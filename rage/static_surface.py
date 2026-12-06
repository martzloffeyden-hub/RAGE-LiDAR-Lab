"""Static surface census of a Windows x64 PE (read-only, nothing is executed).

Measures what a static decompiler can actually read in a binary:
  1. per-section Shannon entropy and the share of 4 KiB pages at >= 7.8 bits/byte;
  2. unwind/prologue consistency: for every x64 exception-table entry, the
     canonical encodings of the declared PUSH_NONVOL / ALLOC_SMALL / ALLOC_LARGE
     prologue operations must be present at the offsets the unwind data gives
     (plaintext MSVC code passes almost always; ciphertext almost never);
  3. RTTI census: MSVC type descriptors (".?AV"/".?AU" names) and their
     complete object locators, vtables and the share of vtable slots that land
     on an exception-table function start.
Only counts and digests are written; no code bytes and no names leave the file
except the namespace-level family counters.

Usage:
  python -B rage/static_surface.py OUT.json TARGET.exe [--control FILE ...]
"""
import argparse
import hashlib
import json
import math
import re
import struct
import sys
from collections import Counter


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def entropy(buf):
    if not buf:
        return 0.0
    c = Counter(buf)
    n = len(buf)
    return -sum(v / n * math.log2(v / n) for v in c.values())


class PE:
    def __init__(self, path):
        self.data = open(path, 'rb').read()
        d = self.data
        e_lfanew = struct.unpack_from('<I', d, 0x3C)[0]
        if d[e_lfanew:e_lfanew + 4] != b'PE\0\0':
            raise ValueError('not a PE file')
        coff = e_lfanew + 4
        self.machine, nsec = struct.unpack_from('<HH', d, coff)
        opt_size = struct.unpack_from('<H', d, coff + 16)[0]
        opt = coff + 20
        magic = struct.unpack_from('<H', d, opt)[0]
        if magic != 0x20B:
            raise ValueError('not PE32+')
        self.image_base = struct.unpack_from('<Q', d, opt + 24)[0]
        ndirs = struct.unpack_from('<I', d, opt + 108)[0]
        self.dirs = [struct.unpack_from('<II', d, opt + 112 + 8 * i) for i in range(ndirs)]
        sec = opt + opt_size
        self.sections = []
        for i in range(nsec):
            name = d[sec:sec + 8].rstrip(b'\0').decode('latin-1')
            vsize, rva, rsize, roff = struct.unpack_from('<IIII', d, sec + 8)
            flags = struct.unpack_from('<I', d, sec + 36)[0]
            self.sections.append(dict(index=i, name=name, rva=rva, vsize=vsize,
                                      raw_off=roff, raw_size=rsize, flags=flags))
            sec += 40

    def section_of(self, rva):
        for s in self.sections:
            if s['rva'] <= rva < s['rva'] + max(s['vsize'], s['raw_size']):
                return s
        return None

    def off(self, rva):
        s = self.section_of(rva)
        if s is None or rva - s['rva'] >= s['raw_size']:
            return None
        return s['raw_off'] + rva - s['rva']

    def is_exec(self, s):
        return bool(s['flags'] & 0x20000000)


def section_table(pe):
    rows = []
    for s in pe.sections:
        raw = pe.data[s['raw_off']:s['raw_off'] + s['raw_size']]
        pages = [raw[i:i + 4096] for i in range(0, len(raw) - 4095, 4096)]
        hi = sum(1 for p in pages if entropy(p) >= 7.8)
        rows.append(dict(index=s['index'], name=s['name'], executable=pe.is_exec(s),
                         raw_bytes=s['raw_size'], entropy_bits_per_byte=round(entropy(raw), 4),
                         pages_4k=len(pages), pages_entropy_ge_7_8=hi))
    return rows


def unwind_census(pe):
    rva, size = pe.dirs[3] if len(pe.dirs) > 3 else (0, 0)
    out = dict(entries=0, chained=0, tested=0, consistent=0, inconsistent=0,
               untestable=0, ops_checked=0, ops_matched=0)
    starts = set()
    if not rva or not size:
        return out, starts
    base = pe.off(rva)
    for k in range(size // 12):
        b, e, u = struct.unpack_from('<III', pe.data, base + 12 * k)
        if b == 0 and e == 0:
            continue
        out['entries'] += 1
        starts.add(b)
        uo = pe.off(u & ~1)
        fo = pe.off(b)
        if uo is None or fo is None:
            out['untestable'] += 1
            continue
        vf, prolog, ncodes = pe.data[uo], pe.data[uo + 1], pe.data[uo + 2]
        version, flags = vf & 7, vf >> 3
        if flags & 4:  # UNW_FLAG_CHAININFO
            out['chained'] += 1
        if version not in (1, 2):
            out['untestable'] += 1
            continue
        slots = [struct.unpack_from('<BB', pe.data, uo + 4 + 2 * i) for i in range(ncodes)]
        checks = []
        i = 0
        while i < len(slots):
            off, opinfo = slots[i]
            op, info = opinfo & 15, opinfo >> 4
            if op == 0:  # PUSH_NONVOL: push reg ends at off
                checks.append(('push', off, info))
                i += 1
            elif op == 1:  # ALLOC_LARGE
                if info == 0 and i + 1 < len(slots):
                    sz = (slots[i + 1][0] | (slots[i + 1][1] << 8)) * 8
                    checks.append(('alloc_large', off, sz))
                    i += 2
                elif i + 2 < len(slots):
                    lo = slots[i + 1][0] | (slots[i + 1][1] << 8)
                    hi = slots[i + 2][0] | (slots[i + 2][1] << 8)
                    checks.append(('alloc_large', off, lo | (hi << 16)))
                    i += 3
                else:
                    break
            elif op == 2:  # ALLOC_SMALL
                checks.append(('alloc_small', off, info * 8 + 8))
                i += 1
            elif op in (4, 8):
                i += 2
            elif op in (5, 9):
                i += 3
            else:
                i += 1
        if not checks:
            out['untestable'] += 1
            continue
        out['tested'] += 1
        ok_all = True
        d = pe.data
        for kind, end, val in checks:
            out['ops_checked'] += 1
            p = fo + end
            ok = False
            if kind == 'push':
                ok = p >= 1 and d[p - 1] == 0x50 + (val & 7) and (val < 8 or (p >= 2 and d[p - 2] == 0x41))
            elif kind == 'alloc_small':
                ok = p >= 4 and d[p - 4:p - 1] == b'\x48\x83\xec' and d[p - 1] == val
            elif kind == 'alloc_large':
                ok = p >= 7 and d[p - 7:p - 4] == b'\x48\x81\xec' and struct.unpack_from('<I', d, p - 4)[0] == val
            if ok:
                out['ops_matched'] += 1
            else:
                ok_all = False
        if ok_all:
            out['consistent'] += 1
        else:
            out['inconsistent'] += 1
    out['consistency_rate'] = round(out['consistent'] / out['tested'], 6) if out['tested'] else None
    return out, starts


FAMILIES = [
    ('rage_physics_ph', re.compile(r'^\.\?A[VU]ph[A-Z]\w*@rage@@')),
    ('rage_fragments_frag', re.compile(r'^\.\?A[VU]frag\w*@rage@@')),
    ('rage_other', re.compile(r'@rage@@$')),
    ('game_vehicle', re.compile(r'^\.\?A[VU]C\w*(Vehicle|Automobile|Wheel|Bike|Heli|Plane|Boat|Trailer)\w*@@')),
    ('game_physical', re.compile(r'^\.\?A[VU]C\w*(Physic|Physical|Collision|Deform|Damage|Frag)\w*@@')),
]


def rtti_census(pe, starts):
    d = pe.data
    names = {}
    for m in re.finditer(rb'\.\?A[VU][\x20-\x7e]{1,512}?@@\0', d):
        off = m.start()
        rva = None
        for s in pe.sections:
            if s['raw_off'] <= off < s['raw_off'] + s['raw_size']:
                rva = s['rva'] + off - s['raw_off']
        if rva is not None:
            names[rva - 16] = m.group(0)[:-1].decode('latin-1')
    fam = Counter()
    for n in names.values():
        for key, rx in FAMILIES:
            if rx.search(n):
                fam[key] += 1
                break
        else:
            fam['other'] += 1
    # complete object locators: signature 1, pTypeDescriptor in names, pSelf == own RVA
    cols = {}
    for s in pe.sections:
        if pe.is_exec(s):
            continue
        raw = d[s['raw_off']:s['raw_off'] + s['raw_size']]
        for i in range(0, len(raw) - 23, 4):
            if raw[i] != 1 or raw[i + 1:i + 4] != b'\0\0\0':
                continue
            sig, _o, _c, td, cd, me = struct.unpack_from('<IIIIII', raw, i)
            if sig == 1 and td in names and me == s['rva'] + i:
                cols[s['rva'] + i] = td
    text = [s for s in pe.sections if pe.is_exec(s)]

    def in_text(va):
        r = va - pe.image_base
        return any(s['rva'] <= r < s['rva'] + s['vsize'] for s in text)

    vt = Counter()
    slots_total = slots_on_start = 0
    fam_slots = Counter()
    for s in pe.sections:
        if pe.is_exec(s):
            continue
        raw = d[s['raw_off']:s['raw_off'] + s['raw_size']]
        for i in range(0, len(raw) - 15, 8):
            q = struct.unpack_from('<Q', raw, i)[0]
            r = q - pe.image_base
            if r not in cols:
                continue
            n = 0
            j = i + 8
            while j + 8 <= len(raw):
                va = struct.unpack_from('<Q', raw, j)[0]
                if not in_text(va):
                    break
                n += 1
                slots_total += 1
                if (va - pe.image_base) in starts:
                    slots_on_start += 1
                j += 8
            nm = names[cols[r]]
            key = next((k for k, rx in FAMILIES if rx.search(nm)), 'other')
            vt[key] += 1
            fam_slots[key] += n
    return dict(type_descriptors=len(names), by_family=dict(fam),
                complete_object_locators=len(cols), vtables_by_family=dict(vt),
                vtable_slots=slots_total, vtable_slots_on_exception_starts=slots_on_start,
                vtable_slots_by_family=dict(fam_slots))


def census(path, with_rtti):
    pe = PE(path)
    unw, starts = unwind_census(pe)
    lfanew = struct.unpack_from('<I', pe.data, 0x3C)[0]
    res = dict(file=path.replace('\\', '/').split('/')[-1], sha256=sha256(path), bytes=len(pe.data),
               msvc_rich_header=b'Rich' in pe.data[:lfanew],
               sections=section_table(pe), unwind=unw)
    if with_rtti:
        res['rtti'] = rtti_census(pe, starts)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('target')
    ap.add_argument('--control', action='append', default=[])
    a = ap.parse_args()
    report = dict(method=__doc__.strip().splitlines()[0], target=census(a.target, True),
                  controls=[census(c, False) for c in a.control])
    with open(a.out, 'w', encoding='utf-8') as f:
        json.dump(report, f, indent=1)
    t = report['target']
    print('target', t['file'], t['sha256'][:16], 'unwind', t['unwind']['consistent'], '/', t['unwind']['tested'])
    for c in report['controls']:
        print('control', c['file'], 'unwind', c['unwind']['consistent'], '/', c['unwind']['tested'])


if __name__ == '__main__':
    sys.exit(main())
