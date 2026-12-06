"""Build, test and run every NodeBeam scenario, then compare with the references.

Usage (from the repository root or from nodebeam/):
    python -B nodebeam/tools/run_all.py [--quick]

Writes nodebeam/results/: build.log, unit_tests.txt, one CSV/JSON per scenario,
summary.json, gap.json, gap_table.md, determinism.json, SHA256SUMS.txt and the SVG
figures under nodebeam/figures/. Needs MinGW-w64 g++ (C++17) and Python 3.10+.
"""
import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SRC = os.path.join(ROOT, 'src')
BIN = os.path.join(ROOT, 'bin')
RES = os.path.join(ROOT, 'results')
FIG = os.path.join(ROOT, 'figures')
EXE = os.path.join(BIN, 'nodebeam.exe' if os.name == 'nt' else 'nodebeam')
TEST = os.path.join(BIN, 'nb_tests.exe' if os.name == 'nt' else 'nb_tests')
FLAGS = ['-std=c++17', '-O2', '-Wall', '-Wextra']
STATIC = ['-static'] if os.name == 'nt' else []

SCENARIOS = [
    ('settle', []),
    ('wall', ['speed=15']), ('wall', ['speed=30']), ('wall', ['speed=50']),
    ('wall', ['speed=56', 'replay=1']), ('wall', ['speed=64']), ('wall', ['speed=80']),
    ('offset', ['speed=56', 'replay=1']), ('pole', ['speed=30', 'replay=1']),
    ('repeat', ['speed=30', 'times=2']),
    ('bounce', []), ('drop', ['height=0.5']),
    ('accel', []), ('brake', ['speed=100']),
    ('stepsteer', ['speed=80', 'input=0.06']),
    ('lanechange', ['speed=60']), ('lanechange', ['speed=80', 'replay=1']),
    ('skidpad', ['radius=40']),
    ('baseline', ['speed=40']), ('kerb', ['speed=60', 'height=0.20', 'angle=60']), ('offsetdrive', ['speed=30']),
]
QUICK = {'settle', 'wall', 'bounce', 'brake', 'stepsteer', 'baseline'}


def portable(text):
    # logs must not carry machine-specific absolute paths (user names, install folders)
    gxx = shutil.which('g++') or 'g++'
    top = os.path.dirname(ROOT)
    for prefix in (top + os.sep, top.replace(os.sep, '/') + '/'):
        text = text.replace(prefix, '')
    return text.replace(gxx, 'g++')


def sh(cmd, log=None):
    p = subprocess.run(cmd, capture_output=True, text=True)
    if log:
        with open(log, 'a', encoding='utf-8') as f:
            f.write(portable('$ ' + ' '.join(cmd) + '\n' + p.stdout + p.stderr + 'exit %d\n' % p.returncode))
    return p


def build():
    os.makedirs(BIN, exist_ok=True)
    log = os.path.join(RES, 'build.log')
    open(log, 'w').close()
    gxx = shutil.which('g++')
    if not gxx:
        sys.exit('g++ not found on PATH')
    sh([gxx, '--version'], log)
    core = os.path.join(SRC, 'nb_core.cpp')
    a = sh([gxx] + FLAGS + STATIC + ['-o', TEST, core, os.path.join(SRC, 'nb_tests.cpp')], log)
    b = sh([gxx] + FLAGS + STATIC + ['-o', EXE, core, os.path.join(SRC, 'nb_vehicle.cpp'), os.path.join(SRC, 'nb_main.cpp')], log)
    if a.returncode or b.returncode:
        sys.exit('build failed, see ' + log)
    warnings = sum(l.count('warning:') for l in open(log, encoding='utf-8'))
    return warnings


def run_scenario(name, args, out=RES):
    p = sh([EXE, name] + args + ['out=' + out])
    if p.returncode:
        raise RuntimeError('%s %s failed: %s' % (name, args, p.stderr))
    return p.stdout.strip()


def load_metrics():
    m = {}
    for f in sorted(os.listdir(RES)):
        if f.endswith('.json') and not f.endswith('.replay.json') and f not in ('summary.json', 'gap.json', 'determinism.json', 'calibration.json'):
            d = json.load(open(os.path.join(RES, f), encoding='utf-8'))
            if 'scenario' in d:
                m[d['scenario']] = d
    return m


def sha(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        h.update(f.read())
    return h.hexdigest()


def determinism():
    tmp = os.path.join(RES, '_det')
    os.makedirs(tmp, exist_ok=True)
    digests = []
    for _ in range(2):
        run_scenario('wall', ['speed=56', 'name=det'], tmp)
        digests.append(sha(os.path.join(tmp, 'det.csv')))
    shutil.rmtree(tmp)
    return {'scenario': 'wall speed=56', 'csv_sha256': digests, 'identical': digests[0] == digests[1]}


# ------------------------------------------------------------------ comparison
def band(value, lo, hi):
    if value is None:
        return 'n/a'
    return 'inside' if lo <= value <= hi else ('below' if value < lo else 'above')


def load_captures(folder=os.path.join(ROOT, 'reference', 'beamng_captures')):
    # BeamNG captures written by beamng-capture/capture_beamng.py (none exist yet)
    caps = {}
    if os.path.isdir(folder):
        for f in os.listdir(folder):
            if f.endswith('.json'):
                d = json.load(open(os.path.join(folder, f), encoding='utf-8'))
                caps[d.get('scenario', f[:-5])] = d
    return caps


def compare(M, captures=None):
    captures = load_captures() if captures is None else captures
    phys = json.load(open(os.path.join(ROOT, 'reference', 'physical.json'), encoding='utf-8'))
    bng = json.load(open(os.path.join(ROOT, 'reference', 'beamng_published.json'), encoding='utf-8'))
    rows = []

    def add(group, metric, value, ref, ref_kind, verdict, note=''):
        rows.append({'group': group, 'metric': metric, 'model': value, 'reference': ref, 'reference_kind': ref_kind,
                     'verdict': verdict, 'note': note})

    cam = phys['wall_residual_crush_m']
    fit = {'15', '56', '80'}
    for s in ['15', '30', '50', '56', '64', '80']:
        d = M.get('wall_%skmh' % s)
        if not d:
            continue
        c = d['crush_residual_m']
        rel = (c - cam[s]) / cam[s]
        add('crash', 'residual crush, rigid wall %s km/h (m)' % s, round(c, 3), cam[s], 'physical (Campbell law)',
            ('within 25 %' if abs(rel) <= 0.25 else 'outside 25 %') + ' (%+.0f %%)' % (100 * rel),
            'calibration point' if s in fit else 'hold-out')
    w = M.get('wall_56kmh', {})
    p = phys['wall_56kmh_pulse']
    if w:
        add('crash', 'pulse mean, 56 km/h (g, time to zero)', round(w['pulse_mean_g'], 1), p['mean_g_time_to_zero'], 'physical range',
            band(w['pulse_mean_g'], *p['mean_g_time_to_zero']))
        add('crash', 'pulse peak, 56 km/h (g, CFC 60)', round(w['pulse_peak_g_cfc60'], 1), p['peak_g_cfc60'], 'physical range',
            band(w['pulse_peak_g_cfc60'], *p['peak_g_cfc60']))
        add('crash', 'pulse duration, 56 km/h (s)', round(w['pulse_duration_s'], 3), p['duration_s'], 'physical range',
            band(w['pulse_duration_s'], *p['duration_s']))
        add('crash', 'restitution, 56 km/h', round(w['restitution'], 3), p['restitution'], 'physical range', band(w['restitution'], *p['restitution']))
    w15 = M.get('wall_15kmh')
    if w15:
        r = phys['wall_15kmh_restitution']['range']
        add('crash', 'restitution, 15 km/h', round(w15['restitution'], 3), r, 'physical range', band(w15['restitution'], *r))
    b = M.get('bounce')
    if b:
        add('suspension', 'heave frequency (Hz)', round(b['heave_frequency_static_hz'], 2), phys['ride']['heave_frequency_hz'], 'physical range',
            band(b['heave_frequency_static_hz'], *phys['ride']['heave_frequency_hz']))
        add('suspension', 'heave damping ratio', round(b['heave_damping_ratio'], 2), phys['ride']['damping_ratio'], 'physical range',
            band(b['heave_damping_ratio'], *phys['ride']['damping_ratio']))
    st = M.get('stepsteer_80kmh')
    h = phys['handling_80kmh']
    if st:
        add('driving', 'yaw-rate response time, 80 km/h step (s)', round(st['yaw_response_time_s'], 3), h['yaw_response_time_s'], 'physical range',
            band(st['yaw_response_time_s'], *h['yaw_response_time_s']))
        add('driving', 'roll gradient (deg/g)', round(st['roll_gradient_deg_per_g'], 1), h['roll_gradient_deg_per_g'], 'physical range',
            band(st['roll_gradient_deg_per_g'], *h['roll_gradient_deg_per_g']))
    sk = M.get('skidpad_r40')
    if sk:
        add('driving', 'steer gradient on a 40 m circle (deg/g)', round(sk['understeer_gradient_deg_per_g'], 2), h['understeer_gradient_deg_per_g'],
            'physical range', band(sk['understeer_gradient_deg_per_g'], *h['understeer_gradient_deg_per_g']), 'path-following driver, noisy')
    br = M.get('brake_100kmh')
    if br:
        add('driving', 'braking 100-0, MFDD (g)', round(br['mfdd_g'], 3), phys['braking_100_0']['mfdd_g'], 'physical range',
            band(br['mfdd_g'], *phys['braking_100_0']['mfdd_g']), 'wheels locked: %s/%s (front/rear)' % (int(br['front_locked']), int(br['rear_locked'])))
    cov = bng['ibishu_covet_1_5_dxi_m']
    ac = M.get('accel')
    if ac:
        for key, ref, label in (('t_0_100kmh_s', cov['zero_to_100_kmh_s'], '0-100 km/h (s)'), ('v_max_kmh', cov['top_speed_kmh'], 'top speed (km/h)')):
            v = ac[key]
            rel = (v - ref) / ref
            add('driving', label, round(v, 2), ref, 'BeamNG published output (Covet 1.5 DXi M)', '%+.0f %%' % (100 * rel),
                'gear ratios, drag area and launch are hypotheses; BeamNG does not publish them')
    for nm, label in (('baseline_40kmh_drive', 'undamaged car, steering locked, 60 m'), ('kerb_60kmh_drive', 'after 20 cm kerb at 60 km/h, 60 m'),
                      ('offset_30kmh_drive', 'after 30 % offset crash at 30 km/h, 60 m')):
        d = M.get(nm)
        if d:
            add('damage-to-driving', 'lateral drift (m): ' + label, round(d['drift_after_60m_m'], 3), 'no numeric reference', 'qualitative (BeamNG: damaged cars pull)',
                'measured', 'toe FL %.2f deg, FR %.2f deg' % (d['toe_front_left_deg'], d['toe_front_right_deg']))
    for scen, cap in sorted(captures.items()):
        mine = M.get(scen, {})
        for key, val in cap.items():
            if isinstance(val, (int, float)) and key in mine and key not in ('speed_kmh',):
                rel = (mine[key] - val) / val if val else float('nan')
                add('BeamNG capture', '%s %s' % (scen, key), round(mine[key], 3), round(val, 3), 'BeamNG capture (capture_beamng.py)',
                    '%+.0f %%' % (100 * rel), cap.get('captured', ''))
    rp = M.get('repeat_2x30kmh')
    if rp:
        add('irreversibility', 'second 30 km/h hit adds (m)', round(rp['increment_hit2_m'], 3), 'positive and smaller than the first', 'qualitative',
            'inside' if 0 < rp['increment_hit2_m'] < rp['increment_hit1_m'] else 'outside', 'first hit %.3f m' % rp['increment_hit1_m'])
    return rows


def gap_table(rows):
    out = ['| Group | Metric | Model | Reference | Kind | Verdict | Note |', '|---|---|---|---|---|---|---|']
    for r in rows:
        ref = r['reference']
        if isinstance(ref, list):
            ref = '%s-%s' % (ref[0], ref[1])
        out.append('| %s | %s | %s | %s | %s | %s | %s |' % (r['group'], r['metric'], r['model'], ref, r['reference_kind'], r['verdict'], r['note']))
    return '\n'.join(out) + '\n'


# ------------------------------------------------------------------ figures
def figures(M):
    sys.path.insert(0, HERE)
    import svgplot  # noqa: E402
    os.makedirs(FIG, exist_ok=True)
    phys = json.load(open(os.path.join(ROOT, 'reference', 'physical.json'), encoding='utf-8'))
    cam = phys['wall_residual_crush_m']
    speeds = [15, 30, 50, 56, 64, 80]
    model = [(s, M['wall_%dkmh' % s]['crush_residual_m']) for s in speeds if 'wall_%dkmh' % s in M]
    ref = [(int(s), v) for s, v in sorted(cam.items(), key=lambda kv: int(kv[0]))]
    lo = [(x, 0.75 * y) for x, y in ref]
    hi = [(x, 1.25 * y) for x, y in ref]
    sbv = [(15, 0.05), (30, 0.17), (50, 0.50), (80, 0.86)]   # SoftBody V 2, offline cage (repo softbody-v/README.md)
    gta = [(50, 0.095)]                                      # GTA V alone, in-game E8: 8-11 cm sheet metal at 50 km/h
    svgplot.lines(os.path.join(FIG, 'crush-vs-speed.svg'), 'Residual crush, full-width rigid wall', 'Impact speed (km/h)', 'Residual crush (m)',
                  [('Campbell law (physical)', ref, 'ref'), ('NodeBeam prototype', model, 'a'), ('SoftBody V 2 cage (offline)', sbv, 'b'),
                   ('GTA V alone, visible dent (in game, E8)', gta, 'c')], band=(lo, hi), points=True)
    import csv
    rows = list(csv.DictReader(open(os.path.join(RES, 'wall_56kmh.csv'), encoding='utf-8')))
    t = [float(r['t']) for r in rows]
    t0 = M['wall_56kmh']['t_contact_s']
    v = [float(r['vx_cabin']) for r in rows]
    acc = []
    for i in range(1, len(v) - 1, 4):
        acc.append(((t[i] - t0) * 1000, -(v[i + 1] - v[i - 1]) / (t[i + 1] - t[i - 1]) / 9.81))
    acc = [p for p in acc if 0 <= p[0] <= 150]
    crush = [((float(r['t']) - t0) * 1000, float(r['crush'])) for r in rows[::4] if 0 <= (float(r['t']) - t0) * 1000 <= 150]
    svgplot.lines(os.path.join(FIG, 'pulse-56kmh.svg'), 'Cabin deceleration at 56 km/h (unfiltered, 2 ms samples)', 'Time after contact (ms)', 'Deceleration (g)',
                  [('cabin floor average', acc, 'a')])
    svgplot.lines(os.path.join(FIG, 'crush-56kmh.svg'), 'Crush history at 56 km/h', 'Time after contact (ms)', 'Crush (m)', [('bumper to B-pillar', crush, 'a')])
    rows = list(csv.DictReader(open(os.path.join(RES, 'stepsteer_80kmh.csv'), encoding='utf-8')))
    yaw = [(float(r['t']) - 2.0, float(r['yaw_rate']) * 57.2958) for r in rows if 1.5 <= float(r['t']) <= 4.0]
    st = [(float(r['t']) - 2.0, float(r['steer_deg']) * 7) for r in rows if 1.5 <= float(r['t']) <= 4.0]
    svgplot.lines(os.path.join(FIG, 'stepsteer-80kmh.svg'), 'Step steer at 80 km/h', 'Time after the step (s)', 'deg/s',
                  [('yaw rate', yaw, 'a'), ('road-wheel steer x 7 (deg)', st, 'b')])
    drift = []
    for nm, label, key in (('baseline_40kmh_drive', 'undamaged', 'ref'), ('kerb_60kmh_drive', 'after kerb strike', 'b'), ('offset_30kmh_drive', 'after offset crash', 'a')):
        p = os.path.join(RES, nm + '.csv')
        if os.path.exists(p):
            rr = list(csv.DictReader(open(p, encoding='utf-8')))
            drift.append((label, [(float(r['x']), float(r['y'])) for r in rr], key))
    svgplot.lines(os.path.join(FIG, 'damage-drift.svg'), 'Coasting with the steering locked at zero', 'Distance (m)', 'Lateral drift (m)', drift)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--quick', action='store_true', help='run a subset (CI smoke test)')
    a = ap.parse_args()
    os.makedirs(RES, exist_ok=True)
    warnings = build()
    t = sh([TEST])
    open(os.path.join(RES, 'unit_tests.txt'), 'w', encoding='utf-8').write(t.stdout + 'exit %d\n' % t.returncode)
    print(t.stdout.strip().splitlines()[-1], '| build warnings:', warnings)
    for name, args in SCENARIOS:
        if a.quick and name not in QUICK:
            continue
        print(run_scenario(name, args)[:300], flush=True)
    M = load_metrics()
    json.dump(M, open(os.path.join(RES, 'summary.json'), 'w', encoding='utf-8'), indent=1, sort_keys=True)
    det = determinism()
    json.dump(det, open(os.path.join(RES, 'determinism.json'), 'w'), indent=1)
    print('determinism:', det['identical'])
    rows = compare(M)
    json.dump(rows, open(os.path.join(RES, 'gap.json'), 'w', encoding='utf-8'), indent=1)
    open(os.path.join(RES, 'gap_table.md'), 'w', encoding='utf-8').write(gap_table(rows))
    if not a.quick:
        figures(M)
    with open(os.path.join(RES, 'SHA256SUMS.txt'), 'w') as f:
        for fn in sorted(os.listdir(RES)):
            p = os.path.join(RES, fn)
            if os.path.isfile(p) and fn != 'SHA256SUMS.txt' and fn != 'build.log':
                f.write('%s  %s\n' % (sha(p), fn))
    if t.returncode or not det['identical']:
        sys.exit(1)


if __name__ == '__main__':
    main()
