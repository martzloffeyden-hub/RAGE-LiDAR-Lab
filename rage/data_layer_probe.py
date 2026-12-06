"""Read-only probe of the plaintext data layer of a local GTA V Legacy install.

The executable's code sections are ciphertext on disk (see static_surface.py),
so the statically readable engine layer is the data the engine loads. This probe
reads two such tables from the local archives and writes only a few counters
and values (no file is copied):
  - common/data/gameconfig.xml: declared pool sizes whose names relate to
    physics, collision, fragments, wheels, vehicles or shape tests;
  - common/data/materials/materials.dat: number of material rows, the column
    names of the physical coefficients and three example rows.

Needs PyMateria (shipped with the Sollumz add-on for Blender). Run with the
Blender Python, for example:
  "<Blender>/5.2/python/bin/python.exe" -I rage/data_layer_probe.py "<GTA V folder>" OUT.json [SITE_PACKAGES]
"""
import io
import json
import os
import re
import site
import sys

KEYS = ('shape', 'probe', 'worldprobe', 'phys', 'frag', 'phinst', 'bound', 'collision',
        'vehicle', 'wheel', 'deform', 'contact', 'manifold')
EXAMPLES = ('TARMAC', 'CONCRETE', 'CAR_METAL')


def main():
    game, out = sys.argv[1], sys.argv[2]
    sp = sys.argv[3] if len(sys.argv) > 3 else os.path.expandvars(
        r'%APPDATA%\Blender Foundation\Blender\5.2\config\sollumz\data\lib\python3.13\site-packages')
    site.addsitedir(sp)
    from pymateria.rpf7 import PackFile

    archives = [os.path.join(game, 'mods', 'update', 'update.rpf'),
                os.path.join(game, 'update', 'update.rpf'), os.path.join(game, 'common.rpf')]
    found = {}
    failures = []
    for path in archives:
        if not os.path.isfile(path):
            continue
        try:
            pack = PackFile.import_rpf(path)  # keep the pack alive while its entries are exported
            entries = pack.get_all_entries()
        except Exception as ex:  # noqa: BLE001 - report and continue
            failures.append([os.path.basename(path), str(ex)])
            continue
        for e in entries:
            fp = str(e.full_path).lower()
            name = fp.rsplit('/', 1)[-1]
            if name not in ('gameconfig.xml', 'materials.dat') or name in found:
                continue
            buf = io.BytesIO()
            try:
                e.entry.export(buf)
            except Exception as ex:  # noqa: BLE001
                failures.append([fp, str(ex)])
                continue
            found[name] = (os.path.relpath(path, game).replace('\\', '/'), fp, buf.getvalue().decode('latin-1'))
    res = {'archives_failed': failures}
    if 'gameconfig.xml' in found:
        arc, fp, txt = found['gameconfig.xml']
        pools = {m.group(1): int(m.group(2)) for m in re.finditer(
            r'<PoolName>([^<]*)</PoolName>\s*<PoolSize value="(\d+)"', txt)}
        res['gameconfig'] = {'archive': arc, 'entry': fp, 'pools_declared': len(pools),
                             'physics_related_pools': {k: v for k, v in pools.items()
                                                       if any(t in k.lower() for t in KEYS)},
                             'pools_matching_shape_or_probe': sorted(
                                 k for k in pools if 'shape' in k.lower() or 'probe' in k.lower())}
    if 'materials.dat' in found:
        arc, fp, txt = found['materials.dat']
        rows = [l.split() for l in txt.splitlines() if l.strip() and not l.lstrip().startswith('#')]
        rows = [r for r in rows if len(r) > 8 and re.match(r'^[A-Z0-9_]+$', r[0])]
        cols = [c for c in ('RAGE_FRICTION', 'RAGE_ELASTICITY', 'DENSITY', 'TYRE_GRIP', 'WET_GRIP') if c in txt]
        res['materials'] = {'archive': arc, 'entry': fp, 'rows': len(rows), 'coefficient_columns': cols,
                            'examples': {r[0]: {'RAGE_FRICTION': float(r[6]), 'RAGE_ELASTICITY': float(r[7]),
                                                'DENSITY': float(r[8]), 'TYRE_GRIP': float(r[9])}
                                         for r in rows if r[0] in EXAMPLES}}
    with open(out, 'w', encoding='utf-8') as f:
        json.dump(res, f, indent=1)
    print(json.dumps({k: (v if k != 'gameconfig' else v['physics_related_pools']) for k, v in res.items()})[:1500])


if __name__ == '__main__':
    main()
