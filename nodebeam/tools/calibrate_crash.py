"""Crash-curve calibration of the NodeBeam car against the lab's Campbell reference.

Fitted: residual crush at 15, 56 and 80 km/h (Campbell law) and the 56 km/h pulse mean
(22 g, middle of the physical range). Cost = rms relative crush error / 5 % + |pulse mean
- 22 g| / 5 g (declared weights). Grid over the bumper and firewall crush forces and the
bumper stiffness, everything else fixed at the defaults of nb_vehicle.h.

Never fitted: 30, 50 and 64 km/h. Their errors in the first version of the car are what
showed that the front had to be rebuilt, so they are not blind any more. 22 and 72 km/h
are: they were first simulated after the parameters had been frozen.

Runs in parallel (one process per simulation); writes results/calibration.json.
Usage: python -B tools/calibrate_crash.py [bin/nodebeam.exe] [results/calibration]
"""
import itertools
import json
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

EXE = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join('bin', 'nodebeam.exe' if os.name == 'nt' else 'nodebeam'))
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.join('results', 'calibration')
REF = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'reference', 'physical.json')))['wall_residual_crush_m']
FIT, KNOWN, BLIND = ['15', '56', '80'], ['30', '50', '64'], ['22', '72']
PULSE_TARGET = 22.0
GRID = {'f0': [80e3, 85e3, 90e3, 95e3], 'f1': [185e3, 200e3, 215e3], 'bumperk': [2.5e6, 3.0e6]}


def run(job):
    speed, params = job
    name = 'cal_%s_%s' % (speed, '_'.join('%g' % v for v in params))
    subprocess.run([EXE, 'wall', 'speed=' + speed, 'out=' + OUT, 'name=' + name] + ['%s=%g' % kv for kv in zip(GRID, params)],
                   check=True, capture_output=True)
    d = json.load(open(os.path.join(OUT, name + '.json')))
    os.remove(os.path.join(OUT, name + '.csv'))
    return d


def main():
    os.makedirs(OUT, exist_ok=True)
    combos = list(itertools.product(*GRID.values()))
    pool = ThreadPoolExecutor(max(1, (os.cpu_count() or 4) - 2))
    jobs = [(s, c) for c in combos for s in FIT]
    done = dict(zip(jobs, pool.map(run, jobs)))
    rows = []
    for c in combos:
        crush = {s: done[s, c]['crush_residual_m'] for s in FIT}
        pulse = done['56', c]['pulse_mean_g']
        rel = (sum((crush[s] / REF[s] - 1) ** 2 for s in FIT) / len(FIT)) ** 0.5
        rows.append({'parameters': dict(zip(GRID, c)), 'crush': crush, 'pulse_mean_56_g': pulse, 'rms_relative_error': rel,
                     'cost': rel / 0.05 + abs(pulse - PULSE_TARGET) / 5.0})
    rows.sort(key=lambda r: r['cost'])
    best = rows[0]
    c = tuple(best['parameters'].values())
    held = dict(zip(KNOWN + BLIND, pool.map(run, [(s, c) for s in KNOWN + BLIND])))
    ref = {s: REF.get(s, (float(s) - 8.0) / 87.27) for s in KNOWN + BLIND}
    result = {'reference': REF, 'pulse_target_g': PULSE_TARGET, 'cost': 'rms relative crush error / 5 % + |pulse - 22 g| / 5 g',
              'fit_speeds_kmh': FIT, 'grid': rows, 'best': best,
              'not_fitted': {s: {'crush_m': held[s]['crush_residual_m'], 'reference_m': ref[s], 'relative_error': held[s]['crush_residual_m'] / ref[s] - 1,
                                 'blind': s in BLIND} for s in KNOWN + BLIND}}
    json.dump(result, open(os.path.join(OUT, '..', 'calibration.json'), 'w'), indent=1)
    for r in rows[:6]:
        print('cost %.2f  %s  %s  pulse %.1f g' % (r['cost'], r['parameters'], ' '.join('%s:%+.0f%%' % (s, 100 * (r['crush'][s] / REF[s] - 1)) for s in FIT), r['pulse_mean_56_g']))
    print('not fitted: ' + ' '.join('%s:%+.0f%%%s' % (s, 100 * v['relative_error'], ' (blind)' if v['blind'] else '') for s, v in result['not_fitted'].items()))


if __name__ == '__main__':
    main()
