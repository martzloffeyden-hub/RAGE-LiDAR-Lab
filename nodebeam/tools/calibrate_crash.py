"""Crash-curve calibration of the NodeBeam car against the lab's Campbell reference.

Calibration targets: residual crush at 15, 56 and 80 km/h (Campbell law) and the
56 km/h pulse mean (22 g, middle of the physical range). Cost = rms crush error / 5 cm
+ |pulse mean - 22 g| / 5 g (declared weights). Engine setback fixed at 0.10 m.
Hold-out points (reported, never fitted): residual crush at 30, 50 and 64 km/h.
Grid search over three shape parameters; writes results/calibration.json.
Usage: python -B tools/calibrate_crash.py [bin/nodebeam.exe] [results/calibration]
"""
import itertools
import json
import os
import subprocess
import sys

EXE = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join('bin', 'nodebeam.exe'))
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.join('results', 'calibration')
REF = json.load(open(os.path.join(os.path.dirname(__file__), '..', 'reference', 'physical.json')))['wall_residual_crush_m']
FIT = ['15', '56', '80']
HOLD = ['30', '50', '64']


SETBACK = 0.10
PULSE_TARGET = 22.0


def run_full(speed, deform, bumper, firewall):
    name = 'cal_%s_%d_%.2f_%.2f' % (speed, deform, bumper, firewall)
    subprocess.run([EXE, 'wall', 'speed=' + speed, 'deform=%d' % deform, 'bumper=%.2f' % bumper, 'firewall=%.2f' % firewall,
                    'setback=%.2f' % SETBACK, 'out=' + OUT, 'name=' + name], check=True, capture_output=True)
    return json.load(open(os.path.join(OUT, name + '.json')))


def run(speed, deform, bumper, firewall):
    return run_full(speed, deform, bumper, firewall)['crush_residual_m']


def main():
    os.makedirs(OUT, exist_ok=True)
    rows = []
    for deform, bumper, firewall in itertools.product([16000, 18000, 20000, 22000], [0.8, 1.1, 1.4], [1.6, 2.4, 3.2]):
        full = {s: run_full(s, deform, bumper, firewall) for s in FIT}
        c = {s: full[s]['crush_residual_m'] for s in FIT}
        pulse = full['56']['pulse_mean_g']
        err = (sum((c[s] - REF[s]) ** 2 for s in FIT) / len(FIT)) ** 0.5
        cost = err / 0.05 + abs(pulse - PULSE_TARGET) / 5.0
        rows.append({'deform': deform, 'bumper': bumper, 'firewall': firewall, 'crush': c, 'pulse_mean_56_g': pulse, 'rms_error_m': err, 'cost': cost})
        print('%6d %.2f %.2f  %s  pulse %.1f g  rms %.3f  cost %.2f' % (deform, bumper, firewall, ' '.join('%s:%.3f' % (s, c[s]) for s in FIT), pulse, err, cost), flush=True)
    best = min(rows, key=lambda r: r['cost'])
    hold = {s: run(s, best['deform'], best['bumper'], best['firewall']) for s in HOLD}
    result = {'reference': REF, 'engine_setback_m': SETBACK, 'pulse_target_g': PULSE_TARGET, 'cost': 'rms crush / 0.05 m + |pulse - 22 g| / 5 g', 'fit_speeds_kmh': FIT, 'holdout_speeds_kmh': HOLD, 'grid': rows, 'best': best,
              'holdout_crush': hold, 'holdout_error_m': {s: hold[s] - REF[s] for s in HOLD}}
    json.dump(result, open(os.path.join(OUT, '..', 'calibration.json'), 'w'), indent=1)
    print('best', best, 'holdout', hold)


if __name__ == '__main__':
    main()
