"""BeamNG reference capture kit for the NodeBeam scenarios. UNTESTED.

No BeamNG installation was available to the lab when this was written, so this script
has never run. It encodes the protocol, not a result. It needs BeamNG.tech (or a
BeamNG.drive build that accepts BeamNGpy) and `pip install beamngpy`; API names follow
BeamNGpy 1.2x and may need adjusting to the installed version.

It replays the NodeBeam scenarios with BeamNG's own Ibishu Covet and writes one JSON per
scenario into nodebeam/reference/beamng_captures/, using the same metric names as the
prototype (crush_residual_m, restitution, pulse_mean_g, t_0_100kmh_s, ...).
nodebeam/tools/run_all.py then adds a "BeamNG capture" column to the gap table.

Usage:
  python capture_beamng.py --home "<BeamNG folder>" --config vehicles/covet/<file>.pc [--only wall_56kmh]
"""
import argparse
import json
import math
import os
import time

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'reference', 'beamng_captures')
WALL_SPEEDS = [15, 30, 50, 56, 64, 80]
G = 9.81


def bbox_length(vehicle):
    """Front-to-rear length of BeamNG's oriented bounding box (crush proxy)."""
    b = vehicle.get_bbox()
    front = [(b['front_bottom_left'][i] + b['front_bottom_right'][i]) / 2 for i in range(3)]
    rear = [(b['rear_bottom_left'][i] + b['rear_bottom_right'][i]) / 2 for i in range(3)]
    return math.dist(front, rear)


def speed(vehicle):
    vehicle.sensors.poll()
    v = vehicle.state['vel']
    return math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)


def save(name, metrics):
    os.makedirs(OUT, exist_ok=True)
    metrics = dict(metrics, scenario=name, source='BeamNG capture (capture_beamng.py)', captured=time.strftime('%Y-%m-%d %H:%M'))
    with open(os.path.join(OUT, name + '.json'), 'w', encoding='utf-8') as f:
        json.dump(metrics, f, indent=1)
    print(name, metrics)


def wall_test(bng, beamngpy, config, kmh):
    from beamngpy.sensors import AdvancedIMU, Electrics
    sc = beamngpy.Scenario('smallgrid', 'nodebeam_wall_%d' % kmh)
    car = beamngpy.Vehicle('ego', model='covet', part_config=config)
    car.sensors.attach('electrics', Electrics())
    # BeamNG cars face -Y: the wall stands 20 m ahead along -Y, wider than the car
    sc.add_vehicle(car, pos=(0, 0, 0.3), rot_quat=(0, 0, 0, 1))
    sc.add_procedural_mesh(beamngpy.ProceduralCube(name='wall', pos=(0, -20, 1.5), rot_quat=(0, 0, 0, 1), size=(12, 2, 3)))
    sc.make(bng)
    bng.scenario.load(sc)
    bng.scenario.start()
    bng.control.pause()
    imu = AdvancedIMU('imu', bng, car, pos=(0, 0, 0.5), physics_update_time=0.0005, is_send_immediately=True)
    L0 = bbox_length(car)
    v0 = kmh / 3.6
    car.set_velocity(v0, dt=0.1)
    acc, rebound = [], 0.0
    for _ in range(300):            # 300 x 10 ms = 3 s
        bng.control.step(20)        # 20 physics steps of 0.5 ms
        data = imu.poll()
        if isinstance(data, dict):
            for r in data.values():
                acc.append(r.get('accSmooth', r.get('acc', [0, 0, 0])))
        car.sensors.poll()
        rebound = max(rebound, car.state['vel'][1])   # +Y after the car bounces off the wall
    car.control(brake=1)
    bng.control.step(4000)
    L1 = bbox_length(car)
    imu.remove()
    decel = [math.hypot(a[0], a[1]) / G for a in acc] or [float('nan')]
    return {'speed_kmh': kmh, 'crush_residual_m': L0 - L1, 'restitution': rebound / v0, 'pulse_peak_g_unfiltered': max(decel),
            'note': 'crush from the bounding-box length; restitution and pulse need the IMU axes checked on the installed version'}


def drive_tests(bng, beamngpy, config):
    from beamngpy.sensors import Electrics
    sc = beamngpy.Scenario('smallgrid', 'nodebeam_drive')
    car = beamngpy.Vehicle('ego', model='covet', part_config=config)
    car.sensors.attach('electrics', Electrics())
    sc.add_vehicle(car, pos=(0, 0, 0.3), rot_quat=(0, 0, 0, 1))
    sc.make(bng)
    bng.scenario.load(sc)
    bng.scenario.start()
    bng.control.pause()
    res = {}
    car.control(throttle=1, gear=1)
    t, t100, vmax = 0.0, float('nan'), 0.0
    while t < 90:
        bng.control.step(100)       # 50 ms
        t += 0.05
        v = speed(car) * 3.6
        vmax = max(vmax, v)
        if math.isnan(t100) and v >= 100:
            t100 = t
    res['accel'] = {'t_0_100kmh_s': t100, 'v_max_kmh': vmax}
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--home', required=True, help='BeamNG installation folder')
    ap.add_argument('--config', required=True, help='Covet part config, for example vehicles/covet/<1.5 DXi manual>.pc')
    ap.add_argument('--only', default='')
    a = ap.parse_args()
    import beamngpy
    bng = beamngpy.BeamNGpy('localhost', 25252, home=a.home)
    bng.open(launch=True)
    try:
        bng.settings.set_deterministic(2000)
        for kmh in WALL_SPEEDS:
            name = 'wall_%dkmh' % kmh
            if a.only and a.only != name:
                continue
            save(name, wall_test(bng, beamngpy, a.config, kmh))
        if not a.only or a.only == 'accel':
            for name, m in drive_tests(bng, beamngpy, a.config).items():
                save(name, m)
    finally:
        bng.close()


if __name__ == '__main__':
    main()
