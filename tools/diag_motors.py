#!/usr/bin/env python3
"""
Crazyflie motor diagnosis. Two tests:

  python3 diag_motors.py spin   # spins ONE motor at a time (M1, M2, M3, M4), 3 s each
  python3 diag_motors.py log    # tries a 0.3 m take-off and records what each motor gets

Run from the drone-control-framework folder with its .venv active (uses cflib).
Ctrl+C at any time stops all motors.
"""
import csv
import sys
import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

URI = 'radio://0/80/2M/E7E7E7E7E7'
WHERE = {1: 'front right (next to the power button)', 2: 'back right',
         3: 'back left', 4: 'front left'}


def setp(cf, name, value):
    cf.param.set_value(name, str(value))
    time.sleep(0.05)


def motors_off(cf):
    for i in (1, 2, 3, 4):
        setp(cf, f'motorPowerSet.m{i}', 0)
    setp(cf, 'motorPowerSet.enable', 0)


def spin_test(cf, power):
    print(f'\nEach motor spins alone for 3 s at power {power} (of 65535).')
    print('Watch WHICH corner spins, and hold a tissue ~10 cm ABOVE it:')
    print('  tissue pulled DOWN toward the propeller = correct')
    print('  tissue blown UP = wrong (that corner pushes the drone down)\n')
    cf.supervisor.send_arming_request(True)
    time.sleep(1.0)
    motors_off(cf)
    setp(cf, 'motorPowerSet.enable', 1)
    try:
        for i in (1, 2, 3, 4):
            print(f'>>> M{i}: should be the {WHERE[i]} motor (label M{i} on the board)')
            setp(cf, f'motorPowerSet.m{i}', power)
            time.sleep(3.0)
            setp(cf, f'motorPowerSet.m{i}', 0)
            time.sleep(1.5)
    finally:
        motors_off(cf)
        cf.supervisor.send_arming_request(False)
        print('\nmotors off, disarmed')


def log_test(cf):
    print('\nTake-off attempt to 0.3 m with recording. Stand back 1-2 m.')
    print('If it tilts more than 45 deg the motors are cut automatically.\n')
    rows = []
    state = {'tilt': 0.0, 'stop': False}

    lg = LogConfig(name='diag', period_in_ms=10)
    for v in ('stabilizer.roll', 'stabilizer.pitch'):
        lg.add_variable(v, 'float')
    for i in (1, 2, 3, 4):
        lg.add_variable(f'motor.m{i}', 'uint16_t')
    t0 = time.time()

    def on_log(ts, data, _):
        r, p = data['stabilizer.roll'], data['stabilizer.pitch']
        rows.append([round(time.time() - t0, 3), r, p] + [data[f'motor.m{i}'] for i in (1, 2, 3, 4)])
        state['tilt'] = max(abs(r), abs(p))
        if state['tilt'] > 45 and not state['stop']:
            state['stop'] = True
            cf.loc.send_emergency_stop()

    cf.log.add_config(lg)
    lg.data_received_cb.add_callback(on_log)

    setp(cf, 'commander.enHighLevel', 1)
    setp(cf, 'kalman.resetEstimation', 1)
    setp(cf, 'kalman.resetEstimation', 0)
    time.sleep(1.0)
    for s in range(5, 0, -1):
        print(f'starting in {s}...')
        time.sleep(1.0)
    lg.start()
    cf.supervisor.send_arming_request(True)
    time.sleep(1.0)
    cf.high_level_commander.takeoff(0.3, 2.0)
    end = time.time() + 4.0
    while time.time() < end and not state['stop']:
        time.sleep(0.01)
    if not state['stop']:
        cf.high_level_commander.land(0.0, 2.0)
        time.sleep(2.5)
    lg.stop()
    cf.supervisor.send_arming_request(False)

    name = time.strftime('diag_log_%H%M%S.csv')
    with open(name, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'roll_deg', 'pitch_deg', 'm1', 'm2', 'm3', 'm4'])
        w.writerows(rows)
    print(f'\nsaved {len(rows)} samples to {name}')
    summarize(rows, state['stop'])


def summarize(rows, flipped):
    if not rows:
        print('no data recorded')
        return
    # look at the 0.5 s before the flip (or the whole flight if no flip)
    if flipped:
        i_flip = next(i for i, r in enumerate(rows) if max(abs(r[1]), abs(r[2])) > 45)
        window = rows[max(0, i_flip - 50):i_flip]
        print('FLIPPED. Last 0.5 s before the flip:')
    else:
        window = [r for r in rows if max(r[3:7]) > 0]
        print('Did not flip. Whole flight:')
    if not window:
        print('motors never ran')
        return
    avg = [sum(r[3 + k] for r in window) / len(window) for k in range(4)]
    for k in range(4):
        bar = '#' * int(40 * avg[k] / 65535)
        print(f'  M{k + 1} {WHERE[k + 1]:40s} avg {avg[k]:7.0f}  {bar}')
    hi = max(range(4), key=lambda k: avg[k])
    lo = min(range(4), key=lambda k: avg[k])
    print(f'\nHighest command: M{hi + 1} ({WHERE[hi + 1]})')
    print(f'Lowest command:  M{lo + 1} ({WHERE[lo + 1]})')
    print('The drone pushes HARDEST on the motor that is NOT lifting its corner.')
    print('So the suspect is the high one: check that corner\'s propeller type, '
          'that it is right side up and pressed on, and its connector.')
    last = window[-1]
    print(f'Attitude at the end: roll {last[1]:+.0f} deg, pitch {last[2]:+.0f} deg')


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ('spin', 'log'):
        print(__doc__)
        return
    power = int(sys.argv[2]) if len(sys.argv) > 2 else 12000
    cflib.crtp.init_drivers()
    with SyncCrazyflie(URI, cf=Crazyflie(rw_cache='./cache')) as scf:
        cf = scf.cf
        time.sleep(1.0)
        try:
            if sys.argv[1] == 'spin':
                spin_test(cf, power)
            else:
                log_test(cf)
        except KeyboardInterrupt:
            print('\nCtrl+C: stopping motors')
            cf.loc.send_emergency_stop()
            motors_off(cf)


if __name__ == '__main__':
    main()
