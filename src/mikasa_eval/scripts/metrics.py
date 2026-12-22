#!/usr/bin/env python3
"""metrics.py [--mass <kg>] <run_dir>...: one CSV row per run, metrics M2 to M7 as defined in the mikasa-vla MuJoCo study.
metrics.py --trace <run_dir>: height of the lowest side of the beam from hover to landing, 5 Hz."""
import csv
import math
import sys
from pathlib import Path

import yaml

PADS = {'blue': (0.85, -0.55), 'red': (0.85, 0.55)}
BEAM_LENGTH = 0.9  # m between the eyelets, the distance the drones should keep
BEAM_HALF_LENGTH = 0.478
BEAM_RADIUS = 0.028
SETTLE_TIME = 0.5  # s after the release, the MuJoCo runs end there


def read(run_dir):
    with open(run_dir / 'ground_truth.csv') as f:
        return [{k: v if k == 'phase' else float(v) for k, v in row.items()} for row in csv.DictReader(f)]


def tilt(r):
    """angle of the beam axis (its y axis) to the ground, rad"""
    return math.asin(min(1.0, abs(2 * (r['beam_qy'] * r['beam_qz'] + r['beam_qx'] * r['beam_qw']))))


def rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else math.nan


def hover_time(rows):
    return next((r['t'] for r in rows if r['phase'] == 'approach'), math.nan)


def metrics(run_dir, mass=0.4):
    rows = read(run_dir)
    result = yaml.safe_load((run_dir / 'result.yaml').read_text())
    start = hover_time(rows)
    # carry is the time both drones are latched, the ground contact at both ends included
    carry = [r for r in rows if r['t'] >= start and r['uav_1_latched'] and r['uav_2_latched']]
    release = math.nan
    if carry:
        release = next((r['t'] for r in rows if r['t'] > carry[-1]['t']
                        and not r['uav_1_latched'] and not r['uav_2_latched']), math.nan)
    settled = next((r for r in rows if r['t'] >= release + SETTLE_TIME), rows[-1])
    pad = PADS[result['pad']]

    separation = [math.dist([r[f'uav_1_{a}'] for a in 'xyz'], [r[f'uav_2_{a}'] for a in 'xyz']) - BEAM_LENGTH
                  for r in carry]
    tension = [(r['tension_1'], r['tension_2']) for r in carry if r['tension_1'] + r['tension_2'] > 0.2 * mass * 9.81]
    imbalance = [100 * abs(a - b) / (a + b) for a, b in tension]
    droop = [0.5 * sum(max(r[f'uav_{i}_zd'] - r[f'uav_{i}_z'], 0.0) for i in (1, 2)) for r in carry]
    return {
        'run': run_dir.name,
        'pad': result['pad'],
        'success': int(result['task_passed']),
        'M2_placement_err_cm': 100 * math.dist((settled['beam_x'], settled['beam_y']), pad),
        'M3_sep_err_rms_cm': 100 * rms(separation),
        'M4_tilt_max_deg': math.degrees(max(map(tilt, carry), default=math.nan)),
        'M5_tension_imb_pct': sum(imbalance) / len(imbalance) if imbalance else math.nan,
        'M6_droop_rms_cm': 100 * rms(droop),
        'M7_time_s': release - start,
    }


def trace(run_dir):
    rows = read(run_dir)
    start = hover_time(rows)
    print('t_s,beam_bottom_cm,phase')
    due = 0.0
    for r in rows:
        t = r['t'] - start
        if t < due - 1e-6:
            continue
        bottom = r['beam_z'] - BEAM_HALF_LENGTH * math.sin(tilt(r)) - BEAM_RADIUS
        print(f"{t:.2f},{100 * bottom:.2f},{r['phase']}")
        due += 0.2


def main():
    args = sys.argv[1:]
    if len(args) == 2 and args[0] == '--trace':
        trace(Path(args[1]))
        return
    mass = 0.4
    if args[:1] == ['--mass']:
        mass = float(args[1])
        args = args[2:]
    if not args:
        sys.exit(__doc__)
    table = [metrics(Path(a), mass) for a in args]
    writer = csv.DictWriter(sys.stdout, fieldnames=table[0].keys(), lineterminator='\n')
    writer.writeheader()
    for row in table:
        writer.writerow({k: f'{v:.3f}' if isinstance(v, float) else v for k, v in row.items()})


if __name__ == '__main__':
    main()
