#!/usr/bin/env python3
"""experiments.py <out_dir> <tier>: flies the matrix of config/experiments/report.yaml, one row per flight in results.csv.
Start it again to continue, a flight that has a row is never flown again."""
import csv
import re
import subprocess
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

COLUMNS = ['tier', 'condition', 'mass_kg', 'pad', 'final_pad', 'seed', 'offset_lat_m', 'offset_yaw_deg', 'switch_s',
           'success', 'failure', 'M2_placement_err_cm', 'M3_sep_err_rms_cm', 'M4_tilt_max_deg', 'M5_tension_imb_pct',
           'M6_droop_rms_cm', 'M7_time_s']


def flights(tier):
    path = Path(get_package_share_directory('mikasa_bringup')) / 'config/experiments/report.yaml'
    for name, c in yaml.safe_load(path.read_text())['conditions'].items():
        if c['tier'] != tier:
            continue
        for mass in c['masses']:
            for pads in (c['pads'] if isinstance(c['pads'], list) else [None]):
                for seed, values in c['seeds'].items():
                    pad = pads or ('red' if seed % 2 else 'blue')
                    yield {'tier': tier, 'condition': name, 'mass_kg': mass, 'pad': pad, 'seed': seed,
                           'offset_lat_m': values[0], 'offset_yaw_deg': values[1],
                           'switch_s': values[2] if len(values) > 2 else ''}


def failure(run_dir, result):
    """what the planner reported, then the judge criteria that failed"""
    log = (run_dir / 'launch.log').read_text(errors='ignore')
    causes = re.findall(r'\[ERROR\].*\[planning\.transport\]: (.*)', log)
    if result is None:
        return '; '.join(causes + ['no result from the judge'])
    causes += [name for name, c in result['criteria'].items() if not c['passed']]
    if not result['time_limit_met']:
        causes.append('time limit')
    return '; '.join(causes)


def fly(flight, run_dir):
    args = [f"beam_mass:={flight['mass_kg']}", f"pad:={flight['pad']}",
            f"beam_offset_lat:={flight['offset_lat_m']}", f"beam_yaw_deg:={flight['offset_yaw_deg']}"]
    if flight['switch_s'] != '':
        args += ['pad_switch:=true', f"pad_switch_delay:={flight['switch_s']}"]
    subprocess.run(['ros2', 'run', 'mikasa_bringup', 'fly.sh', str(run_dir), *args], stdout=subprocess.DEVNULL)

    row = dict(flight, success=0)
    result_file = run_dir / 'result.yaml'
    if not result_file.exists():
        row['failure'] = failure(run_dir, None)
        return row
    result = yaml.safe_load(result_file.read_text())
    row['success'] = int(result['task_passed'] and result['time_limit_met'])
    row['failure'] = '' if row['success'] else failure(run_dir, result)
    row['final_pad'] = result['pad']
    out = subprocess.run(['ros2', 'run', 'mikasa_eval', 'metrics.py', '--mass', str(flight['mass_kg']), str(run_dir)],
                         capture_output=True, text=True, check=True).stdout
    values = next(csv.DictReader(out.splitlines()))
    row.update({k: v for k, v in values.items() if k.startswith('M')})
    return row


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    out_dir = Path(sys.argv[1])
    out_dir.mkdir(parents=True, exist_ok=True)
    table = out_dir / 'results.csv'
    done = set()
    if table.exists():
        with open(table) as f:
            done = {(r['condition'], r['mass_kg'], r['pad'], r['seed']) for r in csv.DictReader(f)}
    else:
        table.write_text(','.join(COLUMNS) + '\n')

    for flight in flights(sys.argv[2]):
        key = tuple(str(flight[k]) for k in ('condition', 'mass_kg', 'pad', 'seed'))
        if key in done:
            continue
        row = fly(flight, out_dir / '_'.join(key))
        with open(table, 'a', newline='') as f:
            csv.DictWriter(f, COLUMNS, lineterminator='\n').writerow(row)
        print('_'.join(key), 'ok' if row['success'] else 'FAILED: ' + row['failure'], flush=True)


if __name__ == '__main__':
    main()
