"""Audit temporary speed caps against matching vehicles' previous insertion speeds."""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import pandas as pd

from corridor.reconstruction.replay_trials import REVIEW


def audit(output, baseline, names):
    groups, details = [], []
    for name in names:
        trial = REVIEW / 'trials' / name
        for runtime in sorted(trial.glob('seed*/period*/entry_speed_runtime.json')):
            candidate = runtime.parent
            control = REVIEW / 'trials' / baseline / candidate.parent.name / candidate.name
            states = json.loads(runtime.read_text(encoding='utf-8'))
            original = {v.get('id'): float(v.get('departSpeed'))
                        for v in ET.parse(control / 'tripinfo.xml').getroot()
                        if float(v.get('depart')) >= 0}
            keys = dict(trial=name, seed=int(candidate.parent.name[4:]), period=int(candidate.name[6:]))
            paired = []
            for vehicle, item in states['applied'].items():
                paired.append(dict(**keys, vehicle_id=vehicle, observed_cap_mps=item['cap_mps'],
                                   control_mps=original.get(vehicle), bounded_mps=item['actual_mps']))
            if not paired:
                groups.append(dict(**keys, capped=0, uninserted=len(states['uninserted']),
                                   matched_control=0, cap_excess_count=0,
                                   control_mae_mps=None, bounded_mae_mps=None))
                continue
            records = pd.DataFrame(paired)
            excess = records.bounded_mps - records.observed_cap_mps
            groups.append(dict(**keys, capped=len(records), uninserted=len(states['uninserted']),
                               matched_control=int(records.control_mps.notna().sum()),
                               cap_excess_count=int(excess.gt(.001).sum()),
                               control_mae_mps=(records.control_mps-records.observed_cap_mps).abs().mean(),
                               bounded_mae_mps=excess.abs().mean()))
            details.extend(paired)
    pd.DataFrame(groups).to_csv(output / 'entry_speed_summary.csv', index=False)
    pd.DataFrame(details).to_csv(output / 'entry_speed_pairs.csv', index=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('baseline')
    parser.add_argument('names', nargs='+')
    arguments = parser.parse_args()
    audit(arguments.output, arguments.baseline, arguments.names)
