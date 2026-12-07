"""Rerun the fixed J2 scene with the finite signal replay shifted by a constant offset.

Only the first and last all-red phases of the tlLogic are changed, so every
phase boundary moves by the requested offset while the 900 s replay length is
preserved.  Behaviour parameters stay at the explicit default group values.
"""
import argparse
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from src.calibration.default_behavior_comparison import BASE, run_seed
from src.calibration.j2_evaluator import sha


def shifted_base(shift, seed, scratch, rtor_links=()):
    source = BASE/f'seed{seed}'
    target = scratch/f'seed{seed}'
    shutil.copytree(source/'simulation', target/'simulation')
    shutil.copy2(source/'simulation_profile.json', target/'simulation_profile.json')
    path = target/'simulation/diagnostic.net.xml'
    tree = ET.parse(path)
    records = []
    for logic in tree.getroot().findall('tlLogic'):
        phases = logic.findall('phase')
        if not phases:
            continue
        first, last = float(phases[0].get('duration')), float(phases[-1].get('duration'))
        if first+shift <= 0.1 or last-shift <= 0.1:
            raise ValueError('Shift would make the first or last phase non-positive')
        phases[0].set('duration', f'{first+shift:.7f}')
        phases[-1].set('duration', f'{last-shift:.7f}')
        changes = 0
        for phase in phases:
            state = list(phase.get('state', ''))
            for index in rtor_links:
                if index < len(state) and state[index] == 'r':
                    state[index] = 's'
                    changes += 1
            phase.set('state', ''.join(state))
        records.append(dict(tl_id=logic.get('id'), first_before=first, first_after=first+shift,
                            last_before=last, last_after=last-shift,
                            rtor_links=list(rtor_links), rtor_state_changes=changes))
    tree.write(path, encoding='utf-8', xml_declaration=True)
    return scratch, path, records


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--shift', type=float, required=True,
                        help='Seconds added to every signal phase boundary')
    parser.add_argument('--seed', type=int, choices=(42, 43, 44), default=42)
    parser.add_argument('--parameters', default='{}',
                        help='JSON object with accel/tau/lcSpeedGain_N_to_S/lcSpeedGain_N_to_E')
    parser.add_argument('--rtor-links', default='',
                        help='Comma-separated linkIndex values changed from r to s during red')
    parser.add_argument('--signal-ref', type=Path,
                        help='Optional signal reference JSON, e.g. one with a trial RTOR rule')
    parser.add_argument('--scratch', type=Path)
    args = parser.parse_args()
    parameters = json.loads(args.parameters)
    rtor_links = tuple(int(value) for value in args.rtor_links.split(',') if value.strip())
    scratch = (args.scratch or (args.output.parent/f'_scratch_{args.output.name}')).resolve()
    if scratch.exists():
        shutil.rmtree(scratch)
    scratch.mkdir(parents=True)
    try:
        base, net, records = shifted_base(args.shift, args.seed, scratch, rtor_links)
        before = sha(BASE/f'seed{args.seed}/simulation/diagnostic.net.xml')
        summary = run_seed(args.seed, args.output.resolve(), base=base, parameters=parameters,
                           signal_ref=args.signal_ref)
        manifest = dict(shift_s=args.shift, seed=args.seed, parameters=parameters,
                        rtor_links=list(rtor_links), signal_ref=str(args.signal_ref) if args.signal_ref else None,
                        source_net_sha256=before,
                        shifted_net_sha256=sha(net), tl_logic_records=records,
                        verdict=summary['verdict'],
                        evaluation=str((args.output.resolve()/f'seed{args.seed}'/'evaluation'/'eval_summary.json')))
        (args.output.resolve()/'shift_manifest.json').write_text(
            json.dumps(manifest, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        print(json.dumps(manifest, ensure_ascii=False))
    finally:
        shutil.rmtree(scratch, ignore_errors=True)


if __name__ == '__main__':
    main()
