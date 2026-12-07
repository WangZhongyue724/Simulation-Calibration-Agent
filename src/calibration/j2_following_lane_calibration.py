"""Run one reproducible following/lane-change candidate on the frozen J2 scene."""
import argparse
import json
from pathlib import Path

from src.calibration.default_behavior_comparison import run_seed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--seed',type=int,choices=(42,43,44),default=42)
    parser.add_argument('--accel',type=float)
    parser.add_argument('--tau',type=float)
    parser.add_argument('--gain-straight',type=float)
    parser.add_argument('--gain-left',type=float)
    args = parser.parse_args()
    parameters = {k:v for k,v in (('accel',args.accel),('tau',args.tau),
        ('lcSpeedGain_N_to_S',args.gain_straight),('lcSpeedGain_N_to_E',args.gain_left)) if v is not None}
    limits = dict(accel=(1.8,2.6),tau=(1.,1.4),lcSpeedGain_N_to_S=(0.,1.),lcSpeedGain_N_to_E=(0.,1.))
    for name,value in parameters.items():
        if not limits[name][0]<=value<=limits[name][1]:
            parser.error(f'{name} outside registered development bounds {limits[name]}')
    summary = run_seed(args.seed,args.output.resolve(),parameters=parameters)
    print(json.dumps(summary['verdict'],ensure_ascii=False),flush=True)


if __name__=='__main__':
    main()
