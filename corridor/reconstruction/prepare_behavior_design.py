"""Prepare the fixed-budget paired corridor behavior design without launching SUMO."""
import argparse
import json
from pathlib import Path

import numpy as np


def design(config, protocol, budget, design_seed):
    if budget < 1:
        raise ValueError("budget must be positive")
    rng = np.random.default_rng(design_seed)
    search = protocol["parameters"]
    sample = {key: low+(high-low)*(rng.permutation(budget)+rng.uniform(size=budget))/budget
              for key,(low,high) in search.items()}
    settings, candidates = {}, {}
    for i in range(budget):
        params = {key:round(float(values[i]),4) for key,values in sample.items()}
        behavior = {k:v for k,v in params.items() if k!="speedFactor_mean"}
        behavior["speedFactor"] = f'normc({params["speedFactor_mean"]},0.1,0.2,2)'
        variants = {}
        for case, base in [("native",protocol["baseline"]),("pressure",protocol["pressure_baseline"])]:
            name = f"freeze_behavior_{i+1:02d}_{case}"
            settings[name] = dict(config[base],passenger_behavior=behavior)
            variants[case] = name
        candidates[str(i+1)] = dict(parameters=params, trials=variants)
    return settings,candidates


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config",type=Path)
    parser.add_argument("protocol",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--budget",type=int,default=8)
    parser.add_argument("--seed",type=int,default=1202)
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    base = json.loads(args.config.read_text("utf-8"))
    protocol = json.loads(args.protocol.read_text("utf-8"))
    settings,index = design(base,protocol,args.budget,args.seed)
    for name,data in (("design_trials.json",settings),("design_index.json",index)):
        (args.output/name).write_text(json.dumps(data,indent=2),encoding="utf-8")

