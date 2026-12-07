"""Score behavior candidates against the immutable, confirmed corridor passage cohort."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from corridor.reconstruction.audit_clean_passages import KEYS
from corridor.reconstruction.replay_trials import REVIEW


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def run_path(trial, seed, period):
    return REVIEW/"trials"/trial/f"seed{seed}"/f"period{period}"


def route_signature(path, parameters):
    root = ET.parse(path).getroot()
    for vtype in root.findall("vType"):
        for name in parameters:
            vtype.attrib.pop(name, None)
    return hashlib.sha256(ET.tostring(root)).hexdigest()


def pinned_assets(trial, seed, period, parameters):
    path = run_path(trial,seed,period)
    return {"network": sha(path/"corridor.net.xml"), "signal": sha(path/f"period{period}.add.xml"),
            "demand": route_signature(path/"traffic.rou.xml",parameters)}


def frame_files(directory):
    events = pd.read_csv(directory/"passages.csv.gz")
    queue = pd.read_csv(directory/"queues.csv")
    safety = pd.read_csv(directory/"safety.csv")
    return events,queue,safety


def freeze(protocol_path, directory, output, gate_status):
    protocol = json.loads(protocol_path.read_text("utf-8"))
    events, _, safety = frame_files(directory)
    cohorts = []
    assets = {}
    for baseline in [protocol["baseline"],protocol["pressure_baseline"]]:
        for p in protocol["periods"]:
            for seed in protocol["seeds"]:
                rows = safety.loc[safety.trial.eq(baseline)&safety.period.eq(p)&safety.seed.eq(seed)]
                if len(rows)!=1 or not rows.safe.iloc[0]:
                    raise ValueError(f"Baseline unsafe or unavailable: {baseline}, {p}, {seed}")
                assets[f"{baseline}:{p}:{seed}"] = pinned_assets(baseline,seed,p,
                  [name.removesuffix("_mean") for name in protocol["parameters"]])
                subset = events.loc[events.trial.eq(baseline)&events.period.eq(p)&events.seed.eq(seed)&events.paired,
                                    ["trial","period","seed",*KEYS,"obs_confirmed","error_s"]]
                if subset.empty:
                    raise ValueError(f"Empty verified baseline cohort for {baseline}, {p}, {seed}")
                cohorts.append(subset)
    cohort_file = output/"baseline_cohort.csv"
    pd.concat(cohorts).to_csv(cohort_file,index=False)
    inputs = {
        "protocol":sha(protocol_path), "cohort":sha(cohort_file),
        "baseline_passages":sha(directory/"passages.csv.gz"), "baseline_queues":sha(directory/"queues.csv"),
        "passage_engine":sha(Path(__file__).with_name("audit_clean_passages.py")),
        "scoring_engine":sha(Path(__file__)),
        "near_line_evidence_engine":sha(REVIEW.parent/"j4_stopline_gapout_20261202/audit_j4_stopline.py")}
    metadata = {"inputs":inputs,"run_assets":assets,"launch_gate":gate_status,
                "external_independent_holdout":protocol["evaluation"]["external_independent_holdout_status"]}
    (output/"checkpoint.json").write_text(json.dumps(metadata,indent=2),encoding="utf-8")


def select(table, name, period, seed):
    return table.loc[table.trial.eq(name)&table.period.eq(period)&table.seed.eq(seed)]


def score(protocol_path, checkpoint_dir, baseline_dir, candidate_dir, native_name, pressure_name):
    protocol = json.loads(protocol_path.read_text("utf-8"))
    checkpoint = json.loads((checkpoint_dir/"checkpoint.json").read_text("utf-8"))
    cohort_file = checkpoint_dir/"baseline_cohort.csv"
    expected = checkpoint["inputs"]
    for key,path in {"protocol":protocol_path,"cohort":cohort_file,
                     "baseline_queues":baseline_dir/"queues.csv",
                     "passage_engine":Path(__file__).with_name("audit_clean_passages.py"),
                     "scoring_engine":Path(__file__),
                     "near_line_evidence_engine":REVIEW.parent/"j4_stopline_gapout_20261202/audit_j4_stopline.py"}.items():
        if sha(path)!=expected[key]:
            raise ValueError(f"Frozen input hash mismatch: {key}")
    cohort = pd.read_csv(cohort_file)
    _, base_queue, _ = frame_files(baseline_dir)
    observed, queue, safety = frame_files(candidate_dir)
    records = []
    for b,name in [(protocol["baseline"],native_name),(protocol["pressure_baseline"],pressure_name)]:
        for period in protocol["periods"]:
            for seed in protocol["seeds"]:
                parameters = [n.removesuffix("_mean") for n in protocol["parameters"]]
                if pinned_assets(name,seed,period,parameters) != checkpoint["run_assets"][f"{b}:{period}:{seed}"]:
                    raise ValueError(f"Geometry, signal, or demand drift for {name} {period}/{seed}")
                base = select(cohort,b,period,seed)
                raw = select(observed,name,period,seed)
                pair = base.merge(raw[KEYS+["error_s","obs_confirmed"]],on=KEYS,how="left",
                                  suffixes=("_base","_trial"),validate="one_to_one")
                seen = pair.error_s_trial.notna()
                if not np.allclose(pair.loc[seen,"obs_confirmed_base"],pair.loc[seen,"obs_confirmed_trial"],rtol=0,atol=1e-9):
                    raise ValueError("Observation timestamp drift")
                states = select(safety,name,period,seed)
                safe = bool(len(states)==1 and states.safe.iloc[0])
                before,after = pair.error_s_base.abs(),pair.error_s_trial.abs()
                threshold = protocol["hard_gates"]["large_error_threshold_s"]
                large_base, large = int(before.ge(threshold).sum()), int(after.ge(threshold).sum())
                eligible = safe and seen.all() and large<=large_base
                qnames = protocol["objective"]["queue_edges"]
                q0 = select(base_queue,b,period,seed).set_index("approach").loc[qnames,"queue_mae"].mean()
                q1 = select(queue,name,period,seed).set_index("approach").loc[qnames,"queue_mae"].mean()
                obj = protocol["objective"]
                weighted = obj["passage_mae_weight"]*after.mean()/before.mean()+obj["queue_mae_weight"]*q1/q0
                records.append(dict(trial=name,period=period,seed=seed,pressure=b!=protocol["baseline"],
                                    safe=safe,eligible=eligible,pairs=int(seen.sum()),expected_pairs=len(base),
                                    large_before=large_base,large_after=large,passage_mae=after.mean(),
                                    queue_mae=q1,score=weighted if eligible else None))
    return pd.DataFrame(records)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("protocol",type=Path)
    parser.add_argument("baseline",type=Path)
    parser.add_argument("checkpoint",type=Path)
    parser.add_argument("--candidate",type=Path)
    parser.add_argument("--native")
    parser.add_argument("--pressure")
    parser.add_argument("--gate-status",default="pending")
    parser.add_argument("--output",type=Path)
    args = parser.parse_args()
    if args.candidate:
        score(args.protocol,args.checkpoint,args.baseline,args.candidate,args.native,args.pressure).to_csv(args.output,index=False)
    else:
        args.checkpoint.mkdir(parents=True,exist_ok=False)
        freeze(args.protocol,args.baseline,args.checkpoint,args.gate_status)

