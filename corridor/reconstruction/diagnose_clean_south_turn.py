"""Summarize southern-right-turn arrival and phase evidence on the same vehicles."""
import argparse
from pathlib import Path

import pandas as pd

from corridor.reconstruction.audit_clean_passages import CONTROL
from corridor.reconstruction.infer_signal import road_links
from corridor.reconstruction.replay_trials import NETWORK, REVIEW
from corridor.review.j4_stopline_gapout_20261202.audit_j4_stopline import lamp_clock, lamp_color

REPLAY = "freeze_j2_south_arrival_only"


def phase_context(clock, indices, timestamp):
    if pd.isna(timestamp):
        return "unverified"
    active = [name for name, links in indices.items()
              if any(lamp_color(clock,i,timestamp) in "Gg" for i in links)]
    return "+".join(active) if active else "neither"


def summary(output, base, replay):
    events = pd.concat([pd.read_csv(path/"j2_se_decomposition.csv") for path in (base,replay)],ignore_index=True)
    j2 = road_links(NETWORK)[0]["J2"][0]
    phase_links = {label: [x["index"] for x in j2 if x["movement"]==movement]
                   for label,movement in [("P2_SN","SN"),("P3_EW","EW")]}
    summaries = []
    required = ["trial","period","seed"]
    for (name,p,k),group in events.groupby(required):
        clock = lamp_clock(REVIEW/"trials"/name/f"seed{k}"/f"period{p}","J2",p)
        for side in ("obs","sim"):
            events.loc[group.index,side+"_phase_context"] = group[side+"_confirmed"].map(
                lambda t: phase_context(clock,phase_links,t))
        verified = group.loc[group.paired].copy()
        common = verified.dropna(subset=["entry_error_s","local_error_s"])
        summaries.append(dict(trial=name,period=p,seed=k,original=len(group),matched=len(verified),
            movement_conflicts=group.obs_status.eq("movement_conflict").sum(),mae_s=verified.error_s.abs().mean(),
            large=verified.error_s.abs().ge(60).sum(),common_entry=len(common),
            entry_mae_s=common.entry_error_s.abs().mean(),local_mae_s=common.local_error_s.abs().mean(),
            entry_bias_s=common.entry_error_s.mean(),local_bias_s=common.local_error_s.mean(),
            obs_red=verified.obs_signal.isin(["r","R"]).sum(),sim_red=verified.sim_signal.isin(["r","R"]).sum(),
            complete_obs_blockage_pairs=len(common.dropna(subset=["obs_blocked_sample_s","sim_blocked_sample_s"])),
            obs_blocked_mean_s=common.obs_blocked_sample_s.mean(),sim_blocked_mean_s=common.sim_blocked_sample_s.mean()))
    events.to_csv(output/"j2_se_phase_and_arrival_events.csv",index=False)
    pd.DataFrame(summaries).to_csv(output/"j2_se_diagnosis_summary.csv",index=False)
    scope = ["seed","period","vehicle_id"]
    cols = scope+["error_s","obs_confirmed","sim_confirmed","sim_signal"]
    paired = events.loc[events.trial.eq(CONTROL)&events.paired,cols].merge(
        events.loc[events.trial.eq(REPLAY)&events.paired,cols],on=scope,
        validate="one_to_one",suffixes=("_native","_arrival"))
    for label in ("native","arrival"):
        paired["mae_"+label] = paired["error_s_"+label].abs()
        paired["large_"+label] = paired["mae_"+label].ge(60)
    paired.to_csv(output/"j2_se_arrival_only_pairs.csv",index=False)
    paired.groupby(["period","seed"]).agg(pairs=("vehicle_id","size"),native_mae_s=("mae_native","mean"),
        arrival_mae_s=("mae_arrival","mean"),native_large=("large_native","sum"),
        arrival_large=("large_arrival","sum")).to_csv(output/"j2_se_arrival_only_summary.csv")


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("baseline",type=Path)
    parser.add_argument("arrival_replay",type=Path)
    args=parser.parse_args()
    summary(args.output,args.baseline,args.arrival_replay)

