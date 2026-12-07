"""Apply the same passage, queue, and movement evidence rules to all four corridor junctions."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import gzip
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from corridor.reconstruction.infer_signal import road_links
from corridor.reconstruction.replay_trials import NETWORK, REVIEW, WINDOW_SECONDS, prepare_reference, read_observations
from corridor.review.j4_stopline_gapout_20261202.audit_j4_stopline import lamp_clock, lamp_color, measure_crossing

KEYS = ["vehicle_id", "junction", "movement"]
FOCUS = ("N_in", "S_in", "J4_S_in")
CONTROL = "freeze_guard65_native"
VERIFIED = {"verified_exit", "verified_downstream_progress", "verified_visible_traverse"}


def track_groups(frame):
    return {int(vid): group for vid, group in frame.groupby("vehicle_id", sort=False)}


def fcd(path, aliases):
    rows = []
    with gzip.open(path, "rb") as stream:
        for _, node in ET.iterparse(stream, events=("end",)):
            if node.tag != "timestep":
                continue
            tick = round(float(node.get("time")) * 10)
            for car in node:
                lane = car.get("lane")
                edge = lane.rsplit("_", 1)[0]
                rows.append((int(car.get("id").split("_", 1)[1]), tick, lane, aliases.get(edge, edge),
                             float(car.get("x")), float(car.get("y")), float(car.get("speed"))))
            node.clear()
    return pd.DataFrame(rows, columns=["vehicle_id", "tick", "sumo_lane", "sumo_edge", "x", "y", "speed"])


def passage(track, rule, timestamp, network):
    via, destinations = network
    if track is None or not np.isfinite(timestamp):
        return dict(status="missing", confirmed=np.nan)
    result = measure_crossing(track, rule, timestamp, 0., via)
    if result is None:
        return dict(status="no_geometric_crossing", confirmed=np.nan)
    geometric, confirmed, start, end, exit_seen, committed = result
    # The first independently observed exit of this junction corroborates the movement.
    target = destinations[rule["junction"]]
    after = track.loc[track.tick.between(round(geometric*10), round((geometric+105)*10))]
    exits = after.loc[after.sumo_edge.isin(target), "sumo_edge"]
    if len(exits):
        committed = rule["movement"][0] + target[exits.iloc[0]]
        exit_seen = True
    if committed is not None and committed != rule["movement"]:
        status = "movement_conflict"
    elif confirmed is None:
        status = "unconfirmed_release"
    elif exit_seen:
        status = "verified_exit"
    elif start is not None and committed is not None:
        status = "verified_downstream_progress"
    else:
        status = "geometric_only"
    return dict(status=status, confirmed=confirmed, geometric=geometric, hold_start=start, hold_end=end,
                committed_movement=committed, exit_verified=exit_seen)


def visible_traverse(track, via_id, timestamp):
    """Corroborate a clipped crossing with continuous movement on its internal lane."""
    if track is None or pd.isna(timestamp):
        return False
    local = track.loc[track.tick.between(round(timestamp*10),round((timestamp+3)*10))]
    if len(local)<5:
        return False
    time = local.tick.to_numpy()
    lane = local.sumo_lane.to_numpy()
    speed = local.speed.to_numpy()
    xy = local[["x","y"]].to_numpy()
    for i in np.flatnonzero(lane==via_id):
        if time[i]-time[0]>5:
            break
        # Use the uninterrupted initial run, so a later restart cannot qualify the old crossing.
        breaks = np.flatnonzero((lane[i:]!=via_id) | (speed[i:]<1.5)
                               | np.r_[False,np.diff(time[i:])>2])
        end = i+int(breaks[0]) if len(breaks) else len(time)
        if end-i>=5 and time[end-1]-time[i]>=4 and np.linalg.norm(xy[end-1]-xy[0])>=6.:
            return True
    return False


def entry_event(track, edge, timestamp):
    """Use previous-to-current edge transitions in both sources, with the same gap limit."""
    if pd.isna(timestamp):
        return np.nan
    rows = track.loc[track.tick.le(round(timestamp*10))].copy()
    e = rows.sumo_edge
    following = e.shift(-1).eq(edge)
    entered = rows.loc[e.eq(edge) & following & e.shift().notna() & e.ne(e.shift())
                       & rows.tick.diff().le(5), "tick"]
    if len(entered):
        return float(entered.iloc[0])/10
    return np.nan


def queue_evidence(frame, rules):
    """Record sampled seconds behind a stationary same-lane leader."""
    edges = {r["src"] for r in rules}
    lanes = {r["lane"]:r for r in rules}
    rows = frame.loc[frame.sumo_edge.isin(edges) & frame.tick.mod(2).eq(0)].copy()
    rows["station"] = np.nan
    for lane, rule in lanes.items():
        mask = rows.sumo_lane.eq(lane)
        rows.loc[mask,"station"] = (rows.loc[mask,["x","y"]].to_numpy()-rule["point"])@rule["direction"]
    rows = rows.dropna(subset=["station"]).sort_values(["tick","sumo_lane","station"])
    group = rows.groupby(["tick","sumo_lane"],sort=False)
    ahead = group[["station","speed","vehicle_id"]].shift(-1)
    mask = (ahead.station-rows.station).between(.01,15.) & ahead.speed.lt(.5) & rows.speed.le(2.)
    return {vid: group.assign(leader_id=ahead.vehicle_id.loc[group.index])
            for vid, group in rows.loc[mask].groupby("vehicle_id",sort=False)}


def stopped_counts(frame, tracks, events, side, ticks, approaches):
    rows = frame.loc[frame.tick.isin(ticks) & frame.speed.lt(.5) & frame.sumo_edge.isin(approaches)]
    counts = rows.groupby(["sumo_edge", "tick"]).size().to_dict()
    for row in events.itertuples(index=False):
        start, stop = getattr(row, side+"_hold_start"), getattr(row, side+"_hold_end")
        if pd.isna(start) or pd.isna(stop):
            continue
        source = getattr(row, side+"_approach")
        track = tracks[row.vehicle_id]
        internal = getattr(row, side+"_via").rsplit("_",1)[0]
        samples = track.loc[track.tick.between(start, stop) & track.speed.lt(.5)
                            & track.sumo_lane.str.rsplit("_",n=1).str[0].eq(internal), "tick"]
        for tick in samples:
            if tick in ticks:
                counts[source, tick] = counts.get((source, tick), 0) + 1
    return counts


def audit(path, period, observation, reference, obs_tracks, rules, via, network, observed_cache):
    seed = int(path.parent.name[4:])
    settings = json.loads((path/"trial.json").read_text(encoding="utf-8"))["settings"]
    guard = settings.get("lane_guard", {})
    aliases = {guard["guard_edge"]:guard["edge"]} if guard else {}
    simulated = fcd(path/"simulation.fcd.xml.gz", aliases)
    sim_tracks = track_groups(simulated)
    clocks = {j: lamp_clock(path, j, period) for j in rules}
    raw = pd.read_csv(path/"paired_stopline_crossings.csv").set_index(KEYS)["simulated_s"]
    prepared = {}
    focus = [r for r in rules["J2"].values() if r["src"]=="S_in"]
    leader_obs = queue_evidence(observation,focus)
    leader_sim = queue_evidence(simulated,focus)
    for vid, track in sim_tracks.items():
        hits = track.loc[track.sumo_lane.isin(via), ["tick", "sumo_lane"]]
        for tick, lane in hits.drop_duplicates("sumo_lane").itertuples(index=False, name=None):
            link = via[lane]
            key = vid, link["junction"], link["movement"]
            prepared.setdefault(key, (link, tick/10))
    events = []
    for event in reference.itertuples(index=False):
        key = event.vehicle_id, event.junction, event.movement
        obs_rule = rules[event.junction][event.link_index]
        o = observed_cache[key]
        sim_rule, ts = prepared.get(key, (obs_rule, np.nan))
        s = passage(sim_tracks.get(event.vehicle_id), sim_rule, ts, network)
        row = dict(zip(KEYS, key), period=period, seed=seed, obs_original_s=event.observed_s,
                   sim_original_s=raw.get(key, np.nan))
        for side, result, branch in (("obs", o, obs_rule), ("sim", s, sim_rule)):
            for field in ("status", "confirmed", "geometric", "hold_start", "hold_end", "committed_movement",
                          "exit_verified"):
                row[side+"_"+field] = result.get(field)
            row[side+"_approach"], row[side+"_via"] = branch["src"], branch["via"]
            row[side+"_lane"] = branch["lane"]
            row[side+"_signal"] = lamp_color(clocks[event.junction], branch["index"], result.get("confirmed"))
            row[side+"_old_signal"] = lamp_color(clocks[event.junction], branch["index"], row[side+"_original_s"])
        row["eligible_observation"] = o["status"] in VERIFIED and pd.notna(o.get("confirmed"))
        row["paired"] = row["eligible_observation"] and s["status"] in VERIFIED and pd.notna(s.get("confirmed"))
        if (event.junction,event.movement) == ("J2","SE") and row["paired"]:
            for side, track, result, branch, leaders in (
                    ("obs",obs_tracks[event.vehicle_id],o,obs_rule,leader_obs),
                    ("sim",sim_tracks[event.vehicle_id],s,sim_rule,leader_sim)):
                arrived = entry_event(track, obs_rule["src"], result["confirmed"])
                row[side+"_entry_s"] = arrived
                row[side+"_approach_s"] = result["confirmed"]-arrived
                row[side+"_entry_lamp"] = lamp_color(clocks["J2"],branch["index"],arrived)
                behind = leaders.get(event.vehicle_id)
                if pd.notna(arrived):
                    held = behind.loc[behind.tick.between(arrived*10,result["confirmed"]*10)] if behind is not None else None
                    row[side+"_blocked_sample_s"] = len(held)*.2 if held is not None else 0.
                    row[side+"_leading_vehicle"] = int(held.leader_id.mode().iloc[0]) if held is not None and len(held) else None
        events.append(row)
    frame = pd.DataFrame(events)
    frame["error_s"] = (frame.sim_confirmed-frame.obs_confirmed).where(frame.paired)
    frame["entry_error_s"] = frame.sim_entry_s-frame.obs_entry_s if "sim_entry_s" in frame else np.nan
    frame["local_error_s"] = frame.error_s-frame.entry_error_s
    ticks = range(0, WINDOW_SECONDS[period-1]*10, 2)
    approaches = {r["src"] for j in rules.values() for r in j.values()}
    obs_stop = stopped_counts(observation, obs_tracks, frame, "obs", ticks, approaches)
    sim_stop = stopped_counts(simulated, sim_tracks, frame, "sim", ticks, approaches)
    series = pd.DataFrame([(edge, tick/10, obs_stop.get((edge,tick),0),sim_stop.get((edge,tick),0))
                           for edge in sorted(approaches) for tick in ticks],
                          columns=["approach","time_s","observed","simulated"])
    series["absolute_error"] = (series.observed-series.simulated).abs()
    queues = series.groupby("approach").agg(queue_mae=("absolute_error","mean"),
              obs_p95=("observed", lambda x:x.quantile(.95)), sim_p95=("simulated",lambda x:x.quantile(.95)))
    queues = queues.assign(period=period,seed=seed).reset_index()
    return frame, queues


def inputs():
    junctions, via = road_links(NETWORK)
    rules = {j: {r["index"]:r for r in rows} for j,(rows,_) in junctions.items()}
    dest = {j: {r["dst"]:r["movement"][1] for r in rows.values()} for j,rows in rules.items()}
    network = via, dest
    observations = read_observations()
    observations["speed"] = observations.v_vel*.3048
    epochs = sorted(observations.recording.unique())
    result = {}
    for p,epoch in enumerate(epochs,1):
        obs = observations.loc[observations.recording.eq(epoch)]
        tracks = track_groups(obs)
        source = prepare_reference(p,observations)[1]
        cache = {(r.vehicle_id,r.junction,r.movement):
                 passage(tracks[r.vehicle_id],rules[r.junction][r.link_index],r.observed_s,network)
                 for r in source.itertuples(index=False)}
        result[p] = obs,source,tracks,rules,via,network,cache
    return result


def safety(path):
    result = json.loads((path/"evaluation.json").read_text())["safety"]
    with gzip.open(path/"simulation_summary.xml.gz","rb") as stream:
        result["teleports"] = max(result["teleports"],max((int(r.get("teleports","0")) for r in ET.parse(stream).getroot()),default=0))
    result["safe"] = result["inserted"] == result["demand"] and not any(
        result[k] for k in ("collisions","teleports","sumo_errors"))
    return result


def run_audits(output, names, jobs):
    reference = inputs()
    tasks = [(n, int(p.name[6:]), p) for n in names for p in sorted((REVIEW/"trials"/n).glob("seed*/period*"))
             if (p/"evaluation.json").exists()]
    if not tasks:
        raise ValueError("No evaluated input runs")
    def run(task):
        name, p, path = task
        frame, q = audit(path,p,*reference[p])
        return frame.assign(trial=name), q.assign(trial=name), dict(trial=name,period=p,
              seed=int(path.parent.name[4:]),**safety(path))
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        result = list(pool.map(run,tasks))
    events = pd.concat([x[0] for x in result],ignore_index=True)
    queues = pd.concat([x[1] for x in result],ignore_index=True)
    queues.to_csv(output/"queues.csv",index=False)
    pd.DataFrame([x[2] for x in result]).to_csv(output/"safety.csv",index=False)
    export_events(events,output)


def export_events(events, output):
    events.to_csv(output/"passages.csv.gz",index=False,compression="gzip")
    summary = events.assign(abs_s=events.error_s.abs(), huge=events.error_s.abs().ge(60),
                            conflict=events.obs_status.eq("movement_conflict"),
                            red_old=events.obs_old_signal.isin(["r","R"])&events.paired,
                            red_clean=events.obs_signal.isin(["r","R"])&events.paired)
    summary.groupby(["trial","period","seed","junction","movement"]).agg(
        events=("vehicle_id","size"),eligible=("eligible_observation","sum"),paired=("paired","sum"),
        conflicts=("conflict","sum"),red_old=("red_old","sum"),red_clean=("red_clean","sum"),
        mae_s=("abs_s","mean"),large=("huge","sum")).to_csv(output/"movements.csv")
    se=events.loc[events.junction.eq("J2")&events.movement.eq("SE")]
    se.to_csv(output/"j2_se_decomposition.csv",index=False)
    north=events.loc[events.movement.eq("SN")&events.junction.isin(["J2","J3","J4"])]
    wide=north.pivot(index=["trial","period","seed","vehicle_id"],columns="junction",values="error_s").reset_index()
    wide["j2_to_j3_added_s"]=wide.J3-wide.J2
    wide["j3_to_j4_added_s"]=wide.J4-wide.J3
    wide.to_csv(output/"northbound_propagation.csv",index=False)


def recover_visible(source,output):
    """Revalidate the no-stop events whose expected exit is outside the observed domain."""
    events = pd.read_csv(source/"passages.csv.gz")
    positions = read_observations()
    positions["speed"] = positions.v_vel*.3048
    support = {}
    for period,epoch in enumerate(sorted(positions.recording.unique()),1):
        tracks = track_groups(positions.loc[positions.recording.eq(epoch)])
        selected = events.loc[events.period.eq(period)&events.obs_status.eq("geometric_only")]
        for row in selected.drop_duplicates(KEYS).itertuples(index=False):
            support[(period, *(getattr(row,k) for k in KEYS))] = visible_traverse(
                tracks.get(row.vehicle_id),row.obs_via,row.obs_geometric)
    obs = events.obs_status.eq("geometric_only")
    obs_match = [support.get(tuple(values),False)
                 for values in events.loc[obs,["period",*KEYS]].to_numpy()]
    events.loc[events.loc[obs].index[obs_match],"obs_status"] = "verified_visible_traverse"
    candidates = events.loc[events.sim_status.eq("geometric_only")]
    for (trial,p,seed), group in candidates.groupby(["trial","period","seed"]):
        path = REVIEW/"trials"/trial/f"seed{seed}"/f"period{p}"
        tracked = track_groups(fcd(path/"simulation.fcd.xml.gz",{}))
        for row in group.itertuples():
            if visible_traverse(tracked.get(row.vehicle_id),row.sim_via,row.sim_geometric):
                events.at[row.Index,"sim_status"] = "verified_visible_traverse"
    events["eligible_observation"] = events.obs_status.isin(VERIFIED)&events.obs_confirmed.notna()
    events["paired"] = events.eligible_observation&events.sim_status.isin(VERIFIED)&events.sim_confirmed.notna()
    events["error_s"] = (events.sim_confirmed-events.obs_confirmed).where(events.paired)
    events["local_error_s"] = events.error_s-events.entry_error_s
    for filename in ("queues.csv","safety.csv"):
        (output/filename).write_bytes((source/filename).read_bytes())
    export_events(events,output)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("names",nargs="*")
    parser.add_argument("--jobs",type=int,default=2)
    parser.add_argument("--recover-visible",type=Path)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    if args.recover_visible:
        recover_visible(args.recover_visible,args.output)
    else:
        run_audits(args.output,args.names,args.jobs)

