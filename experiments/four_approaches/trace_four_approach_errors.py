"""Trace specific four-approach errors back to the source and SUMO lanes."""
import xml.etree.ElementTree as ET

import pandas as pd

from compare_four_approaches import MODEL_COLORS, OUTPUT, RUN
import sys
from pathlib import Path

_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'src/calibration/evaluation'))

from evaluate import crossing
from plots import plt

T0 = 1118935800000
EXAMPLES = ('S1-329', 'S1-338', 'S1-174', 'S1-172', 'S1-339', 'S1-564')
NORTH_GATE = {'axis': 'y', 'value': 147.4, 'sign': -1, 'lateral_min': -25, 'lateral_max': 1}
NORTH_LANES = {'N_in_4': 12, 'N_in_5': 11}


def read_lane_samples(ids, directory=RUN):
    rows = []
    for _, frame in ET.iterparse(directory / 'simulation.fcd.xml', events=('end',)):
        if frame.tag != 'timestep':
            continue
        t = float(frame.get('time'))
        for vehicle in frame:
            if vehicle.get('id') in ids:
                rows.append((vehicle.get('id'), t, float(vehicle.get('x')), float(vehicle.get('y')),
                             float(vehicle.get('speed')), vehicle.get('lane')))
        frame.clear()
    return pd.DataFrame(rows, columns=['trajectory', 't', 'x', 'y', 'speed', 'lane'])


def north_left_checks(pairs, observations, sim):
    comparison = pairs[(pairs.approach == 'N') & (pairs.exit_side == 'E') & pairs.valid_time_pair]
    rows = []
    for car in comparison.itertuples():
        a, b = observations.get_group(car.trajectory), sim.get_group(car.trajectory)
        observed_near = a[a.y.between(147.4,153)].head(1)
        simulated_near = b[b.y.between(147.4,153, inclusive='right') & b.lane.str.startswith('N_in')].head(1)
        row = {
            'trajectory': car.trajectory,
            'observed_mouth_s': crossing(a, NORTH_GATE), 'simulated_mouth_s': crossing(b, NORTH_GATE),
            'observed_near_mouth_lane_code': observed_near.lane_id.iloc[0],
            'simulated_near_mouth_lane': simulated_near.lane.iloc[0],
            'simulated_lane_mapped_code': NORTH_LANES.get(simulated_near.lane.iloc[0]),
            'exit_error_s': car.simulated_exit_s - car.observed_exit_s,
        }
        rows.append(row)
    return pd.DataFrame(rows)


def plot_cases(observed, sim, checks):
    states = pd.read_csv(RUN / 'candidate_tls_timeline.csv')
    fig, axes = plt.subplots(2, 1, figsize=(10.8, 6.5), sharex=True, layout='constrained')
    for ax, ident in zip(axes, EXAMPLES[:2]):
        for phase in states[states.state.str[4]=='G'].itertuples():
            ax.axvspan(phase.start_s,phase.end_s,color='#daeada',lw=0)
        for source, group, txt in [('observed', observed, '实测'), ('simulated', sim, 'SUMO')]:
            car = group.get_group(ident)
            ax.plot(car.t,car.y,label=txt,color=MODEL_COLORS[source],lw=1.8)
        evidence = checks.set_index('trajectory').loc[ident]
        ax.axhline(NORTH_GATE['value'],color='#697581',linestyle='--',lw=.8,label='近口门断面')
        ax.set_title(
            f'{ident}　实测车道 {evidence.observed_near_mouth_lane_code}，'
            f'仿真车道 {int(evidence.simulated_lane_mapped_code)}',loc='left')
        ax.set(xlim=(88,272),ylim=(140,285),ylabel='车辆前端 y（米）')
        ax.grid(alpha=.2)
    axes[0].legend(frameon=False,ncols=3,loc='upper right')
    fig.supxlabel('距 08:30:00 的秒数 · 浅绿色时段为北左转候选绿灯')
    fig.suptitle('北左转的两辆车在实测与模拟中进入不同放行周期',fontsize=15)
    fig.savefig(OUTPUT/'06_north_left_queue_cases.png',dpi=150,facecolor='white')
    plt.close(fig)


def main():
    pairs = pd.read_csv(OUTPUT/'per_vehicle.csv')
    north = pairs[(pairs.approach=='N') & (pairs.exit_side=='E') & pairs.valid_time_pair]
    ids = set(north.trajectory) | set(EXAMPLES)
    raw = pd.read_csv(RUN/'post_entry_observed_trajectories.csv')
    raw = raw[raw.trajectory.isin(ids)].copy()
    raw['t'] = (raw.global_time-T0)/1000
    raw['speed'] = raw.v_vel*.3048
    observed = raw.sort_values('t').groupby('trajectory')
    sim = read_lane_samples(ids).groupby('trajectory')
    checks = north_left_checks(pairs, observed, sim)
    checks.to_csv(OUTPUT/'north_left_lane_checks.csv',index=False,float_format='%.4f')
    audit = pd.read_csv(RUN/'input_state_audit.csv').set_index('trajectory')
    evidence = []
    for ident in EXAMPLES:
        row = pairs.set_index('trajectory').loc[ident]
        car = sim.get_group(ident)
        initial = audit.loc[ident]
        lane = car[car.lane==initial.actual_lane]
        evidence.append({
            'trajectory': ident, 'initial_sumo_lane': initial.actual_lane,
            'input_request_s': row.input_request_s, 'inserted_s': row.actual_simulated_insertion_s,
            'insertion_shift_m': row.insertion_position_error_m,
            'simulated_low_speed_samples_on_initial_lane_s': (lane.speed<.5).sum()/10,
            'observed_exit_s': row.observed_exit_s, 'simulated_exit_s': row.simulated_exit_s,
        })
    pd.DataFrame(evidence).to_csv(OUTPUT/'error_case_evidence.csv',index=False,float_format='%.4f')
    plot_cases(observed,sim,checks)


if __name__ == '__main__':
    main()
