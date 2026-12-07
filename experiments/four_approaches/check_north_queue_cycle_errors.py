"""Locate severe north-left errors and test one upstream connection rule."""
import json
import shutil
import xml.etree.ElementTree as ET

import pandas as pd

from check_lane_mapping_causes import ANCHORS, queue_audit, simulate_aligned
from compare_four_approaches import gate
import sys
from pathlib import Path

_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'src/calibration/evaluation'))

from evaluate import ROOT, crossing
from plots import plt
from trace_four_approach_errors import T0, north_left_checks, read_lane_samples

RUN = ROOT / 'outputs/experiments/four_approaches_min_gap/sim'
EVAL = ROOT / 'outputs/experiments/four_approaches_min_gap/eval'
OUTPUT = EVAL / 'north_left_cycle_audit'
TRIAL = ROOT / 'outputs/archive/temporary_runs/north_cycle_keepclear_check.tmp'
INPUT_FILES = ('complete_cohort.csv', 'complete_cohort.rou.xml', 'observed_trajectories.csv',
               'comparison.sumocfg', 'diagnostic.net.xml', 'manifest.json')
GENERATED_FILES = ('input_states.csv', 'tripinfo.xml', 'simulation.fcd.xml', 'summary.xml', 'run.log',
                   'input_state_audit.csv', 'actual_signal_states.csv', 'simulation_departures.csv')


def compare_connection_rule(north, meta, base):
    TRIAL.mkdir(exist_ok=False)
    try:
        for name in INPUT_FILES:
            shutil.copyfile(RUN/name, TRIAL/name)
        net = ET.parse(TRIAL/'diagnostic.net.xml')
        connection = net.find("./connection[@from='N_top'][@to='N_mid'][@fromLane='2'][@toLane='3']")
        if connection is None:
            raise ValueError('Missing target GAR connection')
        connection.set('keepClear', 'false')
        net.write(TRIAL/'diagnostic.net.xml', encoding='utf-8', xml_declaration=True)
        simulate_aligned(signal_mode='absolute_timeline', directory=TRIAL, require_complete=False,
                         initial_lane_anchors=ANCHORS)
        sim = read_lane_samples(set(north.trajectory), directory=TRIAL).groupby('trajectory')
        exit_gate = gate(meta['gates']['E']['exit'])
        result = north[['trajectory', 'observed_exit_s', 'simulated_exit_s']].copy()
        result['trial_exit_s'] = result.trajectory.map(lambda ident: crossing(sim.get_group(ident),exit_gate))
        result['baseline_error_s'] = result.simulated_exit_s - result.observed_exit_s
        result['trial_error_s'] = result.trial_exit_s - result.observed_exit_s
        result['baseline_first_gar_s'] = result.trajectory.map(
            lambda ident: base.get_group(ident).loc[lambda x:x.lane.eq(':GAR_6_3'),'t'].min())
        result['trial_first_gar_s'] = result.trajectory.map(
            lambda ident: sim.get_group(ident).loc[lambda x:x.lane.eq(':GAR_6_3'),'t'].min())
        result.to_csv(OUTPUT/'gar_keepclear_sensitivity.csv', index=False, float_format='%.4f')
        checked = json.loads((TRIAL/'manifest.json').read_text('utf-8'))['simulation_checks']
        return {'collisions': len(checked['collision_events']), 'teleports': len(checked['teleport_events']),
                'completed': checked['completed']}
    finally:
        if TRIAL.resolve().parent != (ROOT/'outputs/archive/temporary_runs').resolve():
            raise ValueError('Unexpected diagnostic working directory')
        for name in (*INPUT_FILES, *GENERATED_FILES):
            (TRIAL/name).unlink(missing_ok=True)
        TRIAL.rmdir()


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    pairs = pd.read_csv(EVAL/'per_vehicle.csv')
    north = pairs[(pairs.approach=='N') & (pairs.exit_side=='E') & pairs.valid_time_pair]
    ids = set(north.trajectory)
    meta = json.loads((RUN/'manifest.json').read_text('utf-8'))
    obs = pd.read_csv(RUN/'post_entry_observed_trajectories.csv')
    obs = obs[obs.trajectory.isin(ids)].copy()
    obs['t'] = (obs.global_time-T0)/1000
    observations = obs.sort_values('t').groupby('trajectory')
    simulated = read_lane_samples(ids, directory=RUN).groupby('trajectory')
    sections, order = queue_audit(north, observations, simulated)
    order.to_csv(OUTPUT/'queue_order.csv',index=False)
    lanes = north_left_checks(pairs, observations, simulated)
    phase_starts = pd.read_csv(RUN/'actual_signal_states.csv')
    green = phase_starts.state.str[4] == 'G'
    onsets = phase_starts.loc[green & ~green.shift(fill_value=False),'time_s'].to_numpy()
    def release_window(t):
        preceding = onsets[onsets<=t]
        return len(preceding) if len(preceding) else None
    complete = sections.merge(lanes.drop(columns=['exit_error_s','observed_mouth_s','simulated_mouth_s']),
                              on='trajectory', validate='one_to_one')
    for source in ('observed','simulated'):
        complete[source+'_preceding_p1_onset_number'] = complete[source+'_mouth_147p4_s'].map(release_window)
    complete.to_csv(OUTPUT/'north_left_sections_and_lanes.csv', index=False, float_format='%.4f')
    severe=complete[complete.exit_error_s.abs()>=70]
    severe.to_csv(OUTPUT/'15_large_errors.csv', index=False, float_format='%.4f')
    all_lanes = complete.assign(early=complete.exit_error_s<=-70, late=complete.exit_error_s>=70)
    lane_summary = all_lanes.groupby('observed_near_mouth_lane_code').agg(
        vehicles=('trajectory', 'size'), early_70s=('early', 'sum'), late_70s=('late', 'sum'),
        median_exit_error_s=('exit_error_s', 'median'))
    lane_summary.to_csv(OUTPUT/'observed_lane_error_summary.csv', float_format='%.4f')
    plot_lane_errors(complete)
    checked=compare_connection_rule(north, meta, simulated)
    sensitivity=pd.read_csv(OUTPUT/'gar_keepclear_sensitivity.csv')
    paired=sensitivity.dropna(subset=['baseline_error_s','trial_error_s'])
    info = {
        'north_left_pairs': len(north),
        'large_error_pairs': len(severe),
        'large_error_early': int((severe.exit_error_s<0).sum()),
        'trial': checked,
        'comparison_n': len(paired),
        'base_large_errors_n': int(paired.baseline_error_s.abs().ge(70).sum()),
        'trial_large_errors_n': int(paired.trial_error_s.abs().ge(70).sum()),
        'resolved_large_errors_n': int((paired.baseline_error_s.abs().ge(70) & paired.trial_error_s.abs().lt(70)).sum()),
        'new_large_errors_n': int((paired.baseline_error_s.abs().lt(70) & paired.trial_error_s.abs().ge(70)).sum()),
        'base_mae_s': paired.baseline_error_s.abs().mean(),
        'trial_mae_s': paired.trial_error_s.abs().mean(),
    }
    (OUTPUT/'summary.json').write_text(json.dumps(info,indent=2),encoding='utf-8')
    print(json.dumps(info,indent=2))


def plot_lane_errors(complete):
    fig, ax = plt.subplots(figsize=(9, 3.6), layout='constrained')
    ax.axvspan(-110,-70,color='#edf4fa')
    ax.axvspan(70,110,color='#fcf1e7')
    ax.axvline(0,color='#526673',lw=1)
    for idx, (code, rows) in enumerate(complete.groupby('observed_near_mouth_lane_code')):
        errors = rows.exit_error_s
        y = [idx + ((k%5)-2)*.045 for k in range(len(rows))]
        colors = ['#245477' if value<=-70 else '#c66724' if value>=70 else '#8795a1' for value in errors]
        ax.scatter(errors, y, s=28, c=colors, alpha=.8)
        ax.text(109,idx-.24,f'{len(rows)} 辆',ha='right',color='#435b6c',fontsize=9)
    ax.set_yticks(range(2),['实测 11 号左转道','实测 12 号左转道'])
    ax.set(xlabel='仿真驶出减实测驶出（秒）',xlim=(-110,110),ylim=(1.45,-.45))
    ax.set_title('北左转大幅提前和延后集中在不同实测车道',loc='left',fontsize=14)
    ax.grid(axis='x',alpha=.25)
    fig.savefig(OUTPUT/'north_left_errors_by_observed_lane.png',dpi=150,facecolor='white')
    plt.close(fig)


if __name__ == '__main__':
    main()
