"""Check the RSM clock candidate against observed queue departures near J2."""
from pathlib import Path
import json

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[3]
DATA = ROOT / 'outputs/experiments/four_approaches/sim'
CANDIDATE = ROOT / 'outputs/archive/south_only/sim/signal_versions/after_signal_change'
OUTPUT = ROOT / 'outputs/experiments/signal_timing/eval'
T0 = 1118935800000
PRIOR = -28
RECOMMENDED = -30
PHASE = {
    ('N', 'E'): 1, ('S', 'N'): 2, ('E', 'S'): 3, ('E', 'W'): 3,
    ('W', 'E'): 4, ('S', 'W'): 5, ('N', 'S'): 6,
}
# Approach-side bands in SUMO coordinates. Front-of-vehicle positions may
# creep beyond the candidate lane end. These bands are not surveyed stop bars.
NEAR_JUNCTION = {
    'N': (-19, 0, 145, 160), 'S': (0, 17, 93, 110),
    'E': (12, 27, 129, 140), 'W': (-32, -16, 113, 127),
}


def find_releases(cohort, observations, speed_limit=.5, min_stop_samples=20, band_margin=0):
    releases = []
    for route in cohort.itertuples():
        phase = PHASE.get((route.approach, route.exit_side))
        if phase is None:
            continue
        track = observations.get_group(route.trajectory)
        time = (track.global_time.to_numpy() - T0) / 1000
        speed = track.v_vel.to_numpy() * .3048
        x, y = track.x.to_numpy(), track.y.to_numpy()
        slow = np.flatnonzero(speed < speed_limit)
        breaks = np.flatnonzero((np.diff(slow) != 1) | (np.diff(time[slow]) > .101)) + 1
        for run in reversed(np.split(slow, breaks)):
            if len(run) < min_stop_samples:
                continue
            end = run[-1]
            sx, sy = np.median(x[run[-10:]]), np.median(y[run[-10:]])
            x0, x1, y0, y1 = NEAR_JUNCTION[route.approach]
            if not (x0-band_margin <= sx <= x1+band_margin and y0-band_margin <= sy <= y1+band_margin):
                continue
            # Use the first sustained motion after the stop. Keep only episodes
            # subsequently observed at the route's outbound gate.
            if end + 11 >= len(time):
                continue
            restart = end + 1
            if time[restart + 9] - time[end] > 1.001 or np.any(speed[restart:restart + 10] < speed_limit):
                continue
            lag_to_exit = route.exit_time_s - time[restart]
            if not (0 <= time[restart] < 300 and 0 < lag_to_exit <= 28):
                continue
            lookahead = min(restart + 40, len(time) - 1)
            if np.hypot(x[lookahead] - sx, y[lookahead] - sy) < 4:
                continue
            releases.append({
                'trajectory': route.trajectory, 'approach': route.approach,
                'exit_side': route.exit_side, 'phase': phase,
                'stop_x_m': sx, 'stop_y_m': sy, 'stop_duration_s': len(run) / 10,
                'restart_s': time[restart], 'exit_s': route.exit_time_s,
            })
            break
    return pd.DataFrame(releases)


def classify(events, phases, offset):
    scored = []
    shift = offset - PRIOR
    for event in events.itertuples(index=False):
        options = phases[phases.phase == event.phase]
        t = event.restart_s
        inside = options[(options.start + shift <= t) & (t < options.green_end + shift)]
        if inside.empty:
            distance = np.maximum(options.start + shift - t, t - options.green_end - shift)
            window = options.loc[distance.idxmin()]
        else:
            window = inside.iloc[0]
        start, end = window.start + shift, window.green_end + shift
        relation = 'green' if not inside.empty else 'before_green' if t < start else 'after_green'
        scored.append({
            **event._asdict(), 'RSM_TIME': window.RSM_TIME, 'candidate_green_start_s': start,
            'candidate_green_end_s': end, 'since_green_start_s': t - start, 'relation': relation,
        })
    return pd.DataFrame(scored)


def main():
    cohort = pd.read_csv(DATA / 'complete_cohort.csv')
    obs = pd.read_csv(DATA / 'post_entry_observed_trajectories.csv').sort_values('global_time')
    phases = pd.read_csv(CANDIDATE / 'inferred_phase_intervals.csv')
    events = find_releases(cohort, obs.groupby('trajectory'))
    if events.empty or set(events.approach) != {'N', 'S', 'E', 'W'}:
        raise ValueError('Queue-release evidence does not cover all four approaches')
    prior = classify(events, phases, PRIOR).sort_values('restart_s')
    # Use the first eligible restart for each phase and cycle. Freeze that set
    # before shifting the clock to avoid choosing different vehicles per offset.
    leaders = prior.drop_duplicates(['phase', 'RSM_TIME'])
    leaders = events[events.trajectory.isin(leaders.trajectory)]
    scores = []
    scored_offsets = {}
    for offset in [*range(-35, -20), 26]:
        checks = classify(events, phases, offset)
        scored_offsets[offset] = checks
        earliest = checks[checks.trajectory.isin(leaders.trajectory)]
        lag = earliest.since_green_start_s
        in_green = earliest.relation == 'green'
        scores.append({
            'clock_offset_s': offset,
            'all_restarts_during_green': int((checks.relation == 'green').sum()),
            'first_restarts_during_green': int(in_green.sum()),
            'first_restarts_within_4s_of_green_start': int((in_green & lag.between(0, 4)).sum()),
            'first_restarts_within_6s_of_green_start': int((in_green & lag.between(0, 6)).sum()),
            'first_restarts_within_8s_of_green_start': int((in_green & lag.between(0, 8)).sum()),
        })
    OUTPUT.mkdir(parents=True, exist_ok=True)
    prior.to_csv(OUTPUT / 'observed_queue_restarts.csv', index=False, float_format='%.3f', encoding='utf-8-sig')
    pd.DataFrame(scores).to_csv(OUTPUT / 'clock_offset_sensitivity.csv', index=False, encoding='utf-8-sig')
    name = 'earliest_observed_restart_by_phase_cycle'
    prior[prior.trajectory.isin(leaders.trajectory)].to_csv(
        OUTPUT / f'{name}.csv', index=False, float_format='%.3f', encoding='utf-8-sig')
    recommended = scored_offsets[RECOMMENDED].sort_values('restart_s')
    recommended.to_csv(OUTPUT / 'observed_queue_restarts_minus30s.csv', index=False,
                       float_format='%.3f', encoding='utf-8-sig')
    window = phases.copy()
    for col in ('start', 'green_end', 'yellow_end'):
        window[col] += RECOMMENDED - PRIOR
    window = window[(window.start < 300) & (window.yellow_end > 0)].copy()
    window['controller_to_trajectory_clock_s'] = RECOMMENDED
    historical = pd.read_csv(CANDIDATE.parents[2] / 'signal/historical_phase_facts.csv')
    window = window.merge(historical[['historical_phase', 'movement', 'all_red_s']],
                          left_on='phase', right_on='historical_phase', validate='many_to_one')
    window = window.drop(columns='historical_phase')
    window['green_duration_s'] = window.green_end - window.start
    window['yellow_duration_s'] = window.yellow_end - window.green_end
    for col in ('start', 'green_end', 'yellow_end'):
        window[f'{col}_PDT'] = pd.to_datetime(T0, unit='ms') + pd.to_timedelta(window[col].round(3), unit='s')
        # T0 is 15:30 UTC on 2005-06-16, corresponding to 08:30 PDT.
        window[f'{col}_PDT'] = (window[f'{col}_PDT'] - pd.Timedelta(hours=7)).dt.strftime('%H:%M:%S.%f').str[:-3]
    window.sort_values(['start', 'phase']).to_csv(
        OUTPUT / 'candidate_signal_timing_0830_0835.csv', index=False, float_format='%.3f', encoding='utf-8-sig')
    tls = pd.read_csv(CANDIDATE / 'inferred_tls_timeline.csv')
    shift = RECOMMENDED - PRIOR
    tls = tls.assign(start_s=(tls.start_s + shift).clip(lower=0),
                     end_s=(tls.end_s + shift).clip(upper=300))
    tls = tls[tls.end_s > tls.start_s]
    if (tls.start_s.iloc[0] != 0 or tls.end_s.iloc[-1] != 300
            or not np.allclose(tls.start_s.iloc[1:], tls.end_s.iloc[:-1])):
        raise ValueError('Candidate TLS intervals must cover the five-minute window')
    tls.to_csv(OUTPUT / 'candidate_tls_states_0830_0835.csv', index=False,
               float_format='%.3f', encoding='utf-8-sig')
    summary = {
        'observed_restarts': len(events), 'first_restarts_by_phase_cycle': len(leaders),
        'by_approach': events.approach.value_counts().to_dict(),
        'by_phase': events.phase.value_counts().to_dict(),
        'prior': next(score for score in scores if score['clock_offset_s'] == PRIOR),
        'recommended': next(score for score in scores if score['clock_offset_s'] == RECOMMENDED),
        'alternative_plus_26': scores[-1],
        'verified_by_direct_lamp_observations': False,
    }
    (OUTPUT / 'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
