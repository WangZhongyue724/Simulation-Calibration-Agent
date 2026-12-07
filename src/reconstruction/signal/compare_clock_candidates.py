"""Compare offset choices using restarts, held-out cycles and passage events."""
import numpy as np
import pandas as pd

from check_queue_releases import CANDIDATE, DATA, OUTPUT, PRIOR, classify, find_releases

OFFSETS = list(range(-35, -20))


def screen_restarts(events, phases):
    assigned = classify(events, phases, PRIOR).sort_values('restart_s')
    return assigned.drop_duplicates(['phase', 'RSM_TIME'])


def restart_metrics(first, offset):
    lag = first.since_green_start_s - (offset - PRIOR)
    green_length = first.candidate_green_end_s - first.candidate_green_start_s
    during_green = (lag >= 0) & (lag < green_length)
    return int((during_green & (lag <= 4)).sum()), int(during_green.sum())


def crossing_metrics(events, phases, offset):
    shift = offset - PRIOR
    green = np.zeros(len(events), dtype=bool)
    yellow = np.zeros(len(events), dtype=bool)
    for phase in phases.itertuples():
        phase_events = events.phase == phase.phase
        green |= phase_events & events.t.ge(phase.start + shift) & events.t.lt(phase.green_end + shift)
        yellow |= phase_events & events.t.ge(phase.green_end + shift) & events.t.lt(phase.yellow_end + shift)
    red = ~(green | yellow)
    return {
        'green_crossings': int(green.sum()),
        'yellow_crossings': int(yellow.sum()),
        'red_crossings': int(red.sum()),
        'red_crossings_at_2m_s_or_more': int((red & events.speed_m_s.ge(2)).sum()),
        'red_crossings_at_5m_s_or_more': int((red & events.speed_m_s.ge(5)).sum()),
    }


def main():
    cohort = pd.read_csv(DATA / 'complete_cohort.csv')
    observations = pd.read_csv(DATA / 'post_entry_observed_trajectories.csv').sort_values('global_time')
    groups = observations.groupby('trajectory')
    phases = pd.read_csv(CANDIDATE / 'inferred_phase_intervals.csv')
    crossings = pd.read_csv(CANDIDATE.parents[2] / 'signal/current_geometry_events.csv')
    first = screen_restarts(find_releases(cohort, groups), phases)
    scores = []
    for offset in np.arange(-35, -20.75, .25):
        early, green = restart_metrics(first, offset)
        scores.append({
            'offset_s': offset, 'first_restarts': len(first), 'first_within_4s': early,
            'first_during_green': green, 'crossings': len(crossings),
            **crossing_metrics(crossings, phases, offset),
        })
    pd.DataFrame(scores).to_csv(OUTPUT / 'offset_restart_and_crossing_scores.csv', index=False)

    folds = []
    for cycle in first.RSM_TIME.unique():
        train = first[first.RSM_TIME != cycle]
        held = first[first.RSM_TIME == cycle]
        train_scores = {offset: restart_metrics(train, offset) for offset in OFFSETS}
        best = max(train_scores.values())
        for offset in OFFSETS:
            early, green = restart_metrics(held, offset)
            folds.append({
                'held_out_rsm_cycle': cycle, 'offset_s': offset, 'first_restarts': len(held),
                'first_within_4s': early, 'first_during_green': green,
                'tied_for_best_in_training_cycles': train_scores[offset] == best,
            })
    pd.DataFrame(folds).to_csv(OUTPUT / 'leave_one_cycle_out.csv', index=False)

    sensitivity = []
    for speed in (.3, .5, .8):
        for stop_samples in (20, 30):
            for margin in (-2, 0, 2):
                events = find_releases(cohort, groups, speed, stop_samples, margin)
                earliest = screen_restarts(events, phases)
                metrics = {offset: restart_metrics(earliest, offset) for offset in OFFSETS}
                best = max(metrics.values())
                sensitivity.append({
                    'low_speed_threshold_m_s': speed, 'minimum_stop_samples': stop_samples,
                    'band_margin_m': margin, 'restarts': len(events), 'first_restarts': len(earliest),
                    'best_offsets_s': ' '.join(str(offset) for offset, score in metrics.items() if score == best),
                    'best_first_within_4s': best[0], 'best_first_during_green': best[1],
                    'minus30_first_within_4s': metrics[-30][0], 'minus30_first_during_green': metrics[-30][1],
                })
    pd.DataFrame(sensitivity).to_csv(OUTPUT / 'restart_definition_sensitivity.csv', index=False)


if __name__ == '__main__':
    main()
