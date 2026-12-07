"""Test an end-of-coordinated-green reference without changing RSM values.

This is a hypothesis audit, not measured SPaT and not an importable controller.
Run after audit_signal.py has created the source records and crossing events.
"""
from pathlib import Path
import csv
import json

P = Path(__file__).resolve().parents[3] / 'outputs/experiments/signal_evidence/eval'


def read(name):
    with (P / name).open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def save(name, rows):
    with (P / name).open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def intervals(timestamp_record, values_record, delta):
    # The existing exported t includes a LEGACY +26s hypothesis. Undo it.
    end = float(timestamp_record['t']) - 26 + delta
    g = {p: float(values_record[f'p{p}']) for p in [1, 2, 3, 4, 5, 6]}
    parts = {}
    for p, through in [(1, 2), (5, 6)]:
        if g[p] > 0:
            a = end - g[through] - 4 - g[p]
            parts[p] = (a, a + g[p], a + g[p] + 3)
    for p in [2, 6]:
        if g[p] > 0:
            parts[p] = (end - g[p], end, end + 3.9)
    a = end - float(timestamp_record['cycle']) + 5.4
    for p in [3, 4]:
        if g[p] > 0:
            parts[p] = (a, a + g[p], a + g[p] + 3.5)
            a += g[p] + 5.9
    return parts


def classify(event, schedules):
    t, phase = float(event['t']), int(event['phase'])
    matching = [(r, parts[phase]) for r, parts in schedules if phase in parts]
    for color, lo, hi in [('green', 0, 1), ('yellow', 1, 2)]:
        for record, part in matching:
            if part[lo] <= t < part[hi]:
                return color, record['time'], part
    record, part = min(matching, key=lambda rp: min(abs(t-rp[1][0]), abs(t-rp[1][2])))
    return 'red_candidate', record['time'], part


def main():
    records = read('selected_rsm_records.csv')
    events = read('current_geometry_events.csv')
    search = []
    for shift in [-1, 0, 1]:
        for delta in range(-35, -20):
            schedules = [(r, intervals(r, records[j+shift], delta))
                         for j, r in enumerate(records) if 0 <= j+shift < len(records)]
            colors = [classify(e, schedules)[0] for e in events]
            search.append(dict(record_shift=shift, rsm_to_trajectory_delta_s=delta,
                               green=colors.count('green'), yellow=colors.count('yellow'),
                               red=colors.count('red_candidate')))
    search.sort(key=lambda r: (r['red'], -r['green']))
    save('coordinated_end_reference_test.csv', search)

    # Use the independently published approximate value, not the best-fit offset.
    schedules = [(r, intervals(r, r, -28)) for r in records]
    timeline = []
    for r, parts in schedules:
        for phase, (a, b, c) in parts.items():
            timeline.append(dict(RSM_TIME=r['time'], phase=phase,
                                 green_start_sim_s=a, green_end_sim_s=b, yellow_end_sim_s=c,
                                 clock_delta_s=-28, status='INFERRED_NOT_OBSERVED'))
    save('end_reference_candidate_intervals.csv', timeline)
    audited = []
    for event in events:
        color, record, part = classify(event, schedules)
        audited.append(dict(**event, candidate_color=color, associated_RSM_TIME=record,
                            candidate_green_start=part[0], candidate_green_end=part[1],
                            candidate_yellow_end=part[2]))
    save('end_reference_event_audit.csv', audited)
    counts = {c: sum(e['candidate_color'] == c for e in audited)
              for c in ['green', 'yellow', 'red_candidate']}
    result = dict(literature_clock_candidate_s=-28,
                  time_reference_hypothesis='TIME = end of coordinated phase 2/6 green; same-row values',
                  counts=counts, events=len(events), search_best=search[0],
                  raw_green_values_modified=False,
                  direct_signal_observations_available=False,
                  independently_validated=False,
                  safe_to_deploy_as_measured_signal=False)
    (P / 'clock_reference_audit.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps(result, indent=2))
    print('Remaining candidate contradictions:')
    for e in audited:
        if e['candidate_color'] == 'red_candidate':
            print(e['trajectory'], e['phase'], e['t'], e['speed_m_s'])


if __name__ == '__main__':
    main()
