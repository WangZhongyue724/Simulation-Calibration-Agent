"""Build the J2 results home and its views by date and experiment."""
from collections import defaultdict
from datetime import datetime, timedelta, timezone
from html import escape
import os
from pathlib import Path
import re
from urllib.parse import quote

ROOT = Path(__file__).resolve().parents[2]
OUTPUTS = ROOT / 'outputs'
BY_DATE = OUTPUTS / 'by_date'
CURRENT = OUTPUTS / 'experiments/j2_west_garage/eval'
BASELINE = OUTPUTS / 'experiments/j2_west_stopbar/eval'
SHANGHAI = timezone(timedelta(hours=8))
MEDIA = {'.mp4': '视频', '.png': '图表', '.svg': '图表', '.csv': '数据', '.json': '数据',
         '.html': '报告', '.md': '报告'}

TITLES = {
    '01': '01 · 90 秒假定信号', '02': '02 · RSM 信号候选',
    '04': '04 · 四进口交通流', '05': '05 · −30 秒配时',
    '06': '06 · 北进口放行', '07': '07 · 南北进口放行',
    '08': '08 · 按周期调整绿灯', '09': '09 · 四进口放行复核',
    '10': '10 · 初始车道修复', '11': '11 · 最小净距调整',
    '12': '12 · 北左转接入修订', '13': '13 · 北进口上移与接道',
    '14': '14 · 首轮标定', '15': '15 · 四进口复核与修订',
    '16': '16 · 北左转车道试验', '17': '17 · 东进口接入与北左转',
    '18': '18 · 早期车库口排队试验', '19': '19 · A5 北左转换道',
    '20': '20 · 西进口停车线', '21': '21 · 车库口连续排队',
}
RESULTS = {
    '09': 'four_approaches_09',
    '10': 'four_approaches_final',
    '11': 'four_approaches_min_gap',
    '12': 'four_approaches_north_queue_revision',
    '13': 'four_approaches_north_boundary_310 four_approaches_north_shared_310',
    '14': 'j2_calibration',
    '15': 'j2_repairs',
    '16': 'j2_north_lane_trials',
    '17': 'j2_checkpoint_trials',
    '18': 'j2_checkpoint_trials/eval/garage_review',
    '19': 'j2_a5_window/eval/gain_verified j2_a5_rules',
    '20': 'j2_west_stopbar',
    '21': 'j2_west_garage j2_west_garage/eval/traffic_comparison',
}
ARCHIVED = {'four_approaches_09', 'j2_repairs', 'j2_a5_window', 'version_comparison'}
VIDEO_TOPICS = {
    '01': 'version_comparison', '02': 'version_comparison', '04': 'four_approaches',
    '05': 'four_approaches_rsm_minus30', '06': 'four_approaches_north_release_trial',
    '07': 'four_approaches_north_south_release_trial', '08': 'four_approaches_green_onset_trial',
    '09': 'four_approaches_09', '10': 'four_approaches_final', '11': 'four_approaches_min_gap',
    '12': 'four_approaches_north_queue_revision', '14': 'j2_calibration', '15': 'j2_repairs',
    '16': 'j2_north_lane_trials', '17': 'j2_checkpoint_trials', '18': 'j2_checkpoint_trials',
    '19': 'j2_a5_window', '20': 'j2_west_stopbar', '21': 'j2_west_garage',
}
SUMMARY_PATTERNS = ('*.html', '*.md', '*.png', '*.svg', '*metrics.csv', '*summary.csv',
                    'exit_counts_30s.csv', 'per_vehicle.csv', 'travel_pairs.csv',
                    'protocol_metrics.json', 'target_pair.csv', 'west_snapshot_98p4.csv')
STYLE = """
body{margin:0;background:#f0f3f5;color:#203343;font:16px/1.65 system-ui,"Microsoft YaHei",sans-serif}
main{max-width:960px;margin:auto;padding:32px 22px}header{padding-bottom:14px}
h1{font-size:clamp(26px,5vw,38px);line-height:1.2}
h2{font-size:20px;margin:0 0 10px}h3{margin-bottom:5px;font-size:16px}
section{background:white;border-radius:12px;padding:20px 24px;margin:16px 0}
p{margin:8px 0}ul{margin-top:4px}a{color:#155c91;overflow-wrap:anywhere}
summary{cursor:pointer}small{color:#516575}li{margin:3px 0}
"""


def evaluation_folder(location):
    topic, _, subfolder = location.partition('/')
    shelf = 'archive' if topic in ARCHIVED else 'experiments'
    return OUTPUTS / shelf / topic / (subfolder or 'eval')


def video_view(source):
    version = source.name.split('_')[0]
    if version == '13':
        topic = source.stem[3:]
        topic = f'four_approaches_{topic}'
    else:
        topic = VIDEO_TOPICS.get(version)
    if topic is None:
        return
    shelves = [OUTPUTS / area / topic for area in ('experiments', 'archive')]
    existing = [path for path in shelves if path.is_dir()]
    if len(existing) != 1:
        raise ValueError(f'Expected one topic for {source.name}: {existing}')
    target = existing[0] / 'video' / source.name
    target.parent.mkdir(exist_ok=True)
    if not target.exists():
        os.link(source, target)
    if not target.samefile(source):
        raise FileExistsError(target)


def selected_files():
    files = {}
    for video in sorted((ROOT / 'outputs/videos').glob('*.mp4')):
        version = video.name.split('_')[0]
        files[video] = TITLES.get(version, 'A5 · 诊断视频' if version == '' else f'{version} · 仿真视频')

    def add(title, folder, patterns):
        for pattern in patterns:
            for path in sorted((ROOT / folder).glob(pattern)):
                if path.is_file() and path.suffix in MEDIA:
                    files[path] = title

    for version, locations in RESULTS.items():
        for location in locations.split():
            add(TITLES[version], evaluation_folder(location), SUMMARY_PATTERNS)
    add(TITLES['11'], evaluation_folder('four_approaches_min_gap') / 'north_left_cycle_audit', ('*.md', '*.png', '*.csv'))
    add(TITLES['05'], 'outputs/experiments/signal_timing/eval', ('*.md', '*.png', '*.csv'))
    add('早期信号与仿真评价', evaluation_folder('version_comparison'),
        ('*.html', '*/report.html', '*/figures/*.png', '*/metrics_by_group.csv'))
    model = evaluation_folder('model_validation')
    add('早期迭代与模型核验', model, ('iteration_*.html', 'iteration_*.png', 'iteration_*.svg'))
    add('早期信号重新评价', model / 'version_comparison',
        ('*.html', '*/report.html', '*/figures/*.png', '*/metrics_by_group.csv'))
    for name in ('001_krauss_baseline', '002_parameter_wiring_tau1p1'):
        add('早期迭代与模型核验', model / 'runs' / name / 'evaluation',
            ('report.html', 'figures/*.png', 'metrics_by_group.csv'))
    add('阶段报告与研究图', 'docs/reports', ('stage_a/*.md', 'stage_b/*.md', 'network_and_materials/*.md'))
    add('阶段报告与研究图', 'docs/figures', ('*.png', '*.svg'))
    add('断面与路网统计', 'outputs/statistics', ('**/*.csv',))
    return files


def href(page, target):
    return quote(Path(os.path.relpath(target, page.parent)).as_posix(), safe='/')


def link(page, target, caption):
    return f'<a href="{href(page, target)}">{escape(caption)}</a>'


def page_html(title, lead, body):
    return f"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>{escape(title)}</title><style>{STYLE}</style></head>
<body><main><header><h1>{escape(title)}</h1>{lead}</header>{body}</main></body></html>
"""


def caption(path):
    if path.suffix == '.md':
        match = re.search(r'^#\s+(.+)$', path.read_text(encoding='utf-8-sig'), re.MULTILINE)
        if match:
            return match.group(1)
    if path.name in {'index.html', 'report.html'}:
        match = re.search(r'<title[^>]*>([^<]+)</title>', path.read_text(encoding='utf-8-sig'), re.IGNORECASE)
        if match:
            return match.group(1)
    if path.stem in {'metrics', 'repair_metrics', 'per_vehicle', 'protocol_metrics'}:
        return f'{path.name} · {path.parent.name}'
    return path.name


def dated_page(day, groups, index):
    folder = BY_DATE / day
    folder.mkdir(parents=True, exist_ok=True)
    page = folder / 'index.html'
    sections, counts = [], defaultdict(int)
    for title, sources in sorted(groups.items(), reverse=True):
        entries = defaultdict(list)
        for source in sources:
            kind = MEDIA[source.suffix]
            entries[kind].append(f'<li>{link(page, source, caption(source))}</li>')
            counts[kind] += 1
        content = ''.join(f'<details open><summary>{kind}（{len(entries[kind])}）</summary>'
                          f'<ul>{"".join(entries[kind])}</ul></details>'
                          for kind in ('报告', '视频', '图表', '数据') if entries[kind])
        sections.append(f'<section><h2>{escape(title)}</h2>{content}</section>')
    back = link(page, index, '返回日期总览')
    lead = f'<p>{back}</p><p>日期取项目文件最后修改时间（北京时间）。</p>'
    page.write_text(page_html(f'{day} · J2 结果', lead, ''.join(sections)), encoding='utf-8')
    return counts


def main():
    dates = defaultdict(lambda: defaultdict(list))
    files = selected_files()
    for source, title in files.items():
        if source.suffix == '.mp4':
            video_view(source)
        day = datetime.fromtimestamp(source.stat().st_mtime, SHANGHAI).date().isoformat()
        dates[day][title].append(source)
    index = OUTPUTS / 'index.html'
    summaries = []
    for day in sorted(dates, reverse=True):
        groups = dates[day]
        counts = dated_page(day, groups, index)
        heading = link(index, BY_DATE / day / 'index.html', day)
        breakdown = ' · '.join(f'{kind} {counts[kind]}' for kind in ('报告', '视频', '图表', '数据') if counts[kind])
        names = ' · '.join(escape(title) for title in sorted(groups, reverse=True))
        summaries.append(f'<section><h2>{heading}</h2><p>{names}</p><small>{breakdown}</small></section>')
    latest = OUTPUTS / 'latest/index.html'
    latest.parent.mkdir(exist_ok=True)

    def current_cards(page):
        versions = [
            ('第 21 版 · 最新实测对比', CURRENT / 'traffic_comparison/index.html',
             '完整指标图', '21_j2_garage_continuous_queue.mp4', CURRENT / 'metrics.csv', 'l12_42'),
            ('第 20 版 · 标定对照', BASELINE / 'west_closeup_0831384.png',
             '停车线放大图', '20_j2_west_stopbar_checked.mp4', BASELINE / 'metrics.csv', 'w42'),
        ]
        return ''.join(f'<section><h2>{name}</h2><p>{link(page, chart, label)} · '
                       f'{link(page, OUTPUTS / "videos" / video, "对比视频")} · '
                       f'{link(page, metrics, "三次仿真数据")} · '
                       f'{link(page, metrics.parent.parent / "sim" / run / "manifest.json", "仿真记录")}</p></section>'
                       for name, chart, label, video, metrics, run in versions)

    latest.write_text(page_html('J2 当前结果', f'<p>{link(latest, index, "返回总览")}</p>',
                                current_cards(latest)), encoding='utf-8')
    topic_rows = defaultdict(list)
    for source, title in files.items():
        topic_rows[title].append(source)
    topics = []
    for title, sources in sorted(topic_rows.items(), reverse=True):
        preferred = [s for s in sources if s.suffix in {'.mp4', '.html', '.md'}]
        if not preferred:
            continue
        links = ' · '.join(link(index, path, caption(path)) for path in preferred)
        topics.append(f'<p><strong>{escape(title)}</strong><br>{links}</p>')
    archive = OUTPUTS / 'archive/README.md'
    archive_link = f' · {link(index, archive, "旧版归档")}' if archive.is_file() else ''
    header = (f'<p>{link(index, latest, "当前结果")} · <a href="#topics">按实验版本</a>'
              f' · <a href="#dates">按日期</a>{archive_link}</p>')
    body = (current_cards(index) + f'<section id="topics"><h2>按实验版本</h2>{"".join(topics)}</section>'
            '<h2 id="dates">按文件最后修改日期（北京时间）</h2>' + ''.join(summaries))
    index.write_text(page_html('J2 仿真结果总览', header, body), encoding='utf-8')
    old_index = BY_DATE / 'index.html'
    old_index.write_text(page_html('J2 仿真结果总览',
                                  f'<p>{link(old_index, index, "打开统一结果总览")}</p>', ''),
                         encoding='utf-8')
    print(f'{len(files)} files indexed across {len(dates)} dates')


if __name__ == '__main__':
    main()
