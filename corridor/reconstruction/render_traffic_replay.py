"""Render synchronized observation and SUMO video on the registered aerial."""

import argparse
import gzip
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import cv2
import imageio_ffmpeg
import numpy as np
import pandas as pd

from corridor.reconstruction.build_corridor import points
from corridor.reconstruction.traffic_replay import (
    BASE, FEET, NETWORK, OUTPUT, SIGNALS, WINDOW_SECONDS, Road, read_observations,
)


WIDTH, HEIGHT = 2320, 1120
FPS = 20
SAMPLE_TICKS = 2
FONT = cv2.FONT_HERSHEY_SIMPLEX
INK = (57, 41, 22)
PAPER = (243, 246, 249)
VEHICLE_COLORS = ((68, 79, 208), (39, 167, 248), (156, 124, 0))
OUTSIDE_LIFETIME_COLOR = (112, 112, 112)
LIGHT_COLORS = {'G': (84, 191, 36), 'g': (123, 199, 84), 'y': (27, 205, 248),
                'r': (49, 66, 224)}
ZOOMS = {'J1': (7, 20), 'J2': (0, 145), 'J3': (-18, 325), 'J4': (-65, 453)}


def text(img, label, x, y, size=.55, color=INK, thickness=1):
    cv2.putText(img, label, (x, y), FONT, size, color, thickness, cv2.LINE_AA)


class View:
    def __init__(self, photo, extent, rect, center, scale, road, show_stoplines=True):
        self.width, self.height = rect[2:]
        self.rect = rect
        self.scale = scale
        self.x0 = center[0] - self.width / (2 * scale)
        self.y1 = center[1] + self.height / (2 * scale)
        px = ((self.x0 + np.arange(self.width) / scale - extent[0]) /
              (extent[1] - extent[0]) * photo.shape[1])
        py = ((extent[3] - self.y1 + np.arange(self.height) / scale) /
              (extent[3] - extent[2]) * photo.shape[0])
        x, y = np.meshgrid(px.astype('float32'), py.astype('float32'))
        bg = cv2.remap(photo, x, y, cv2.INTER_LINEAR, borderValue=PAPER)
        self.background = cv2.addWeighted(bg, .69, np.full_like(bg, 242), .31, 0)
        self.light_positions = {}
        if not show_stoplines:
            return
        for con in road.root.findall('connection'):
            if not con.get('tl'):
                continue
            lane = f"{con.get('from')}_{con.get('fromLane')}"
            markings = points(road.lanes[lane]['shape'])
            vector = markings[-1] - markings[-2]
            if np.linalg.norm(vector) <= 1e-5:
                continue
            side = 1.45 * np.array([-vector[1], vector[0]]) / np.linalg.norm(vector)
            a, b = self.pixels(np.array([markings[-1] - side, markings[-1] + side]))
            cv2.line(self.background, tuple(a), tuple(b), (233, 235, 236), 2, cv2.LINE_AA)
            center = self.pixels(np.asarray([markings[-1] + .5 * side]))[0]
            if self.contains(center):
                self.light_positions.setdefault((con.get('tl'), lane), (center, []))[1].append(
                    int(con.get('linkIndex')))

    def pixels(self, xy):
        return np.rint((xy - (self.x0, self.y1)) * (self.scale, -self.scale)).astype(np.int32)

    def contains(self, point):
        return 0 <= point[0] < self.width and 0 <= point[1] < self.height

    def draw(self, canvas, tracks, lights=None, outside_lifetime=None):
        x, y, w, h = self.rect
        layer = canvas[y:y + h, x:x + w]
        layer[:] = self.background
        if lights is not None:
            for (junction, _), (location, indices) in self.light_positions.items():
                states = [lights[junction][i] for i in indices]
                state = next((letter for letter in ('G', 'g', 'y', 'r') if letter in states), 'r')
                cv2.circle(layer, tuple(location), 4, (31, 31, 31), -1, cv2.LINE_AA)
                cv2.circle(layer, tuple(location), 3, LIGHT_COLORS[state], -1, cv2.LINE_AA)
        if not len(tracks):
            return 0
        front = tracks[:, :2]
        pixel_front = self.pixels(front)
        selected = ((pixel_front >= (-12, -12)) &
                    (pixel_front < (w + 12, h + 12))).all(axis=1)
        vehicles = tracks[selected]
        if not len(vehicles):
            return 0
        front, direction = vehicles[:, :2], vehicles[:, 2:4]
        side = np.column_stack((-direction[:, 1], direction[:, 0])) * vehicles[:, 5:6] / 2
        back = front - direction * vehicles[:, 4:5]
        boxes = self.pixels(np.stack((front + side, front - side, back - side, back + side), axis=1))
        categories = np.digitize(vehicles[:, 6], [.5, 3.])
        outside = outside_lifetime[selected] if outside_lifetime is not None else np.zeros(len(vehicles), dtype=bool)
        for box, category, outside_window in zip(boxes, categories, outside):
            color = OUTSIDE_LIFETIME_COLOR if outside_window else VEHICLE_COLORS[category]
            cv2.fillConvexPoly(layer, box, color, lineType=cv2.LINE_AA)
            if self.scale >= 2:
                cv2.polylines(layer, [box], True, (249, 250, 252), 1, cv2.LINE_AA)
        return int(len(vehicles))


def lane_tangents(tracks, road):
    tangent = pd.DataFrame(np.nan, index=tracks.index, columns=['x', 'y'])
    located = tracks.loc[tracks.sumo_lane.notna() & tracks.s_m.notna()
                         & tracks.distance_m.le(2.5) & tracks.status.ne('opposed_heading')]
    for lane, rows in located.groupby('sumo_lane', sort=False):
        attrs = road.lanes.get(lane)
        if attrs is None:
            continue
        vectors = np.diff(points(attrs['shape']), axis=0)
        lengths = np.linalg.norm(vectors, axis=1)
        valid = lengths > 1e-6
        if not valid.any():
            continue
        lengths = lengths[valid]
        vectors = vectors[valid] / lengths[:, None]
        indices = np.searchsorted(np.cumsum(lengths), rows.s_m, side='right')
        tangent.loc[rows.index] = vectors[np.minimum(indices, len(vectors) - 1)]
    return tangent


def observed_headings(tracks, road):
    group = tracks.groupby('vehicle_id', sort=False)
    past, future = group[['x', 'y']].shift(4), group[['x', 'y']].shift(-4)
    displacement = future.fillna(tracks[['x', 'y']]) - past.fillna(tracks[['x', 'y']])
    norm = np.linalg.norm(displacement.to_numpy(), axis=1)
    speed = tracks.v_vel.mul(FEET)
    reliable = (norm >= .45) & speed.ge(1.0)
    measured = displacement.div(np.maximum(norm, .001), axis=0).where(reliable, axis=0)
    prior = measured.groupby(tracks.vehicle_id, sort=False).ffill()
    later = measured.groupby(tracks.vehicle_id, sort=False).bfill()
    last_reliable_tick = tracks.tick.where(reliable).groupby(tracks.vehicle_id, sort=False).ffill()
    tangent = lane_tangents(tracks, road)
    agrees = prior.mul(tangent).sum(axis=1, min_count=2).ge(np.cos(np.deg2rad(20.0)))
    use_prior = tracks.tick.sub(last_reliable_tick).le(20) & agrees
    steady = tangent.where(~use_prior, prior, axis=0).fillna(prior).fillna(later)
    heading = measured.fillna(steady)
    heading['x'] = heading.x.fillna(tracks.direction.map({1: 1., 2: 0., 3: -1., 4: 0.})).fillna(0.)
    heading['y'] = heading.y.fillna(tracks.direction.map({1: 0., 2: 1., 3: 0., 4: -1.})).fillna(1.)
    return heading


def observed_frames(data, period, road=None):
    recording = sorted(data.recording.unique())[period - 1]
    duration = WINDOW_SECONDS[period - 1]
    tracks = data.loc[data.recording.eq(recording) & data.tick.between(0, duration * 10 - 1)].copy()
    tracks[['dx', 'dy']] = observed_headings(tracks, road or Road(NETWORK))
    tracks = tracks.loc[tracks.tick.mod(SAMPLE_TICKS).eq(0)]
    return {tick: group[['x', 'y', 'dx', 'dy', 'v_length', 'v_width', 'v_vel']].to_numpy()
            * (1, 1, 1, 1, FEET, FEET, FEET) for tick, group in tracks.groupby('tick')}


def simulated_frames(output, include_id=False):
    sizes = pd.read_csv(output / 'vehicle_input_audit.csv').dropna(subset=['sumo_id']).set_index('sumo_id')
    sizes = sizes[['length_m', 'width_m']].apply(tuple, axis=1).to_dict()
    result = {}
    with gzip.open(output / 'simulation.fcd.xml.gz', 'rb') as data:
        for _, node in ET.iterparse(data, events=('end',)):
            if node.tag != 'timestep':
                continue
            tick = round(float(node.get('time')) * 10)
            if tick % SAMPLE_TICKS == 0:
                vehicles = []
                for car in node:
                    length, width = sizes[car.get('id')]
                    direction = np.deg2rad(float(car.get('angle')))
                    pose = (float(car.get('x')), float(car.get('y')), np.sin(direction),
                            np.cos(direction), length, width, float(car.get('speed')))
                    if include_id:
                        pose += (int(car.get('id').split('_', 1)[1]),)
                    vehicles.append(pose)
                result[tick] = np.asarray(vehicles).reshape(-1, 8 if include_id else 7)
            node.clear()
    return result


def signal_frames(period):
    result = {}
    for program in ET.parse(SIGNALS / f'period{period}.add.xml').getroot():
        lamps = []
        for phase in program:
            lamps.extend([phase.get('state')] * round(float(phase.get('duration')) * 10))
        result[program.get('id')] = lamps
    return result


def base_image(road):
    aerial = BASE / 'review'
    photo = cv2.imread(str(aerial / 'corridor_historical_orthophoto.png'))
    extent = json.loads((aerial / 'corridor_historical_aerial_manifest.json').read_text('utf-8'))['sumo_extent_m']
    base = np.full((HEIGHT, WIDTH, 3), PAPER, dtype=np.uint8)
    views = []
    for i, (junction, center) in enumerate(ZOOMS.items()):
        left, top = 16 + (i % 2) * 868, 108 + (i // 2) * 500
        text(base, junction, left, top - 10, .78, thickness=2)
        text(base, 'OBSERVED', left + 78, top - 11, .6)
        text(base, 'SUMO', left + 430 + 78, top - 11, .6)
        rects = [(left, top, 426, 462), (left + 430, top, 426, 462)]
        views.append((junction, [View(photo, extent, rect, center, 3.35, road) for rect in rects]))
    text(base, 'FULL CORRIDOR', 1763, 96, .64, thickness=2)
    text(base, 'Observed', 1765, 151, .54)
    text(base, 'SUMO', 2041, 151, .54)
    overview = [View(photo, extent, (x, 163, 265, 690), (-35, 253), 1.16, road)
                for x in (1763, 2036)]
    for junction, node in [(n.get('id'), n) for n in road.root.findall('junction') if n.get('id') in ZOOMS]:
        location = np.array([[float(node.get('x')), float(node.get('y'))]])
        for panel in overview:
            _, y = panel.pixels(location)[0]
            cv2.line(panel.background, (0, y), (22, y), (244, 244, 250), 1, cv2.LINE_AA)
            text(panel.background, junction, 4, y - 4, .42, thickness=1)
    for i, (label, color) in enumerate(zip(('Stopped < 0.5 m/s', 'Slow 0.5-3 m/s', 'Moving > 3 m/s'),
                                          VEHICLE_COLORS)):
        y = 976 + i * 25
        cv2.rectangle(base, (1767, y - 12), (1786, y + 2), color, -1)
        text(base, label, 1795, y, .54)
    text(base, 'Signal dots: inferred SUMO state', 1767, 1071, .49)
    text(base, 'Historical aerial: NGSIM / FHWA', 1767, 1097, .49)
    return base, views, overview


def render(root, period, observed, duration_limit=None):
    output = root / f'period{period}'
    simulated = simulated_frames(output)
    signals = signal_frames(period)
    base, views, overview = base_image(Road(NETWORK))
    duration = WINDOW_SECONDS[period - 1] if duration_limit is None else duration_limit
    video = output / ('observed_vs_sumo.mp4' if duration_limit is None else 'video_preview.mp4')
    clock_start = [8 * 3600 + 28 * 60, 8 * 3600 + 45 * 60][period - 1]
    empty = np.empty((0, 7))
    width, height = WIDTH, HEIGHT
    process = subprocess.Popen([
        imageio_ffmpeg.get_ffmpeg_exe(), '-hide_banner', '-loglevel', 'error', '-y',
        '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{width}x{height}', '-r', str(FPS),
        '-i', '-', '-an', '-c:v', 'libx264', '-preset', 'veryfast', '-threads', '4', '-crf', '21',
        '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(video),
    ], stdin=subprocess.PIPE)
    try:
        for tick in range(0, int(duration * 10), SAMPLE_TICKS):
            obs = observed.get(tick, empty)
            sim = simulated.get(tick, empty)
            lamps = {j: states[tick] for j, states in signals.items()}
            frame = base.copy()
            clock = clock_start + tick // 10
            timestamp = f'{clock // 3600:02d}:{clock // 60 % 60:02d}:{clock % 60:02d}.{tick % 10}'
            text(frame, 'Lankershim Boulevard   /   J1-J4', 16, 42, 1.03, thickness=2)
            text(frame, f'Period {period}   |   {timestamp}   |   t = {tick / 10:06.1f} s   |   4x playback',
                 1210, 41, .72, thickness=2)
            for _, panels in views:
                panels[0].draw(frame, obs)
                panels[1].draw(frame, sim, lamps)
            observed_count = overview[0].draw(frame, obs)
            sumo_count = overview[1].draw(frame, sim, lamps)
            text(frame, f'Vehicles in view  {observed_count}', 1765, 887, .58)
            text(frame, f'Vehicles in view  {sumo_count}', 2041, 887, .58)
            if tick == (1200 if duration_limit is None else 0):
                cv2.imwrite(str(output / ('comparison_frame.png' if duration_limit is None
                                          else 'preview_frame.png')), frame)
            process.stdin.write(frame.data)
            if tick and tick % 1800 == 0:
                print(f'Period {period}: {tick / 10:.0f}/{duration:.0f} simulated seconds rendered', flush=True)
    finally:
        process.stdin.close()
        status = process.wait()
    if status:
        raise RuntimeError(f'ffmpeg failed with code {status}')
    metadata = {'period': period, 'resolution': [WIDTH, HEIGHT], 'frames': len(range(0, int(duration * 10), SAMPLE_TICKS)),
                'fps': FPS, 'simulated_duration_s': duration, 'playback_speed': FPS * SAMPLE_TICKS / 10,
                'video': video.name, 'observed': 'historical NGSIM trajectories redrawn on registered aerial',
                'simulated': 'SUMO FCD and inferred signal states on the same aerial'}
    (output / ('video_manifest.json' if duration_limit is None else 'preview_manifest.json')).write_text(
        json.dumps(metadata, indent=2), encoding='utf-8')


def corridor_canvas(road, show_scope=False, sim_label='SUMO SIMULATION'):
    width, height = 1192, 1624
    aerial = BASE / 'review'
    photo = cv2.imread(str(aerial / 'corridor_historical_orthophoto.png'))
    extent = json.loads((aerial / 'corridor_historical_aerial_manifest.json').read_text('utf-8'))['sumo_extent_m']
    layout = np.full((height, width, 3), PAPER, dtype=np.uint8)
    text(layout, 'Lankershim Boulevard', 24, 48, 1.22, thickness=2)
    text(layout, 'J1-J4  /  FULL CORRIDOR', 811, 45, .71, thickness=2)
    views = []
    for x, label in ((24, 'OBSERVED TRAJECTORIES'), (604, sim_label)):
        text(layout, label, x, 104, .76, thickness=2)
        views.append(View(photo, extent, (x, 124, 560, 1446), (-35., 253.52), 2.45, road,
                          show_stoplines=False))
    for x, (label, color) in zip((24, 233, 470), zip(('Stopped', 'Slow', 'Moving'), VEHICLE_COLORS)):
        cv2.rectangle(layout, (x, 1590), (x + 21, 1603), color, -1)
        text(layout, label, x + 31, 1603, .59)
    if show_scope:
        cv2.rectangle(layout, (690, 1590), (711, 1603), OUTSIDE_LIFETIME_COLOR, -1)
        text(layout, 'Outside this vehicle\'s observed time span', 721, 1603, .57)
    else:
        text(layout, 'Historical aerial  /  NGSIM - FHWA', 786, 1603, .53)
    return layout, views


def render_corridor(root, periods, data, duration_limit=None, show_scope=False,
                    sim_label='SUMO SIMULATION'):
    """Write both windows consecutively as one full-corridor comparison."""
    output = root / 'full_corridor'
    output.mkdir(exist_ok=True)
    video_name = 'full_corridor_observed_vs_sumo.mp4' if duration_limit is None else 'preview.mp4'
    video = output / video_name
    temporary = video.with_suffix('.partial.mp4')
    road = Road(NETWORK)
    base, views = corridor_canvas(road, show_scope, sim_label)
    height, width = base.shape[:2]
    empty = np.empty((0, 7))
    empty_sim = np.empty((0, 8 if show_scope else 7))
    metadata = {'resolution': [width, height], 'fps': FPS, 'playback_speed': FPS * SAMPLE_TICKS / 10,
                'layout': 'two synchronized full-corridor views', 'video': video_name, 'windows': [],
                'observed_headings': 'reliable movement or local lane tangent at low speed',
                'observed_positions': 'original observation coordinates',
                'simulation_label': sim_label,
                'simulated_outside_observed_lifetime_gray': show_scope}
    frame_count = 0
    ffmpeg = subprocess.Popen([
        imageio_ffmpeg.get_ffmpeg_exe(), '-hide_banner', '-loglevel', 'error', '-y',
        '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{width}x{height}', '-r', str(FPS),
        '-i', '-', '-an', '-c:v', 'libx264', '-preset', 'veryfast', '-threads', '4', '-crf', '20',
        '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(temporary),
    ], stdin=subprocess.PIPE)
    try:
        for period in periods:
            obs_frames = observed_frames(data, period, road)
            sim_frames = simulated_frames(root / f'period{period}', include_id=show_scope)
            if show_scope:
                recording = sorted(data.recording.unique())[period - 1]
                lifetimes = data.loc[data.recording.eq(recording)].groupby('vehicle_id').tick.agg(['min', 'max'])
                bounds = lifetimes.to_dict(orient='index')
            duration = WINDOW_SECONDS[period - 1]
            if duration_limit is not None:
                duration = min(duration, duration_limit)
            start = frame_count
            clock_start = 8 * 3600 + (28 if period == 1 else 45) * 60
            for tick in range(0, round(duration * 10), SAMPLE_TICKS):
                obs, sim = obs_frames.get(tick, empty), sim_frames.get(tick, empty_sim)
                frame = base.copy()
                clock = clock_start + tick // 10
                stamp = f'{clock // 3600:02d}:{clock // 60 % 60:02d}:{clock % 60:02d}.{tick % 10}'
                text(frame, f'{stamp}  PDT  |  Window {period}  |  4x', 402, 80, .62)
                views[0].draw(frame, obs)
                if show_scope:
                    intervals = [bounds.get(int(vid), {'min': np.inf, 'max': np.inf}) for vid in sim[:, 7]]
                    before = np.array([tick < value['min'] for value in intervals], dtype=bool)
                    after = np.array([tick > value['max'] for value in intervals], dtype=bool)
                    outside = before | after
                    views[1].draw(frame, sim, outside_lifetime=outside)
                    text(frame, f'{len(obs)} tracked', 400, 103, .58)
                    text(frame, f'{len(sim) - outside.sum()} in span  |  {before.sum()} before  |  {after.sum()} after',
                         855, 103, .49)
                else:
                    views[1].draw(frame, sim)
                if (duration_limit is None and tick == 1200) or (duration_limit is not None and tick == 0):
                    prefix = 'preview' if duration_limit is not None else 'comparison'
                    cv2.imwrite(str(output / f'{prefix}_period{period}.png'), frame)
                ffmpeg.stdin.write(frame.data)
                frame_count += 1
                if tick and tick % 3000 == 0:
                    print(f'Full corridor, period {period}: {tick / 10:.0f}/{duration:.0f} s rendered', flush=True)
            metadata['windows'].append({'period': period, 'video_start_s': start / FPS,
                                        'video_end_s': frame_count / FPS, 'scenario_s': duration})
    finally:
        ffmpeg.stdin.close()
        status = ffmpeg.wait()
    if status:
        raise RuntimeError(f'ffmpeg failed with code {status}')
    temporary.replace(video)
    metadata['frames'] = frame_count
    metadata['duration_s'] = frame_count / FPS
    name = 'video_manifest.json' if duration_limit is None else 'preview_manifest.json'
    (output / name).write_text(json.dumps(metadata, indent=2), encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, default=OUTPUT)
    parser.add_argument('--period', type=int, nargs='+', choices=(1, 2), default=[1, 2])
    parser.add_argument('--preview-seconds', type=float)
    parser.add_argument('--overview-only', action='store_true')
    parser.add_argument('--show-observation-scope', action='store_true')
    parser.add_argument('--sim-label', default='SUMO SIMULATION')
    args = parser.parse_args()
    data = read_observations()
    if args.overview_only:
        render_corridor(args.input, args.period, data, args.preview_seconds,
                        args.show_observation_scope, args.sim_label)
        return
    for period in args.period:
        render(args.input, period, observed_frames(data, period), args.preview_seconds)


if __name__ == '__main__':
    main()
