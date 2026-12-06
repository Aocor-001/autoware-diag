"""Review recorded poses and paths, optionally against a local Lanelet2 map."""
from __future__ import annotations

import tempfile
from collections import Counter
from math import hypot
from pathlib import Path

from .core import _decoding_status, _open_mcap, _require_file_path
from .errors import INTERNAL_ERROR, INVALID_PARAMS, AnalysisError
from .mcap_support import Ros2DecoderFactory
from .specialty import LANE, LOC, TRAJECTORY, snapshot_times
from .vector_map import load_map as _load_map, xy as _xy
from .window import bounded_window, time_range, window_iso

MAP_DIR = Path(__file__).resolve().parents[1] / 'map'
MAP_FRAME = 'map'
MAX_EGO_SAMPLES = 2000
MAX_PLOT_SKEW_NS = 250_000_000
PATH_TOPICS = {
    '/planning/path_candidate/lane_change_left': ('Left candidate', '#147d73'),
    '/planning/path_candidate/lane_change_right': ('Right candidate', '#993788'),
    LANE + 'behavior_planning/path': ('Behavior path', '#b55716'),
    LANE + 'behavior_planning/path_with_lane_id': ('Behavior path with lane IDs', '#876129'),
    TRAJECTORY: ('Final trajectory', '#154e9a'),
}


def _invalid(message):
    return AnalysisError(INVALID_PARAMS, message)


def _selected_map(name):
    relative = Path(name)
    if relative.is_absolute() or '..' in relative.parts or relative.suffix.lower() != '.osm' or '\0' in str(relative):
        raise _invalid('Select an .osm file by its relative path inside map/')
    if MAP_DIR.is_symlink():
        raise _invalid('map/ cannot be a symbolic link')
    current = MAP_DIR
    for part in relative.parts:
        current /= part
        if current.is_symlink():
            raise _invalid('Map selection cannot follow symbolic links')
    return current if current.is_file() else None


def _contains(lane, point):
    x, y = point
    lo_x, lo_y, hi_x, hi_y = lane.bounds
    if not (lo_x <= x <= hi_x and lo_y <= y <= hi_y):
        return False
    inside = False
    start = lane.polygon[-1]
    for end in lane.polygon:
        ax, ay = start
        bx, by = end
        if (min(ax, bx) <= x <= max(ax, bx) and min(ay, by) <= y <= max(ay, by)
                and abs((x-ax)*(by-ay) - (y-ay)*(bx-ax)) < 1e-8):
            return True
        if (ay > y) != (by > y) and x < ax + (bx-ax) * (y-ay) / (by-ay):
            inside = not inside
        start = end
    return inside


def _ego_lanelet_context(vector_map, anchor):
    times, point = anchor
    lanes = [lane for lane in vector_map.lanes if _contains(lane, point)]
    rules = {ref for lane in lanes for ref in lane.traffic_rules}
    lights, stop_lines = set(), set()
    for ref in rules:
        lights.update(vector_map.traffic_rules[ref].lights)
        stop_lines.update(vector_map.traffic_rules[ref].stop_lines)
    return {**times, 'candidate_lanelet_count': len(lanes),
            'candidate_lanelet_subtypes': dict(Counter(lane.subtype for lane in lanes)),
            'motor_vehicle_lanelet_count': sum(lane.vehicle for lane in lanes),
            'linked_traffic_light_bodies': len(lights), 'linked_stop_lines': len(stop_lines)}


def _map_samples(path, start, end, center):
    topics = (LOC, *PATH_TOPICS)
    counts = {topic: Counter(messages=0, decode_failures=0, invalid_geometry=0, frame_mismatch=0) for topic in topics}
    ego, paths, decoders = [], {}, {}
    factory = Ros2DecoderFactory()
    reader, stream = _open_mcap(path)
    try:
        summary = reader.get_summary()
        recorded = {channel.topic for channel in summary.channels.values()} if summary else None
        for schema, channel, raw in reader.iter_messages(topics=topics, start_time=start, end_time=end+1,
                                                          log_time_order=False):
            topic = channel.topic
            coverage = counts[topic]
            coverage['messages'] += 1
            try:
                if channel.id not in decoders:
                    decoders[channel.id] = factory.decoder_for(channel.message_encoding, schema)
                decoded = decoders[channel.id](raw.data) if decoders[channel.id] else None
                if decoded is None:
                    raise ValueError('No decoder')
            except Exception:
                coverage['decode_failures'] += 1
                continue
            try:
                if decoded.header.frame_id != MAP_FRAME:
                    coverage['frame_mismatch'] += 1
                    continue
                times = snapshot_times(raw, decoded)
                if topic == LOC:
                    point = decoded.pose.pose.position
                    xy = _xy(point.x, point.y)
                    if len(ego) < MAX_EGO_SAMPLES:
                        ego.append((times, xy))
                    else:
                        coverage['omitted'] += 1
                    continue
                if not len(decoded.points):
                    coverage['empty_paths'] += 1
                stamp = raw.log_time
                rank = (abs(stamp-center), stamp > center)
                if topic in paths and rank >= paths[topic][0]:
                    continue
                points = []
                for entry in decoded.points:
                    position = getattr(entry, 'point', entry).pose.position
                    points.append(_xy(position.x, position.y))
                paths[topic] = (rank, times, points)
            except Exception:
                coverage['invalid_geometry'] += 1
    finally:
        stream.close()
    for topic, coverage in counts.items():
        coverage['recorded'] = bool(coverage['messages'] or topic in recorded) if recorded is not None else (
            True if coverage['messages'] else None)
    ego.sort(key=lambda row: row[0]['log_time_ns'])
    return ego, paths, counts


def _coverage_results(ego, lanes):
    if not lanes:
        return {'status': 'no_motor_vehicle_lanelets'}
    samples = [(times, any(_contains(lane, point) for lane in lanes)) for times, point in ego]
    transitions = [(then, now) for then, now in zip(samples, samples[1:]) if then[1] != now[1]]
    return {'status': 'available' if samples else 'no_usable_ego_pose_in_window',
            'inside_samples': sum(inside for _, inside in samples),
            'outside_samples': sum(not inside for _, inside in samples),
            'first_sample_inside': samples[0][1] if samples else None,
            'transitions': [{'previous_log_time_ns': then[0]['log_time_ns'], **now[0], 'inside': now[1]}
                            for then, now in transitions[:24]], 'transitions_omitted': max(0, len(transitions)-24)}


def _dashed_line(draw, pixels, edge, color):
    # Keep dash phase across vertices. Clip the iteration to the visible part of each segment.
    dash, period = 7, 12
    phase = 0.0
    for (x, y), (end_x, end_y) in zip(pixels, pixels[1:]):
        dx, dy = end_x - x, end_y - y
        length = hypot(dx, dy)
        if length == 0:
            continue
        start, end = 0.0, 1.0
        for origin, delta in ((x, dx), (y, dy)):
            if delta == 0:
                if not (0 <= origin <= edge):
                    end = -1.0
                continue
            lo, hi = sorted((-origin / delta, (edge - origin) / delta))
            start, end = max(start, lo), min(end, hi)
        if start < end:
            first, last = start * length, end * length
            cursor = first - (phase + first) % period
            while cursor < last:
                lo, hi = max(first, cursor), min(last, cursor + dash)
                if lo < hi:
                    draw.line(((x + dx * lo / length, y + dy * lo / length),
                               (x + dx * hi / length, y + dy * hi / length)), fill=color, width=2)
                cursor += period
        phase = (phase + length) % period


def _png(vector_map, ego, anchor, aligned_paths):
    try:
        from PIL import Image, ImageDraw, ImageFont
    except ImportError as exc:
        raise AnalysisError(INTERNAL_ERROR, 'Map plot requires Pillow. Omit --plot for the coverage check.') from exc
    image = Image.new('RGB', (1060, 788), '#f3f6fa')
    plot = Image.new('RGB', (680, 680), 'white')
    draw, annotation = ImageDraw.Draw(plot), ImageDraw.Draw(image)
    title, body = ImageFont.load_default(size=24), ImageFont.load_default(size=16)
    cx, cy = anchor[1]
    half_range = 40.0
    scale = (plot.width-1) / (2*half_range)

    def screen(x, y):
        return (x-cx+half_range)*scale, (cy-y+half_range)*scale

    def visible(polygon):
        lo_x, lo_y, hi_x, hi_y = polygon.bounds
        return lo_x <= cx+half_range and hi_x >= cx-half_range and lo_y <= cy+half_range and hi_y >= cy-half_range

    map_legend = {}
    for lane in sorted(vector_map.lanes, key=lambda lane: lane.high_priority):
        if not visible(lane):
            continue
        if lane.high_priority:
            style = ('High-priority lanelet', '#ffe4a6')
        elif lane.subtype == 'crosswalk':
            style = ('Crosswalk', '#e6d4ee')
        elif lane.subtype in ('walkway', 'shared_walkway', 'stairs'):
            style = ('Walkway', '#d7ead9')
        elif lane.subtype == 'bicycle_lane':
            style = ('Bicycle lane', '#cce9fc')
        elif lane.vehicle:
            style = ('Motor-vehicle lanelet', '#e8eef5')
        else:
            style = ('Other lanelet', '#eee8e2')
        label, fill = style
        draw.polygon([screen(*p) for p in lane.polygon], fill=fill)
        map_legend[label] = fill

    feature_styles = {
        'two_wheeler_parking_area': ('Two-wheeler parking area', '#007581', '#bde6e9'),
        'station': ('Station', '#316b4a', '#bbe4ab'),
        'stop_line': ('Stop line', '#a0395a', None),
        'traffic_light': ('Traffic light body', '#633990', None),
    }
    for kind, (label, outline, fill) in feature_styles.items():
        for way in vector_map.features[kind].values():
            if not visible(way):
                continue
            pixels = [screen(*p) for p in way.points]
            if way.area:
                draw.polygon(pixels, fill=fill, outline=outline, width=2)
            else:
                draw.line(pixels, fill=outline, width=4)
            map_legend[label] = outline

    boundary_styles = {
        'other': ('Other boundary', '#8699af'),
        'solid': ('Solid boundary', '#526579'),
        'dashed': ('Dashed boundary', '#526579'),
        'mixed': ('Mixed boundary marking', '#8c623f'),
    }
    boundary_legend = {}
    for marking, ways in vector_map.boundaries.items():
        if marking in ('solid_solid', 'dashed_dashed'):
            style = marking.split('_')[0]
        elif marking in ('dashed_solid', 'solid_dashed'):
            style = 'mixed'
        else:
            style = marking
        label, color = boundary_styles[style]
        for way in ways.values():
            if not visible(way):
                continue
            pixels = [screen(*p) for p in way.points]
            if style == 'dashed':
                _dashed_line(draw, pixels, plot.width - 1, color)
            else:
                draw.line(pixels, fill=color, width=1 if style == 'other' else 2)
            boundary_legend[label] = color
    for topic, (times, points) in aligned_paths.items():
        if points:
            pixels = [screen(*p) for p in points]
            color = PATH_TOPICS[topic][1]
            if len(pixels) == 1:
                x, y = pixels[0]
                draw.ellipse((x-3, y-3, x+3, y+3), fill=color)
            else:
                draw.line(pixels, fill=color, width=3)
    # Show pose observations as points, without interpolating across recorded gaps.
    for _, point in ego:
        x, y = screen(*point)
        draw.ellipse((x-2, y-2, x+2, y+2), fill='#253348')
    x, y = screen(*anchor[1])
    draw.ellipse((x-6, y-6, x+6, y+6), fill='#d02235', outline='white', width=2)
    image.paste(plot, (24, 86))
    annotation.text((24, 20), 'Ego pose and planning on the selected vector map', fill='#17273c', font=title)
    annotation.text((24, 54), window_iso(anchor[0]['log_time_ns']) + '   |   map XY   |   80 m × 80 m',
                    fill='#43536a', font=body)
    legend = [(label, color, 'fill') for label, color in map_legend.items()]
    legend.extend((label, color, 'dash' if label == 'Dashed boundary' else 'line')
                  for label, color in boundary_legend.items())
    legend.extend((('Ego pose samples', '#253348', 'line'), ('Ego at marked time', '#d02235', 'line')))
    legend.extend((PATH_TOPICS[t][0], PATH_TOPICS[t][1], 'line') for t, (_, points) in aligned_paths.items() if points)
    for index, (label, color, style) in enumerate(legend):
        y = 105 + index*28
        if style == 'fill':
            annotation.rectangle((729, y+2, 754, y+14), fill=color, outline='#95a1af')
        elif style == 'dash':
            for x in (729, 739, 749):
                annotation.line((x, y+8, x+5, y+8), fill=color, width=3)
        else:
            annotation.line((729, y+8, 754, y+8), fill=color, width=3)
        annotation.text((763, y), label, fill='#17273c', font=body)
    return image


def _save_private_plot(image):
    directory = MAP_DIR / '.autoware-diag'
    try:
        directory.mkdir(mode=0o700, exist_ok=True)
        if directory.is_symlink():
            raise OSError('Symbolic link cannot be used for private output')
        # NamedTemporaryFile creates an exclusive owner-only file.
        with tempfile.NamedTemporaryFile(dir=directory, prefix='overlay-', suffix='.png', delete=False) as stream:
            try:
                image.save(stream, format='PNG')
            except BaseException:
                Path(stream.name).unlink()
                raise
    except OSError as exc:
        raise AnalysisError(INTERNAL_ERROR, 'Could not save the plot inside map/.autoware-diag/') from exc
    return f'map/.autoware-diag/{Path(stream.name).name}'


def _optional_map(name, confirmed):
    if name is None:
        return 'not_requested', None, None
    try:
        selected = _selected_map(name)
    except OSError:
        return 'unavailable', None, 'Unable to access the selected .osm inside map/'
    if selected is None:
        return 'unavailable', None, 'Selected .osm file was not found inside map/'
    try:
        vector_map = _load_map(selected)
    except AnalysisError as exc:
        return 'unavailable', None, exc.message
    if not confirmed:
        return 'alignment_unverified', vector_map, None
    return 'available', vector_map, None


def map_review(args):
    bag = _require_file_path(args)
    start, end, center = bounded_window(args, default_seconds=2, max_duration=15)
    center = (start+end)//2 if center is None else center
    map_status, vector_map, map_detail = _optional_map(args.get('map_file'), args.get('confirm_map_alignment'))
    aligned_map = map_status == 'available'
    ego, paths, counts = _map_samples(bag, start, end, center)
    anchor = min(ego, key=lambda row: abs(row[0]['log_time_ns']-center), default=None)
    if anchor and abs(anchor[0]['log_time_ns']-center) > MAX_PLOT_SKEW_NS:
        anchor = None
    aligned_paths = {}
    for topic, (_, times, points) in paths.items():
        skew = times['log_time_ns'] - anchor[0]['log_time_ns'] if anchor else None
        counts[topic]['nearest_sample'] = {**times, 'point_count': len(points), 'ego_log_skew_ns': skew}
        if skew is not None and abs(skew) <= MAX_PLOT_SKEW_NS:
            aligned_paths[topic] = (times, points)
    result = {'time_range': time_range(start, end), 'frame_id': MAP_FRAME, 'center_log_time_ns': center,
              'coordinate_source': 'osm_local_x_local_y' if aligned_map else None, 'ros2_decoding': _decoding_status(),
              'map_status': map_status, 'map_alignment': 'confirmed_by_caller' if aligned_map else 'unverified',
              'topic_coverage': counts, 'ego_pose_samples': len(ego), 'overlay_anchor': anchor[0] if anchor else None,
              'max_overlay_skew_ns': MAX_PLOT_SKEW_NS,
              'ego_2d_reference_point_coverage': _coverage_results(ego, vector_map.lanes) if aligned_map else
              {'status': f'map_{map_status}'}}
    result['ego_2d_motor_vehicle_lanelet_coverage'] = (
        _coverage_results(ego, [lane for lane in vector_map.lanes if lane.vehicle]) if aligned_map else
        {'status': f'map_{map_status}'})
    if aligned_map and anchor is not None:
        result['ego_lanelet_context'] = _ego_lanelet_context(vector_map, anchor)
    if vector_map is not None:
        result['map_features'] = vector_map.feature_counts()
    if map_detail:
        result['map_detail'] = map_detail
    if args.get('plot'):
        if not aligned_map:
            result['plot_status'] = f'map_{map_status}'
        elif anchor is None:
            result['plot_status'] = 'no_usable_ego_pose_near_window_center'
        else:
            result['local_plot'] = _save_private_plot(_png(vector_map, ego, anchor, aligned_paths))
            result['plot_status'] = 'available'
    return result
