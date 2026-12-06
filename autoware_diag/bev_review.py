"""Review camera, object classifications, motion flags and planner evidence offline."""
from __future__ import annotations

from collections import Counter, defaultdict
from io import BytesIO
from math import hypot, isfinite
from pathlib import Path
import uuid

from .aeb_scene import _rotate, _rotation, _xyz
from .camera import MAX_BYTES, camera_frames, cleanup_camera
from .core import _open_mcap, _require_file_path
from .errors import AnalysisError, INTERNAL_ERROR, INVALID_PARAMS
from .mcap_support import HAVE_ROS2, Ros2DecoderFactory
from .specialty import (BEV, LANE, LOC, PREDICT, TRACK, TRAJECTORY, Samples, _availability,
                        _field, _objects, _position, _project, object_class_labels, snapshot_times)
from .window import bounded_window, message_stamp_ns, time_range, window_iso

OBJECT_TOPICS = (BEV + 'objects', BEV + 'validation/objects', TRACK, PREDICT)
MOTION_PLANNER = LANE + 'motion_planning/obstacle_cruise_planner/'
STATIC_PLANNER = LANE + 'behavior_planning/behavior_path_planner/'
PLANNER_TOPICS = (
    STATIC_PLANNER + 'virtual_wall/static_obstacle_avoidance',
    STATIC_PLANNER + 'debug/static_obstacle_avoidance',
    STATIC_PLANNER + 'info/static_obstacle_avoidance',
    '/planning/path_candidate/static_obstacle_avoidance',
    MOTION_PLANNER + 'virtual_wall/stop', MOTION_PLANNER + 'virtual_wall/cruise',
    MOTION_PLANNER + 'virtual_wall/slow_down', MOTION_PLANNER + 'virtual_wall/slowdown',
    MOTION_PLANNER + 'debug/marker', MOTION_PLANNER + 'debug/stop_planning_info',
    MOTION_PLANNER + 'debug/cruise_planning_info', MOTION_PLANNER + 'debug/slow_down_planning_info',
    '/planning/planning_validator/virtual_wall', TRAJECTORY,
)
MAX_OBJECTS = 20
OBJECT_SKEW_NS = 150_000_000
ODOMETRY_SKEW_NS = 50_000_000
PLANNING_SKEW_NS = 250_000_000
CANDIDATE_RADIUS_M = 2.5


def _planner_branch(topic):
    if topic == TRAJECTORY:
        return 'final_trajectory'
    if 'planning_validator/' in topic:
        return 'planning_validator'
    if 'static_obstacle_avoidance' in topic:
        return 'static_obstacle_avoidance'
    if 'slowdown' in topic or 'slow_down' in topic:
        return 'obstacle_slow_down'
    if '/stop' in topic or 'obstacle_stop' in topic:
        return 'obstacle_stop'
    if topic.endswith('/cruise') or 'cruise_planning_info' in topic or '/obstacle_cruise/' in topic:
        return 'obstacle_cruise'
    return 'obstacle_planner_debug'


def _planner_topic(topic):
    # Discover the dedicated obstacle modules present on other recorded releases.
    return topic.startswith('/planning/') and (
        any(key in topic for key in ('obstacle_stop', 'obstacle_cruise', 'obstacle_slow_down',
                                     'obstacle_slowdown', 'static_obstacle_avoidance'))
        and any(key in topic for key in ('/virtual_wall', '/planning_factor', '/path_candidate',
                                         '/velocity_limit', 'planning_info')))


def _planner_data(topic, msg):
    if hasattr(msg, 'markers'):
        markers = msg.markers
        actions = Counter({name: 0 for name in ('ADD', 'DELETE', 'DELETEALL', 'OTHER')})
        live = {}
        for marker in markers:
            action = {0: 'ADD', 2: 'DELETE', 3: 'DELETEALL'}.get(marker.action, 'OTHER')
            actions[action] += 1
            key = (marker.ns, marker.id)
            if action == 'ADD':
                live[key] = marker
            elif action == 'DELETE':
                live.pop(key, None)
            elif action == 'DELETEALL':
                live.clear()
        # IDs can be reused, and marker arrays can be updates rather than complete state.
        state = ('add_in_message' if live else 'empty_message' if not markers else
                 'delete_update' if actions['DELETE'] or actions['DELETEALL'] else 'unclassified_update')
        return {'kind': 'virtual_wall' if '/virtual_wall' in topic else 'debug_markers',
                'observation': state, 'marker_count': len(markers), 'actions': dict(actions),
                'surviving_adds_in_message': len(live), 'adds_omitted': max(0, len(live) - 8),
                'adds': [{'namespace': m.ns, 'id': m.id, 'type': m.type, 'text': m.text[:180],
                          'pose': _position(m.pose), 'frame_id': _field(m, 'header.frame_id'),
                          'header_stamp_ns': message_stamp_ns(m)} for m in list(live.values())[:8]]}
    factors = getattr(msg, 'factors', None)
    if factors is not None:
        return {'kind': 'planning_factors', 'observation': 'factors_present' if factors else 'empty_message',
                'factor_count': len(factors), 'factors_omitted': max(0, len(factors) - 8),
                'factors': [{field: value[:180] if isinstance(value, str) else value
                             for field in ('behavior', 'type', 'detail', 'uuid')
                             if isinstance(value := getattr(factor, field, None), (int, str))}
                            for factor in factors[:8]]}
    if topic.endswith('_planning_info'):
        values = getattr(msg, 'data', ())
        return {'kind': 'planner_debug', 'observation': 'raw_debug_values',
                'values': [v if isfinite(v) else None for v in values[:24]],
                'values_omitted': max(0, len(values) - 24)}
    values = _project(topic, msg, None)
    if topic == TRAJECTORY:
        kind = 'final_trajectory'
        speeds = [point.longitudinal_velocity_mps for point in getattr(msg, 'points', [])
                  if isfinite(point.longitudinal_velocity_mps)]
        values['speed_range_mps'] = [min(speeds), max(speeds)] if speeds else None
    elif '/path_candidate/' in topic:
        kind = 'path_candidate'
    else:
        kind = 'velocity_limit' if '/velocity_limit' in topic else 'planner_debug'
    return dict(values, kind=kind, observation=kind + '_message')


def _nearest(rows, stamp, key, max_skew):
    if not stamp:
        return None
    candidates = (row for row in rows if row[key] and abs(row[key] - stamp) <= max_skew)
    return min(candidates, key=lambda row: (abs(row[key] - stamp), row[key] > stamp, row['log_time_ns']),
               default=None)


def _point_xyz(pose):
    values = tuple(pose.get(f'position.{axis}') for axis in 'xyz')
    return values if all(v is not None and isfinite(v) for v in values) else None


def _target_candidates(detections, track, odometry):
    """Propose nearby detections for a selected track without class-based gating."""
    if not track or not detections or not track['objects']:
        return {'status': 'track_or_detection_unavailable'}
    det_stamp, track_stamp = detections['header_stamp_ns'], track['header_stamp_ns']
    if not det_stamp or not track_stamp or abs(det_stamp - track_stamp) > OBJECT_SKEW_NS:
        return {'status': 'header_alignment_unavailable'}
    point = _point_xyz(track['objects'][0]['pose'])
    if point is None:
        return {'status': 'track_geometry_unavailable'}
    source, target = track['frame_id'], detections['frame_id']
    transform = None
    if not source or not target:
        return {'status': 'coordinate_alignment_unavailable'}
    if source != target:
        transform = _nearest([row for row in odometry if row['frame_id'] == source
                              and row['child_frame_id'] == target], det_stamp,
                             'header_stamp_ns', ODOMETRY_SKEW_NS)
        if transform is None:
            return {'status': 'coordinate_alignment_unavailable'}
        pose = transform['pose']
        try:
            inverse = tuple(zip(*_rotation(pose)))
            point = _rotate(inverse, tuple(a-b for a, b in zip(point, _xyz(pose.position))))
        except (ValueError, AttributeError, TypeError):
            return {'status': 'coordinate_alignment_unavailable'}
        if not all(isfinite(v) for v in point):
            return {'status': 'coordinate_alignment_unavailable'}
    candidates = []
    for obj in detections['objects']:
        position = _point_xyz(obj['pose'])
        if position is not None:
            distance = hypot(position[0] - point[0], position[1] - point[1])
            if distance <= CANDIDATE_RADIUS_M:
                candidates.append({'object_index': obj['object_index'], 'distance_xy_m': distance})
    candidates.sort(key=lambda candidate: candidate['distance_xy_m'])
    return {'status': 'geometric_candidates' if candidates else 'no_geometric_candidate',
            'track_to_detection_header_delta_ns': track_stamp - det_stamp,
            'odometry_header_stamp_ns': transform['header_stamp_ns'] if transform else None,
            'track_position_in_detection_frame_m': point, 'candidate_count': len(candidates),
            'candidates': candidates[:3]}


def _bounded_objects(row, association):
    candidates = {candidate['object_index'] for candidate in association.get('candidates', [])}

    def order(obj):
        point = _point_xyz(obj['pose'])
        distance = hypot(*point[:2]) if point and row['frame_id'] == 'base_link' else float('inf')
        return (obj['object_index'] not in candidates, distance, obj['object_index'])

    objects = sorted(row['objects'], key=order)
    return dict(row, objects=objects[:MAX_OBJECTS], objects_omitted=len(objects[MAX_OBJECTS:]))


def _collect(path, start, end, anchors, target):
    factory = Ros2DecoderFactory()
    decoders, labels = {}, {}
    aligned_objects = [dict.fromkeys(OBJECT_TOPICS) for _ in anchors]
    clocks = [('header_stamp_ns', anchor['frame_stamp_ns']) if anchor.get('frame_stamp_ns') else
              ('log_time_ns', anchor['log_time_ns']) for anchor in anchors]
    planner_rows = defaultdict(list)
    odometry = []
    reader, fp = _open_mcap(path)
    try:
        summary = reader.get_summary()
        channels = defaultdict(set)
        if summary:
            for channel in summary.channels.values():
                channels[channel.topic].add(channel.id)
        planner_topics = list(dict.fromkeys([*PLANNER_TOPICS, *(t for t in channels if _planner_topic(t))]))
        topics = [*OBJECT_TOPICS, *planner_topics, *([LOC] if target else [])]
        counts = {topic: Counter(messages=0, decode_failures=0) for topic in topics}
        stats = summary.statistics if summary else None
        for schema, channel, raw in reader.iter_messages(topics=topics, start_time=start, end_time=end+1,
                                                         log_time_order=False):
            topic = channel.topic
            channels[topic].add(channel.id)
            counts[topic]['messages'] += 1
            try:
                if channel.id not in decoders:
                    decoders[channel.id] = factory.decoder_for(channel.message_encoding, schema) if schema else None
                decode = decoders[channel.id]
                obj = decode(raw.data) if decode else None
                if obj is None:
                    raise ValueError('unsupported message schema')
                times = snapshot_times(raw, obj)
                if topic in OBJECT_TOPICS:
                    slots = []
                    for index, (key, instant) in enumerate(clocks):
                        current = aligned_objects[index][topic]
                        if _nearest([row for row in (current, times) if row is not None], instant, key,
                                    OBJECT_SKEW_NS) is times:
                            slots.append(index)
                    if slots:
                        if schema.id not in labels:
                            labels[schema.id] = object_class_labels(schema)
                        data = _objects(topic, obj, target, labels[schema.id], limit=len(obj.objects))
                        for index in slots:
                            aligned_objects[index][topic] = dict(times, **data)
                elif topic == LOC:
                    odometry.append(dict(times, frame_id=_field(obj, 'header.frame_id'),
                                         child_frame_id=obj.child_frame_id, pose=obj.pose.pose))
                else:
                    planner_rows[topic].append(dict(times, **_planner_data(topic, obj)))
            except (KeyboardInterrupt, MemoryError):
                raise
            except Exception:
                counts[topic]['decode_failures'] += 1
    finally:
        fp.close()

    coverage = {}
    for topic, count in counts.items():
        # Presence in summary channels with a statistics record enables a reliable zero count.
        total = sum(stats.channel_message_counts.get(cid, 0) for cid in channels[topic]) if stats else None
        coverage[topic] = dict(count, bag_messages=total, availability=_availability(count, total, channels[topic]))
    planning = {}
    for topic in planner_topics:
        rows = sorted(planner_rows[topic], key=lambda row: row['log_time_ns'])
        transitions = Samples(10)
        observations = Counter(row['observation'] for row in rows)
        previous = None
        for row in rows:
            state = (row['observation'], tuple((m['namespace'], m['text']) for m in row.get('adds', [])))
            if previous != state:
                transitions.add(row)
                previous = state
        planning[topic] = {'branch': _planner_branch(topic), 'observation_counts': dict(observations),
                           'state_examples': transitions.result()}
    frames = []
    for anchor, (key, instant), rows in zip(anchors, clocks, aligned_objects):
        associations = {}
        for topic, row in rows.items():
            if row is not None:
                association = {}
                if target and topic.startswith(BEV):
                    association = _target_candidates(row, rows[TRACK], odometry)
                    associations[topic] = association
                rows[topic] = dict(_bounded_objects(row, association), alignment_delta_ns=row[key] - instant)
        nearby_planner = {}
        for topic in planner_topics:
            row = _nearest(planner_rows[topic], anchor['log_time_ns'], 'log_time_ns', PLANNING_SKEW_NS)
            if row is not None:
                nearby_planner[topic] = dict(row, log_delta_ns=row['log_time_ns'] - anchor['log_time_ns'])
        frames.append({'anchor': anchor, 'object_time_basis': key, 'objects': rows,
                       'bev_candidates_for_uuid': associations, 'nearby_planner': nearby_planner})
    return dict(topic_coverage=coverage, frames=frames, planning=planning)


def bev_review(args):
    if not HAVE_ROS2:
        raise AnalysisError(INTERNAL_ERROR, 'BEV review requires mcap-ros2-support')
    path = str(Path(_require_file_path(args)).resolve())
    start, end, center = bounded_window(args, default_seconds=2, max_duration=15)
    frame_count = args.get('frame_count', 3)
    if not 1 <= frame_count <= 12:
        raise AnalysisError(INVALID_PARAMS, 'frame-count must be between 1 and 12')
    target = args.get('object_uuid')
    if target:
        try:
            target = uuid.UUID(target).hex
        except ValueError as exc:
            raise AnalysisError(INVALID_PARAMS, 'Expected a full 128-bit object UUID') from exc
    if frame_count == 1:
        times = [center if center is not None else (start + end) // 2]
    else:
        times = [start + (end - start)*i // (frame_count - 1) for i in range(frame_count)]
    anchors = [{'log_time_ns': t, 'log_time': window_iso(t)} for t in dict.fromkeys(times)]
    media = None
    camera = {'status': 'not_requested'}
    try:
        if args.get('camera_frames'):
            try:
                media = camera_frames(dict(args, window_seconds=args.get('window_seconds', 2))
                                      if center is not None else args)
            except AnalysisError as exc:
                camera = {'status': 'unavailable', 'error': exc.message, 'details': exc.data}
            else:
                anchors = [{**{k: v for k, v in artifact.items() if k not in ('path', 'bytes')},
                            'log_time': window_iso(artifact['log_time_ns'])} for artifact in media['artifacts']]
                camera = {k: media[k] for k in ('camera', 'topic', 'decoding')}
        evidence = _collect(path, start, end, anchors, target)
        result = dict(evidence, file_path=path, time_range=time_range(start, end), object_uuid=target,
                      max_object_skew_ns=OBJECT_SKEW_NS, max_planner_log_skew_ns=PLANNING_SKEW_NS,
                      candidate_radius_m=CANDIDATE_RADIUS_M, camera=camera)
        if media is not None:
            try:
                _render_frames(media['artifacts'], evidence['frames'])
            except (OSError, ImportError, ValueError) as exc:
                cleanup_camera({'lease_id': media['lease_id']})
                camera.update(status='unavailable', error=f'Comparison image failed: {exc}')
            else:
                camera['status'] = 'available'
                result.update(lease_id=media['lease_id'], artifacts=media['artifacts'],
                              lease_expires_in_seconds=media['lease_expires_in_seconds'])
        return result
    except BaseException:
        if media is not None:
            cleanup_camera({'lease_id': media['lease_id']})
        raise


def _class_text(obj):
    best = max(obj['classification'], key=lambda label: label.get('probability') or 0, default={})
    label = best.get('name', f'label {best["label"]}') if 'label' in best else 'class unavailable'
    probability = best.get('probability')
    return f'{label}  {probability:.0%}' if probability is not None else label


def _render_frames(artifacts, frames):
    from PIL import Image, ImageDraw, ImageFont

    total_bytes = sum(artifact['bytes'] for artifact in artifacts)
    title, normal, small = (ImageFont.load_default(size=size) for size in (23, 15, 13))
    ink, muted = '#162838', '#445a69'
    for artifact, frame in zip(artifacts, frames, strict=True):
        path = Path(artifact['path'])
        with Image.open(path) as source:
            camera = source.convert('RGB')
        camera.thumbnail((1040, 800))
        left = camera.width + 34
        image = Image.new('RGB', (left + 600, max(640, camera.height + 108)), '#edf2f6')
        image.paste(camera, (16, 54))
        draw = ImageDraw.Draw(image)
        draw.text((16, 14), 'Recorded camera frame', fill=ink, font=title)
        draw.text((left, 14), 'BEV detections', fill=ink, font=title)
        draw.text((left, 44), 'Top view in base_link | X forward, Y left | camera shown separately',
                  fill=muted, font=small)
        colors = ('#146773', '#82532c')
        geometry = []
        for stage, (topic, name, color) in enumerate(zip(OBJECT_TOPICS[:2], ('Raw', 'Validated'), colors)):
            row = frame['objects'][topic]
            x = left + 280 * stage
            # Put each label table below the coordinate plot.
            objects = row['objects'][:6] if row else []
            count = row['object_count'] if row else 0
            summary = f'{len(objects)}/{count} objects' if row else 'no aligned message'
            draw.text((x, 409), f'{name} | {summary}', fill=color, font=normal)
            if row:
                draw.text((x, 432), f'{row["frame_id"]}  {row["alignment_delta_ns"]/1e6:+.1f} ms',
                          fill=muted, font=small)
            candidates = frame['bev_candidates_for_uuid'].get(topic, {}).get('candidates', [])
            candidate_ids = {candidate['object_index'] for candidate in candidates}
            for index, obj in enumerate(objects):
                ident = ('R' if stage == 0 else 'V') + str(obj['object_index'] + 1)
                point = _point_xyz(obj['pose'])
                highlight = ' *' if obj['object_index'] in candidate_ids else ''
                coords = f'   ({point[0]:.1f}, {point[1]:.1f})' if point else ''
                draw.text((x, 456 + index * 21), f'{ident}{highlight}  {_class_text(obj)}{coords}',
                          fill=color, font=small)
                if point and row['frame_id'] == 'base_link':
                    geometry.append((point[0], point[1], ident, color, stage))

        x_min = min([-3.0, *(x-2 for x, _, _, _, _ in geometry)])
        x_max = max([10.0, *(x+2 for x, _, _, _, _ in geometry)])
        y_extent = max([3.0, *(abs(y)+1 for _, y, _, _, _ in geometry)])
        scale = min(310 / (x_max - x_min), 530 / (2*y_extent))

        def pixel(x, y):
            return left+290-y*scale, 389-(x-x_min)*scale

        draw.rectangle((left, 68, left + 580, 394), outline='#bfd0da', fill='white')
        zero_x, zero_y = pixel(0, 0)
        draw.line((left+7, zero_y, left+573, zero_y), fill='#d6e1e8')
        draw.line((zero_x, 74, zero_x, 389), fill='#d6e1e8')
        draw.polygon([(zero_x, zero_y-8), (zero_x-6, zero_y+5), (zero_x+6, zero_y+5)], fill=ink)
        draw.text((zero_x+8, zero_y+3), 'ego', fill=ink, font=small)
        for x, y, ident, color, stage in geometry:
            px, py = pixel(x, y)
            radius = 7 if stage else 4
            draw.ellipse((px-radius, py-radius, px+radius, py+radius), fill=None if stage else color,
                         outline=color, width=2)
            offset = -19 if stage else 4
            draw.text((px+8, py+offset), ident, fill=color, font=small,
                      stroke_width=1, stroke_fill='white')
        flags = []
        for stage, topic in (('Track', TRACK), ('Prediction', PREDICT)):
            row = frame['objects'][topic]
            if row and row['uuid_filter_applied'] and row['objects']:
                obj = row['objects'][0]
                speed = (obj['twist'] or {}).get('linear.x')
                motion = ', '.join(f'{field.split(".")[-1]}={str(value).lower()}'
                                   for field, value in obj['motion_flags'].items())
                velocity = f'vx {speed:.2f} m/s' if speed is not None else 'vx unavailable'
                flags.append(f'{stage} {_class_text(obj)} | {velocity}' + (f' | {motion}' if motion else ''))
        for index, text in enumerate(flags):
            draw.text((16, 59+camera.height+index*20), text, fill=ink, font=small)
        if frame['bev_candidates_for_uuid']:
            draw.text((left, 598), '* Geometry candidate for the selected UUID', fill=muted, font=small)
        with BytesIO() as output:
            image.save(output, format='JPEG', quality=88)
            jpeg = output.getvalue()
        total_bytes += len(jpeg) - artifact['bytes']
        if total_bytes > MAX_BYTES:
            raise ValueError('BEV comparison images exceed 20 MiB')
        path.write_bytes(jpeg)
        artifact['bytes'] = len(jpeg)
