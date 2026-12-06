"""Read recorded AEB geometry and optionally render a disposable top-down plot."""
from __future__ import annotations

from collections import Counter
from math import hypot, isfinite
from pathlib import Path
from types import SimpleNamespace
import uuid

from .camera import LEASE_SECONDS, MAX_BYTES, _lease
from .core import _open_mcap, _require_file_path
from .errors import AnalysisError, INTERNAL_ERROR, INVALID_PARAMS
from .mcap_support import HAVE_ROS2, Ros2DecoderFactory
from .parsers import _parse_aeb_obstacle_debug
from .specialty import LOC, OBSTACLE, PREDICT, snapshot_times
from .window import bounded_window, message_stamp_ns, time_range

MARKERS = '/control/autonomous_emergency_braking/debug/markers'
DEBUG_MARKERS = {'imu_path', 'imu_polygon', 'imu_objects', 'hulls', 'collision_point',
                 'mpc_path', 'mpc_polygon', 'mpc_objects'}
FRAME = 'base_link'
MAX_MARKER_POINTS = 2400
SKEW_NS = 50_000_000


def _xyz(value):
    return tuple(getattr(value, axis) for axis in 'xyz')


def _rotation(pose):
    q = pose.orientation
    norm = hypot(q.x, q.y, q.z, q.w)
    if not isfinite(norm) or norm < 1e-9:
        raise ValueError('invalid pose quaternion')
    x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
    return ((1 - 2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)),
            (2*(x*y+w*z), 1 - 2*(x*x+z*z), 2*(y*z-w*x)),
            (2*(x*z-w*y), 2*(y*z+w*x), 1 - 2*(x*x+y*y)))


def _rotate(matrix, vector):
    return tuple(sum(a*b for a, b in zip(row, vector)) for row in matrix)


def _positioned(matrix, offset, vector):
    return tuple(a+b for a, b in zip(offset, _rotate(matrix, vector)))


def _marker_layers(message):
    layers = []
    omitted = Counter()
    live = {}
    for marker in message.markers:
        if marker.action == 3:
            live.clear()
        elif marker.ns in DEBUG_MARKERS:
            key = (marker.ns, marker.id)
            if marker.action == 0:
                live[key] = marker
            elif marker.action == 2:
                live.pop(key, None)
    for marker in live.values():
        if len(layers) >= 24:
            omitted['layer_limit'] += 1
            continue
        if marker.header.frame_id != FRAME:
            omitted['unsupported_frame'] += 1
            continue
        if marker.ns == 'collision_point' and marker.type == 2:
            kind = 'point'
            points = [_xyz(marker.pose.position)]
        elif marker.type in (4, 5, 7):
            kind = {4: 'line_strip', 5: 'line_list', 7: 'points'}[marker.type]
            try:
                matrix = _rotation(marker.pose)
            except ValueError:
                omitted['invalid_pose'] += 1
                continue
            points = [_positioned(matrix, _xyz(marker.pose.position), _xyz(p))
                      for p in marker.points[:MAX_MARKER_POINTS]]
        else:
            omitted['unsupported_type'] += 1
            continue
        if any(not all(isfinite(v) for v in p) for p in points):
            omitted['nonfinite_geometry'] += 1
            continue
        if points:
            omitted_points = max(0, len(marker.points) - MAX_MARKER_POINTS)
            layers.append({'namespace': marker.ns, 'kind': kind, 'frame_id': FRAME,
                           'header_stamp_ns': message_stamp_ns(marker), 'points_m': points,
                           'points_omitted': omitted_points})
    return layers, dict(omitted)


def _target_geometry(prediction, target, odometry):
    """Transform a predicted box using the closest odometry for its sample stamp."""
    obj = next((o for o in prediction.objects if bytes(o.object_id.uuid).hex() == target), None)
    if obj is None:
        return None
    # ROS Shape.BOUNDING_BOX=0. Avoid displaying other shape types as recorded boxes.
    if obj.shape.type != 0:
        raise ValueError('predicted target does not declare a bounding box')
    length, width, _ = _xyz(obj.shape.dimensions)
    if not all(isfinite(v) and v > 0 for v in (length, width)):
        raise ValueError('invalid target dimensions')
    pose = obj.kinematics.initial_pose_with_covariance.pose
    rotation = _rotation(pose)
    origin = _xyz(pose.position)
    corners = ((length/2, width/2, 0), (-length/2, width/2, 0),
               (-length/2, -width/2, 0), (length/2, -width/2, 0))
    points = [_positioned(rotation, origin, corner) for corner in corners]
    if prediction.header.frame_id != FRAME:
        base_pose = odometry.pose.pose
        inverse = tuple(zip(*_rotation(base_pose)))
        offset = _xyz(base_pose.position)
        points = [_rotate(inverse, tuple(a-b for a, b in zip(point, offset))) for point in points]
    if any(not all(isfinite(v) for v in point) for point in points):
        raise ValueError('nonfinite target geometry')
    return points + points[:1]


def _stamped_nearest(rows, anchor, stamp_source):
    candidates = [(raw, obj, stamp_source(obj)) for raw, obj in rows]
    candidates = [item for item in candidates if item[2] and abs(item[2] - anchor) <= SKEW_NS]
    if not candidates:
        return None
    return min(candidates, key=lambda item: (abs(item[2] - anchor),
                                             item[2] > anchor, item[0].log_time))


def aeb_scene(args):
    if not HAVE_ROS2:
        raise AnalysisError(INTERNAL_ERROR, 'AEB scene requires mcap-ros2-support')
    path = str(Path(_require_file_path(args)).resolve())
    start, end, center = bounded_window(args, default_seconds=0.3, max_duration=10)
    if center is None:
        center = (start + end) // 2
    target = args.get('object_uuid')
    if target:
        try:
            target = uuid.UUID(target).hex
        except ValueError as exc:
            raise AnalysisError(INVALID_PARAMS, 'Expected a full 128-bit object UUID') from exc
    topics = [MARKERS, OBSTACLE, *([PREDICT, LOC] if target else [])]
    coverage = {topic: Counter(messages=0, decode_failures=0) for topic in topics}
    candidates = {topic: [] for topic in topics if topic != MARKERS}
    nearest = None
    factory = Ros2DecoderFactory()
    r, f = _open_mcap(path)
    try:
        summary = r.get_summary()
        for schema, channel, raw in r.iter_messages(topics=topics, start_time=start, end_time=end + 1,
                log_time_order=False):
            topic = channel.topic
            coverage[topic]['messages'] += 1
            try:
                decode = factory.decoder_for(channel.message_encoding, schema)
                msg = decode(raw.data) if decode else None
                if msg is None:
                    raise ValueError('unsupported message schema')
            except Exception:
                coverage[topic]['decode_failures'] += 1
                continue
            if topic == MARKERS:
                ranking = (abs(raw.log_time - center), raw.log_time)
                if nearest is None or ranking < nearest[0]:
                    nearest = (ranking, raw, msg)
            elif topic == PREDICT:
                obj = next((o for o in msg.objects if bytes(o.object_id.uuid).hex() == target), None)
                if obj is not None:
                    # Keep only the selected object and timestamps from each prediction frame.
                    msg.objects = [obj]
                    candidates[topic].append((SimpleNamespace(log_time=raw.log_time, publish_time=raw.publish_time), msg))
            else:
                candidates[topic].append((raw, msg))
    finally:
        f.close()
    if nearest is None:
        raise AnalysisError(INVALID_PARAMS, 'No decodable AEB debug marker message in the window', coverage)
    _, marker_raw, marker_msg = nearest
    layers, omitted = _marker_layers(marker_msg)
    gaps = []
    if not layers:
        gaps.append('No supported base_link geometry in the selected MarkerArray')
    if omitted:
        gaps.append('Some AEB visualization markers were skipped, see marker_layers_omitted')
    if any(layer['points_omitted'] for layer in layers):
        gaps.append('Marker points truncated at the per-layer output limit')
    for topic, counts in coverage.items():
        if summary and not any(ch.topic == topic for ch in summary.channels.values()):
            gaps.append(f'{topic}: not recorded')
        elif not counts['messages']:
            gaps.append(f'{topic}: no messages in the window')
        elif counts['decode_failures']:
            gaps.append(f'{topic}: some or all messages failed to decode')

    path_stamp = next((layer['header_stamp_ns'] for layer in layers
                       if layer['namespace'] in ('imu_path', 'mpc_path') and layer['header_stamp_ns']), None)
    obstacle = _stamped_nearest(candidates[OBSTACLE], path_stamp or marker_raw.log_time, message_stamp_ns)
    obstacle_evidence = None
    if obstacle:
        raw, msg, chosen = obstacle
        obstacle_evidence = dict(snapshot_times(raw, msg), topic=OBSTACLE,
                                 alignment_delta_ms=(chosen - (path_stamp or marker_raw.log_time)) / 1e6,
                                 alignment_basis='path_header' if path_stamp else 'marker_log_time',
                                 data={k: None if isinstance(v, float) and not isfinite(v) else v
                                       for k, v in (_parse_aeb_obstacle_debug(msg) or {}).items()})
    else:
        gaps.append('No timestamp-aligned AEB obstacle speed sample')
    if target:
        collision_stamp = next((layer['header_stamp_ns'] for layer in layers
                                if layer['namespace'] == 'collision_point' and layer['header_stamp_ns']), None)
        if collision_stamp is None:
            gaps.append('No stamped collision point for aligning the selected UUID')
        else:
            pred = _stamped_nearest(candidates[PREDICT], collision_stamp, message_stamp_ns)
            if pred is None:
                gaps.append('No timestamp-aligned prediction for the selected UUID')
            else:
                raw, msg, stamp = pred
                poses = candidates[LOC]
                if msg.header.frame_id == FRAME:
                    pose = None
                else:
                    poses = [(odom_raw, odom) for odom_raw, odom in poses
                             if odom.header.frame_id == msg.header.frame_id and odom.child_frame_id == FRAME]
                    pose = _stamped_nearest(poses, stamp, message_stamp_ns)
                if msg.header.frame_id != FRAME and pose is None:
                    gaps.append('No timestamp-aligned odometry with compatible prediction and base_link frames')
                else:
                    try:
                        points = _target_geometry(msg, target, pose[1] if pose else None)
                        layers.append(dict(snapshot_times(raw, msg), topic=PREDICT, namespace='predicted_box',
                                           kind='line_strip', frame_id=FRAME, points_m=points,
                                           object_uuid=target, points_omitted=0,
                                           prediction_to_collision_ms=(stamp - collision_stamp) / 1e6,
                                           ego_pose=dict(snapshot_times(pose[0], pose[1]), topic=LOC,
                                                         prediction_to_pose_ms=(pose[2] - stamp) / 1e6) if pose else None))
                    except ValueError as exc:
                        gaps.append(str(exc))
    result = {'file_path': path, 'time_range': time_range(start, end), 'requested_log_time_ns': center,
              'marker': dict(snapshot_times(marker_raw, marker_msg), topic=MARKERS), 'frame_id': FRAME,
              'layers': layers, 'marker_layers_omitted': omitted, 'obstacle_speed': obstacle_evidence,
              'object_uuid': target, 'coverage': coverage, 'evidence_gaps': gaps,
              'target_association_basis': 'user_selected_uuid_and_timestamp' if target else None,
              'max_alignment_skew_ms': SKEW_NS / 1e6}
    if args.get('plot'):
        if not layers:
            raise AnalysisError(INVALID_PARAMS, 'No geometry to plot', result)
        from .aeb_plot import render
        with _lease(args.get('hold', False)) as directory:
            output = directory / 'aeb-scene.png'
            render(result, output)
            size = output.stat().st_size
            if size > MAX_BYTES:
                raise AnalysisError(INTERNAL_ERROR, 'AEB plot exceeds the media size limit')
            result.update(artifacts=[{'path': str(output), 'bytes': size}], lease_id=directory.name,
                          lease_expires_in_seconds=LEASE_SECONDS)
    return result
