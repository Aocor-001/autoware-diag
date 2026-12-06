"""Bounded, read-only evidence from seven module interfaces."""
from __future__ import annotations

from collections import Counter, defaultdict, deque
import math
from pathlib import Path
import re
import uuid

from .core import _decoding_status, _open_mcap, _require_file_path
from .errors import AnalysisError, INTERNAL_ERROR, INVALID_PARAMS
from .mcap_support import HAVE_ROS2, Ros2DecoderFactory
from .modes import CHASSIS_MODE, GATE_MODE, MODE_TOPICS, ModeEvidence, mode_value
from .parsers import _parse_aeb_obstacle_debug
from .topics import TOPIC_AEB_SHADOW, TOPIC_CHASSIS
from .window import bounded_window, message_stamp_ns, time_range, window_iso

BEV = '/perception/object_recognition/detection/bevfusion/'
TRACK = '/perception/object_recognition/tracking/objects'
PREDICT = '/perception/object_recognition/objects'
PLAN = '/planning/scenario_planning/'
LANE = PLAN + 'lane_driving/'
CONTROL = '/control/command/'
OBSTACLE = '/control/autonomous_emergency_braking/debug/obstacle_data'
RSS = '/control/autonomous_emergency_braking/debug/rss_distance'
MRM = '/system/fail_safe/mrm_state'
MODE = [CHASSIS_MODE, GATE_MODE, '/api/autoware/get/engage',
        '/api/operation_mode/state', '/system/operation_mode/state', '/autoware/state']
LOC = '/localization/kinematic_state'
TRAJECTORY = PLAN + 'trajectory'
STOP_INFO = LANE + 'motion_planning/obstacle_cruise_planner/debug/stop_planning_info'
LEGACY_AEB = '/pix_robobus/av_aeb_ctrl'
BRAKE_FEEDBACK = '/pix_robobus/va_brake_sta_fb'
VALIDATOR = '/planning/planning_validator/validation_status'
DIAGNOSTICS = '/diagnostics'
ROSOUT = '/rosout'

MODULE_TOPICS = {
    'localization': [LOC, '/localization/acceleration', '/sensing/gnss/fix', '/sensing/gnss/heading', DIAGNOSTICS],
    'perception': [BEV + 'objects', BEV + 'validation/objects', TRACK],
    'prediction': [TRACK, PREDICT],
    'planning': [PLAN + 'scenario', LANE + 'behavior_planning/path_with_lane_id',
                 LANE + 'behavior_planning/path', '/planning/path_candidate/lane_change_left',
                 '/planning/path_candidate/lane_change_right', '/planning/path_candidate/static_obstacle_avoidance',
                 TRAJECTORY, STOP_INFO, VALIDATOR, LANE + 'motion_planning/motion_velocity_planner/out_of_lane/debug_markers',
                 ROSOUT],
    'control': ['/control/trajectory_follower/control_cmd', CONTROL + 'control_cmd',
                CONTROL + 'actuation_cmd', CONTROL + 'emergency_cmd', '/vehicle/status/velocity_status',
                '/vehicle/status/steering_status', LEGACY_AEB,
                BRAKE_FEEDBACK, OBSTACLE, RSS, MRM, *MODE, *TOPIC_AEB_SHADOW],
    'hardware': list(dict.fromkeys([*TOPIC_CHASSIS, '/pix_robobus/av_steer_ctrl'])),
    'system': [DIAGNOSTICS, ROSOUT, MRM, '/api/autoware/get/emergency', CONTROL + 'emergency_cmd', *MODE],
}
GAP_GUIDANCE = {
    'localization': 'Capture NDT/EKF diagnostics, map coverage and an independent pose reference to distinguish missing map coverage from poor matching or true lateral offset.',
    'perception': 'BEV detections have no tracked UUID. Match them by frame, time, class and geometry. Capture association and motion-model debug plus deployed configuration to explain a tracker velocity.',
    'prediction': 'Match tracked and predicted objects by UUID and header stamp. Capture predictor input and deployed configuration to explain trajectory selection.',
    'planning': 'Capture route, map, planner reason/stop debug and active control mode to attribute a stop or lane decision.',
    'control': 'Compare the final gated command with chassis feedback. Raw AEB requests and emergency flags alone do not establish an applied brake or an MRM transition.',
    'hardware': 'Capture the relevant CAN trace, counter cadence and deployed interface configuration to distinguish feedback gaps from network or hardware faults.',
    'system': 'Capture operation mode, /diagnostics and /rosout, plus deployed versions and supervisor logs for process failures.',
}
STATE_TOPICS = set(MODE + TOPIC_AEB_SHADOW + [MRM, VALIDATOR, LEGACY_AEB, BRAKE_FEEDBACK,
                                            '/api/autoware/get/emergency', CONTROL + 'emergency_cmd'])


def snapshot_times(message, decoded):
    stamp = message_stamp_ns(decoded)
    return {'log_time_ns': message.log_time, 'log_time': window_iso(message.log_time),
            'publish_time_ns': message.publish_time, 'header_stamp_ns': stamp}


def _field(obj, path):
    for segment in path.split('.'):
        obj = getattr(obj, segment, None)
    return obj


def _scalar(value):
    return None if isinstance(value, float) and not math.isfinite(value) else value


def _fields(obj, *paths):
    return {path: _scalar(value) for path in paths
            if isinstance(value := _field(obj, path), (str, bool, int, float))}


def _direct(obj):
    names = getattr(obj, '__slots__', ())
    return _fields(obj, *(name for name in names if name not in ('stamp', 'header')))


def _position(pose):
    return _fields(pose, 'position.x', 'position.y', 'position.z', 'orientation.x',
                   'orientation.y', 'orientation.z', 'orientation.w')


def _point(point):
    point = getattr(point, 'point', point)
    return {'pose': _position(getattr(point, 'pose', None)), **_fields(point, 'longitudinal_velocity_mps',
            'lateral_velocity_mps', 'acceleration_mps2', 'heading_rate_rps', 'time_from_start.sec',
            'time_from_start.nanosec')}


def object_class_labels(schema):
    """Read enum names from the recorded ObjectClassification definition."""
    labels = {}
    in_classification = False
    for line in schema.data.decode('utf-8', errors='replace').splitlines():
        if line.startswith('MSG:'):
            in_classification = line.strip().endswith('/ObjectClassification')
        elif in_classification and (match := re.fullmatch(
                r'uint8\s+(\w+)\s*=\s*(\d+)', line.split('#', 1)[0].strip())):
            labels[int(match[2])] = match[1]
    return labels


def _objects(topic, msg, target, labels=None, limit=None):
    detected = topic.startswith(BEV)
    objects = getattr(msg, 'objects', [])
    matches = []
    matched = 0
    if limit is None:
        limit = 24 if detected else 12
    for index, obj in enumerate(objects):
        oid = _field(obj, 'object_id.uuid')
        key = bytes(oid).hex() if oid is not None else None
        if target and not detected and key != target:
            continue
        matched += 1
        if len(matches) >= limit:
            continue
        k = obj.kinematics
        predicted = topic == PREDICT
        pose = _field(k, 'initial_pose_with_covariance.pose' if predicted else 'pose_with_covariance.pose')
        twist = _field(k, 'initial_twist_with_covariance.twist' if predicted else 'twist_with_covariance.twist')
        has_twist = getattr(k, 'has_twist', None)
        classification = [_fields(c, 'label', 'probability') for c in obj.classification]
        if labels:
            for entry in classification:
                if entry.get('label') in labels:
                    entry['name'] = labels[entry['label']]
        motion_flags = {name: value for name in ('is_stationary', 'is_static', 'static',
                        'kinematics.is_stationary', 'kinematics.is_static', 'kinematics.static')
                        if isinstance(value := _field(obj, name), bool)}
        data = {'uuid': key, 'object_index': index, 'classification': classification,
                'motion_flags': motion_flags,
                'existence_probability': _scalar(getattr(obj, 'existence_probability', None)),
                'pose': _position(pose), 'dimensions': _fields(_field(obj, 'shape.dimensions'), 'x', 'y', 'z'),
                'has_twist': has_twist, 'twist': None if has_twist is False else
                _fields(twist, 'linear.x', 'linear.y', 'linear.z', 'angular.z')}
        if predicted:
            paths = getattr(k, 'predicted_paths', [])
            data['predicted_path_count'] = len(paths)
            data['predicted_paths_omitted'] = max(0, len(paths) - 6)
            data['predicted_paths'] = [dict(_fields(path, 'confidence', 'time_step.sec', 'time_step.nanosec'),
                point_count=len(path.path), first_pose=_position(path.path[0]) if path.path else None,
                last_pose=_position(path.path[-1]) if path.path else None) for path in paths[:6]]
        matches.append(data)
    return {'frame_id': _field(msg, 'header.frame_id'), 'object_count': len(objects),
            'objects': matches, 'objects_omitted': matched - len(matches),
            'uuid_filter_applied': bool(target and not detected)}


def _project(topic, msg, target, class_labels=None):
    if topic in (TRACK, PREDICT) or topic.startswith(BEV):
        return _objects(topic, msg, target, class_labels)
    if topic == LOC:
        cov = _field(msg, 'pose.covariance')
        return {'frame_id': _field(msg, 'header.frame_id'), 'pose': _position(_field(msg, 'pose.pose')),
                'pose_covariance_diagonal': [_scalar(cov[i]) for i in (0, 7, 14, 21, 28, 35)]
                if cov is not None and len(cov) == 36 else None,
                **_fields(msg, 'twist.twist.linear.x', 'twist.twist.angular.z')}
    if topic.endswith('/fix'):
        return _fields(msg, 'latitude', 'longitude', 'altitude', 'status.status', 'status.service',
                       'position_covariance_type')
    if hasattr(msg, 'points'):
        points = msg.points
        stops = [i for i, point in enumerate(points)
                 if getattr(getattr(point, 'point', point), 'longitudinal_velocity_mps', None) == 0]
        return {'frame_id': _field(msg, 'header.frame_id'), 'point_count': len(points),
                'first': _point(points[0]) if points else None, 'last': _point(points[-1]) if points else None,
                'zero_velocity_point_count': len(stops), 'first_zero_velocity_index': stops[0] if stops else None,
                'first_zero_velocity_point': _point(points[stops[0]]) if stops else None,
                'first_point_lane_ids': list(getattr(points[0], 'lane_ids', []))[:16] if points else []}
    if hasattr(msg, 'markers'):
        point_counts = Counter()
        for marker in msg.markers:
            point_counts[marker.ns] += len(marker.points)
        return {'markers': Counter(marker.ns for marker in msg.markers),
                'marker_point_counts': point_counts}
    if topic == OBSTACLE:
        return {k: _scalar(v) for k, v in (_parse_aeb_obstacle_debug(msg) or {}).items()}
    if topic == STOP_INFO:
        values = msg.data
        return {'value_count': len(values), 'raw_values': [_scalar(v) for v in values[:24]],
                'values_omitted': max(0, len(values) - 24)}
    return {**_direct(msg), **_fields(msg, 'accel.accel.linear.x', 'accel.accel.linear.y',
            'lateral.steering_tire_angle', 'lateral.steering_tire_rotation_rate', 'longitudinal.velocity',
            'longitudinal.acceleration', 'longitudinal.jerk', 'actuation.accel_cmd', 'actuation.brake_cmd',
            'actuation.steer_cmd')}


class Samples:
    """Keep window edges without hiding how many samples were dropped."""

    def __init__(self, limit):
        self.count = 0
        self.head = []
        self.tail = deque(maxlen=limit // 2)
        self.head_limit = limit - self.tail.maxlen

    def add(self, row):
        self.count += 1
        if len(self.head) < self.head_limit:
            self.head.append(row)
        else:
            self.tail.append(row)

    def result(self):
        rows = self.head + list(self.tail)
        return {'rows': rows, 'omitted': self.count - len(rows)}


def _diagnostic_rows(module, msg):
    for status in getattr(msg, 'status', []):
        name = status.name.lower()
        if module == 'localization' and not any(s in name for s in ('ndt', 'ekf', 'localization', 'gnss')):
            continue
        values = list(status.values)
        keys = ('score', 'likelihood', 'update_count', 'cov_ellipse', 'skipping_publish', 'map_points', 'ellipse')
        chosen = [x for x in values if any(key in x.key.lower() for key in keys)] if module == 'localization' else values
        yield status.name, {'level': status.level, 'message': status.message[:400],
                            'values': {x.key: x.value[:200] for x in chosen[:20]},
                            'values_omitted': len(values) - min(20, len(chosen))}


def _state_fields(topic, data):
    if topic == VALIDATOR:
        return {key: value for key, value in data.items() if key.startswith('is_valid_')}
    if topic == LEGACY_AEB:
        keys = ('acu_aeb_active_request', 'acu_aeb_brake_en', 'acu_fcw_active_request')
        return {key: data[key] for key in keys if key in data}
    if topic == BRAKE_FEEDBACK:
        keys = ('vcu_aeb_en_sta_fb', 'vcu_aeb_trigger_sta_fb')
        return {key: data[key] for key in keys if key in data}
    return data


def _availability(stats, total, channels):
    if not stats['messages']:
        if total is None:
            return 'not observed in this window' if channels else 'inventory unknown'
        return 'not observed in this window' if total else 'no messages on this topic' if channels else 'not recorded'
    if stats['decode_failures'] == stats['messages']:
        return 'content unavailable'
    return 'partially decoded' if stats['decode_failures'] else 'available'


def analyze_module(args):
    path = str(Path(_require_file_path(args)).resolve())
    module = args.get('module')
    if module not in MODULE_TOPICS:
        raise AnalysisError(INVALID_PARAMS, 'Unknown module')
    start, end, center = bounded_window(args, default_seconds=2, max_duration=60)
    target = args.get('object_uuid')
    if target:
        if module not in ('perception', 'prediction'):
            raise AnalysisError(INVALID_PARAMS, 'Object UUID is only supported by perception and prediction')
        try:
            target = uuid.UUID(target).hex
        except ValueError as exc:
            raise AnalysisError(INVALID_PARAMS, 'Expected a full 128-bit object UUID') from exc
    limit = args.get('max_samples', 8)
    if not 1 <= limit <= 40:
        raise AnalysisError(INVALID_PARAMS, 'max-samples must be between 1 and 40')
    topics = MODULE_TOPICS[module]
    counts = {topic: Counter(messages=0, decode_failures=0) for topic in topics}
    samples = {topic: Samples(limit) for topic in topics}
    events = Samples(30)
    mode_evidence = ModeEvidence() if module in ('control', 'system') else None
    mode_at_timestamp = ModeEvidence() if mode_evidence is not None and center is not None else None
    mode_events = Samples(limit)
    pairs = Samples(limit)
    pending_pairs = {TRACK: {}, PREDICT: {}}
    align_prediction = module == 'prediction' and target is not None
    pair_buffer_evictions = 0
    previous = {}
    diagnostic_states = {}
    diagnostic_intervals = {}
    object_velocity_state = {}
    out_of_order = 0
    diagnostics = defaultdict(Counter)
    filtered_messages = Counter()
    counters = defaultdict(Counter)
    clock = {}
    decode_functions = {}
    class_labels = {}
    decoder = Ros2DecoderFactory() if HAVE_ROS2 else None
    reader, fp = _open_mcap(path)
    try:
        summary = reader.get_summary()
        stats = summary.statistics if summary else None
        channels = defaultdict(list)
        if summary:
            for channel in summary.channels.values():
                channels[channel.topic].append(channel.id)
        indexed = bool(summary and summary.chunk_indexes)
        for schema, channel, message in reader.iter_messages(
                topics=topics, start_time=start, end_time=end + 1, log_time_order=indexed):
            topic = channel.topic
            channels[topic] = sorted(set(channels[topic]) | {channel.id})
            counts[topic]['messages'] += 1
            last, max_gap = clock.get(topic, (message.log_time, 0))
            if message.log_time < last:
                out_of_order += 1
            clock[topic] = (message.log_time, max(max_gap, message.log_time - last))
            try:
                if not decoder or not schema:
                    counts[topic]['decode_failures'] += 1
                    continue
                key = (channel.message_encoding, schema.id)
                if key not in decode_functions:
                    decode_functions[key] = decoder.decoder_for(channel.message_encoding, schema)
                decode = decode_functions[key]
                if decode is None:
                    counts[topic]['decode_failures'] += 1
                    continue
                msg = decode(message.data)
            except Exception:
                counts[topic]['decode_failures'] += 1
                continue
            times = snapshot_times(message, msg)
            if topic == DIAGNOSTICS:
                matched = False
                for name, status in _diagnostic_rows(module, msg):
                    matched = True
                    if name not in diagnostics and len(diagnostics) >= 250:
                        counts[topic]['diagnostic_statuses_omitted'] += 1
                        continue
                    level = status['level']
                    diagnostics[name][level] += 1
                    before = diagnostic_states.get(name)
                    row = dict(times, topic=topic, name=name, **status)
                    if before is None or before['level'] != level:
                        diagnostic_intervals[name] = dict(level=level, since_log_time_ns=message.log_time)
                        events.add(dict(row, event='initial_state' if before is None else
                                        'observed_recovery' if level == 0 else 'level_change'))
                    diagnostic_states[name] = row
                    if module == 'localization' or level:
                        samples[topic].add(row)
                if not matched:
                    filtered_messages[topic] += 1
                continue
            if topic == ROSOUT:
                data = _fields(msg, 'level', 'name', 'msg')
                text = data.get('msg', '')
                if module == 'planning' and not any(s in text.lower() for s in ('lanelet', 'drivable', 'trajectory', 'stop', 'route')):
                    filtered_messages[topic] += 1
                    continue
                data['msg'] = text[:480]
            else:
                if topic in (TRACK, PREDICT) or topic.startswith(BEV):
                    if schema.id not in class_labels:
                        class_labels[schema.id] = object_class_labels(schema)
                data = _project(topic, msg, target, class_labels.get(schema.id))
                if target and topic in (TRACK, PREDICT) and not data['objects']:
                    filtered_messages[topic] += 1
                    continue
            row = dict(times, data=data)
            samples[topic].add(row)
            if mode_evidence is not None and topic in MODE_TOPICS:
                mode = mode_value(topic, data, schema)
                if mode is not None:
                    event = mode_evidence.add(topic, mode, message.log_time)
                    if mode_at_timestamp is not None and message.log_time <= center:
                        mode_at_timestamp.add(topic, mode, message.log_time)
                    if event is not None:
                        mode_events.add(event)
            if module == 'hardware':
                for field, value in data.items():
                    key = (topic, field)
                    if 'life' in field and isinstance(value, int):
                        stat = counters[key]
                        stat['samples'] += 1
                        stat['changes'] += int(key in previous and previous[key] != value)
                        previous[key] = value
                    if 'communication_lost' in field and isinstance(value, (int, bool)):
                        before = previous.get(key)
                        if before != value:
                            events.add(dict(times, topic=topic, field=field, value=value,
                                            event='initial_state' if before is None else 'state_change'))
                        previous[key] = value
            if topic in STATE_TOPICS:
                state = _state_fields(topic, data)
                before = previous.get(topic)
                if state and state != before:
                    events.add(dict(row, topic=topic, event='initial_state' if before is None else 'state_change'))
                    previous[topic] = state
            if target and topic in (TRACK, PREDICT):
                twist = data['objects'][0]['twist'] or {}
                stamp = times['header_stamp_ns']
                if align_prediction and stamp:
                    side = 'tracking' if topic == TRACK else 'prediction'
                    other_topic = PREDICT if topic == TRACK else TRACK
                    other_side = 'prediction' if side == 'tracking' else 'tracking'
                    observation = dict(times, topic=topic, twist=twist or None)
                    other = pending_pairs[other_topic].pop(stamp, None)
                    if other is not None:
                        pairs.add({'header_stamp_ns': stamp, side: observation, other_side: other})
                    else:
                        waiting = pending_pairs[topic]
                        waiting[stamp] = observation
                        if len(waiting) > 128:
                            del waiting[next(iter(waiting))]
                            pair_buffer_evictions += 1
                values = [twist.get('linear.' + axis) for axis in 'xyz']
                state = 'unavailable' if all(value is None for value in values) else (
                    'nonzero' if any(value for value in values if value is not None) else 'zero')
                before = object_velocity_state.get(topic)
                if before != state:
                    events.add(dict(row, topic=topic, velocity_state=state,
                                    event='initial_state' if before is None else 'velocity_state_change'))
                    object_velocity_state[topic] = state
    except (OSError, ValueError) as exc:
        raise AnalysisError(INTERNAL_ERROR, f'Module analysis could not read MCAP window: {exc}') from exc
    finally:
        fp.close()
    coverage = {}
    for topic in topics:
        total = sum(stats.channel_message_counts.get(i, 0) for i in channels[topic]) if stats else None
        item = counts[topic]
        decoded = item['messages'] - item['decode_failures']
        coverage[topic] = dict(item, bag_messages=total, decoded_messages=decoded,
                               filtered_messages=filtered_messages[topic],
                               status=_availability(item, total, channels[topic]),
                               max_observed_gap_ms=clock[topic][1] / 1e6 if item['messages'] >= 2 else None)
    for name, interval in diagnostic_intervals.items():
        diagnostic_states[name].update(interval)
    sample_results = {topic: samples[topic].result() for topic in topics}
    event_results = events.result()
    evidence_gaps = [dict(topic=topic, status=item['status']) for topic, item in coverage.items()
                     if item['status'] != 'available']
    for topic, item in coverage.items():
        if item['decoded_messages'] and item['filtered_messages'] == item['decoded_messages']:
            evidence_gaps.append(dict(topic=topic, status='no matching content in decoded messages'))
        if sample_results[topic]['omitted']:
            evidence_gaps.append(dict(topic=topic, status='samples truncated', omitted=sample_results[topic]['omitted']))
    if event_results['omitted']:
        evidence_gaps.append(dict(status='events truncated', omitted=event_results['omitted']))
    pair_results = pairs.result() if align_prediction else None
    if pair_results is not None:
        pair_results['unmatched_buffer_evictions'] = pair_buffer_evictions
        if pair_results['omitted']:
            evidence_gaps.append(dict(status='tracking/prediction pairs truncated', omitted=pair_results['omitted']))
    return {'file_path': path, 'module': module, 'object_uuid': target, 'time_range': time_range(start, end),
            'scope': {'time_basis': 'log_time', 'scan_complete': True, 'index_available': indexed,
                      'log_time_order': 'sorted' if indexed else 'record_order',
                      'out_of_order_topic_messages': out_of_order, 'ros2_decoding': _decoding_status(),
                      'max_samples_per_topic': limit},
            'coverage': coverage, 'samples': sample_results,
            'track_prediction_pairs': pair_results,
            'pix_control_mode': (dict(latest=mode_evidence.snapshot(), **mode_events.result(),
                                     at_timestamp=mode_at_timestamp.snapshot(center) if mode_at_timestamp else None)
                                 if mode_evidence is not None else None),
            'events': event_results, 'diagnostic_level_counts': diagnostics,
            'last_diagnostic_states': diagnostic_states,
            'life_counters': [dict(value, topic=topic, field=field) for (topic, field), value in counters.items()],
            'evidence_gaps': evidence_gaps,
            'follow_up_evidence': GAP_GUIDANCE[module]}
