"""Diagnose sensor and perception timing from MCAP timestamps and observations."""
from __future__ import annotations

from bisect import bisect_left
from collections import Counter, defaultdict
from dataclasses import dataclass
from math import ceil, isfinite
from pathlib import Path
from statistics import median
import uuid

from .camera import CAMERA_NAME, _camera_frames, _dependencies
from .core import _open_mcap, _require_file_path
from .errors import AnalysisError, INTERNAL_ERROR, INVALID_PARAMS
from .mcap_support import HAVE_ROS2, Ros2DecoderFactory
from .specialty import BEV, PREDICT, TRACK, Samples, _availability, _field
from .window import bounded_window, message_stamp_ns, time_range, window_iso

CAMERA_ROOT = '/electronic_rearview_mirror/'
DEFAULT_CAMERAS = ('front_3mm', 'front_left', 'front_right', 'rear_3mm', 'rear_left', 'rear_right')
FUSED_LIDAR = '/sensing/lidar/concatenated/pointcloud_cloudini'
OBJECT_TOPICS = (BEV + 'objects', BEV + 'validation/objects', TRACK, PREDICT)
GAP_FACTOR = 1.5
OFFSET_CHANGE_NS = 80_000_000
NEARBY_NS = 200_000_000
MAX_PAIR_NS = 150_000_000


@dataclass(frozen=True)
class Sample:
    log: int
    publish: int
    stamp: int | None
    sequence: int
    decoded: bool
    objects: int | None = None
    target_present: bool | None = None

    def times(self):
        return {'log_time_ns': self.log, 'log_time': window_iso(self.log),
                'publish_time_ns': self.publish, 'header_stamp_ns': self.stamp, 'sequence': self.sequence}


def _camera_topic(name):
    return f'{CAMERA_ROOT}{name}/camera_compressed_image'


def _sensor_kind(topic):
    if topic.startswith(CAMERA_ROOT) or topic.startswith('/sensing/camera/'):
        return 'camera'
    if topic.startswith('/sensing/lidar/'):
        return 'lidar'
    if topic.startswith('/sensing/radar/'):
        return 'radar'
    if topic in OBJECT_TOPICS:
        return 'perception'
    return 'other'


def _stats(values):
    values = sorted(values)
    if not values:
        return {'samples': 0}
    p95 = values[ceil(.95 * len(values)) - 1]
    return {'samples': len(values), 'min_ms': values[0] / 1e6, 'median_ms': median(values) / 1e6,
            'p95_ms': p95 / 1e6, 'max_ms': values[-1] / 1e6}


def _period(deltas):
    positive = [delta for delta in deltas if delta > 0]
    return median(positive) if len(positive) >= 4 else None


def _summarize(rows, expected_period):
    log_gaps, header_gaps = [], []
    stamped = [row for row in rows if row.stamp is not None]
    offset = [row.log - row.stamp for row in stamped]
    publish_offsets = [row.publish - row.stamp for row in rows if row.stamp is not None and row.publish]
    publisher_log_gaps = [row.log - row.publish for row in rows if row.publish]
    edges = []
    for before, after in zip(rows, rows[1:]):
        log_delta = after.log - before.log
        stamp_delta = after.stamp - before.stamp if before.stamp is not None and after.stamp is not None else None
        log_gaps.append(log_delta)
        if stamp_delta is not None:
            header_gaps.append(stamp_delta)
        edges.append((before, after, log_delta, stamp_delta))
    header_period = _period(header_gaps)
    period = expected_period or header_period or _period(log_gaps)
    period_basis = ('configured_hz' if expected_period else 'median_header_interval' if header_period
                    else 'median_log_interval' if period else 'unavailable')
    event_counts, events = Counter(), []
    for before, after, log_delta, stamp_delta in edges:
        flags = []
        estimated_missing = None
        if stamp_delta == 0:
            flags.append('duplicate_header_stamp')
        elif stamp_delta is not None and stamp_delta < 0:
            flags.append('header_stamp_rollback')
        if period and stamp_delta is not None and stamp_delta >= GAP_FACTOR * period:
            flags.append('header_interval_gap')
            if period_basis != 'median_log_interval':
                estimated_missing = max(1, int(stamp_delta / period + .5) - 1)
        if period and log_delta >= GAP_FACTOR * period:
            flags.append('log_interval_gap')
            if stamp_delta is not None and 0 < stamp_delta < GAP_FACTOR * period:
                flags.append('regular_header_interval_across_log_gap')
        if stamp_delta is not None and stamp_delta > 0 and abs(log_delta - stamp_delta) >= OFFSET_CHANGE_NS:
            flags.append('log_minus_header_changed')
        if flags:
            event_counts.update(flags)
            events.append({'flags': flags, 'before': before.times(), 'after': after.times(),
                           'log_interval_ms': log_delta/1e6,
                           'header_interval_ms': stamp_delta/1e6 if stamp_delta is not None else None,
                           'estimated_unobserved_header_slots': estimated_missing})
    observed_sequences = len({row.sequence for row in rows})
    maximum_age = max(stamped, key=lambda row: row.log-row.stamp, default=None)
    result = {'log_intervals': _stats(log_gaps), 'header_intervals': _stats(header_gaps),
              'log_minus_header': _stats(offset),
              'maximum_log_minus_header_sample': maximum_age.times() if maximum_age else None,
              'publish_minus_header': _stats(publish_offsets),
              'log_minus_publish': _stats(publisher_log_gaps),
              'log_equals_publish_messages': sum(row.log == row.publish for row in rows if row.publish),
              'negative_log_minus_header_messages': sum(value < 0 for value in offset),
              'nominal_period_ms': period/1e6 if period is not None else None, 'period_basis': period_basis,
              'distinct_mcap_sequence_values': observed_sequences, 'event_counts': dict(event_counts),
              'first_sample': rows[0].times() if rows else None,
              'last_sample': rows[-1].times() if rows else None}
    return result, events


def _pair(reference, other, max_pair_ns=MAX_PAIR_NS):
    # Pair header times deterministically. Pairing establishes temporal proximity.
    # Process reference stamps in order and consume each chosen sample at most once.
    other = sorted((sample for sample in other if sample.stamp is not None), key=lambda row: row.stamp)
    stamps = [sample.stamp for sample in other]
    deltas, exact_log_deltas = [], []
    last, anchors = -1, 0
    for reference_row in sorted((row for row in reference if row.stamp is not None), key=lambda row: row.stamp):
        stamp = reference_row.stamp
        anchors += 1
        pos = bisect_left(stamps, stamp, lo=last+1)
        candidates = [i for i in (pos-1, pos) if last < i < len(stamps)]
        if not candidates:
            continue
        chosen = min(candidates, key=lambda i: (abs(stamps[i]-stamp), stamps[i]))
        delta = stamps[chosen]-stamp
        if abs(delta) > max_pair_ns:
            continue
        last = chosen
        deltas.append(delta)
        if delta == 0:
            exact_log_deltas.append(other[chosen].log-reference_row.log)
    return {'reference_usable_stamps': anchors, 'matched_pairs': len(deltas),
            'exact_stamp_matches': len(exact_log_deltas), 'unmatched_reference_stamps': anchors-len(deltas),
            'other_minus_reference_header': _stats(deltas), 'abs_header_skew': _stats(abs(delta) for delta in deltas),
            'other_minus_reference_log_time_for_exact_header': _stats(exact_log_deltas)}


def _related_events(events_by_topic, anchor):
    candidates = []
    for topic, events in events_by_topic.items():
        if _sensor_kind(topic) not in ('camera', 'lidar', 'radar'):
            continue
        for event in events:
            left, right = event['before']['log_time_ns'], event['after']['log_time_ns']
            distance = max(left-anchor, anchor-right, 0)
            if distance <= NEARBY_NS:
                candidates.append((distance, right, topic, event))
    candidates.sort(key=lambda item: item[:3])
    return {'rows': [dict(event, topic=topic, distance_to_loss_ms=distance/1e6)
                     for distance, _, topic, event in candidates[:8]], 'omitted': max(0, len(candidates)-8)}


def _flickers(rows, events_by_topic, field):
    before = first_absent = None
    run = 0
    results = Samples(20)
    for row in rows:
        value = getattr(row, field)
        if value is None:
            before = first_absent = None
            run = 0
        elif not value:
            if before is not None:
                first_absent = first_absent or row
                run += 1
        else:
            if first_absent is not None:
                results.add({'last_present': before.times(), 'first_absent': first_absent.times(),
                             'first_reappeared': row.times(), 'absent_decoded_messages': run,
                             'loss_to_reappearance_log_ms': (row.log-first_absent.log)/1e6,
                             'nearby_sensor_timing': _related_events(events_by_topic, first_absent.log)})
            before, first_absent, run = row, None, 0
    output = results.result()
    output['open_loss_at_window_end'] = first_absent.times() if first_absent else None
    return output


def _object_presence(topic, message, target, roi):
    if topic not in OBJECT_TOPICS or not hasattr(message, 'objects'):
        return None, None
    objects = message.objects
    match = None
    if target is not None and topic in (TRACK, PREDICT):
        object_ids = [_field(obj, 'object_id.uuid') for obj in objects]
        if any(object_id is not None and bytes(object_id) == target for object_id in object_ids):
            match = True
        elif all(object_id is not None for object_id in object_ids):
            match = False
    elif roi is not None and topic.startswith(BEV) and _field(message, 'header.frame_id') == 'base_link':
        x0, x1, y0, y1 = roi
        match = False
        for obj in objects:
            p = _field(obj, 'kinematics.pose_with_covariance.pose.position')
            if p is None or not (isfinite(p.x) and isfinite(p.y)):
                match = None
            elif x0 <= p.x <= x1 and y0 <= p.y <= y1:
                match = True
                break
    return len(objects), match


def _decode_check(path, topic, start, end):
    report = {'formats': set(), 'window_messages': 0, 'waiting_for_keyframe': 0, 'decode_failures': 0,
              'rejected_keyframes': 0, 'unsupported_packets': 0, 'unmatched_frames': 0,
              'out_of_order_packets': 0, 'flush_failed': False, 'keyframe_log_time_ns': None}
    usable, corrupt = [], []
    try:
        av, image, _ = _dependencies()
    except AnalysisError as exc:
        return {'status': 'unavailable', 'error': exc.message}
    try:
        for info, frame in _camera_frames(path, topic, start, end, av, image, report):
            (corrupt if frame.is_corrupt else usable).append(info)
    except (AnalysisError, OSError, ValueError, av.FFmpegError) as exc:
        return {'status': 'unavailable', 'error': str(exc)}
    stamps = sorted(row['frame_stamp_ns'] for row in usable if row['frame_stamp_ns'])
    return dict(report, status='available' if usable else 'no_usable_frames', formats=sorted(report['formats']),
                usable_frames=len(usable), corrupt_frames=len(corrupt), corrupt_frame_examples=corrupt[:8],
                usable_frame_header_intervals=_stats(b-a for a, b in zip(stamps, stamps[1:])))


def _timed_sensor_topics(summary, camera):
    selected = [FUSED_LIDAR, *OBJECT_TOPICS]
    selected.extend(_camera_topic(name) for name in ((camera,) if camera else DEFAULT_CAMERAS))
    if summary:
        for channel in summary.channels.values():
            schema = summary.schemas.get(channel.schema_id)
            if not schema:
                continue
            topic = channel.topic
            kind = _sensor_kind(topic)
            message_type = schema.name.rsplit('/', 1)[-1]
            if kind in ('lidar', 'radar') and message_type in (
                    'PointCloud2', 'CompressedPointCloud2', 'RadarScan', 'RadarTracks', 'RadarReturns'):
                selected.append(topic)
            if kind == 'camera' and message_type in ('CompressedImage', 'Image'):
                if not camera or camera in topic.split('/'):
                    selected.append(topic)
    return list(dict.fromkeys(selected))


def _get_scope(args, stats):
    if any(key in args for key in ('timestamp', 'timestamp_iso', 'start', 'start_iso', 'end', 'end_iso')):
        return bounded_window(args, default_seconds=2, max_duration=60)[:2]
    if not stats or not stats.message_count or stats.message_end_time-stats.message_start_time > 60*10**9:
        raise AnalysisError(INVALID_PARAMS, 'Provide a log-time window of at most 60 seconds for this recording')
    return stats.message_start_time, stats.message_end_time


def sensor_timing(args):
    if not HAVE_ROS2:
        raise AnalysisError(INTERNAL_ERROR, 'Sensor timing requires mcap-ros2-support')
    path = str(Path(_require_file_path(args)).resolve())
    camera = args.get('camera')
    if camera is not None and not CAMERA_NAME.fullmatch(camera):
        raise AnalysisError(INVALID_PARAMS, 'Expected a camera name such as front_3mm or front_left')
    if args.get('decode_camera') and not camera:
        raise AnalysisError(INVALID_PARAMS, 'Select one --camera for --decode-camera')
    target = args.get('object_uuid')
    if target:
        try:
            target = uuid.UUID(target).bytes
        except ValueError as exc:
            raise AnalysisError(INVALID_PARAMS, 'Expected a full 128-bit object UUID') from exc
    roi = args.get('bev_roi')
    if roi and (not all(isfinite(value) for value in roi) or roi[0] >= roi[1] or roi[2] >= roi[3]):
        raise AnalysisError(INVALID_PARAMS, 'BEV ROI requires finite X_MIN X_MAX Y_MIN Y_MAX in increasing order')
    expected = {}
    for topic, value in args.get('expected_hz', []):
        try:
            hz = float(value)
            if not isfinite(hz) or not .001 <= hz <= 100_000:
                raise ValueError
        except ValueError as exc:
            raise AnalysisError(INVALID_PARAMS, f'Invalid expected frequency for {topic}: {value}') from exc
        expected[topic] = 1e9 / hz
    chosen_reference = args.get('reference_topic')
    factory = Ros2DecoderFactory()
    decoders, rows, channels = {}, defaultdict(list), defaultdict(set)
    reader, fp = _open_mcap(path)
    try:
        summary = reader.get_summary()
        stats = summary.statistics if summary else None
        start, end = _get_scope(args, stats)
        topics = _timed_sensor_topics(summary, camera) + args.get('topic', []) + list(expected)
        if chosen_reference:
            topics.append(chosen_reference)
        topics = list(dict.fromkeys(topics))
        if summary:
            for channel in summary.channels.values():
                channels[channel.topic].add(channel.id)
        for schema, channel, raw in reader.iter_messages(topics=topics, start_time=start, end_time=end+1,
                                                          log_time_order=False):
            topic = channel.topic
            channels[topic].add(channel.id)
            stamp = count = present = None
            obj = None
            try:
                if channel.id not in decoders:
                    decoders[channel.id] = factory.decoder_for(channel.message_encoding, schema)
                decode = decoders[channel.id]
                obj = decode(raw.data) if decode else None
                if obj is not None:
                    stamp = message_stamp_ns(obj) or None
                    count, present = _object_presence(topic, obj, target, roi)
            except (MemoryError, RecursionError):
                raise
            except Exception:
                obj = None
                stamp = count = present = None
            rows[topic].append(Sample(raw.log_time, raw.publish_time, stamp, raw.sequence,
                                      obj is not None, count, present))
    finally:
        fp.close()

    summaries, timing_events = {}, {}
    for topic in topics:
        samples = rows[topic]
        samples.sort(key=lambda row: row.log)
        total = sum(stats.channel_message_counts.get(cid, 0) for cid in channels[topic]) if stats else None
        counts = {'messages': len(samples), 'decode_failures': sum(not row.decoded for row in samples)}
        summary, events = _summarize(samples, expected.get(topic))
        evidence = Samples(12)
        for event in events:
            evidence.add(event)
        timing_events[topic] = events
        summaries[topic] = dict(summary, **counts, bag_messages=total, channel_count=len(channels[topic]),
                                availability=_availability(counts, total, channels[topic]),
                                missing_or_zero_header_stamps=sum(row.stamp is None for row in samples),
                                events=evidence.result())

    reference_order = [FUSED_LIDAR, *(topic for topic in topics if _sensor_kind(topic) in ('lidar', 'radar')),
                       _camera_topic('front_3mm'), *(topic for topic in topics if _sensor_kind(topic) == 'camera')]
    reference = chosen_reference or next((topic for topic in reference_order
                                          if any(row.stamp is not None for row in rows[topic])), None)
    comparisons = {topic: _pair(rows[reference], rows[topic]) for topic in topics
                   if reference and topic != reference and rows[topic]}
    flicker = {}
    for topic in OBJECT_TOPICS:
        if not rows[topic]:
            continue
        item = {'empty_array_interruptions': _flickers(rows[topic], timing_events, 'objects')}
        if (target and topic in (TRACK, PREDICT)) or (roi and topic.startswith(BEV)):
            item['target_or_roi_interruptions'] = _flickers(rows[topic], timing_events, 'target_present')
            item['matching_messages'] = sum(row.target_present is True for row in rows[topic])
            item['messages_with_unknown_match'] = sum(row.target_present is None for row in rows[topic])
        flicker[topic] = item
    result = {'file_path': path, 'time_range': time_range(start, end), 'streams': summaries,
              'header_alignment': {'reference_topic': reference, 'max_pair_skew_ms': MAX_PAIR_NS/1e6,
                                   'comparisons': comparisons},
              'perception_availability_changes': flicker, 'object_uuid': str(uuid.UUID(bytes=target)) if target else None,
              'bev_roi_base_link_m': roi,
              'thresholds': {'gap_period_multiple': GAP_FACTOR, 'offset_change_ms': OFFSET_CHANGE_NS/1e6,
                             'sensor_proximity_to_perception_loss_ms': NEARBY_NS/1e6}}
    if args.get('decode_camera'):
        result['camera_codec_check'] = dict(_decode_check(path, _camera_topic(camera), start, end),
                                            topic=_camera_topic(camera))
    return result
