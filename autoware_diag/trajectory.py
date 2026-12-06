"""Find repeatedly published trajectory payloads across recordings."""
from __future__ import annotations

from collections import Counter
from contextlib import ExitStack
from hashlib import sha256
from heapq import merge
from pathlib import Path

from .core import _open_mcap
from .errors import AnalysisError, INTERNAL_ERROR, INVALID_PARAMS
from .mcap_support import HAVE_ROS2, Ros2DecoderFactory
from .specialty import Samples, TRAJECTORY
from .window import bounded_window, message_stamp_ns, time_range, window_iso


def scan_trajectory(args):
    paths = list(dict.fromkeys(str(Path(path).resolve()) for path in args['file_paths']))
    if not 1 <= len(paths) <= 16:
        raise AnalysisError(INVALID_PARAMS, 'Provide between 1 and 16 distinct MCAP files')
    min_duration = args.get('min_duration', 1.0)
    max_gap = args.get('max_gap', 0.5)
    if not 0 < min_duration <= 3600 or not 0 < max_gap <= 60:
        raise AnalysisError(INVALID_PARAMS, 'min-duration must be in (0, 3600] and max-gap in (0, 60] seconds')
    topic = args.get('topic', TRAJECTORY)
    has_window = any(k in args for k in ('timestamp', 'timestamp_iso', 'start', 'start_iso', 'end', 'end_iso'))
    if has_window:
        start, end, _ = bounded_window(args, default_seconds=2, max_duration=3600)
    else:
        start, end = None, None
    coverage = {}
    evidence = Samples(30)
    schema_hashes = {}
    decoder_factories = {}
    first = last = run = previous_key = None

    def records(reader, path):
        for schema, channel, msg in reader.iter_messages(topics=[topic], start_time=start,
                                                         end_time=end + 1 if end is not None else None):
            yield msg.log_time, path, schema, channel, msg

    def finish(current):
        if current is None:
            return
        duration = (current['last_log_time_ns'] - current['first_log_time_ns']) / 1e9
        if current['messages'] >= 2 and duration >= min_duration:
            stamp = current['header_stamp_ns']
            evidence.add(dict(current, duration_seconds=duration,
                              first_log_time=window_iso(current['first_log_time_ns']),
                              last_log_time=window_iso(current['last_log_time_ns']),
                              header_stamp=window_iso(stamp) if stamp else None,
                              header_age_at_end_seconds=(current['last_log_time_ns'] - stamp) / 1e9 if stamp else None))

    try:
        with ExitStack() as stack:
            streams = []
            for path in paths:
                reader, stream = _open_mcap(path)
                stack.callback(stream.close)
                if HAVE_ROS2:
                    decoder_factories[path] = Ros2DecoderFactory()
                summary = reader.get_summary()
                channels = [ch.id for ch in summary.channels.values() if ch.topic == topic] if summary else []
                stats = summary.statistics if summary else None
                total = sum(stats.channel_message_counts.get(cid, 0) for cid in channels) if stats else None
                coverage[path] = {'bag_messages': total, 'channel_in_summary': bool(channels) if summary else None,
                                  'window_messages': 0}
                streams.append(records(reader, path))
            for log_time, path, schema, channel, msg in merge(*streams, key=lambda row: row[:2]):
                coverage[path]['window_messages'] += 1
                first = log_time if first is None else first
                schema_key = (path, channel.schema_id)
                if schema_key not in schema_hashes:
                    schema_hashes[schema_key] = sha256(schema.data).hexdigest() if schema else None
                key = (channel.message_encoding, schema.name if schema else None, schema_hashes[schema_key],
                       sha256(msg.data).hexdigest())
                if run is None or key != previous_key or log_time - last > max_gap * 1e9:
                    finish(run)
                    stamp = point_count = None
                    if schema and path in decoder_factories:
                        try:
                            decode = decoder_factories[path].decoder_for(channel.message_encoding, schema)
                            message = decode(msg.data) if decode is not None else None
                            stamp = message_stamp_ns(message)
                            point_count = len(message.points) if hasattr(message, 'points') else None
                        except Exception:
                            pass
                    run = {'first_log_time_ns': log_time, 'last_log_time_ns': log_time, 'messages': 0,
                           'payload_sha256': key[-1], 'header_stamp_ns': stamp, 'point_count': point_count,
                           'messages_by_file': Counter(), 'max_observed_gap_seconds': 0.0}
                else:
                    run['max_observed_gap_seconds'] = max(run['max_observed_gap_seconds'], (log_time - last) / 1e9)
                run['last_log_time_ns'] = last = log_time
                run['messages'] += 1
                run['messages_by_file'][path] += 1
                previous_key = key
            finish(run)
    except (OSError, ValueError) as exc:
        raise AnalysisError(INTERNAL_ERROR, f'Could not scan trajectory: {exc}') from exc
    for item in coverage.values():
        if item['window_messages']:
            item['status'] = 'observed'
        elif item['channel_in_summary'] is False:
            item['status'] = 'not recorded'
        elif item['bag_messages'] == 0:
            item['status'] = 'no messages on this topic'
        elif item['bag_messages'] or item['channel_in_summary']:
            item['status'] = 'not observed in this window'
        else:
            item['status'] = 'inventory unknown'
    return {'topic': topic, 'coverage': coverage, 'time_basis': 'log_time',
            'requested_window': time_range(start, end) if has_window else None,
            'observed_window': time_range(first, last) if first is not None else None,
            'min_duration_seconds': min_duration, 'max_gap_seconds': max_gap,
            'unchanged_payload_runs': evidence.result()}
