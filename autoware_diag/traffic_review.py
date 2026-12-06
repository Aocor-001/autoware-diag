"""Time-aligned traffic light, stop decision and vector-map evidence."""
from __future__ import annotations

from collections import Counter, defaultdict
from io import BytesIO
from math import dist, isfinite
from pathlib import Path
import re

from .aeb_scene import _positioned, _rotation, _xyz
from .bev_review import _nearest, _planner_data
from .camera import CAMERA_NAME, MAX_BYTES, camera_frames, cleanup_camera
from .core import _open_mcap, _require_file_path
from .errors import AnalysisError, INTERNAL_ERROR, INVALID_PARAMS
from .mcap_support import HAVE_ROS2, Ros2DecoderFactory
from .parsers import _CdrReader, _parse_tl_array_cdr, _parse_traffic_light_message
from .specialty import LANE, LOC, TRAJECTORY, _availability, _field, _fields, snapshot_times
from .topics import TOPIC_TRAFFIC_LIGHT_FINAL
from .window import bounded_window, time_range, window_iso

RECOGNITION = TOPIC_TRAFFIC_LIGHT_FINAL.rsplit('/', 1)[0]
VECTOR_MARKERS = ('/map/vector_map_marker_relay', '/map/vector_map_marker')
TRAFFIC_WALL = LANE + 'behavior_planning/behavior_velocity_planner/virtual_wall/traffic_light'
PLANNER_SHARED = ('/planning/stop_reasons', '/planning/scenario_planning/stop_reasons',
                  '/planning/planning_factors', '/api/planning/velocity_factors')
SENSOR_SKEW_NS = 80_000_000
PLANNER_SKEW_NS = 300_000_000
MAX_ROWS = 30
_FACTOR_NAMES = ('planning_factors', 'factors', 'stop_reasons', 'reasons', 'velocity_factors')


def _roi_cdr(raw):
    if raw[:2] != b'\x00\x01':
        raise ValueError('Unsupported ROI CDR encoding')
    cdr = _CdrReader(raw)
    stamp = cdr.time()
    frame_id = cdr.string()
    count = cdr.u32()
    if cdr.o > len(raw) or count > (len(raw) - cdr.o) // 26:
        raise ValueError('Truncated ROI array')
    rois = []
    for _ in range(count):
        x, y, height, width = (cdr.u32() for _ in range(4))
        cdr.u8()  # do_rectify
        light_id, light_type = cdr.i64(), cdr.u8()
        rois.append(dict(light_id=light_id, light_type=light_type, x=x, y=y, width=width, height=height))
    return frame_id, stamp['sec'] * 10**9 + stamp['nanosec'], rois


def _stamp_value(parsed):
    stamp = parsed.get('header_stamp')
    return stamp['sec'] * 10**9 + stamp['nanosec'] if stamp else None


def _bounded(entries):
    return {'entries': entries[:MAX_ROWS], 'entry_count': len(entries),
            'omitted': max(0, len(entries)-MAX_ROWS)}


def _tl_name(name):
    return bool(re.search(r'traffic[ _-]*lights?(?:$|[^a-z])', str(name).lower()))


def _dedicated_planner(topic):
    return topic.startswith(('/planning/', '/api/planning/')) and _tl_name(topic)


def _planner_topics(summary):
    known = [TRAFFIC_WALL, *PLANNER_SHARED, TRAJECTORY]
    if summary:
        for channel in summary.channels.values():
            topic = channel.topic
            if not topic.startswith(('/planning/', '/api/planning/')) or topic in known:
                continue
            schema = summary.schemas.get(channel.schema_id)
            if (_dedicated_planner(topic) or topic.endswith(('/stop_reasons', '/planning_factors', '/velocity_factors'))
                    or (schema and re.search(rb'(?m)^\s*\S+\s+traffic_light\s*(?:#.*)?$', schema.data))):
                known.append(topic)
    return known


def _planner(topic, obj):
    if topic == TRAJECTORY:
        return _planner_data(topic, obj)
    dedicated = _dedicated_planner(topic)
    for field in _FACTOR_NAMES:
        rows = getattr(obj, field, None)
        if rows is None:
            continue
        entries = []
        for row in rows:
            values = _fields(row, 'reason', 'behavior', 'type', 'detail', 'status', 'distance', 'module',
                             'traffic_light', 'traffic_light_id', 'traffic_light_group_id', 'stop_line_id')
            if dedicated or 'traffic_light' in values or any(_tl_name(v) for v in values.values()):
                entries.append(values)
        return dict(_bounded(entries), observation='matching_entries' if entries else 'no_matching_entries',
                    source_field=field, source_entry_count=len(rows))
    fields = _fields(obj, 'traffic_light', 'traffic_light_id', 'traffic_light_group_id', 'stop_line_id')
    if hasattr(obj, 'markers') or dedicated or fields:
        data = _planner_data(topic, obj)
        if hasattr(obj, 'markers') and '/virtual_wall' in topic:
            data['kind'] = 'virtual_wall'
        data.update(fields)
        if 'traffic_light' in fields and not hasattr(obj, 'markers'):
            data['observation'] = 'traffic_light_field_present'
        return data
    return {'observation': 'unsupported_planner_message'}


def _stop_geometry(obj):
    markers = {}
    for marker in obj.markers:
        if marker.action == 3:
            markers.clear()
            continue
        if marker.ns.lower() not in ('stop_lines', 'stop_line'):
            continue
        key = (marker.ns, marker.id)
        if marker.action == 0:
            markers[key] = marker
        elif marker.action == 2:
            markers.pop(key, None)
    shapes = []
    for marker in markers.values():
        try:
            rotation = _rotation(marker.pose)
            origin = _xyz(marker.pose.position)
        except (ValueError, AttributeError):
            continue
        points = [_positioned(rotation, origin, _xyz(point)) for point in marker.points]
        if marker.type == 11:  # TRIANGLE_LIST, as used by the Pix vector-map marker relay
            size, stride = 3, 3
        elif marker.type == 5:  # LINE_LIST
            size, stride = 2, 2
        elif marker.type == 4:  # LINE_STRIP
            size, stride = 2, 1
        else:
            continue
        for index in range(0, len(points)-size+1, stride):
            vertices = points[index:index+size]
            if all(isfinite(value) for vertex in vertices for value in vertex):
                shapes.append((marker.header.frame_id, marker.ns, marker.id, vertices))
    return shapes


def _distance_to_edge(point, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    norm = dx*dx + dy*dy
    if not norm:
        return dist(point[:2], a[:2])
    projected = ((point[0]-a[0])*dx + (point[1]-a[1])*dy) / norm
    fraction = min(1., max(0., projected))
    return dist(point[:2], (a[0]+fraction*dx, a[1]+fraction*dy))


def _near_stop_geometry(shapes, pose, frame_id):
    if pose is None or not all(isfinite(v) for v in pose):
        return []
    candidates = []
    for shape_frame, namespace, marker_id, vertices in shapes:
        if not frame_id or frame_id != shape_frame:
            continue
        sides = [(vertices[0], vertices[1])]
        if len(vertices) == 3:
            sides.extend([(vertices[1], vertices[2]), (vertices[2], vertices[0])])
        distance = min(_distance_to_edge(pose, a, b) for a, b in sides)
        if distance <= 30.:
            candidates.append(dict(distance_xy_to_edge_m=distance, frame_id=shape_frame, namespace=namespace,
                                   visualization_marker_id=marker_id, vertices_m=vertices))
    candidates.sort(key=lambda row: row['distance_xy_to_edge_m'])
    return candidates[:6]


def _map_snapshot(reader, start, indexed, factory, topics):
    """Retrieve the most recent stop-line visualization at or before the analysis time."""
    if not topics:
        return {'status': 'map_marker_topic_unavailable'}, []
    latest = None
    failures = 0
    for schema, channel, msg in reader.iter_messages(topics=topics, end_time=start+1, reverse=indexed,
                                                      log_time_order=indexed):
        if latest and msg.log_time <= latest[0]['log_time_ns']:
            continue
        try:
            decode = factory.decoder_for(channel.message_encoding, schema)
            obj = decode(msg.data) if decode else None
            if obj is None or not hasattr(obj, 'markers'):
                raise ValueError('Unsupported map visualization message')
            shapes = _stop_geometry(obj)
        except Exception:
            failures += 1
            continue
        latest = (dict(snapshot_times(msg, obj), topic=channel.topic), shapes)
        if indexed:
            break
    if latest is None:
        return {'status': 'content_unavailable' if failures else 'no_map_snapshot_at_or_before_time',
                'decode_failures': failures}, []
    times, shapes = latest
    return dict(times, status='available' if shapes else 'no_stop_geometry_in_snapshot',
                primitive_count=len(shapes), decode_failures=failures), shapes


def _collect(path, start, end, anchors, camera):
    root = f'{RECOGNITION}/{camera}'
    fine, rough, expected = (root+'/detection/'+part for part in ('rois', 'rough/rois', 'expect/rois'))
    classifiers = [root+'/classification/'+part for part in
                   ('car/traffic_signals', 'pedestrian/traffic_signals', 'traffic_signals')]
    groups = [f'{RECOGNITION}/{part}' for part in ('internal/traffic_signals', 'judged/traffic_signals', 'traffic_signals')]
    camera_info = f'/sensing/camera/{camera}/camera_info'
    perception = [fine, rough, expected, *classifiers, *groups, camera_info]
    factory = Ros2DecoderFactory()
    decoders, rows, channels = {}, defaultdict(list), defaultdict(set)
    reader, fp = _open_mcap(path)
    try:
        summary = reader.get_summary()
        stats = summary.statistics if summary else None
        if summary:
            for channel in summary.channels.values():
                channels[channel.topic].add(channel.id)
        planning = _planner_topics(summary)
        topics = [*perception, *planning, LOC]
        counts = {topic: Counter(messages=0, decode_failures=0) for topic in topics}
        indexed = bool(summary and summary.chunk_indexes)
        map_topics = [topic for topic in VECTOR_MARKERS if topic in channels] if summary else VECTOR_MARKERS
        vector_map, shapes = _map_snapshot(reader, start, indexed, factory, map_topics)
        for schema, channel, raw in reader.iter_messages(topics=topics, start_time=start, end_time=end+1,
                                                          log_time_order=False):
            topic = channel.topic
            counts[topic]['messages'] += 1
            channels[topic].add(channel.id)
            try:
                if channel.id not in decoders:
                    decoders[channel.id] = factory.decoder_for(channel.message_encoding, schema)
                decode = decoders[channel.id]
                obj = decode(raw.data) if decode else None
                times = snapshot_times(raw, obj)
                if topic in (fine, rough, expected):
                    if obj is not None:
                        frame_id = obj.header.frame_id
                        rois = [dict(light_id=roi.traffic_light_id, light_type=roi.traffic_light_type,
                                     x=roi.roi.x_offset, y=roi.roi.y_offset, width=roi.roi.width,
                                     height=roi.roi.height) for roi in obj.rois]
                    elif (schema and schema.encoding == 'ros2idl' and schema.name.endswith('/TrafficLightRoiArray')
                          and channel.message_encoding == 'cdr'):
                        frame_id, times['header_stamp_ns'], rois = _roi_cdr(raw.data)
                    else:
                        raise ValueError('Unsupported ROI schema')
                    data = dict(_bounded(rois), frame_id=frame_id)
                elif topic in classifiers or topic in groups:
                    parsed = _parse_traffic_light_message(obj) if obj is not None else None
                    if (parsed is None and topic in classifiers and schema and schema.encoding == 'ros2idl'
                            and schema.name.endswith('/TrafficLightArray') and channel.message_encoding == 'cdr'
                            and len(raw.data) >= 20 and raw.data[:2] == b'\x00\x01'):
                        parsed = _parse_tl_array_cdr(raw.data)
                    key = 'signals' if topic in classifiers else 'groups'
                    if parsed is None or key not in parsed:
                        raise ValueError('Unsupported traffic light schema')
                    times['header_stamp_ns'] = times['header_stamp_ns'] or _stamp_value(parsed)
                    data = _bounded(parsed[key])
                elif obj is None:
                    raise ValueError('Unsupported schema')
                elif topic == camera_info:
                    data = {'width': obj.width, 'height': obj.height, 'frame_id': obj.header.frame_id}
                elif topic == LOC:
                    data = {'frame_id': obj.header.frame_id, 'ego_position_m': _xyz(obj.pose.pose.position)}
                else:
                    data = _planner(topic, obj)
                rows[topic].append(dict(times, **data))
                if 'entry_count' in data:
                    counts[topic]['messages_with_entries'] += int(data['entry_count'] > 0)
            except Exception:
                counts[topic]['decode_failures'] += 1
    finally:
        fp.close()

    coverage = {}
    for topic, count in counts.items():
        total = sum(stats.channel_message_counts.get(cid, 0) for cid in channels[topic]) if stats else None
        coverage[topic] = dict(count, bag_messages=total, availability=_availability(count, total, channels[topic]))
    frames = []
    for anchor in anchors:
        frame_stamp = anchor.get('frame_stamp_ns')
        log_time = anchor['log_time_ns']
        source_time = frame_stamp or log_time
        basis = 'header_stamp_ns' if frame_stamp else 'log_time_ns'
        observations = {}
        for topic in perception:
            uses_sensor_clock = topic not in groups and topic != camera_info
            key = basis if uses_sensor_clock else 'log_time_ns'
            ts = source_time if uses_sensor_clock else log_time
            candidates = rows[topic]
            if topic == camera_info and anchor.get('frame_id'):
                candidates = [row for row in candidates if row['frame_id'] == anchor['frame_id']]
            row = _nearest(candidates, ts, key, SENSOR_SKEW_NS if uses_sensor_clock else PLANNER_SKEW_NS)
            if row is not None:
                observations[topic] = dict(row, alignment_basis=key, alignment_delta_ns=row[key]-ts)
        decisions = {}
        for topic in planning:
            row = _nearest(rows[topic], log_time, 'log_time_ns', PLANNER_SKEW_NS)
            if row is not None:
                decisions[topic] = dict(row, log_delta_ns=row['log_time_ns']-log_time)
        ego = _nearest(rows[LOC], log_time, 'log_time_ns', SENSOR_SKEW_NS)
        nearby_stops = _near_stop_geometry(shapes, ego['ego_position_m'], ego['frame_id']) if ego else []
        trajectory = decisions.get(TRAJECTORY, {})
        stop_point = (trajectory.get('first_zero_velocity_point') or {}).get('pose', {})
        xyz = tuple(stop_point.get(f'position.{axis}') for axis in 'xyz')
        nearby_planned_stop = (_near_stop_geometry(shapes, xyz, trajectory.get('frame_id'))
                               if all(value is not None for value in xyz) else [])
        frames.append(dict(anchor=anchor, perception=observations, planning=decisions, ego=ego,
                           nearby_map_stop_geometry=nearby_stops,
                           map_geometry_near_first_zero_speed_point=nearby_planned_stop))
    planner_counts = {topic: dict(Counter(row['observation'] for row in rows[topic])) for topic in planning}
    return dict(frames=frames, topic_coverage=coverage, vector_map=vector_map, planning_observations=planner_counts,
                fine_roi_topic=fine, classifier_topics=classifiers, camera_info_topic=camera_info)


_SIGNAL_COLORS = {'RED': '#ff6f66', 'GREEN': '#77ff9e', 'AMBER': '#ffdf73', 'YELLOW': '#ffdf73'}


def _pixel_labels(frame, result):
    anchor = frame['anchor']
    evidence = frame['perception']
    fine = evidence.get(result['fine_roi_topic'])
    if not fine or not fine['entry_count']:
        return 'no_aligned_detection_boxes', []
    if not anchor.get('frame_stamp_ns') or not anchor.get('frame_id') or fine['frame_id'] != anchor['frame_id']:
        return 'camera_frame_alignment_unavailable', []
    info = evidence.get(result['camera_info_topic'])
    width, height = anchor['source_width'], anchor['source_height']
    if not info or (info['frame_id'], info['width'], info['height']) != (anchor['frame_id'], width, height):
        return 'camera_geometry_unverified', []
    classes = {}
    for topic in result['classifier_topics']:
        row = evidence.get(topic)
        if not row or not row['header_stamp_ns'] or abs(row['header_stamp_ns']-fine['header_stamp_ns']) > SENSOR_SKEW_NS:
            continue
        for signal in row['entries']:
            key = (signal['traffic_light_id'], signal['traffic_light_type'])
            if key not in classes and signal['elements']:
                classes[key] = [dict(element, topic=topic, header_stamp_ns=row['header_stamp_ns'])
                                for element in signal['elements'][:4]]
    boxes = []
    for roi in fine['entries']:
        x, y, w, h = (roi[key] for key in ('x', 'y', 'width', 'height'))
        if w <= 0 or h <= 0 or x < 0 or y < 0 or x+w > width or y+h > height:
            continue
        key = (roi['light_id'], roi['light_type'])
        boxes.append(dict(roi, elements=classes.get(key, [])))
    return 'available' if boxes else 'no_valid_boxes', boxes


def _render(artifacts, result):
    from PIL import Image, ImageDraw, ImageFont

    total = sum(artifact['bytes'] for artifact in artifacts)
    font = ImageFont.load_default(size=14)
    for artifact, frame in zip(artifacts, result['frames'], strict=True):
        status, boxes = _pixel_labels(frame, result)
        frame['camera_roi_overlay'] = {'status': status, 'boxes': boxes}
        if not boxes:
            continue
        path = Path(artifact['path'])
        with Image.open(path) as source:
            image = source.convert('RGB')
        scale_x, scale_y = image.width / artifact['source_width'], image.height / artifact['source_height']
        draw = ImageDraw.Draw(image)
        for box in boxes:
            x, y, w, h = (box[key] for key in ('x', 'y', 'width', 'height'))
            left, top, right, bottom = x*scale_x, y*scale_y, (x+w)*scale_x, (y+h)*scale_y
            labels = [f'{item["color_label"]} {item["shape_label"]} {item["status_label"]}'
                      for item in box['elements']]
            text = ' | '.join([f'ID {box["light_id"]}', *(labels or ['classification unavailable'])])
            color_name = box['elements'][0]['color_label'] if box['elements'] else None
            color = _SIGNAL_COLORS.get(color_name, '#a3d9ff')
            draw.rectangle((left, top, right, bottom), outline=color, width=2)
            label_width = draw.textlength(text, font=font)
            label_x = max(0, min(left, image.width - label_width - 6))
            label_y = max(0, top - 20)
            draw.rectangle((label_x, label_y, label_x + label_width + 5, label_y + 19), fill='#152631')
            draw.text((label_x+2, label_y+1), text, fill=color, font=font)
        with BytesIO() as stream:
            image.save(stream, format='JPEG', quality=88)
            output = stream.getvalue()
        total += len(output) - artifact['bytes']
        if total > MAX_BYTES:
            raise ValueError('Traffic-light images exceed 20 MiB')
        path.write_bytes(output)
        artifact['bytes'] = len(output)


def traffic_light_review(args):
    if not HAVE_ROS2:
        raise AnalysisError(INTERNAL_ERROR, 'Traffic-light review requires mcap-ros2-support')
    path = str(Path(_require_file_path(args)).resolve())
    start, end, center = bounded_window(args, default_seconds=2, max_duration=15)
    camera = args.get('camera', 'front_3mm')
    if not CAMERA_NAME.fullmatch(camera):
        raise AnalysisError(INVALID_PARAMS, 'Expected a camera name such as front_3mm or front_left')
    count = args.get('frame_count', 3)
    if not 1 <= count <= 12:
        raise AnalysisError(INVALID_PARAMS, 'frame-count must be between 1 and 12')
    if count == 1:
        instants = [center if center is not None else (start+end)//2]
    else:
        instants = [start + i*(end-start)//(count-1) for i in range(count)]
    anchors = [{'log_time_ns': stamp, 'log_time': window_iso(stamp)} for stamp in dict.fromkeys(instants)]
    media = None
    camera_status = {'status': 'not_requested'}
    try:
        if args.get('camera_frames'):
            try:
                media = camera_frames(dict(args, window_seconds=args.get('window_seconds', 2)))
            except AnalysisError as exc:
                camera_status = {'status': 'unavailable', 'error': exc.message, 'details': exc.data}
            else:
                camera_status = {key: media[key] for key in ('topic', 'decoding')}
                anchors = [dict({k: v for k, v in artifact.items() if k not in ('path', 'bytes')},
                                log_time=window_iso(artifact['log_time_ns'])) for artifact in media['artifacts']]
        result = _collect(path, start, end, anchors, camera)
        result.update(file_path=path, time_range=time_range(start, end), camera_name=camera, camera=camera_status)
        if media is not None:
            try:
                _render(media['artifacts'], result)
            except (OSError, ValueError, ImportError) as exc:
                cleanup_camera({'lease_id': media['lease_id']})
                camera_status.update(status='unavailable', error=str(exc))
            else:
                camera_status['status'] = 'available'
                result.update(lease_id=media['lease_id'], artifacts=media['artifacts'],
                              lease_expires_in_seconds=media['lease_expires_in_seconds'])
        return result
    except BaseException:
        if media is not None:
            cleanup_camera({'lease_id': media['lease_id']})
        raise
