"""Extract short, disposable camera evidence from a local MCAP."""
from __future__ import annotations

from contextlib import contextmanager
from fractions import Fraction
from io import BytesIO
import json
import os
from pathlib import Path
import re
import select
import shutil
import tempfile
import time
import uuid

from .core import _open_mcap, _require_file_path
from .errors import AnalysisError, INTERNAL_ERROR, INVALID_PARAMS
from .mcap_support import HAVE_ROS2, Ros2DecoderFactory
from .window import bounded_window, message_stamp_ns, time_range, window_iso

MAX_BYTES = 20 * 1024 * 1024
LEASE_SECONDS = 600
NANOSECONDS = 10**9
NAL_START = re.compile(b'\x00\x00(?:\x00)?\x01')
CAMERA_NAME = re.compile(r'[A-Za-z0-9_-]+')
LEASE_ID = re.compile(r'[a-f0-9]{32}')
IMAGE_FORMATS = {'jpeg', 'jpg', 'png'}


def _dependencies():
    try:
        import av
        from PIL import Image, ImageDraw
    except ImportError as exc:
        raise AnalysisError(INTERNAL_ERROR, 'Camera dependencies unavailable. Install requirements-camera.txt.') from exc
    return av, Image, ImageDraw


def _lease_root():
    path = Path(tempfile.gettempdir()) / f'autoware-camera-{os.getuid()}'
    path.mkdir(mode=0o700, exist_ok=True)
    if path.is_symlink() or path.stat().st_uid != os.getuid() or path.stat().st_mode & 0o077:
        raise AnalysisError(INTERNAL_ERROR, f'Camera temporary directory must be private: {path}')
    return path


def _owner_running(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def _remove_lease(path):
    if path.is_dir() and not path.is_symlink():
        shutil.rmtree(path, ignore_errors=False)


def _prune(root):
    now = time.time()
    for path in root.iterdir():
        if not LEASE_ID.fullmatch(path.name) or path.is_symlink():
            continue
        try:
            info = json.loads((path / 'lease.json').read_text())
            if info['state'] in ('active', 'held'):
                stale = not _owner_running(info['pid'])
            else:
                stale = now - info['created'] > LEASE_SECONDS
            if stale:
                _remove_lease(path)
        except (FileNotFoundError, json.JSONDecodeError, KeyError):
            # A concurrently created directory can precede its manifest.
            try:
                if now - path.stat().st_mtime > LEASE_SECONDS:
                    _remove_lease(path)
            except FileNotFoundError:
                pass


def _write_lease(path, state):
    temp = path / 'lease.tmp'
    temp.write_text(json.dumps({'state': state, 'pid': os.getpid(), 'created': time.time()}))
    temp.replace(path / 'lease.json')


@contextmanager
def _lease(hold):
    root = _lease_root()
    _prune(root)
    path = root / uuid.uuid4().hex
    path.mkdir(mode=0o700)
    try:
        _write_lease(path, 'active')
        yield path
        _write_lease(path, 'held' if hold else 'released_to_consumer')
    except BaseException:
        _remove_lease(path)
        raise


def cleanup_camera(args):
    lease_id = args['lease_id']
    if not LEASE_ID.fullmatch(lease_id):
        raise AnalysisError(INVALID_PARAMS, 'Expected a camera lease ID')
    path = _lease_root() / lease_id
    try:
        if path.is_symlink() or not path.is_dir():
            return {'lease_id': lease_id, 'removed': False}
        try:
            info = json.loads((path / 'lease.json').read_text())
        except FileNotFoundError:
            return {'lease_id': lease_id, 'removed': False}
        if info['state'] == 'active' and _owner_running(info['pid']):
            raise AnalysisError(INVALID_PARAMS, 'Camera extraction is still active')
        _remove_lease(path)
    except FileNotFoundError:
        return {'lease_id': lease_id, 'removed': False}
    return {'lease_id': lease_id, 'removed': True}


def wait_for_camera_consumer(result, stream):
    """Hold files until the caller acknowledges, closes stdin or reaches the lease timeout."""
    try:
        if select.select([stream], [], [], LEASE_SECONDS)[0]:
            # One read avoids waiting for a newline after a partial acknowledgement.
            os.read(stream.fileno(), 4096)
    finally:
        cleanup_camera({'lease_id': result['lease_id']})


def _format(value):
    name = value.strip().lower()
    if name in ('h265', 'hevc'):
        return 'hevc'
    if name in IMAGE_FORMATS:
        return name
    # ROS compressed_image_transport also uses "ORIG_PIXFMT; jpeg compressed ...".
    match = re.search(r';\s*(jpeg|png)\s+compressed\b', name)
    return match[1] if match else None


def _hevc_keyframe(data):
    nals = {(data[m.end()] >> 1) & 63 for m in NAL_START.finditer(data) if m.end() < len(data)}
    return {32, 33, 34}.issubset(nals) and bool(nals.intersection(range(16, 22)))


def _decodable_hevc_keyframe(data, av, report):
    if not _hevc_keyframe(data):
        return False
    probe = av.CodecContext.create('hevc', 'r')
    try:
        frames = probe.decode(av.Packet(data)) + probe.decode(None)
        if any(frame.key_frame and not frame.is_corrupt for frame in frames):
            return True
    except av.FFmpegError:
        pass
    report['rejected_keyframes'] += 1
    return False


def _camera_frames(path, topic, start, end, av, Image, report):
    if not HAVE_ROS2:
        raise AnalysisError(INTERNAL_ERROR, 'mcap-ros2-support is required to read camera messages')
    factory = Ros2DecoderFactory()
    functions = {}

    def decode(schema, channel, message):
        if schema is None or not schema.name.endswith('/CompressedImage'):
            raise ValueError('Expected a CompressedImage schema')
        key = (schema.id, channel.message_encoding)
        if key not in functions:
            functions[key] = factory.decoder_for(channel.message_encoding, schema)
        return functions[key](message.data)

    reader, fp = _open_mcap(path)
    codec = None
    pending = {}
    rejected_preroll = set()
    sequence = 0
    last_time = None

    def decoded_frames(frames):
        for frame in frames:
            info = pending.pop(frame.pts, None)
            if info is None:
                report['unmatched_frames'] += 1
                continue
            if start <= info['log_time_ns'] <= end:
                yield info, frame

    try:
        summary = reader.get_summary()
        if summary and summary.channels and not any(ch.topic == topic for ch in summary.channels.values()):
            raise AnalysisError(INVALID_PARAMS, f'Camera topic not recorded: {topic}')
        indexed = bool(summary and summary.chunk_indexes)
        report['index_available'] = indexed
        seek = start
        if indexed:
            for schema, channel, msg in reader.iter_messages(topics=[topic], end_time=start + 1, reverse=True):
                try:
                    obj = decode(schema, channel, msg)
                except Exception:
                    continue
                fmt = _format(obj.format)
                if fmt in IMAGE_FORMATS:
                    break
                if fmt == 'hevc':
                    raw = bytes(obj.data)
                    if _hevc_keyframe(raw):
                        if _decodable_hevc_keyframe(raw, av, report):
                            seek = msg.log_time
                            report['keyframe_log_time_ns'] = seek
                            break
                        rejected_preroll.add((msg.log_time, channel.id, msg.sequence))
        iterator = reader.iter_messages(topics=[topic], start_time=seek if indexed else None,
                                        end_time=end + 1, log_time_order=indexed)
        for schema, channel, msg in iterator:
            in_window = start <= msg.log_time <= end
            report['window_messages'] += int(in_window)
            if last_time is not None and msg.log_time < last_time:
                report['out_of_order_packets'] += 1
                report['decode_failures'] += int(in_window)
                continue
            last_time = msg.log_time
            try:
                obj = decode(schema, channel, msg)
            except Exception:
                report['decode_failures'] += int(in_window)
                continue
            fmt = _format(obj.format)
            report['formats'].add(obj.format)
            info = {'log_time_ns': msg.log_time, 'publish_time_ns': msg.publish_time,
                    'frame_stamp_ns': message_stamp_ns(obj), 'frame_id': getattr(obj.header, 'frame_id', None)}
            raw = bytes(obj.data)
            if fmt in IMAGE_FORMATS:
                if in_window:
                    try:
                        with Image.open(BytesIO(raw)) as image:
                            rgb = image.convert('RGB')
                        yield info, av.VideoFrame.from_image(rgb)
                    except (OSError, ValueError, av.FFmpegError):
                        report['decode_failures'] += 1
                continue
            if fmt != 'hevc':
                report['unsupported_packets'] += int(in_window)
                continue
            if (msg.log_time, channel.id, msg.sequence) in rejected_preroll:
                report['decode_failures'] += int(in_window)
                continue
            if not indexed and msg.log_time < start and _hevc_keyframe(raw):
                # Start again at the latest self-contained preceding keyframe.
                if not _decodable_hevc_keyframe(raw, av, report):
                    continue
                codec = None
                pending.clear()
            if codec is None:
                if not _hevc_keyframe(raw):
                    report['waiting_for_keyframe'] += int(in_window)
                    continue
                codec = av.CodecContext.create('hevc', 'r')
                report['keyframe_log_time_ns'] = msg.log_time
            sequence += 1
            packet = av.Packet(raw)
            packet.pts = sequence
            packet.dts = sequence
            pending[sequence] = info
            try:
                frames = codec.decode(packet)
            except av.FFmpegError:
                report['decode_failures'] += int(in_window)
                codec = None
                pending.clear()
                continue
            yield from decoded_frames(frames)
            if len(pending) > 64:
                pending.pop(next(iter(pending)))
                report['unmatched_frames'] += 1
        if codec:
            try:
                frames = codec.decode(None)
            except av.FFmpegError:
                report['flush_failed'] = True
            else:
                yield from decoded_frames(frames)
        report['unmatched_frames'] += sum(start <= item['log_time_ns'] <= end for item in pending.values())
    finally:
        fp.close()


class OutputLimitError(Exception):
    pass


class LimitedMP4:
    def __init__(self, fp):
        self.fp = fp
        self.limit_exceeded = False

    def write(self, data):
        if self.fp.tell() + len(data) > MAX_BYTES:
            self.limit_exceeded = True
            raise OutputLimitError('Camera clip exceeds 20 MiB')
        return self.fp.write(data)

    def seek(self, offset, whence=0):
        return self.fp.seek(offset, whence)

    def tell(self):
        return self.fp.tell()

    def writable(self):
        return True

    def seekable(self):
        return True


@contextmanager
def _open_bounded_mp4(path, av):
    with path.open('w+b') as fp:
        limited = LimitedMP4(fp)
        try:
            with av.open(limited, mode='w', format='mp4') as output:
                yield output
        except av.FFmpegError as exc:
            # Finalizing the container can mask the original write callback error.
            if limited.limit_exceeded:
                raise OutputLimitError('Camera clip exceeds 20 MiB') from exc
            raise


def _write_clip(path, frames, end, av):
    frame_times = []
    first = last = pts = None
    time_base = Fraction(1, 90_000)
    with _open_bounded_mp4(path, av) as output:
        stream = output.add_stream('libx264', rate=10)
        stream.pix_fmt = 'yuv420p'
        stream.time_base = time_base
        stream.codec_context.time_base = time_base
        stream.options = {'preset': 'veryfast', 'crf': '24', 'tune': 'zerolatency', 'bf': '0'}

        def mux(packet):
            # MP4 derives intermediate durations from DTS. Give the final
            # sample a duration too, without a full extra frame after end.
            remaining = Fraction(end - first, NANOSECONDS) - packet.pts * packet.time_base
            packet.duration = max(1, min(int(remaining / packet.time_base),
                                         int(Fraction(1, 10) / packet.time_base)))
            output.mux(packet)

        for info, frame in frames:
            log_time = info['log_time_ns']
            if first is None:
                first = log_time
                scale = min(1.0, 1280 / max(frame.width, frame.height))
                stream.width = max(2, int(frame.width * scale) // 2 * 2)
                stream.height = max(2, int(frame.height * scale) // 2 * 2)
            if last is not None and log_time < last:
                raise AnalysisError(INTERNAL_ERROR, 'Decoded camera frames are out of log-time order')
            relative_pts = round(Fraction(log_time - first, NANOSECONDS) / time_base)
            pts = relative_pts if pts is None else max(pts + 1, relative_pts)
            image = frame.reformat(width=stream.width, height=stream.height, format='yuv420p')
            image.pts = pts
            image.time_base = time_base
            for packet in stream.encode(image):
                mux(packet)
            frame_times.append(dict(info, offset_seconds=float(pts * time_base)))
            last = log_time
        if frame_times:
            for packet in stream.encode(None):
                mux(packet)
    return frame_times


def _save_jpegs(path, frames, requested_times, ImageDraw):
    nearest = [None] * len(requested_times)
    for info, frame in frames:
        candidates = []
        for index, instant in enumerate(requested_times):
            delta = abs(instant - info['log_time_ns'])
            if nearest[index] is None or delta < nearest[index][0]:
                candidates.append((index, delta))
        if not candidates:
            continue
        image = frame.to_image()
        info = dict(info, source_width=image.width, source_height=image.height)
        image.thumbnail((1280, 1280))
        draw = ImageDraw.Draw(image)
        lines = [f'log  {window_iso(info["log_time_ns"])}']
        if info['frame_stamp_ns']:
            lines.append(f'frame  {window_iso(info["frame_stamp_ns"])}')
        for index, line in enumerate(lines):
            position = (6, 6 + index * 15)
            draw.rectangle(draw.textbbox(position, line), fill='black')
            draw.text(position, line, fill='white')
        with BytesIO() as result:
            image.save(result, format='JPEG', quality=87)
            jpeg = result.getvalue()
        for index, delta in candidates:
            nearest[index] = (delta, info, jpeg)
    artifacts = []
    by_time = {}
    size = 0
    for instant, match in zip(requested_times, nearest):
        if match is None:
            continue
        _, info, jpeg = match
        log_time = info['log_time_ns']
        if log_time not in by_time:
            size += len(jpeg)
            if size > MAX_BYTES:
                raise OutputLimitError('Camera frames exceed 20 MiB')
            image_path = path / f'frame-{len(artifacts) + 1:02d}.jpg'
            image_path.write_bytes(jpeg)
            artifact = dict(info, path=str(image_path), bytes=len(jpeg), requested_times_ns=[])
            by_time[log_time] = artifact
            artifacts.append(artifact)
        by_time[log_time]['requested_times_ns'].append(instant)
    return artifacts


def extract_camera(args, clip=False):
    path = str(Path(_require_file_path(args)).resolve())
    start, end, center = bounded_window(args, default_seconds=3, max_duration=15 if clip else 60)
    camera = args.get('camera', 'front_3mm')
    if not CAMERA_NAME.fullmatch(camera):
        raise AnalysisError(INVALID_PARAMS, 'Expected a camera name such as front_3mm or front_left')
    topic = f'/electronic_rearview_mirror/{camera}/camera_compressed_image'
    frame_count = args.get('frame_count', 3)
    if not 1 <= frame_count <= 12:
        raise AnalysisError(INVALID_PARAMS, 'frame-count must be between 1 and 12')
    hold = args.get('hold', False)
    av, Image, ImageDraw = _dependencies()
    report = {'formats': set(), 'window_messages': 0, 'waiting_for_keyframe': 0, 'decode_failures': 0,
              'rejected_keyframes': 0,
              'unsupported_packets': 0, 'unmatched_frames': 0, 'out_of_order_packets': 0,
              'flush_failed': False, 'keyframe_log_time_ns': None}
    try:
        with _lease(hold) as directory:
            frames = _camera_frames(path, topic, start, end, av, Image, report)
            try:
                if clip:
                    video = directory / 'clip.mp4'
                    frame_times = _write_clip(video, frames, end, av)
                    artifacts = [dict(path=str(video), bytes=video.stat().st_size)] if frame_times else []
                else:
                    if frame_count == 1:
                        requested = [center if center is not None else (start + end) // 2]
                    else:
                        requested = [start + (end - start) * i // (frame_count - 1) for i in range(frame_count)]
                    artifacts = _save_jpegs(directory, frames, requested, ImageDraw)
                    frame_times = []
            finally:
                frames.close()
            report['formats'] = sorted(report['formats'])
            if not artifacts:
                raise AnalysisError(INTERNAL_ERROR, 'No decodable camera frames in the requested window', report)
            return {'file_path': path, 'camera': camera, 'topic': topic, 'time_basis': 'log_time',
                    'time_range': time_range(start, end), 'artifacts': artifacts, 'frame_times': frame_times,
                    'decoding': report, 'lease_id': directory.name, 'lease_expires_in_seconds': LEASE_SECONDS}
    except AnalysisError:
        raise
    except (OutputLimitError, OSError, ValueError, av.FFmpegError) as exc:
        raise AnalysisError(INTERNAL_ERROR, f'Camera extraction failed: {exc}') from exc


def camera_frames(args):
    return extract_camera(args)


def camera_clip(args):
    return extract_camera(args, clip=True)
