"""Offline camera extraction, limited output and cleanup."""
from fractions import Fraction
from io import BytesIO
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from mcap_ros2.writer import Writer

from autoware_diag import camera
from autoware_diag.errors import AnalysisError
from test_cli import BASE_NS, BASE_SECONDS, CLI, TIME_DEFINITION

try:
    import av
    from PIL import Image
except ImportError:
    av = None
    Image = None

TOPIC = '/electronic_rearview_mirror/front_3mm/camera_compressed_image'
DEFINITION = '''std_msgs/Header header
string format
uint8[] data
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
''' + TIME_DEFINITION


def write_frames(path, frames, fmt):
    with path.open('wb') as fp:
        writer = Writer(fp)
        schema = writer.register_msgdef('sensor_msgs/msg/CompressedImage', DEFINITION)
        for index, data in enumerate(frames):
            offset = index * 100_000_000
            writer.write_message(TOPIC, schema, {'header': {'stamp': {'sec': BASE_SECONDS, 'nanosec': offset},
                'frame_id': 'camera'}, 'format': fmt, 'data': list(data)},
                BASE_NS + offset + 50_000_000, BASE_NS + offset + 20_000_000)
        writer.finish()


class CameraWithoutDepsTests(unittest.TestCase):
    def test_discovery_without_optional_dependencies(self):
        script = """
import importlib.abc
import sys
import unittest

class MissingMedia(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in sys.argv[1:]:
            raise ImportError('optional dependency disabled for test: ' + fullname)

sys.meta_path.insert(0, MissingMedia())
loader = unittest.TestLoader()
loader.discover('tests')
if loader.errors:
    sys.exit('\\n'.join(loader.errors))
"""
        for missing in (('av',), ('PIL',), ('av', 'PIL')):
            with self.subTest(missing=missing):
                result = subprocess.run(
                    [sys.executable, '-c', script, *missing],
                    cwd=CLI.parent.parent, capture_output=True, text=True, timeout=30,
                )
                self.assertEqual(result.returncode, 0, result.stderr)

    def test_missing_dependency_has_actionable_cli_error(self):
        with patch.dict(sys.modules, {'av': None}):
            with self.assertRaisesRegex(AnalysisError, 'requirements-camera.txt'):
                camera._dependencies()


@unittest.skipIf(av is None, 'optional PyAV and Pillow unavailable')
class CameraTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        tmpdir = patch.object(tempfile, 'tempdir', str(self.root))
        tmpdir.start()
        self.addCleanup(tmpdir.stop)
        self.path = self.root / 'synthetic.mcap'
        jpeg = BytesIO()
        Image.new('RGB', (64, 64), 'orange').save(jpeg, format='JPEG')
        write_frames(self.path, [jpeg.getvalue()] * 9, 'rgb8; jpeg compressed bgr8')
        self.args = {'file_path': str(self.path), 'start': f'{BASE_SECONDS}.21', 'end': f'{BASE_SECONDS}.62'}

    def assert_clean(self):
        self.assertEqual(list(camera._lease_root().iterdir()), [])

    def test_frame_selection_and_idempotent_manual_cleanup(self):
        data = camera.camera_frames(self.args)
        self.assertEqual(len(data['artifacts']), 3)
        for item in data['artifacts']:
            with Image.open(item['path']) as image:
                image.verify()
            self.assertEqual(item['log_time_ns'] - item['frame_stamp_ns'], 50_000_000)
        self.assertEqual([a['log_time_ns'] - BASE_NS for a in data['artifacts']], [250_000_000, 450_000_000, 550_000_000])
        self.assertTrue(camera.cleanup_camera(data)['removed'])
        self.assertFalse(camera.cleanup_camera(data)['removed'])
        self.assert_clean()

    def test_clip_has_only_requested_frames_and_preserves_timing(self):
        result = camera.camera_clip(self.args)
        with av.open(result['artifacts'][0]['path']) as clip:
            frames = list(clip.decode(video=0))
            self.assertLessEqual(clip.duration, 370_000)
        self.assertEqual(len(frames), 4)
        self.assertEqual([round(frame.time, 6) for frame in frames], [0.0, 0.1, 0.2, 0.3])
        self.assertEqual(result['frame_times'][0]['log_time_ns'], BASE_NS + 250_000_000)
        self.assertEqual(result['frame_times'][-1]['log_time_ns'], BASE_NS + 550_000_000)
        camera.cleanup_camera(result)
        self.assert_clean()

    def test_annex_b_keyframe_preroll(self):
        try:
            codec = av.CodecContext.create('libx265', 'w')
        except ValueError:
            self.skipTest('test fixture needs libx265 encoder')
        codec.width = codec.height = 64
        codec.pix_fmt = 'yuv420p'
        codec.time_base = Fraction(1, 10)
        codec.options = {'preset': 'ultrafast', 'tune': 'zerolatency',
                         'x265-params': 'log-level=error:repeat-headers=1:keyint=10'}
        packets = []
        for index in range(9):
            frame = av.VideoFrame.from_image(Image.new('RGB', (64, 64), (index * 20, 22, 90)))
            frame.pts = index
            packets.extend(bytes(p) for p in codec.encode(frame))
        packets.extend(bytes(p) for p in codec.encode(None))
        self.assertEqual(len(packets), 9)
        # A packet with all the right NAL types but no decodable picture
        # must not hide the earlier valid keyframe.
        packets.insert(1, b''.join(b'\x00\x00\x01' + bytes([kind << 1, 1, 0xff])
                                  for kind in (32, 33, 34, 19)))
        write_frames(self.path, packets, 'h265')
        result = camera.camera_clip(self.args)
        self.assertEqual(result['decoding']['keyframe_log_time_ns'], BASE_NS + 50_000_000)
        self.assertEqual(result['decoding']['rejected_keyframes'], 1)
        self.assertEqual(result['decoding']['waiting_for_keyframe'], 0)
        self.assertEqual(len(result['frame_times']), 4)
        camera.cleanup_camera(result)

    def test_failure_and_output_limits_remove_all_files(self):
        with patch.object(camera, 'MAX_BYTES', 100):
            for method in (camera.camera_frames, camera.camera_clip):
                with self.assertRaisesRegex(AnalysisError, 'exceeds? 20 MiB'):
                    method(self.args)
                self.assert_clean()
        with self.assertRaisesRegex(AnalysisError, 'No decodable'):
            camera.camera_frames(dict(self.args, start=f'{BASE_SECONDS + 2}', end=f'{BASE_SECONDS + 3}'))
        self.assert_clean()

    def test_cleanup_on_acknowledgement_and_termination(self):
        command = [sys.executable, '-B', str(CLI), 'camera-frames', str(self.path),
                   '--start', self.args['start'], '--end', self.args['end'], '--hold']
        for cancel in (False, True):
            with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                  text=True, env={**os.environ, 'TMPDIR': str(self.root)}) as process:
                lines = []
                while (line := process.stdout.readline()):
                    lines.append(line)
                    if line == '}\n':
                        break
                result = json.loads(''.join(lines))
                self.assertTrue(Path(result['artifacts'][0]['path']).is_file())
                if cancel:
                    process.terminate()
                _, stderr = process.communicate(input=None if cancel else 'read\n', timeout=10)
                self.assertEqual(process.returncode, 130 if cancel else 0, stderr)
                self.assert_clean()

    def test_recovers_abandoned_active_and_expired_exports(self):
        prior = camera._lease_root() / ('a' * 32)
        prior.mkdir()
        (prior / 'lease.json').write_text(json.dumps({'state': 'active', 'pid': 1234, 'created': 0}))
        exported = prior.with_name('b' * 32)
        exported.mkdir()
        (exported / 'lease.json').write_text(json.dumps({'state': 'released_to_consumer', 'pid': 1234, 'created': 0}))
        with patch.object(camera, '_owner_running', return_value=False):
            camera._prune(prior.parent)
        self.assert_clean()
