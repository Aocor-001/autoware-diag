from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from mcap_ros2.writer import Writer

from autoware_diag.sensor_timing import (FUSED_LIDAR, TRACK, Sample, _flickers, _pair, _summarize,
                                         sensor_timing)
from test_camera import BASE_NS, BASE_SECONDS, Image, av, write_frames

CAMERA = '/electronic_rearview_mirror/front_3mm/camera_compressed_image'
TARGET = '5eb695b8-ac1a-d26b-69aa-a06f54732b04'
MS = 10**6
HEADER = '''
===
MSG: fixture/Header
fixture/Time stamp
string frame_id
===
MSG: fixture/Time
int32 sec
uint32 nanosec
'''


def write_timing_fixture(path):
    with path.open('wb') as fp:
        writer = Writer(fp)
        cloud = writer.register_msgdef('fixture/msg/CompressedPointCloud2', 'fixture/Header header\n'+HEADER)
        camera = writer.register_msgdef('fixture/msg/CompressedImage', 'fixture/Header header\n'+HEADER)
        tracker = writer.register_msgdef('fixture/msg/TrackedObjects', '''fixture/Header header
fixture/Object[] objects
===
MSG: fixture/Object
fixture/UUID object_id
===
MSG: fixture/UUID
uint8[16] uuid
''' + HEADER)

        def put(topic, schema, stamp_ms, log_ms, **extra):
            stamp = {'sec': BASE_SECONDS, 'nanosec': stamp_ms * MS}
            payload = dict(header={'stamp': stamp, 'frame_id': 'base_link'}, **extra)
            writer.write_message(topic, schema, payload, BASE_NS+log_ms*MS, BASE_NS+log_ms*MS)

        tracked = {'object_id': {'uuid': bytes.fromhex(TARGET.replace('-', ''))}}
        for i in range(8):
            stamp = i * 100
            if i != 4:
                put(FUSED_LIDAR, cloud, stamp, stamp+40)
            # The compressed camera stamps stay regular while one packet is delayed.
            put(CAMERA, camera, stamp, stamp+(125 if i == 2 else 35))
            put(TRACK, tracker, stamp+1, stamp+45, objects=[] if i == 4 else [tracked])
        writer.finish()


class SensorTimingTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / 'timing.mcap'

    def test_bag_separates_acquisition_gaps_and_recording_jitter(self):
        write_timing_fixture(self.path)
        report = sensor_timing({'file_path': str(self.path), 'object_uuid': TARGET})
        lidar = report['streams'][FUSED_LIDAR]
        self.assertEqual(lidar['event_counts']['header_interval_gap'], 1)
        self.assertEqual(lidar['events']['rows'][0]['estimated_unobserved_header_slots'], 1)
        camera = report['streams'][CAMERA]
        self.assertNotIn('header_interval_gap', camera['event_counts'])
        self.assertEqual(camera['event_counts']['regular_header_interval_across_log_gap'], 1)
        self.assertEqual(camera['log_minus_header']['max_ms'], 125.)
        self.assertEqual(camera['log_equals_publish_messages'], 8)
        self.assertEqual(report['header_alignment']['reference_topic'], FUSED_LIDAR)
        changes = report['perception_availability_changes'][TRACK]['target_or_roi_interruptions']
        event, = changes['rows']
        self.assertEqual(event['first_absent']['log_time_ns'], BASE_NS+445*MS)
        self.assertEqual(event['absent_decoded_messages'], 1)
        self.assertEqual(event['nearby_sensor_timing']['rows'][0]['topic'], FUSED_LIDAR)

    def test_invalid_or_undecodable_samples_do_not_become_flicker_events(self):
        before = Sample(100, 100, 100, 0, True, 1, True)
        missing = Sample(200, 200, None, 0, False)
        after = Sample(300, 300, 300, 0, True, 1, True)
        summary, events = _summarize([before, missing, after], 100)
        self.assertEqual(summary['header_intervals']['samples'], 0)
        self.assertEqual(events, [])
        self.assertEqual(_flickers([before, missing, after], {}, 'target_present')['rows'], [])

    def test_duplicate_and_rollback_have_distinct_timestamps(self):
        rows = [Sample(ms*MS, ms*MS, stamp*MS, 0, True) for ms, stamp in [(100, 90), (200, 90), (300, 70)]]
        summary, events = _summarize(rows, 100*MS)
        self.assertEqual(summary['event_counts'], {'duplicate_header_stamp': 1, 'header_stamp_rollback': 1})
        self.assertEqual(events[1]['after']['header_stamp_ns'], 70*MS)

    def test_alignment_does_not_pair_one_scan_multiple_times(self):
        reference = [Sample(t*MS, t*MS, t*MS, 0, True) for t in (100, 200, 300)]
        other = [Sample(100*MS, 100*MS, 100*MS, 0, True)]
        result = _pair(reference, other)
        self.assertEqual(result['exact_stamp_matches'], 1)
        self.assertEqual(result['unmatched_reference_stamps'], 2)

    @unittest.skipIf(av is None, 'optional camera dependencies unavailable')
    def test_recorded_camera_packet_with_bad_jpeg(self):
        with BytesIO() as stream:
            Image.new('RGB', (16, 16), 'red').save(stream, format='JPEG')
            jpeg = stream.getvalue()
        write_frames(self.path, [jpeg, b'invalid JPEG', jpeg], 'jpeg')
        report = sensor_timing(dict(file_path=str(self.path), camera='front_3mm', decode_camera=True))
        self.assertEqual(report['streams'][CAMERA]['messages'], 3)
        self.assertEqual(report['camera_codec_check']['decode_failures'], 1)
        self.assertEqual(report['camera_codec_check']['usable_frames'], 2)
        self.assertNotIn('lease_id', report)
