from io import BytesIO
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from mcap_ros2.writer import Writer

from autoware_diag import traffic_review as review
from autoware_diag.camera import cleanup_camera
from test_camera import DEFINITION as IMAGE_DEFINITION, TOPIC as IMAGE_TOPIC, Image, av

BASE_SECONDS = 1_796_441_000
BASE_NS = BASE_SECONDS * 10**9
CAMERA_NS = 500_000_000
ROOT = review.RECOGNITION + '/front_3mm'
FINE = ROOT + '/detection/rois'
CLASS = ROOT + '/classification/car/traffic_signals'
CAMERA_INFO = '/sensing/camera/front_3mm/camera_info'
PLANNER = '/planning/fixture_status'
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
GEOMETRY = '''
===
MSG: fixture/Pose
fixture/Point position
fixture/Quaternion orientation
===
MSG: fixture/Point
float64 x
float64 y
float64 z
===
MSG: fixture/Quaternion
float64 x
float64 y
float64 z
float64 w
'''


def fixture(path, jpeg=None):
    def hdr(frame_id='camera', stamp=CAMERA_NS):
        return {'frame_id': frame_id, 'stamp': {'sec': BASE_SECONDS, 'nanosec': stamp}}

    def point(x=0., y=0.):
        return {'x': x, 'y': y, 'z': 0.}

    def pose():
        return {'position': point(), 'orientation': {'w': 1.}}

    with path.open('wb') as fp:
        writer = Writer(fp)

        def put(topic, name, fmt, data, log_ns):
            msg = writer.register_msgdef(name, fmt)
            writer.write_message(topic, msg, data, BASE_NS + log_ns, BASE_NS + log_ns)

        put(review.VECTOR_MARKERS[0], 'fixture/msg/Markers', '''fixture/Marker[] markers
===
MSG: fixture/Marker
fixture/Header header
fixture/Pose pose
fixture/Point[] points
string ns
int32 action
int32 id
int32 type
''' + HEADER + GEOMETRY, {'markers': [{'header': hdr('map', 0), 'ns': 'stop_lines', 'id': 0,
            'action': 0, 'type': 11, 'pose': pose(), 'points': [point(4., -1.), point(4., 1.), point(4.2, 1.)]}]}, 0)
        put(CAMERA_INFO, 'fixture/msg/CameraInfo', 'fixture/Header header\nuint32 width\nuint32 height\n'+HEADER,
            {'header': hdr(), 'width': 160, 'height': 90}, 620_000_000)
        put(FINE, 'fixture/msg/TrafficLightRoiArray', '''fixture/Header header
fixture/LightRoi[] rois
===
MSG: fixture/LightRoi
int64 traffic_light_id
uint8 traffic_light_type
fixture/Roi roi
===
MSG: fixture/Roi
uint32 x_offset
uint32 y_offset
uint32 height
uint32 width
''' + HEADER, {'header': hdr(), 'rois': [{'traffic_light_id': 101, 'traffic_light_type': 0,
                  'roi': {'x_offset': 30, 'y_offset': 30, 'width': 24, 'height': 12}}]}, 635_000_000)
        put(CLASS, 'fixture/msg/TrafficLightArray', '''fixture/Header header
fixture/Signal[] signals
===
MSG: fixture/Signal
int64 traffic_light_id
uint8 traffic_light_type
fixture/Element[] elements
===
MSG: fixture/Element
uint8 color
uint8 shape
uint8 status
float64 confidence
''' + HEADER, {'header': hdr(), 'signals': [{'traffic_light_id': 101, 'traffic_light_type': 0,
                  'elements': [{'color': 1, 'shape': 5, 'status': 2, 'confidence': .94}]}]}, 642_000_000)
        put(review.TOPIC_TRAFFIC_LIGHT_FINAL, 'fixture/msg/TrafficLightGroupArray', '''fixture/Time stamp
fixture/Group[] traffic_light_groups
===
MSG: fixture/Group
int64 traffic_light_group_id
fixture/Element[] elements
===
MSG: fixture/Element
uint8 color
uint8 shape
uint8 status
float32 confidence
''' + HEADER, {'stamp': hdr()['stamp'], 'traffic_light_groups': [{'traffic_light_group_id': 901,
                    'elements': [{'color': 3, 'shape': 1, 'status': 2, 'confidence': .99}]}]}, 645_000_000)
        put(PLANNER, 'fixture/msg/PlanningStatus', 'bool traffic_light\nint64 traffic_light_group_id\n',
            {'traffic_light': True, 'traffic_light_group_id': 901}, 660_000_000)
        put(review.LOC, 'fixture/msg/Odometry', 'fixture/Header header\nfixture/PoseWithCovariance pose\n'
            '===\nMSG: fixture/PoseWithCovariance\nfixture/Pose pose\n' + HEADER + GEOMETRY,
            {'header': hdr('map'), 'pose': {'pose': pose()}}, 665_000_000)
        if jpeg is not None:
            put(IMAGE_TOPIC, 'sensor_msgs/msg/CompressedImage', IMAGE_DEFINITION,
                {'header': hdr(), 'format': 'jpeg', 'data': list(jpeg)}, 640_000_000)
        writer.finish()


class TrafficLightReviewTests(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.path = Path(temporary.name) / 'traffic.mcap'
        self.args = {'file_path': str(self.path), 'start': f'{BASE_SECONDS}.58', 'end': f'{BASE_SECONDS}.74',
                     'frame_count': 1}

    def test_message_ids_planner_field_and_latched_map_stop(self):
        fixture(self.path)
        result = review.traffic_light_review(self.args)
        sample, = result['frames']
        self.assertIs(sample['planning'][PLANNER]['traffic_light'], True)
        self.assertEqual(sample['planning'][PLANNER]['traffic_light_group_id'], 901)
        self.assertEqual(result['vector_map']['log_time_ns'], BASE_NS)
        line, = sample['nearby_map_stop_geometry']
        self.assertEqual(line['distance_xy_to_edge_m'], 4.0)
        light, = sample['perception'][CLASS]['entries']
        group, = sample['perception'][review.TOPIC_TRAFFIC_LIGHT_FINAL]['entries']
        self.assertEqual(light['traffic_light_id'], 101)
        self.assertEqual(group['traffic_light_group_id'], 901)
        self.assertEqual(group['elements'][0]['color_label'], 'GREEN')
        self.assertEqual(result['topic_coverage'][review.TRAFFIC_WALL]['availability'], 'not recorded')

    def test_pix_ros2idl_roi_pixel_order_and_truncated_input(self):
        raw = (b'\x00\x01\x00\x00' + struct.pack('<iII', BASE_SECONDS, CAMERA_NS, 4) + b'cam\x00'
               + struct.pack('<IIIII', 1, 7, 9, 12, 24) + b'\x00' * 4
               + struct.pack('<qB', 101, 0))
        frame, stamp, rois = review._roi_cdr(raw)
        self.assertEqual((frame, stamp), ('cam', BASE_NS + CAMERA_NS))
        self.assertEqual(rois, [{'light_id': 101, 'light_type': 0, 'x': 7, 'y': 9, 'width': 24, 'height': 12}])
        with self.assertRaises((ValueError, IndexError)):
            review._roi_cdr(raw[:-5])

    @unittest.skipIf(av is None, 'optional camera dependencies unavailable')
    def test_overlay_labels_correct_lamp_and_qc_dimensions(self):
        with BytesIO() as stream:
            Image.new('RGB', (160, 90), 'gray').save(stream, format='JPEG')
            fixture(self.path, stream.getvalue())
        result = review.traffic_light_review(dict(self.args, camera_frames=True))
        self.addCleanup(cleanup_camera, {'lease_id': result['lease_id']})
        sample, = result['frames']
        overlay = sample['camera_roi_overlay']
        self.assertEqual(overlay['status'], 'available')
        box, = overlay['boxes']
        self.assertEqual(box['elements'][0]['color_label'], 'RED')
        self.assertEqual(box['elements'][0]['topic'], CLASS)
        with Image.open(result['artifacts'][0]['path']) as image:
            self.assertEqual(image.size, (160, 90))
        sample['anchor']['source_width'] = 120
        self.assertEqual(review._pixel_labels(sample, result)[0], 'camera_geometry_unverified')

    def test_media_failure_keeps_planning_and_map(self):
        fixture(self.path)
        error = review.AnalysisError(review.INTERNAL_ERROR, 'Missing camera')
        with patch.object(review, 'camera_frames', side_effect=error):
            result = review.traffic_light_review(dict(self.args, camera_frames=True))
        self.assertEqual(result['camera']['status'], 'unavailable')
        self.assertEqual(result['vector_map']['primitive_count'], 1)
        self.assertIs(result['frames'][0]['planning'][PLANNER]['traffic_light'], True)
