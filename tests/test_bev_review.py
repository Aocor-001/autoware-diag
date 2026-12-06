from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from mcap_ros2.writer import Writer

from autoware_diag import bev_review as review
from autoware_diag.errors import AnalysisError, INTERNAL_ERROR


SECONDS = 1_796_441_000
NS = SECONDS * 10**9
UUID = '5eb695b8-ac1a-d26b-69aa-a06f54732b04'
BEV_RAW, BEV_VALIDATED, TRACK, PREDICT = review.OBJECT_TOPICS
STOP_WALL = review.MOTION_PLANNER + 'virtual_wall/stop'
AVOID_WALL = review.STATIC_PLANNER + 'virtual_wall/static_obstacle_avoidance'
VALIDATOR_WALL = '/planning/planning_validator/virtual_wall'
DEFINITIONS = '''
===
MSG: fixture/Header
fixture/Stamp stamp
string frame_id
===
MSG: fixture/Stamp
int32 sec
uint32 nanosec
===
MSG: fixture/Kinematics
fixture/PoseCov pose_with_covariance
bool has_twist
bool is_stationary
===
MSG: fixture/PoseCov
fixture/Pose pose
===
MSG: fixture/Pose
fixture/Vector position
===
MSG: fixture/Vector
float64 x
float64 y
float64 z
===
MSG: fixture/ObjectClassification
uint8 ROBOBUS=33 # A Pix-specific enum in this synthetic recording.
uint8 TRAILER=4
uint8 label
float32 probability
===
MSG: fixture/UUID
uint8[16] uuid
'''


def write_fixture(path):
    def header(stamp):
        return {'stamp': {'sec': SECONDS, 'nanosec': stamp}, 'frame_id': 'base_link'}

    def objects(klass, stamp, *, tracking=False, x=8.0):
        obj = {'classification': [{'label': klass, 'probability': 0.75}],
               'kinematics': {'pose_with_covariance': {'pose': {'position': {'x': x, 'y': 1.0, 'z': 0.0}}}}}
        if tracking:
            obj['object_id'] = {'uuid': bytes.fromhex(UUID.replace('-', ''))}
            obj['kinematics']['is_stationary'] = False
        return {'header': header(stamp), 'objects': [obj]}

    definition = 'fixture/Header header\nfixture/Object[] objects\n===\nMSG: fixture/Object\n'
    fields = 'fixture/Kinematics kinematics\nfixture/ObjectClassification[] classification\n'
    with path.open('wb') as fp:
        writer = Writer(fp)
        raw_schema = writer.register_msgdef('fixture/msg/DetectedObjects', definition + fields +
            DEFINITIONS.replace('bool is_stationary\n', ''))
        track_schema = writer.register_msgdef('fixture/msg/TrackedObjects', definition + 'fixture/UUID object_id\n' +
            fields + DEFINITIONS)
        markers = writer.register_msgdef('fixture/msg/MarkerArray',
            'fixture/Marker[] markers\n===\nMSG: fixture/Marker\nfixture/Header header\nfixture/Pose pose\n'
            'string ns\nint32 id\nint32 action\nint32 type\nstring text\n' + DEFINITIONS)

        def put(topic, schema, data, logged):
            writer.write_message(topic, schema, data, NS + logged, NS + logged)

        put(BEV_RAW, raw_schema, objects(33, 100_000_000), 300_000_000)
        put(BEV_RAW, raw_schema, objects(4, 310_000_000, x=24.0), 310_000_000)
        put(BEV_VALIDATED, raw_schema, objects(33, 110_000_000), 320_000_000)
        put(TRACK, track_schema, objects(4, 112_000_000, tracking=True), 340_000_000)
        marker = {'header': header(100_000_000), 'ns': 'wall', 'id': 4, 'action': 0, 'type': 9,
                  'text': 'INVALID PLANNING'}
        put(VALIDATOR_WALL, markers, {'markers': [marker]}, 325_000_000)
        put(STOP_WALL, markers, {'markers': [dict(marker, action=2, text='')]}, 330_000_000)
        put(AVOID_WALL, markers, {'markers': []}, 335_000_000)
        writer.finish()


class BevReviewTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / 'evidence.mcap'
        write_fixture(self.path)
        self.args = {'file_path': str(self.path), 'start': f'{SECONDS}.2', 'end': f'{SECONDS}.5',
                     'frame_count': 1, 'object_uuid': UUID}

    def test_camera_clock_classes_and_motion_evidence(self):
        anchor = {'log_time_ns': NS + 311_000_000, 'frame_stamp_ns': NS + 100_000_000}
        result = review._collect(str(self.path), NS + 200_000_000, NS + 500_000_000,
                                 [anchor], UUID.replace('-', ''))
        sample = result['frames'][0]
        self.assertEqual(sample['object_time_basis'], 'header_stamp_ns')
        objects = sample['objects']
        raw, track = (objects[topic]['objects'][0] for topic in (BEV_RAW, TRACK))
        self.assertEqual(raw['classification'][0]['name'], 'ROBOBUS')
        self.assertEqual(raw['motion_flags'], {})
        self.assertIsNone(raw['twist'])
        self.assertEqual(track['classification'][0]['name'], 'TRAILER')
        self.assertEqual(track['motion_flags'], {'kinematics.is_stationary': False})
        self.assertEqual(sample['bev_candidates_for_uuid'][BEV_RAW]['candidates'][0]['distance_xy_m'], 0)
        self.assertIsNone(objects[PREDICT])
        self.assertEqual(result['topic_coverage'][PREDICT]['availability'], 'not recorded')

    def test_planner_branches_and_marker_actions(self):
        result = review.bev_review(self.args)
        planning = result['planning']
        self.assertEqual(planning[STOP_WALL]['branch'], 'obstacle_stop')
        self.assertEqual(planning[STOP_WALL]['observation_counts'], {'delete_update': 1})
        self.assertEqual(planning[AVOID_WALL]['observation_counts'], {'empty_message': 1})
        self.assertEqual(planning[VALIDATOR_WALL]['branch'], 'planning_validator')
        marker = planning[VALIDATOR_WALL]['state_examples']['rows'][0]['adds'][0]
        self.assertEqual(marker['text'], 'INVALID PLANNING')
        self.assertEqual(marker['header_stamp_ns'], NS + 100_000_000)
        self.assertEqual(result['frames'][0]['object_time_basis'], 'log_time_ns')

    def test_missing_camera_dependency_returns_json(self):
        with patch.object(review, 'camera_frames', side_effect=AnalysisError(INTERNAL_ERROR, 'No PyAV')):
            result = review.bev_review(dict(self.args, camera_frames=True))
        self.assertEqual(result['camera']['status'], 'unavailable')
        self.assertNotIn('lease_id', result)
        self.assertEqual(result['planning'][STOP_WALL]['observation_counts'], {'delete_update': 1})

    def test_cleanup_on_failure_and_cancellation(self):
        artifact = {'path': '/tmp/frame.jpg', 'bytes': 1, 'log_time_ns': NS + 320_000_000}
        media = {'artifacts': [artifact], 'lease_id': 'abc', 'camera': 'front_3mm',
                 'topic': '/camera/image', 'decoding': {}}
        with patch.object(review, 'camera_frames', return_value=media), patch.object(review, 'cleanup_camera') as clean:
            with patch.object(review, '_render_frames', side_effect=ValueError('limit')):
                result = review.bev_review(dict(self.args, camera_frames=True))
            self.assertEqual(result['camera']['status'], 'unavailable')
            clean.assert_called_once_with({'lease_id': 'abc'})
            clean.reset_mock()
            with patch.object(review, '_collect', side_effect=KeyboardInterrupt), self.assertRaises(KeyboardInterrupt):
                review.bev_review(dict(self.args, camera_frames=True))
            clean.assert_called_once_with({'lease_id': 'abc'})
