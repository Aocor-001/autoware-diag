"""Windowed module regressions with an offline ROS 2 fixture."""
from types import SimpleNamespace
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from mcap.writer import Writer as RawWriter
from mcap_ros2.writer import Writer

from autoware_diag.errors import AnalysisError
from autoware_diag.specialty import BEV, DIAGNOSTICS, OBSTACLE, PREDICT, RSS, TRACK, TRAJECTORY, _objects, analyze_module
from test_cli import AEB_DEFINITION, BASE_NS, BASE_SECONDS, DIAGNOSTICS_DEFINITION, LOG_DEFINITION

GNSS = '/sensing/gnss/fix'
BRAKE = '/pix_robobus/va_brake_sta_fb'
SHADOW = '/pix/AebInfoShadow'
UUID = '5eb695b8-ac1a-d26b-69aa-a06f54732b04'


def fixture(path, include_prediction=False):
    with path.open('wb') as file:
        writer = Writer(file)
        schemas = {
            GNSS: ('fixture/msg/Gnss', 'float64 longitude\n'),
            RSS: ('fixture/msg/Rss', 'float32 data\n'),
            SHADOW: ('aeb_interfaces/msg/AebInfoShadow', AEB_DEFINITION),
            BRAKE: ('fixture/msg/Brake', 'uint8 vcu_brake_life\nbool vcu_chassis_brake_communication_lost\n'),
            '/rosout': ('rcl_interfaces/msg/Log', LOG_DEFINITION),
            DIAGNOSTICS: ('diagnostic_msgs/msg/DiagnosticArray', DIAGNOSTICS_DEFINITION),
            TRAJECTORY: ('fixture/msg/Trajectory', 'fixture/Point[] points\n' +
                '===\nMSG: fixture/Point\nfloat32 longitudinal_velocity_mps\n'),
            TRACK: ('fixture/msg/TrackedObjects', 'builtin_interfaces/Time stamp\nfixture/TrackedObject[] objects\n' +
                '===\nMSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n' +
                '===\nMSG: fixture/TrackedObject\nfixture/ObjectId object_id\n' +
                'fixture/Kinematics kinematics\nfixture/Classification[] classification\n' +
                '===\nMSG: fixture/ObjectId\nuint8[16] uuid\n' +
                '===\nMSG: fixture/Kinematics\nfixture/Twist twist_with_covariance\n' +
                '===\nMSG: fixture/Twist\nfixture/Velocity twist\n' +
                '===\nMSG: fixture/Velocity\nfixture/Vector linear\n' +
                '===\nMSG: fixture/Vector\nfloat64 x\nfloat64 y\nfloat64 z\n' +
                '===\nMSG: fixture/Classification\nuint8 label\nfloat32 probability\n'),
        }
        if include_prediction:
            schemas[PREDICT] = ('fixture/msg/PredictedObjects',
                                schemas[TRACK][1].replace('twist_with_covariance', 'initial_twist_with_covariance'))
        schema_ids = {topic: writer.register_msgdef(*schema) for topic, schema in schemas.items()}
        for offset in range(3):
            stamp = {'sec': BASE_SECONDS, 'nanosec': offset}
            # Older ROS 2 writers resolve attributes before dictionary keys.
            current_status = SimpleNamespace(
                level=(0, 2, 0)[offset], name='localization: ekf_localizer',
                message='pose not updated' if offset == 1 else 'OK', hardware_id='fixture',
                values=[{'key': 'pose_no_update_count', 'value': str(100 if offset == 1 else 0)}],
            )
            tracked = {'object_id': {'uuid': list(bytes.fromhex(UUID.replace('-', '')))},
                       'kinematics': {'twist_with_covariance': {'twist': {'linear': {'x': (6., 0., 8.)[offset]}}}},
                       'classification': [{'label': 5, 'probability': 1.0}]}
            topic_data = {
                DIAGNOSTICS: {'header': {'stamp': stamp, 'frame_id': ''}, 'status': [current_status]},
                '/rosout': {'stamp': stamp, 'level': 30, 'name': 'planner', 'msg': 'no current lanelet found',
                            'file': '', 'function': '', 'line': 0},
                BRAKE: {'vcu_brake_life': offset, 'vcu_chassis_brake_communication_lost': offset == 1},
                SHADOW: {'aeb_status': 1, 'fcw_status': 1, 'aeb_req_filter': int(offset == 2), 'fcw_req_filter': 0,
                         'aeb_req_no_filter': int(offset >= 1), 'fcw_req_no_filter': 0},
                RSS: {'data': 9.82},
                TRAJECTORY: {'points': [{'longitudinal_velocity_mps': 2.0}, {'longitudinal_velocity_mps': 0.0}]},
                TRACK: {'stamp': stamp, 'objects': [tracked]},
            }
            if include_prediction:
                topic_data[PREDICT] = {'stamp': stamp, 'objects': [dict(tracked, kinematics={
                    'initial_twist_with_covariance': tracked['kinematics']['twist_with_covariance']})]}
            if not offset:
                topic_data[GNSS] = {'longitude': 106.0}
            for topic, data in topic_data.items():
                writer.write_message(topic, schema_ids[topic], data, BASE_NS + offset * 10, BASE_NS + 100)
        writer.finish()


class ModuleTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / 'module.mcap'
        fixture(self.path)

    def run_module(self, module, **kwargs):
        return analyze_module({'file_path': str(self.path), 'module': module,
                               'start': f'{BASE_SECONDS}.000000000', 'end': f'{BASE_SECONDS}.000000020', **kwargs})

    def test_localization_and_system_recovery(self):
        for module in ('localization', 'system'):
            result = self.run_module(module, max_samples=1)
            self.assertEqual(result['diagnostic_level_counts']['localization: ekf_localizer'], {0: 2, 2: 1})
            self.assertEqual(result['events']['rows'][-1]['event'], 'observed_recovery')
            self.assertEqual(result['events']['rows'][-1]['log_time_ns'], BASE_NS + 20)
        result = self.run_module('localization', start=f'{BASE_SECONDS}.000000010')
        self.assertEqual(result['coverage'][GNSS]['status'], 'not observed in this window')
        self.assertEqual(result['coverage']['/localization/kinematic_state']['status'], 'not recorded')

    def test_perception_and_prediction_uuid_filters_and_omissions(self):
        for module in ('perception', 'prediction'):
            data = self.run_module(module, object_uuid=UUID, max_samples=1)
            self.assertEqual(data['samples'][TRACK]['omitted'], 2)
            self.assertEqual(data['samples'][TRACK]['rows'][0]['publish_time_ns'], BASE_NS + 100)
            self.assertEqual(data['object_uuid'], UUID.replace('-', ''))
            self.assertEqual([event['velocity_state'] for event in data['events']['rows']], ['nonzero', 'zero', 'nonzero'])
        result = self.run_module('prediction', object_uuid='00000000-0000-0000-0000-000000000000')
        self.assertEqual(result['samples'][TRACK], {'rows': [], 'omitted': 0})
        self.assertEqual(result['coverage'][TRACK]['messages'], 3)
        self.assertEqual(result['coverage'][TRACK]['filtered_messages'], 3)
        self.assertIn({'topic': TRACK, 'status': 'no matching content in decoded messages'}, result['evidence_gaps'])
        self.assertEqual(result['coverage'][PREDICT]['status'], 'not recorded')
        with self.assertRaisesRegex(AnalysisError, 'full 128-bit'):
            self.run_module('prediction', object_uuid='5eb695b8')

    def test_bev_invalid_twist_and_prediction_path_projection(self):
        v = SimpleNamespace(x=10., y=0., z=0.)
        twist = SimpleNamespace(twist=SimpleNamespace(linear=v))
        predicted = SimpleNamespace(
            initial_twist_with_covariance=twist,
            predicted_paths=[SimpleNamespace(path=[SimpleNamespace(position=v)], confidence=0.8,
                                             time_step=SimpleNamespace(sec=0, nanosec=100))],
        )
        msg = SimpleNamespace(objects=[SimpleNamespace(classification=[], kinematics=predicted)])
        p = _objects(PREDICT, msg, None)['objects'][0]
        self.assertEqual(p['predicted_paths'][0]['point_count'], 1)
        self.assertEqual(p['predicted_paths'][0]['confidence'], 0.8)
        msg.objects[0].kinematics = SimpleNamespace(has_twist=False, twist_with_covariance=twist)
        r = _objects(BEV + 'objects', msg, UUID)
        self.assertEqual(len(r['objects']), 1)
        self.assertFalse(r['uuid_filter_applied'])
        self.assertIsNone(r['objects'][0]['twist'])

    def test_prediction_joins_uuid_on_sensor_stamp_before_sample_truncation(self):
        fixture(self.path, include_prediction=True)
        result = self.run_module('prediction', object_uuid=UUID, max_samples=2)
        pairs = result['track_prediction_pairs']
        self.assertEqual([p['header_stamp_ns'] - BASE_NS for p in pairs['rows']], [0, 2])
        self.assertEqual(pairs['omitted'], 1)
        for pair in pairs['rows']:
            self.assertEqual(pair['tracking']['twist'], pair['prediction']['twist'])

    def test_planning_control_hardware(self):
        planning = self.run_module('planning')
        self.assertEqual(planning['samples'][TRAJECTORY]['rows'][0]['data']['first_zero_velocity_index'], 1)
        self.assertIn('no current lanelet', planning['samples']['/rosout']['rows'][0]['data']['msg'])
        control = self.run_module('control')
        states = [event for event in control['events']['rows'] if event['topic'] == SHADOW]
        self.assertEqual([state['data']['aeb_req_filter'] for state in states], [0, 0, 1])
        self.assertEqual(control['coverage'][OBSTACLE]['status'], 'not recorded')
        hardware = self.run_module('hardware')
        self.assertEqual(hardware['life_counters'][0]['changes'], 2)
        self.assertEqual(hardware['coverage'][BRAKE]['max_observed_gap_ms'], 0.00001)
        communication_states = [event['value'] for event in hardware['events']['rows']
                                if 'communication_lost' in event.get('field', '')]
        self.assertEqual(communication_states, [False, True, False])

    def test_empty_channel_and_decode_failure_are_distinct(self):
        with self.path.open('wb') as out:
            writer = RawWriter(out)
            writer.start()
            writer.register_channel('/rosout', 'cdr', 0)
            valid = writer.register_channel(DIAGNOSTICS, 'unknown', 0)
            writer.add_message(valid, BASE_NS + 10, b'not decodable', BASE_NS + 10)
            writer.finish()
        data = self.run_module('system')
        self.assertEqual(data['coverage']['/rosout']['status'], 'no messages on this topic')
        self.assertEqual(data['coverage'][DIAGNOSTICS]['status'], 'content unavailable')
        with patch('autoware_diag.specialty.HAVE_ROS2', False):
            self.assertEqual(self.run_module('system')['coverage'][DIAGNOSTICS]['decode_failures'], 1)
