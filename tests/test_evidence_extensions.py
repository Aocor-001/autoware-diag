"""Regressions for Pix mode pairing, stale trajectories and recorded AEB geometry."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest

from mcap_ros2.writer import Writer

from autoware_diag import aeb_scene
from autoware_diag.modes import CHASSIS_MODE, GATE_MODE, ModeEvidence, mode_value
from autoware_diag.specialty import TRAJECTORY
from autoware_diag.trajectory import scan_trajectory
from test_cli import BASE_NS, BASE_SECONDS, CLI, TIME_DEFINITION


def vector(x=0, y=0, z=0):
    return NS(x=x, y=y, z=z)


def pose(x=0, y=0):
    return NS(position=vector(x, y), orientation=NS(x=0, y=0, z=0, w=1))


class EvidenceTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)

    def test_across_reversed_bag_input_and_split_on_gap_or_new_payload(self):
        left, right = self.root / 'left.mcap', self.root / 'right.mcap'
        for path, records in ((left, [(0, 1), (200, 1)]),
                              (right, [(400, 1), (500, 2), (1500, 2), (1700, 2)])):
            with path.open('wb') as stream:
                writer = Writer(stream)
                schema = writer.register_msgdef('fixture/msg/Trajectory',
                                                'builtin_interfaces/Time stamp\nuint8 data\n' + TIME_DEFINITION)
                for offset, value in records:
                    writer.write_message(TRAJECTORY, schema, {'stamp': {'sec': BASE_SECONDS - 1}, 'data': value},
                                         BASE_NS + offset * 1_000_000, BASE_NS)
                writer.finish()
        result = scan_trajectory({'file_paths': [right, left], 'min_duration': 0.19})
        runs = result['unchanged_payload_runs']['rows']
        self.assertEqual([run['duration_seconds'] for run in runs], [0.4, 0.2])
        self.assertEqual(runs[0]['messages_by_file'], {str(left.resolve()): 2, str(right.resolve()): 1})
        self.assertEqual(runs[0]['header_age_at_end_seconds'], 1.4)

    def test_pix_modes_in_both_cli_entries(self):
        path = self.root / 'mode.mcap'
        with path.open('wb') as stream:
            writer = Writer(stream)
            chassis = writer.register_msgdef('fixture/msg/ControlMode', 'uint8 AUTONOMOUS=1\nuint8 MANUAL=4\nuint8 mode\n')
            gate = writer.register_msgdef('fixture/msg/GateMode', 'uint8 AUTO=0\nuint8 MANUAL=1\nuint8 data\n')
            for milliseconds, chassis_mode, gate_mode in ((10, 1, 0), (100, 4, 0), (200, 4, 1)):
                instant = BASE_NS + milliseconds * 1_000_000
                writer.write_message(CHASSIS_MODE, chassis, {'mode': chassis_mode}, instant, instant)
                writer.write_message(GATE_MODE, gate, {'data': gate_mode}, instant + 1, instant + 1)
            writer.finish()
        for command in ('incident', 'module'):
            suffix = ['--module', 'control'] if command == 'module' else []
            result = json.loads(subprocess.check_output([sys.executable, str(CLI), command, str(path),
                                '--timestamp', f'{BASE_SECONDS}.15', '--window-seconds', '0.15', *suffix]))
            modes = result['pix_control_mode']
            self.assertEqual([row['state'] for row in modes['rows']],
                             ['AUTONOMOUS', 'MANUAL_TAKEOVER_WITH_AUTO_GATE', 'MANUAL'])
            self.assertEqual(modes['at_timestamp']['state'], 'MANUAL_TAKEOVER_WITH_AUTO_GATE')
            self.assertEqual(modes['rows'][0]['event'], 'initial_state')

    def test_external_and_expired_pairs(self):
        evidence = ModeEvidence()
        external = mode_value(GATE_MODE, {'data': 1}, NS(data=b'uint8 EXTERNAL=1\nuint8 data'))
        self.assertEqual(external['label'], 'EXTERNAL')
        self.assertIsNone(evidence.add(CHASSIS_MODE, {'label': 'MANUAL'}, BASE_NS))
        self.assertEqual(evidence.add(GATE_MODE, external, BASE_NS + 100)['state'], 'UNRESOLVED')
        self.assertEqual(evidence.snapshot(BASE_NS + 300_000_000)['state'], 'INSUFFICIENT_EVIDENCE')

    def test_marker_actions_pose_and_frame_filters(self):
        def marker(ns, *, action=0, kind=4, frame='base_link'):
            return NS(ns=ns, id=0, action=action, type=kind, pose=pose(2, 3), points=[vector(1), vector(2)],
                      header=NS(frame_id=frame, stamp=NS(sec=BASE_SECONDS, nanosec=0)))

        layers, omitted = aeb_scene._marker_layers(NS(markers=[marker('imu_path'), marker('imu_path', action=2),
            marker('imu_polygon', frame='map'), marker('hulls', kind=5), marker('collision_point', kind=2)]))
        self.assertEqual([layer['namespace'] for layer in layers], ['hulls', 'collision_point'])
        self.assertEqual(layers[0]['points_m'], [(3.0, 3.0, 0.0), (4.0, 3.0, 0.0)])
        self.assertEqual(omitted, {'unsupported_frame': 1})

    def test_prediction_box_transformed_to_ego(self):
        identifier = '11' * 16
        target = NS(object_id=NS(uuid=bytes.fromhex(identifier)), shape=NS(type=0, dimensions=vector(4, 2, 1)),
                    kinematics=NS(initial_pose_with_covariance=NS(pose=pose(13, 21))))
        prediction = NS(objects=[target], header=NS(frame_id='map'))
        ego = NS(pose=NS(pose=pose(10, 20)))
        points = aeb_scene._target_geometry(prediction, identifier, ego)
        self.assertEqual(points, [(5., 2., 0.), (1., 2., 0.), (1., 0., 0.), (5., 0., 0.), (5., 2., 0.)])
