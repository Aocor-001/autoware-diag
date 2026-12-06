"""Exercise local map review and the Git checks with synthetic data only."""
from contextlib import redirect_stdout
from io import StringIO
import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from mcap_ros2.writer import Writer

from autoware_diag import map_review as review
from autoware_diag.errors import AnalysisError
from test_traffic_review import GEOMETRY, HEADER

REPO = Path(__file__).resolve().parents[1]
BASE = 1_800_000_000


def _write_osm(path):
    points = ((0, -2), (10, -2), (10, 2), (0, 2), (12, -2), (12, 2),
              (0, 4), (10, 4), (0, 6), (10, 6), (5, -1), (5, 1), (5, 2.5), (5, 3.5))
    nodes = ''.join(f'<node id="{i}"><tag k="local_x" v="{x}"/><tag k="local_y" v="{y}"/>'
                    f'<tag k="ele" v="{3.5 if i >= 13 else 0}"/></node>'
                    for i, (x, y) in enumerate(points, 1))
    path.write_text(f'''<osm>{nodes}
<way id="1"><nd ref="1"/><nd ref="2"/><tag k="subtype" v="solid"/></way>
<way id="2"><nd ref="3"/><nd ref="4"/><tag k="subtype" v="dashed"/></way>
<way id="6"><nd ref="2"/><nd ref="5"/><tag k="subtype" v="solid_dashed"/></way>
<way id="7"><nd ref="3"/><nd ref="6"/></way>
<way id="8"><nd ref="7"/><nd ref="8"/></way>
<way id="9"><nd ref="9"/><nd ref="10"/></way>
<relation id="10"><member type="way" ref="1" role="right"/><member type="way" ref="2" role="left"/>
<member type="relation" ref="private-light-rule" role="regulatory_element"/>
<tag k="type" v="lanelet"/><tag k="subtype" v="road"/><tag k="high_priority" v="1"/></relation>
<relation id="11"><member type="way" ref="6" role="right"/><member type="way" ref="7" role="left"/>
<tag k="type" v="lanelet"/><tag k="subtype" v="crosswalk"/><tag k="high_priority" v="0"/></relation>
<relation id="12"><member type="way" ref="2" role="right"/><member type="way" ref="8" role="left"/>
<tag k="type" v="lanelet"/><tag k="subtype" v="walkway"/></relation>
<relation id="13"><member type="way" ref="8" role="right"/><member type="way" ref="9" role="left"/>
<tag k="type" v="lanelet"/><tag k="subtype" v="bicycle_lane"/></relation>
<way id="3"><nd ref="1"/><nd ref="2"/><nd ref="3"/>
<tag k="type" v="two_wheeler_parking_area"/><tag k="area" v="yes"/></way>
<way id="4"><nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="1"/>
<tag k="type" v="two-wheeler-praking-area"/></way>
<way id="5"><nd ref="1"/><nd ref="2"/><nd ref="99"/>
<tag k="type" v="two_wheeler_parking_area"/></way>
<way id="14"><nd ref="5"/><nd ref="6"/><tag k="type" v="station"/></way>
<way id="private-stop-line"><nd ref="11"/><nd ref="12"/><tag k="type" v="stop_line"/></way>
<way id="private-light-body"><nd ref="13"/><nd ref="14"/>
<tag k="type" v="traffic_light"/><tag k="height" v="1.2"/></way>
<relation id="private-light-rule"><tag k="type" v="regulatory_element"/><tag k="subtype" v="traffic_light"/>
<member type="way" ref="private-light-body" role="refers"/>
<member type="way" ref="private-stop-line" role="ref_line"/></relation>
<relation id="unlinked-signal"><tag k="type" v="regulatory_element"/><tag k="subtype" v="traffic_light"/>
<member type="way" ref="private-light-body" role="refers"/>
<member type="way" ref="missing-line" role="ref_line"/></relation>
</osm>''')

def _write_bag(path):
    def header(frame):
        return {'frame_id': frame, 'stamp': {'sec': BASE}}

    def pose(x, y):
        return {'position': {'x': x, 'y': y}, 'orientation': {'w': 1.}}

    with path.open('wb') as stream:
        writer = Writer(stream)
        odom = writer.register_msgdef('fixture/msg/Odom', '''fixture/Header header
fixture/WithCovariance pose
===
MSG: fixture/WithCovariance
fixture/Pose pose
''' + HEADER + GEOMETRY)
        path_type = writer.register_msgdef('fixture/msg/Path', 'fixture/Header header\nfixture/Pose[] discarded\n'
                                           'fixture/PathPoint[] points\n===\nMSG: fixture/PathPoint\n'
                                           'fixture/Pose pose\n' + HEADER + GEOMETRY)
        for ms, x, frame in ((0, -2., 'map'), (100, 0., 'map'), (200, 9., 'odom'), (300, 11., 'map')):
            timestamp = BASE * 10**9 + ms * 10**6
            writer.write_message(review.LOC, odom, {'header': header(frame), 'pose': {'pose': pose(x, 0.)}},
                                 timestamp, timestamp)
        timestamp = BASE * 10**9 + 100_000_000
        writer.write_message(review.TRAJECTORY, path_type, {'header': header('map'),
                             'points': [{'pose': pose(0., 0.)}, {'pose': pose(10., 0.)}]}, timestamp, timestamp)
        writer.finish()


class TestLocalMapReview(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.maps = self.root / 'map'
        self.maps.mkdir()
        (self.maps / 'sub').mkdir()
        self.selected = self.maps / 'sub' / 'synthetic.osm'
        _write_osm(self.selected)
        bag = self.root / 'recording.mcap'
        _write_bag(bag)
        self.args = {'file_path': str(bag), 'map_file': 'sub/synthetic.osm', 'timestamp': f'{BASE}.1'}
        patcher = patch.object(review, 'MAP_DIR', self.maps)
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_cli_checks_coverage_without_exporting_map_data(self):
        stdout = StringIO()
        argv = ['autoware_diag.py', 'map-review', self.args['file_path'], '--map-file', self.args['map_file'],
                '--timestamp', self.args['timestamp'], '--confirm-map-alignment']
        with patch.object(sys, 'argv', argv), redirect_stdout(stdout):
            with self.assertRaises(SystemExit) as exit_context:
                runpy.run_path(str(REPO / 'scripts/autoware_diag.py'), run_name='__main__')
        self.assertEqual(exit_context.exception.code, 0)
        result = json.loads(stdout.getvalue())
        self.assertNotIn('synthetic.osm', stdout.getvalue())
        self.assertNotIn('private-', stdout.getvalue())
        features = result['map_features']
        self.assertEqual(features['lanelets'], {'road': 1, 'crosswalk': 1, 'walkway': 1, 'bicycle_lane': 1})
        self.assertEqual(features['motor_vehicle_lanelets'], 1)
        self.assertEqual(features['high_priority_lanelets'], 1)
        self.assertEqual(features['two_wheeler_parking_areas'], 2)
        self.assertEqual(features['unusable_two_wheeler_parking_areas'], 1)
        self.assertEqual(features['stations'], 1)
        self.assertEqual(features['stop_lines'], 1)
        self.assertEqual(features['traffic_light_bodies'], 1)
        self.assertEqual(features['traffic_light_bodies_with_elevation_and_height'], 1)
        self.assertEqual(features['traffic_light_rules'], 2)
        self.assertEqual(features['traffic_light_rules_with_light_and_stop_line'], 1)
        self.assertEqual(features['lanelets_with_traffic_light_rules'], 1)
        self.assertEqual(features['nodes_with_elevation'], 14)
        for style in ('solid', 'dashed', 'solid_dashed'):
            self.assertEqual(features['lanelet_boundary_markings'][style], 1)
        self.assertEqual(features['lanelet_boundary_markings']['other'], 3)
        coverage = result['ego_2d_reference_point_coverage']
        self.assertEqual((coverage['inside_samples'], coverage['outside_samples']), (2, 1))
        self.assertEqual([event['inside'] for event in coverage['transitions']], [True])
        motor = result['ego_2d_motor_vehicle_lanelet_coverage']
        self.assertEqual((motor['inside_samples'], motor['outside_samples']), (1, 2))
        self.assertEqual([event['inside'] for event in motor['transitions']], [True, False])
        context = result['ego_lanelet_context']
        self.assertEqual(context['candidate_lanelet_subtypes'], {'road': 1})
        self.assertEqual(context['linked_traffic_light_bodies'], 1)
        self.assertEqual(context['linked_stop_lines'], 1)
        self.assertEqual(result['topic_coverage'][review.LOC]['frame_mismatch'], 1)
        self.assertEqual(result['topic_coverage'][review.TRAJECTORY]['nearest_sample']['point_count'], 2)
        self.assertFalse((self.maps / '.autoware-diag').exists())

    def _assert_bag_only(self, result, status):
        self.assertEqual(result['map_status'], status)
        self.assertEqual(result['ego_2d_reference_point_coverage'], {'status': f'map_{status}'})
        self.assertEqual(result['ego_2d_motor_vehicle_lanelet_coverage'], {'status': f'map_{status}'})
        self.assertNotIn('ego_lanelet_context', result)
        self.assertEqual(result['plot_status'], f'map_{status}')
        self.assertNotIn('local_plot', result)
        self.assertIsNone(result['coordinate_source'])
        self.assertEqual(result['ego_pose_samples'], 3)
        self.assertEqual(result['topic_coverage'][review.TRAJECTORY]['nearest_sample']['point_count'], 2)
        self.assertFalse((self.maps / '.autoware-diag').exists())

    def test_cli_defaults_to_bag_only_without_looking_for_maps(self):
        stdout = StringIO()
        argv = ['autoware_diag.py', 'map-review', self.args['file_path'],
                '--timestamp', self.args['timestamp'], '--plot']
        with patch.object(sys, 'argv', argv), redirect_stdout(stdout), patch.object(review, '_selected_map') as select:
            with self.assertRaises(SystemExit) as exit_context:
                runpy.run_path(str(REPO / 'scripts/autoware_diag.py'), run_name='__main__')
        self.assertEqual(exit_context.exception.code, 0)
        select.assert_not_called()
        self._assert_bag_only(json.loads(stdout.getvalue()), 'not_requested')

    def test_alignment_confirmation_required_for_geometry(self):
        self._assert_bag_only(review.map_review({**self.args, 'plot': True}), 'alignment_unverified')

    def test_missing_selected_map_keeps_recording_evidence(self):
        result = review.map_review({**self.args, 'map_file': 'not-found.osm',
                                    'confirm_map_alignment': True, 'plot': True})
        self._assert_bag_only(result, 'unavailable')
        self.assertNotIn('not-found.osm', json.dumps(result))

    def test_private_output_and_input_paths_reject_symlinks(self):
        outside = self.root / 'outside.osm'
        _write_osm(outside)
        (self.maps / 'link.osm').symlink_to(outside)
        for name in (str(outside), '../outside.osm', 'link.osm'):
            with self.subTest(name=name), self.assertRaises(AnalysisError):
                review.map_review({**self.args, 'map_file': name})
        (self.maps / '.autoware-diag').symlink_to(self.root, target_is_directory=True)
        with self.assertRaises(AnalysisError):
            review._save_private_plot(None)

    def test_plot_stays_in_ignored_directory(self):
        try:
            from PIL import Image
        except ImportError:
            self.skipTest('Pillow is optional')
        result = review.map_review({**self.args, 'plot': True, 'confirm_map_alignment': True})
        image_path = self.root / result['local_plot']
        self.assertEqual(image_path.parent, self.maps / '.autoware-diag')
        self.assertEqual(image_path.stat().st_mode & 0o777, 0o600)
        with Image.open(image_path) as image:
            self.assertEqual(image.format, 'PNG')
            colors = {color for _, color in image.getcolors(maxcolors=4096)}
            self.assertIn((255, 228, 166), colors)  # High-priority lane fill
            self.assertIn((189, 230, 233), colors)  # Two-wheeler parking area fill
            for color in ((230, 212, 238), (215, 234, 217), (204, 233, 252),
                          (49, 107, 74), (160, 57, 90), (99, 57, 144)):
                self.assertIn(color, colors)
            # Sample along the dashed boundary over a span free of the other layers.
            scale = 679 / 80
            y = 86 + int((40 - 2) * scale)
            dashed = (82, 101, 121)
            pixels = [image.getpixel((x, y)) for x in range(24 + 395, 24 + 415)]
            self.assertIn(dashed, pixels)
            self.assertTrue(any(pixel != dashed for pixel in pixels))

    def test_missing_coordinate_tags_do_not_fall_back_to_wrong_projection(self):
        self.selected.write_text(self.selected.read_text().replace('local_x', 'unknown_x', 1))
        result = review.map_review({**self.args, 'confirm_map_alignment': True, 'plot': True})
        self._assert_bag_only(result, 'unavailable')
        self.assertIn('local_x/local_y', result['map_detail'])


class TestMapGitProtection(unittest.TestCase):
    def test_ignored_files_and_hook_checks(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            env = {**os.environ, 'GIT_CONFIG_NOSYSTEM': '1', 'GIT_CONFIG_GLOBAL': os.devnull}

            def git(*args, check=True):
                return subprocess.run(['git', *args], cwd=root, env=env, check=check, capture_output=True, text=True)

            git('init', '-q')
            git('config', 'user.email', 'test@example.invalid')
            git('config', 'user.name', 'Local fixture')
            (root / '.gitignore').write_bytes((REPO / '.gitignore').read_bytes())
            git('add', '.gitignore')
            git('commit', '-qm', 'Ignore local maps')
            clean_oid = git('rev-parse', 'HEAD').stdout.strip()
            (root / 'map').mkdir()
            (root / 'map' / 'fixture.osm').touch()
            git('check-ignore', 'map/fixture.osm')
            git('config', 'core.hooksPath', str(REPO / 'scripts/git-hooks'))
            git('add', '-f', 'map/fixture.osm')
            blocked = git('commit', '-qm', 'Block this commit', check=False)
            self.assertEqual(blocked.returncode, 1)
            self.assertNotIn('fixture.osm', blocked.stderr)
            git('commit', '-qm', 'Create synthetic private history', '--no-verify')
            git('rm', '-q', '--cached', 'map/fixture.osm')
            git('commit', '-qm', 'Delete synthetic map from tip')
            unsafe_oid = git('rev-parse', 'HEAD').stdout.strip()
            for oid, expected in ((clean_oid, 0), (unsafe_oid, 1)):
                result = subprocess.run([str(REPO / 'scripts/git-hooks/pre-push')], cwd=root, env=env,
                                        input=f'refs/heads/test {oid} refs/heads/test {"0"*len(oid)}\n',
                                        text=True, capture_output=True)
                self.assertEqual(result.returncode, expected, result.stderr)
                self.assertNotIn('fixture.osm', result.stderr)
