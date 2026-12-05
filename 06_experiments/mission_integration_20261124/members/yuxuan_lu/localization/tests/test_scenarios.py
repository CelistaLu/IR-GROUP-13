"""Static integration checks against A's real assets, not detector performance."""
import tempfile
import unittest
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
from g13_localization.scenarios import load_scenario
from g13_localization.core import validate_detection

ROOT = Path(__file__).resolve().parents[1]
A = ROOT.parents[1] / 'sheng_lin/simulation'
CONFIG = ROOT / 'src/g13_localization/config/scenarios.yaml'


class ScenarioTests(unittest.TestCase):
    def test_inventories_match_each_world_and_all_meshes_exist(self):
        for name, count in [('branch', 3), ('loop', 6), ('blocked', 6)]:
            with self.subTest(scene=name):
                scene = load_scenario(CONFIG, name, A)
                world = ET.parse(scene['world']).find('world')
                self.assertEqual(world.attrib['name'], 'default')
                actual = {}
                for model in world.findall('model'):
                    uri = model.findtext('.//mesh/uri', '')
                    if uri.startswith('model://inspection_signs/'):
                        mesh = A / 'models' / uri.removeprefix('model://')
                        self.assertTrue(mesh.is_file(), mesh)
                        actual[model.attrib['name']] = mesh.stem
                self.assertEqual(len(actual), count)
                self.assertEqual(actual, dict(zip(scene['required_ids'], scene['required_classes'])))

    def test_spawn_matches_a_launchers(self):
        scripts = {'branch': 'start_branch_signs.sh', 'loop': 'start_loop_signs.sh', 'blocked': 'start_blocked.sh'}
        for name, script in scripts.items():
            scene = load_scenario(CONFIG, name, A)
            text = (A / 'scripts' / script).read_text()
            self.assertIn(f"x_pose:={scene['spawn'][0]}", text)
            self.assertIn(f"y_pose:={scene['spawn'][1]}", text)
            self.assertIn(scene['world'].name, text)

    def test_blocked_preserves_the_isolated_target(self):
        loop = load_scenario(CONFIG, 'loop', A)
        blocked = load_scenario(CONFIG, 'blocked', A)
        self.assertEqual(loop['required_ids'], blocked['required_ids'])
        self.assertIn('loop_sign_valve_02', blocked['required_ids'])

    def test_later_map_ids_pass_b_validation(self):
        for name in ('branch', 'loop', 'blocked'):
            scene = load_scenario(CONFIG, name, A)
            required = dict(zip(scene['required_ids'], scene['required_classes']))
            for target, label in required.items():
                validate_detection(10, 10.1, 'inspection_camera_optical_frame', target, label,
                    [0, 0, 2], [0, 0, 0, 1], 0.2, 'synthetic/frame', True,
                    required, 'inspection_camera_optical_frame')
            with self.assertRaisesRegex(ValueError, 'unexpected_target_or_class'):
                validate_detection(10, 10.1, 'inspection_camera_optical_frame', 'foreign_id', 'EXIT',
                    [0, 0, 2], [0, 0, 0, 1], 0.2, 'synthetic/frame', True,
                    required, 'inspection_camera_optical_frame')

    def test_unknown_scene_and_missing_world_fail(self):
        with self.assertRaisesRegex(ValueError, 'Unknown scenario'):
            load_scenario(CONFIG, 'missing', A)
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaisesRegex(ValueError, 'Missing or external'):
                load_scenario(CONFIG, 'branch', d)

    def test_runtime_config_cannot_add_truth_coordinates(self):
        data = yaml.safe_load(CONFIG.read_text())
        data['branch']['truth_positions'] = [[1, 2, 3]]
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 'config.yaml'; p.write_text(yaml.safe_dump(data))
            with self.assertRaisesRegex(ValueError, 'only world_file'):
                load_scenario(p, 'branch', A)

    def test_nonfinite_spawn_and_unknown_class_fail(self):
        for change in ({'spawn': [float('nan'), 0, 0, 0]}, {'targets': {'id': 'TYPO'}}):
            data = yaml.safe_load(CONFIG.read_text()); data['branch'].update(change)
            with tempfile.TemporaryDirectory() as d:
                p = Path(d) / 'config.yaml'; p.write_text(yaml.safe_dump(data))
                with self.assertRaises(ValueError): load_scenario(p, 'branch', A)

if __name__ == '__main__': unittest.main()
