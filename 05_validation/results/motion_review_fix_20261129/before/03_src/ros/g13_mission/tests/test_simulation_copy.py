import importlib.util
from pathlib import Path
import tempfile
import unittest

import yaml


package = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('run_live_test', package / 'scripts/run_live_test.py')
harness = importlib.util.module_from_spec(spec)
spec.loader.exec_module(harness)


class SimulationCopyTests(unittest.TestCase):
    def test_each_run_changes_only_behavior_server_spin_limit(self):
        source = package.parents[2] / '06_experiments/mission_integration_20261124/members/sheng_lin/simulation'
        relative = Path('config/tb3_demo.yaml')
        original = (source / relative).read_bytes()
        with tempfile.TemporaryDirectory() as directory:
            dest = harness.simulation_copy(source, Path(directory) / 'run')
            config = yaml.safe_load((dest / relative).read_bytes())
            self.assertEqual(config['behavior_server']['ros__parameters']['max_rotational_vel'], .5)
            self.assertEqual(config['behavior_server']['ros__parameters']['min_rotational_vel'], .4)
            for p in source.rglob('*'):
                if p.is_file():
                    expected = (original.replace(b'max_rotational_vel: 1.0', b'max_rotational_vel: 0.5')
                                if p == source / relative else p.read_bytes())
                    self.assertEqual((dest / p.relative_to(source)).read_bytes(), expected, str(p))
            self.assertEqual((source / relative).read_bytes(), original)
