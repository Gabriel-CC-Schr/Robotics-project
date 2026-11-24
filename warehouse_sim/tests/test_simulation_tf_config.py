"""Verify the real Clearpath generator honors the simulation TF choice."""
from pathlib import Path
import ast
import importlib.util
import shutil
import tempfile
import unittest

from clearpath_config.clearpath_config import ClearpathConfig
from clearpath_generator_common.param.platform import PlatformParam

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('simulation_launch_generator', ROOT / 'docker/generate_simulation_launch.py')
launch_generator = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch_generator)


class SimulationTFConfigTests(unittest.TestCase):
    def test_generated_ekfs_publish_navigation_tf_with_expected_inputs_and_frames(self):
        for file, namespace in (('robot.yaml', 'r100_0000'), ('robot2.yaml', 'r100_0001')):
            with self.subTest(robot=file), tempfile.TemporaryDirectory(prefix='checkpoint-tf-config-') as output:
                config = ClearpathConfig(str(ROOT / 'config' / file))
                generator = PlatformParam(PlatformParam.LOCALIZATION, config, output)
                generator.generate_parameters(use_sim_time=True)
                params = generator.param_file.parameters['ekf_node']
                self.assertIs(params['publish_tf'], True)
                self.assertIs(params['use_sim_time'], True)
                self.assertEqual(params['odom_frame'], 'odom')
                self.assertEqual(params['base_link_frame'], 'base_link')
                self.assertEqual(params['world_frame'], 'odom')
                self.assertEqual(params['odom0'], 'platform/odom')
                self.assertEqual(config.system.namespace, namespace)

    def test_real_generated_launch_isolates_only_the_gazebo_odometry_tf_stream(self):
        for file, namespace in (('robot.yaml', 'r100_0000'), ('robot2.yaml', 'r100_0001')):
            with self.subTest(robot=file), tempfile.TemporaryDirectory(prefix='checkpoint-bridge-') as output:
                shutil.copyfile(ROOT / 'config' / file, Path(output) / 'robot.yaml')
                generator = launch_generator.SimulationLaunchGenerator(output + '/')
                generator.generate()
                path = Path(output) / 'platform/launch/platform-service.launch.py'
                tree = ast.parse(path.read_text())
                nodes = {}
                for node in ast.walk(tree):
                    if not isinstance(node, ast.Call):
                        continue
                    kw = {k.arg: k.value for k in node.keywords}
                    if isinstance(kw.get('name'), ast.Constant):
                        nodes[kw['name'].value] = kw
                bridge = nodes['odom_base_tf_bridge']
                self.assertEqual(ast.literal_eval(bridge['namespace']), namespace)
                self.assertEqual(ast.literal_eval(bridge['remappings']),
                                 [(f'/model/{namespace}/robot/tf', 'simulation/ground_truth_tf')])
                cmd = nodes['cmd_vel_bridge']
                self.assertEqual(ast.literal_eval(cmd['remappings']),
                                 [(f'{namespace}/cmd_vel', 'cmd_vel'),
                                  (f'/model/{namespace}/robot/cmd_vel', 'platform/cmd_vel')])
