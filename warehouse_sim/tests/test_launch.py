"""Evaluate launch wiring with the real launch library, without starting nodes."""
import importlib.util
import unittest
from pathlib import Path
from unittest.mock import patch

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

ROOT = Path(__file__).resolve().parents[1]


def load_launch(name, home=None):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'launch' / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    with patch.object(module, 'get_package_share_directory',
                      side_effect=lambda n: str(ROOT / 'src/pathfinding') if n == 'warehouse_pathfinding'
                      else '/opt/ros/jazzy/share/' + n), \
         patch.object(module.Path, 'home', return_value=home or Path.home()):
        return module.generate_launch_description()


def includes(description, overrides=None):
    context = LaunchContext()
    context.launch_configurations.update(overrides or {})
    found = []

    def visit(action):
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        elif isinstance(action, IncludeLaunchDescription):
            source = action.launch_description_source
            # Resolve its path, but do not load external launch files or nodes.
            with patch.object(source, '_get_launch_description', return_value=LaunchDescription()):
                source.get_launch_description(context)
            found.append((source.location,
                          {k: perform_substitutions(context, normalize_to_list_of_substitutions(v))
                           for k, v in action.launch_arguments}))
        elif isinstance(action, TimerAction):
            for child in action.actions:
                visit(child)
        elif isinstance(action, GroupAction):
            for child in action.execute(context):
                visit(child)
        else:
            # GroupAction's Push/PopLaunchConfigurations and environment scope.
            action.execute(context)
    for action in description.entities:
        visit(action)
    return found


class LaunchTests(unittest.TestCase):
    def test_simulation_uses_project_file_and_distinct_spawns(self):
        launches = includes(load_launch('two_robot.launch.py'))
        self.assertEqual(len(launches), 3)
        self.assertEqual(launches[0][1]['world'], str(ROOT / 'worlds/clearpath_warehouse'))
        for index, (_path, args) in enumerate(launches[1:], 1):
            self.assertEqual(args['world'], 'warehouse')
            self.assertEqual(args['setup_path'], str(Path.home() / f'clearpath{index}') + '/')
            self.assertEqual(args['generate'], 'true')
        self.assertNotEqual(launches[1][1]['x'], launches[2][1]['x'])

    def test_navigation_overrides_reach_matching_robot(self):
        launches = includes(load_launch('two_robot_nav.launch.py'), {
            'setup_path_1': '/tmp/one/', 'setup_path_2': '/tmp/two/',
            'x1': '-1.0', 'x2': '4.0', 'map': '/tmp/test.yaml', 'mission': 'false',
        })
        base, first, second, beams = launches
        self.assertEqual(base[0], str(ROOT / 'launch/two_robot.launch.py'))
        # Optional RViz beam view (only started with beams:=true).
        self.assertEqual(beams[0], str(ROOT / 'src/pathfinding/launch/beams.launch.py'))
        self.assertEqual(beams[1]['robots'], 'r100_0000,r100_0001')
        for navigation, setup, x in ((first, '/tmp/one/', '-1.0'),
                                     (second, '/tmp/two/', '4.0')):
            self.assertEqual(navigation[1]['setup_path'], setup)
            self.assertEqual(navigation[1]['x'], x)
            self.assertEqual(navigation[1]['map'], '/tmp/test.yaml')
            self.assertEqual(navigation[1]['mission'], 'false')
            self.assertEqual(navigation[1]['world'], 'clearpath')
        self.assertEqual(base[1]['x2'], second[1]['x'])

    def test_native_defaults_follow_current_user_and_docker_overrides_work(self):
        home = Path('/home/ee')
        for name in ('two_robot.launch.py', 'two_robot_nav.launch.py'):
            with self.subTest(launch=name):
                launches = includes(load_launch(name, home=home))
                if name == 'two_robot.launch.py':
                    self.assertEqual(launches[1][1]['setup_path'], '/home/ee/clearpath1/')
                    self.assertEqual(launches[2][1]['setup_path'], '/home/ee/clearpath2/')
                else:
                    self.assertEqual(launches[0][1]['setup_path_1'], '/home/ee/clearpath1/')
                    self.assertEqual(launches[1][1]['setup_path'], '/home/ee/clearpath1/')
                    self.assertEqual(launches[2][1]['setup_path'], '/home/ee/clearpath2/')
        launches = includes(load_launch('two_robot_nav.launch.py', home=home), {
            'setup_path_1': '/root/clearpath1/', 'setup_path_2': '/root/clearpath2/',
            'generate': 'false',
        })
        self.assertEqual(launches[0][1]['generate'], 'false')
        self.assertEqual(launches[1][1]['setup_path'], '/root/clearpath1/')
        self.assertEqual(launches[2][1]['setup_path'], '/root/clearpath2/')


if __name__ == '__main__':
    unittest.main()
