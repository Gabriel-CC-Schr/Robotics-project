"""Run shell wrappers against fake Docker/X11 commands; no containers are created."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class RunnerTests(unittest.TestCase):
    def run_wrapper(self, name, mode, *arguments):
        # Keep artifacts in /tmp for inspection; never remove user files.
        directory = Path(tempfile.mkdtemp(prefix='warehouse-runner-test-'))
        docker = directory / 'docker'
        docker.write_text('''#!/usr/bin/env python3
import json, os, sys
with open(os.environ['DOCKER_TEST_LOG'], 'a') as log:
    log.write(json.dumps(sys.argv[1:]) + '\\n')
mode = os.environ['DOCKER_TEST_MODE']
if sys.argv[1] == 'info':
    sys.exit(1 if mode == 'offline' else 0)
if sys.argv[1:3] == ['image', 'inspect']:
    sys.exit(1 if mode == 'missing-image' else 0)
if sys.argv[1] == 'ps':
    if mode in ('already-running', 'single-running'):
        print('ridgeback-two-robots')
    sys.exit(0)
if sys.argv[1] == 'exec':
    sys.exit(0)
if sys.argv[1] == 'stop':
    sys.exit(0)
if sys.argv[1] == 'run':
    if mode == 'run-fails':
        print('Fake launch failed', file=sys.stderr)
        sys.exit(7)
    sys.exit(0)
sys.exit('Unexpected Docker command')
''')
        docker.chmod(0o755)
        xhost = directory / 'xhost'
        xhost.write_text('#!/bin/sh\nexit 0\n')
        xhost.chmod(0o755)
        log = directory / 'calls.jsonl'
        env = dict(os.environ, PATH=f'{directory}:' + os.environ['PATH'],
                   DOCKER_TEST_MODE=mode, DOCKER_TEST_LOG=str(log),
                   CHECKPOINT_LOG_DIR=str(directory))
        result = subprocess.run(['bash', str(ROOT / 'docker' / name), *arguments],
                                env=env, text=True, capture_output=True, timeout=10)
        calls = [json.loads(line) for line in log.read_text().splitlines()]
        return result, calls

    def test_offline_daemon_never_triggers_build(self):
        for runner in ('run_robot.sh', 'run_two_robots.sh', 'run_two_robots_nav.sh'):
            with self.subTest(runner=runner):
                result, calls = self.run_wrapper(runner, 'offline')
                self.assertNotEqual(result.returncode, 0)
                self.assertIn('Docker is unavailable', result.stderr)
                self.assertEqual(calls, [['info']])

    def test_missing_image_requires_explicit_build(self):
        for runner in ('run_robot.sh', 'run_two_robots.sh', 'run_two_robots_nav.sh'):
            with self.subTest(runner=runner):
                result, calls = self.run_wrapper(runner, 'missing-image')
                self.assertNotEqual(result.returncode, 0)
                self.assertIn('Build it explicitly', result.stderr)
                self.assertEqual([c[0] for c in calls], ['info', 'image'])

    def test_single_robot_navigation_arguments_are_preserved(self):
        result, calls = self.run_wrapper('run_robot.sh', 'ready', 'clearpath', 'nav', 'x:=1.0')
        self.assertEqual(result.returncode, 0, result.stderr)
        args = calls[-1]
        self.assertEqual(args[-4:], ['bash', 'world:=clearpath', 'nav:=true', 'x:=1.0'])
        self.assertIn('NAV=true', args)

    def test_running_simulation_prevents_a_second_world(self):
        for runner in ('run_robot.sh', 'run_two_robots.sh', 'run_two_robots_nav.sh'):
            with self.subTest(runner=runner):
                result, calls = self.run_wrapper(runner, 'already-running')
                self.assertNotEqual(result.returncode, 0)
                self.assertIn('Simulation already running', result.stderr)
                self.assertNotIn('run', [call[0] for call in calls])

    def test_checkpoint_helper_routes_goal_arguments_to_only_running_container(self):
        result, calls = self.run_wrapper('checkpoint.sh', 'single-running',
                                        'goal', 'r100_0001', '2', '2')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls[-1], ['exec', '-i', 'ridgeback-two-robots', 'bash',
                                    '/warehouse_sim/docker/checkpoint.sh', '--inside',
                                    'goal', 'r100_0001', '2', '2'])

    def test_checkpoint_stop_targets_only_the_identified_project_container(self):
        result, calls = self.run_wrapper('checkpoint.sh', 'single-running', 'stop')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls[-1], ['stop', '--timeout', '20', 'ridgeback-two-robots'])
        self.assertNotIn('run', [call[0] for call in calls])

    def test_checkpoint_stop_is_harmless_when_no_project_container_is_running(self):
        result, calls = self.run_wrapper('checkpoint.sh', 'ready', 'stop')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual([call[0] for call in calls], ['ps'])

    def test_short_navigation_start_saves_a_unique_log_and_preserves_overrides(self):
        result, calls = self.run_wrapper('checkpoint.sh', 'ready', 'start-nav', 'x2:=4.0')
        self.assertEqual(result.returncode, 0, result.stderr)
        log_path = Path(result.stdout.split('Launch log: ', 1)[1].splitlines()[0])
        self.assertTrue(log_path.is_file())
        self.assertEqual((log_path.parent / 'checkpoint-latest-launch.txt').read_text().strip(), str(log_path))
        self.assertEqual(calls[-1][-3:], ['bash', 'mission:=false', 'x2:=4.0'])

    def test_short_navigation_start_propagates_failure_through_logging_pipeline(self):
        result, _calls = self.run_wrapper('checkpoint.sh', 'run-fails', 'start-nav')
        self.assertEqual(result.returncode, 7)
        log_path = Path(result.stdout.split('Launch log: ', 1)[1].splitlines()[0])
        self.assertIn('Fake launch failed', log_path.read_text())

    def test_launch_overrides_are_preserved(self):
        for runner in ('run_two_robots.sh', 'run_two_robots_nav.sh'):
            with self.subTest(runner=runner):
                result, calls = self.run_wrapper(runner, 'ready', 'x2:=4.0', 'y2:=-2.0')
                self.assertEqual(result.returncode, 0, result.stderr)
                args = calls[-1]
                self.assertEqual(args[0], 'run')
                self.assertEqual(args[-3:], ['bash', 'x2:=4.0', 'y2:=-2.0'])
                self.assertIn('"$@"', args[-4])
                self.assertIn('generate:=false', args[-4])

    def test_model_cache_persists_and_two_robot_assets_prepare_before_launch(self):
        for runner in ('run_robot.sh', 'run_two_robots.sh', 'run_two_robots_nav.sh'):
            with self.subTest(runner=runner):
                arguments = ('world:=/tmp/test-world',) if runner != 'run_robot.sh' else ()
                result, calls = self.run_wrapper(runner, 'ready', *arguments)
                self.assertEqual(result.returncode, 0, result.stderr)
                args = calls[-1]
                self.assertIn('warehouse_gazebo_fuel:/root/.gz/fuel', args)
                if runner != 'run_robot.sh':
                    launch_code = args[-3]
                    self.assertLess(launch_code.index('prepare_fuel.py'), launch_code.index('generate_description'))
                    self.assertLess(launch_code.index('prepare_fuel.py'), launch_code.index('exec ros2 launch'))
                    self.assertIn('prepare_fuel.py "$@"', launch_code)


if __name__ == '__main__':
    unittest.main()
