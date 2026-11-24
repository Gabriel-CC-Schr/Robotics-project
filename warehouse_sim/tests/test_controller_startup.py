"""Exercise the launch transformation without modifying installed ROS files."""
import ast
import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('controller_startup', ROOT / 'docker/configure_controller_timeouts.py')
startup = importlib.util.module_from_spec(spec)
spec.loader.exec_module(startup)


class ControllerStartupTests(unittest.TestCase):
    def test_actual_clearpath_launch_preserves_wiring_and_extends_every_spawner(self):
        path = Path('/opt/ros/jazzy/share/clearpath_control/launch/control.launch.py')
        if not path.exists():
            self.skipTest('Clearpath launch not installed on this machine')
        original = path.read_text()
        patched = startup.configure(original)
        before, after = ast.parse(original), ast.parse(patched)
        changed = 0
        for node in ast.walk(after):
            if not isinstance(node, ast.Call):
                continue
            kw = {k.arg: k for k in node.keywords}
            if (isinstance(kw.get('executable', None), ast.keyword)
                    and isinstance(kw['executable'].value, ast.Constant)
                    and kw['executable'].value.value == 'spawner'):
                expression = kw['arguments'].value
                self.assertIsInstance(expression, ast.BinOp)
                self.assertEqual(ast.literal_eval(expression.left),
                                 ['--switch-timeout', '60', '--service-call-timeout', '90'])
                kw['arguments'].value = expression.right
                changed += 1
        self.assertGreater(changed, 0)
        self.assertEqual(ast.dump(before), ast.dump(after))
        self.assertEqual(patched, startup.configure(patched))

    def test_unknown_launch_fails_without_guessing(self):
        with self.assertRaisesRegex(ValueError, 'No Clearpath spawner'):
            startup.configure('Node(package="something_else", executable="spawner")')
