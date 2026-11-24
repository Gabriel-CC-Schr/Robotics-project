"""Reuse Clearpath launch generation, keeping Gazebo TF off navigation TF topics.

The EKF owns odom -> base_link. Keep the simulator's optional transform stream
available on a diagnostic topic rather than giving that edge two authorities.
This runs on generated container setup directories, never installed ROS files.
"""
import argparse

from clearpath_generator_gz.launch.generator import GzLaunchGenerator


class SimulationLaunchGenerator(GzLaunchGenerator):
    def __init__(self, setup_path):
        super().__init__(setup_path)
        expected = [(f'/model/{self.robot_name}/tf', 'tf')]
        if self.odom_base_node.remappings != expected:
            raise ValueError('Unexpected Clearpath odometry bridge wiring; inspect before overriding')
        self.odom_base_node.remappings = [
            (expected[0][0], 'simulation/ground_truth_tf')]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('-s', '--setup-path', required=True)
    args = parser.parse_args()
    generator = SimulationLaunchGenerator(args.setup_path)
    generator.generate()
    print(f'{generator.namespace}: EKF navigation TF; Gazebo TF -> simulation/ground_truth_tf', flush=True)


if __name__ == '__main__':
    main()
