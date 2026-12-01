from glob import glob
from setuptools import setup

package_name = 'warehouse_pathfinding'

setup(

    name=package_name,
    version='0.1.0',
    packages=[package_name],

    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotics Team', maintainer_email='team@example.com', description='A* pathfinding with blackout zones',
      license='MIT', entry_points={'console_scripts': [
        'pathfinder = warehouse_pathfinding.pathfinder_node:main',
        'plan_offline = warehouse_pathfinding.plan_offline:main',
        'beam_viewer = warehouse_pathfinding.beam_viewer:main',
    ]},
)
