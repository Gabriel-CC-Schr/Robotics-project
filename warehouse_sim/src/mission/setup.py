from glob import glob
from setuptools import setup

package_name = 'warehouse_mission'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotics Team',
    maintainer_email='team@example.com',
    description='Mission manager for the warehouse robot',
    license='MIT',
    entry_points={'console_scripts': [
        'mission_manager = warehouse_mission.mission_manager:main',
        'fleet_dispatcher = warehouse_mission.fleet_dispatcher:main',
    ]},
)
