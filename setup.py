from glob import glob

from setuptools import setup


package = 'robot_lidar_sim'
setup(
    name=package,
    version='0.1.0',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package}']),
        (f'share/{package}', ['package.xml']),
        *((f'share/{package}/{folder}', glob(f'{folder}/{pattern}')) for folder, pattern in [
            ('launch', '*.launch.py'), ('config', '*.yaml'), ('models', '*.urdf'),
            ('rviz', '*.rviz'), ('worlds', '*.sdf'),
        ]),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'slam = robot_lidar_sim.slam_node:main',
        'localization = robot_lidar_sim.localization_node:main',
        'drive_demo = robot_lidar_sim.drive_demo:main',
        'corridor_metrics = robot_lidar_sim.corridor_metrics:main',
        'smoke = robot_lidar_sim.smoke:main',
    ]},
)
