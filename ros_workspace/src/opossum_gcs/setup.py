from glob import glob

from setuptools import setup

package_name = 'opossum_gcs'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Eric Lind',
    maintainer_email='elind1@berkeley.edu',
    description='Opossum GCS: mission orchestration, ArUco vision and ground SLAM.',
    license='UNLICENSED',
    entry_points={
        'console_scripts': [
            'mission_node = opossum_gcs.mission_node:main',
            'vision_node = opossum_gcs.vision_node:main',
            'slam_node = opossum_gcs.slam_node:main',
            'slam_replay = opossum_gcs.slam_replay:main',
            'hop_test_node = opossum_gcs.hop_test_node:main',
            'viz_node = opossum_gcs.viz_node:main',
            'coordinator = opossum_gcs.coordinator:main',
            'sim_node = opossum_gcs.sim_node:main',
            'child_ball_test = opossum_gcs.child_ball_test:main',
            'grid_search = opossum_gcs.grid_search:main',
        ],
    },
)
