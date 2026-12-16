from glob import glob

from setuptools import setup

package_name = 'parent_slam'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Eric Lind',
    maintainer_email='elind1@berkeley.edu',
    description="Ground reconstruction on the parent's Jetson: the child's ground SLAM on the RealSense.",
    license='UNLICENSED',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'parent_slam = parent_slam.node:main',
            'cube_flight = parent_slam.cube_flight:main',
            'grid_flight = parent_slam.grid_flight:main',
            'replay = parent_slam.replay:main',
        ],
    },
)
