from setuptools import setup

package_name = 'reciever'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Eric Lind',
    maintainer_email='elind1@berkeley.edu',
    description='ROS 2 package for the opossum drone cube mission.',
    license='UNLICENSED',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cube_mission = reciever.cube_mission:main',
            'circle_mission = reciever.circle_mission:main',
            'drone_pose_visualizer = reciever.drone_pose_visualizer:main',
            'manhattan_controller = reciever.manhattan_controller:main',
            'opossum_mission = reciever.opossum_mission:main',
        ],
    },
)
