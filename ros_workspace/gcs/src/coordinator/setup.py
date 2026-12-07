
"""
ROS 2 package setup for the Project Opossum coordinator.

Registers coordinator.py as an executable ROS 2 node.
The coordinator manages parent and child drone missions
through ROS 2 actions, topics, and services.
"""

from setuptools import setup

package_name = 'coordinator'

setup(
    name=package_name,
    version='0.1.0',
    py_modules=['coordinator'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jay',
    maintainer_email='jaehyun0618@gmail.com',
    description='Mission coordinator for Project Opossum',
    license='UNLICENSED',
    entry_points={
        'console_scripts': [
            'coordinator = coordinator:main',
        ],
    },
)
