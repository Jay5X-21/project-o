from setuptools import setup

package_name = 'camera_bridge'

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
    description='Receives the camera board UDP JPEG stream and publishes it to ROS 2.',
    license='UNLICENSED',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_bridge = camera_bridge.bridge_node:main',
            'camera_view = camera_bridge.stream_receiver:main',
        ],
    },
)
