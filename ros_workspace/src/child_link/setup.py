from setuptools import setup

package_name = 'child_link'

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
    description="The child drone's link on the GCS: ROS 2 topics <-> MAVLink to its PX4.",
    license='UNLICENSED',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'child_link = child_link.link_node:main',
        ],
    },
)
