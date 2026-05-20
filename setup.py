from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'mapping_data_collector'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['tests']),
    scripts=['scripts/mapping_data_collector_node'],
    data_files=[
        ('share/ament_index/resource_index/packages',
         [os.path.join('resource', package_name)]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='sjohnson',
    maintainer_email='sjohnson@example.com',
    description='Collect per-waypoint ROS 2 bag datasets from RViz-selected map points.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mapping_data_collector_node = mapping_data_collector.node_main:main',
        ],
    },
)
