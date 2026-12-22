import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'station_nodes'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py'))),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='sw202@rice.edu',
    description='Command station (laptop) ROS 2 nodes for the rover',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'command_pc_gateway = station_nodes.command_pc_gateway:main',
        ],
    },
)
