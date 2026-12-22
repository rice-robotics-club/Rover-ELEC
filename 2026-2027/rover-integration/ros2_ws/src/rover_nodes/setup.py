import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rover_nodes'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py'))),
    ],
    install_requires=['setuptools', 'pyserial', 'spidev'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='sw202@rice.edu',
    description='On-rover (Jetson) ROS 2 nodes for radio gateway, drive gating, and SPI',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'rover_gateway = rover_nodes.rover_gateway:main',
            'manual_drive = rover_nodes.manual_drive:main',
            'master_spi = rover_nodes.master_spi:main',
        ],
    },
)
