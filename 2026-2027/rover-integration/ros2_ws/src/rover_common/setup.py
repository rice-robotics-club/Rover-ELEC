from setuptools import find_packages, setup

package_name = 'rover_common'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='user',
    maintainer_email='sw202@rice.edu',
    description='Shared radio/SPI protocol helpers and steady timer for rover nodes',
    license='Apache-2.0',
)
