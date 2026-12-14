from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'ajk_driver'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='kikai',
    maintainer_email='igarashi.jetson@gmail.com',
    description='ROS 2 TWE-Lite driver for the AJK',
    license='MIT',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'ajk_driver_node = '
            'ajk_driver.ajk_driver_node:main',
        ],
    },
)
