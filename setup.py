from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'trotbot'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TrotBot Team',
    maintainer_email='your-email@domain.com',
    description='TrotBot Quadruped Robot Package',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'servo_interface = trotbot.hal.interfaces.servo_interface:main',
            'calibrate_servos = trotbot.hal.utils.calibrate_servos:main',
            'calibrate_tool = trotbot.hal.utils.calibrate_tool:main',
            'calibration_status = trotbot.hal.utils.calibration_status:main',
        ],
    },
)
