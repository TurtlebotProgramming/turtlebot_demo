from setuptools import setup
import os
from glob import glob

package_name = 'client_gripper'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name, f'{package_name}.dynamixel'],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'gripper_server = client_gripper.gripper_server:main',
            'dynamixel_driver = client_gripper.dynamixel.dynamixel_driver:main',
        ],
    },
)
