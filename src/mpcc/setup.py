import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'mpcc'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*launch.py')),
        (os.path.join('share', package_name, 'waypoints'), glob('waypoints/*.csv')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rares',
    maintainer_email='rares.hamburda@gmail.com',
    description='MPC cu model dinamic și MPCC (acados)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'validate_model = mpcc.validate_model:main',
            'nmpc_node = mpcc.nmpc_node:main',
            'mpcc_node = mpcc.mpcc_node:main',
        ],
    },
)
