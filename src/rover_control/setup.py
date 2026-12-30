import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'rover_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Dodaje wszystkie pliki *launch.py z katalogu launch/ do instalacji ROS 2
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pawla',
    maintainer_email='pawlakkuba272@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'sterowanie_node = rover_control.sterowanie:main',
            'mpc_node = rover_control.mpc:main',
            'traj_node = rover_control.traj:main',
            'map_node = rover_control.map:main',
            'nav2_path_node = rover_control.nav2_path:main',
            'kontrola_node = rover_control.kontrola:main'
        ],
    },
)