from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'aruco_localization'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mahtab',
    maintainer_email='116436369+mahtabebrahimi33@users.noreply.github.com',
    description='ROS 2 localization, mapping, planning, navigation, and search nodes.',
    license='License to be determined',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'aruco_detector = aruco_localization.aruco_detector:main',
            'ekf_localizer = aruco_localization.ekf_localizer:main',
            'occupancy_mapper = aruco_localization.occupancy_mapper:main',
            'path_planner = aruco_localization.path_planner:main',
            'pure_pursuit = aruco_localization.pure_pursuit:main',
            'search_controller = aruco_localization.search_controller:main',
        ],
    },
)
