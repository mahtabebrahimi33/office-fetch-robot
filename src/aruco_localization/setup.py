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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mahtab',
    maintainer_email='116436369+mahtabebrahimi33@users.noreply.github.com',
    description='ArUco marker detection and EKF robot localization.',
    license='License to be determined',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'aruco_detector = aruco_localization.aruco_detector:main',
            'ekf_localizer = aruco_localization.ekf_localizer:main',
        ],
    },
)
