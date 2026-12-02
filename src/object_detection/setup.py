from setuptools import find_packages, setup

package_name = 'object_detection'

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
    description='ROS 2 color-based object detection and shape classification.',
    license='License to be determined',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'color_detector = object_detection.color_detector:main',
        ],
    },
)
