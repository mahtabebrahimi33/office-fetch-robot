from setuptools import find_packages, setup

package_name = 'occupancy_mapping'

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
    description='LiDAR-based occupancy grid mapping for the mobile robot.',
    license='License to be determined',
    entry_points={
        'console_scripts': [
            'occupancy_mapper = occupancy_mapping.occupancy_mapper:main',
        ],
    },
)
