from setuptools import find_packages, setup

package_name = 'robot_control'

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
    description='Lookahead waypoint tracking and robot velocity control.',
    license='License to be determined',
    entry_points={
        'console_scripts': [
            'pure_pursuit = robot_control.pure_pursuit:main',
        ],
    },
)
