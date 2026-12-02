from setuptools import find_packages, setup

package_name = 'search_strategy'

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
    description='Reachability analysis and coverage search coordination.',
    license='License to be determined',
    entry_points={
        'console_scripts': [
            'search_controller = search_strategy.search_controller:main',
        ],
    },
)
