import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'tb3_mission_lab'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*.yaml') + glob('maps/*.pgm')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'layouts'), glob('layouts/*.txt')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='See Jo Kim',
    maintainer_email='sjkim1@gknu.ac.kr',
    description='TurtleBot3 + Nav2 office delivery mission lab',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'delivery_node = tb3_mission_lab.delivery_node:main',
            'world_builder = tb3_mission_lab.world_builder:main',
            'sdf_to_map = tb3_mission_lab.sdf_to_map:main',
            'map_compare = tb3_mission_lab.map_compare:main',
            'plan_preview = tb3_mission_lab.plan_preview:main',
            'plot_report = tb3_mission_lab.plot_report:main',
        ],
    },
)
