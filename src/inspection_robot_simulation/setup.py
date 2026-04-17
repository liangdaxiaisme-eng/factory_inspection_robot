import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'inspection_robot_simulation'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Student',
    maintainer_email='student@example.com',
    description='工厂巡检机器人仿真节点',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sim_lidar = inspection_robot_simulation.sim_lidar:main',
            'sim_odom = inspection_robot_simulation.sim_odom:main',
            'sim_robot = inspection_robot_simulation.sim_robot:main',
            'sim_factory_env = inspection_robot_simulation.sim_factory_env:main',
        ],
    },
)
