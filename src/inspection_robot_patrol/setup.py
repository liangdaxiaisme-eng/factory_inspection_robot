import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'inspection_robot_patrol'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
         glob(os.path.join('config', '*.yaml'))),
        (os.path.join('share', package_name, 'launch'),
         glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Student',
    maintainer_email='student@example.com',
    description='工厂巡检机器人多点巡检与任务调度',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'patrol_manager = inspection_robot_patrol.patrol_manager:main',
            'task_scheduler = inspection_robot_patrol.task_scheduler:main',
            'status_monitor = inspection_robot_patrol.status_monitor:main',
        ],
    },
)
