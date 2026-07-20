import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'aubo_palletizing'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cyw',
    maintainer_email='1099256421@qq.com',
    description='Aubo i5 palletizing task with MoveIt2 and Gazebo',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'palletizing_task_node = aubo_palletizing.palletizing_task_node:main',
            'suction_controller_node = aubo_palletizing.suction_controller_node:main',
            'spawn_boxes_node = aubo_palletizing.spawn_boxes_node:main',
            'vision_node = aubo_palletizing.vision_node:main',
            'adjust_camera = aubo_palletizing.adjust_camera:main',
            'vlm_planner_node = aubo_palletizing.vlm_planner_node:main',
        ],
    },
)
