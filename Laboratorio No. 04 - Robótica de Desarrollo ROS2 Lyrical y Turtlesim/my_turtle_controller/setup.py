import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'my_turtle_controller'

setup(
    name=package_name,
    version='1.0.0',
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
    maintainer='Juan Diego Ruiz Trejo',
    maintainer_email='juandiegoruizt@gmail.com',
    description='Lab 04 Robotica 2026-II: turtlesim con teclado, figuras, '
                'letras y lider-seguidor (ROS 2 Lyrical Luth).',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'move_turtle = my_turtle_controller.move_turtle:main',
            'turtle_follower = my_turtle_controller.turtle_follower:main',
        ],
    },
)
