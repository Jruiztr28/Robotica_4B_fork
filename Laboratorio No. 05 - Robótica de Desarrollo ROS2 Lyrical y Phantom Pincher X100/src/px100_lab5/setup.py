from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'px100_lab5'

PROGRAMAS = [
    'articular', 'calibracion', 'limites', 'movimientos', 'interpolacion', 'sinusoidal',
    'cinematica_directa', 'cinematica_inversa', 'ensenanza', 'trazado', 'coreografia',
    'marcar_tiempos',
]

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Juan Diego Ruiz Trejo',
    maintainer_email='juandiegoruizt@gmail.com',
    description='Laboratorio 5 - PhantomX Pincher X100 con ROS 2 Lyrical.',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [f'{p} = {package_name}.{p}:main' for p in PROGRAMAS],
    },
)
