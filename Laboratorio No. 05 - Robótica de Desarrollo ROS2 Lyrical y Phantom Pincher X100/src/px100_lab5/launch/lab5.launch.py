"""Sistema completo del Laboratorio 5.

Incluye pincher_system.launch.py (controlador + robot_state_publisher), sin la
GUI del curso por defecto para que solo los programas del laboratorio envíen
comandos, publica el marco 'tcp' (punta de la pinza, L4 = 119 mm después de
la muñeca) y abre RViz con el modelo, las TF y el trazo de la Actividad 14.

  ros2 launch px100_lab5 lab5.launch.py                         # RViz, sin robot
  ros2 launch px100_lab5 lab5.launch.py use_hardware:=true      # robot real
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    control_share = get_package_share_directory('pincher_control')
    lab_share = get_package_share_directory('px100_lab5')
    sistema = PythonLaunchDescriptionSource(
        os.path.join(control_share, 'launch', 'pincher_system.launch.py'))

    args = [
        DeclareLaunchArgument('motor_model', default_value='ax12a'),
        DeclareLaunchArgument('use_hardware', default_value='false'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baudrate', default_value='1000000'),
        DeclareLaunchArgument('use_meshes', default_value='false'),
        DeclareLaunchArgument('start_gui', default_value='false',
                              description='GUI Tkinter del curso (no usar junto a los programas)'),
        DeclareLaunchArgument('start_rviz', default_value='true'),
    ]
    # GroupAction con scoped=True: los argumentos que se pasan al launch incluido
    # (p. ej. start_rviz:=false para no abrir el RViz del curso) no deben
    # sobrescribir los de este archivo.
    return LaunchDescription(args + [
        GroupAction(scoped=True, forwarding=True, actions=[IncludeLaunchDescription(sistema, launch_arguments={
            'motor_model': LaunchConfiguration('motor_model'),
            'use_hardware': LaunchConfiguration('use_hardware'),
            'port': LaunchConfiguration('port'),
            'baudrate': LaunchConfiguration('baudrate'),
            'read_rate_hz': '25.0',
            'start_gui': LaunchConfiguration('start_gui'),
            'start_rviz': 'false',
            'use_meshes': LaunchConfiguration('use_meshes'),
        }.items())]),
        Node(
            package='tf2_ros', executable='static_transform_publisher', name='tcp_tf',
            arguments=['--x', '0.0', '--y', '0', '--z', '0',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'tcp', '--child-frame-id', 'tcp_lab5'],
        ),
        Node(
            package='rviz2', executable='rviz2', name='rviz2', output='screen',
            arguments=['-d', os.path.join(lab_share, 'rviz', 'lab5.rviz')],
            # En WSLg Qt usa Wayland por defecto y Ogre (GLX) no puede crear la
            # ventana de render ("Invalid parentWindowHandle"): se fuerza X11.
            additional_env={'QT_QPA_PLATFORM': 'xcb'},
            condition=IfCondition(LaunchConfiguration('start_rviz')),
        ),
    ])
