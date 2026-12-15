"""
Launch del Laboratorio 04: abre turtlesim y el nodo seguidor (turtle2).

move_turtle NO se lanza aqui porque necesita leer el teclado de una terminal
propia; se ejecuta aparte con:  ros2 run my_turtle_controller move_turtle
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            name='turtlesim',
            output='screen',
        ),
        Node(
            package='my_turtle_controller',
            executable='turtle_follower',
            name='turtle_follower',
            output='screen',
        ),
    ])
