#!/usr/bin/env python3
"""Espera el primer mensaje de /joint_states (sale con 0) o falla tras N segundos."""
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

limite = float(sys.argv[1]) if len(sys.argv) > 1 else 40.0
rclpy.init()
nodo = Node('lab5_espera_joint_states')
llego = []
nodo.create_subscription(JointState, '/joint_states', lambda m: llego.append(m), 10)
t0 = time.monotonic()
while not llego and time.monotonic() - t0 < limite:
    rclpy.spin_once(nodo, timeout_sec=0.2)
nodo.destroy_node()
rclpy.shutdown()
sys.exit(0 if llego else 1)
