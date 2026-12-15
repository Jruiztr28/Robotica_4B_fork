#!/usr/bin/env python3
"""
turtle_follower.py - Laboratorio No. 04, Robotica 2026-II (UNAL, LabSIR).

Nodo seguidor: crea ``turtle2`` con el servicio /spawn y la hace seguir
automaticamente a ``turtle1`` (lider, controlada por move_turtle.py).

Autores: Juan Diego Ruiz Trejo y Carlos Guzman Sandoval.

Arquitectura
------------
  Se suscribe: /turtle1/pose      (turtlesim_msgs/msg/Pose)  pose del lider
               /turtle2/pose      (turtlesim_msgs/msg/Pose)  pose del seguidor
  Publica:     /turtle2/cmd_vel   (geometry_msgs/msg/Twist)
  Clientes:    /spawn             (turtlesim_msgs/srv/Spawn)
               /turtle2/set_pen   (turtlesim_msgs/srv/SetPen)

Ley de control (proporcional, a 20 Hz)
--------------------------------------
  dx = x1 - x2,  dy = y1 - y2
  d  = sqrt(dx^2 + dy^2)                  distancia entre tortugas
  a  = atan2(dy, dx)                      direccion hacia el lider
  e  = wrap(a - theta2)                   orientacion relativa (error angular)
  v  = min(v_max, k_lin * (d - d_seg)) * max(0, cos(e))   si d > d_seg
  w  = sat(k_ang * e, w_max)
  Si d <= d_seg la tortuga se detiene (no se monta sobre el lider).
  El factor cos(e) evita que avance mientras esta mirando hacia otro lado.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

try:
    from turtlesim_msgs.msg import Pose
    from turtlesim_msgs.srv import SetPen, Spawn
except ImportError:  # pragma: no cover - compatibilidad con Jazzy/Humble
    from turtlesim.msg import Pose
    from turtlesim.srv import SetPen, Spawn


def wrap_angle(angle):
    """Normaliza un angulo al intervalo (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class TurtleFollower(Node):
    """Crea turtle2 y la hace perseguir a turtle1 con un control proporcional."""

    def __init__(self):
        super().__init__('turtle_follower')

        # ---------------- Parametros ----------------------------------------
        self.leader = self.declare_parameter('leader', 'turtle1').value
        self.follower = self.declare_parameter('follower', 'turtle2').value
        self.spawn_x = self.declare_parameter('spawn_x', 1.5).value
        self.spawn_y = self.declare_parameter('spawn_y', 1.5).value
        self.k_lin = self.declare_parameter('k_linear', 1.2).value
        self.k_ang = self.declare_parameter('k_angular', 5.0).value
        self.v_max = self.declare_parameter('max_linear', 2.5).value
        self.w_max = self.declare_parameter('max_angular', 4.0).value
        self.safe_dist = self.declare_parameter('safe_distance', 1.0).value
        self.follower_pen = self.declare_parameter('follower_pen', False).value

        # ---------------- Comunicacion ROS 2 --------------------------------
        self.leader_sub = self.create_subscription(
            Pose, '/%s/pose' % self.leader, self.leader_callback, 10)
        self.follower_sub = self.create_subscription(
            Pose, '/%s/pose' % self.follower, self.follower_callback, 10)
        self.cmd_pub = self.create_publisher(
            Twist, '/%s/cmd_vel' % self.follower, 10)
        self.spawn_client = self.create_client(Spawn, '/spawn')
        self.pen_client = self.create_client(
            SetPen, '/%s/set_pen' % self.follower)

        # ---------------- Estado --------------------------------------------
        self.leader_pose = None
        self.follower_pose = None
        self.last_follower_msg = None    # instante del ultimo /turtle2/pose
        self.spawn_future = None
        self.spawn_requested_at = None
        self.pen_configured = False
        self.was_moving = False

        self.timer = self.create_timer(0.05, self.control_loop)   # 20 Hz
        self.get_logger().info(
            'Seguidor iniciado: %s seguira a %s.' % (self.follower, self.leader))

    def now(self):
        """Tiempo actual del reloj del nodo en segundos."""
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------
    # Suscripciones
    # ------------------------------------------------------------------
    def leader_callback(self, msg):
        """Lee la posicion de turtle1 desde /turtle1/pose."""
        self.leader_pose = msg

    def follower_callback(self, msg):
        """Lee la posicion de turtle2 desde /turtle2/pose."""
        self.follower_pose = msg
        self.last_follower_msg = self.now()

    # ------------------------------------------------------------------
    # Creacion de turtle2 con el servicio /spawn
    # ------------------------------------------------------------------
    def ensure_follower_exists(self, t):
        """
        Pide /spawn si turtle2 no existe (o si desaparecio, p. ej. por /reset).

        Devuelve True cuando ya hay poses recientes de turtle2.
        """
        # 1) Revisar si llego la respuesta de un /spawn pendiente
        if self.spawn_future is not None and self.spawn_future.done():
            try:
                name = self.spawn_future.result().name
                if name:
                    self.get_logger().info(
                        'Tortuga "%s" creada con /spawn en (%.1f, %.1f).'
                        % (name, self.spawn_x, self.spawn_y))
                else:
                    self.get_logger().info(
                        '"%s" ya existia; se reutiliza.' % self.follower)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error('Fallo /spawn: %s' % exc)
            self.spawn_future = None
            self.pen_configured = False

        # 2) turtle2 existe si sus poses siguen llegando
        if self.last_follower_msg is not None and t - self.last_follower_msg < 2.0:
            return True
        if self.spawn_future is not None:
            return False                    # esperando respuesta de /spawn

        # 3) Pedir /spawn (con un reintento cada 3 s como maximo)
        if self.spawn_requested_at is not None and t - self.spawn_requested_at < 3.0:
            return False
        if not self.spawn_client.service_is_ready():
            if self.spawn_requested_at is None:
                self.get_logger().info('Esperando el servicio /spawn de turtlesim...')
                self.spawn_requested_at = t - 2.0
            return False

        req = Spawn.Request()
        req.x = float(self.spawn_x)
        req.y = float(self.spawn_y)
        req.theta = 0.0
        req.name = self.follower
        self.spawn_future = self.spawn_client.call_async(req)
        self.spawn_requested_at = t
        return False

    def configure_pen(self):
        """Apaga el lapiz de turtle2 para que no raye las figuras del lider."""
        if self.pen_configured or not self.pen_client.service_is_ready():
            return
        req = SetPen.Request()
        req.r, req.g, req.b = 255, 200, 0      # amarillo si se activa
        req.width = 2
        req.off = 0 if self.follower_pen else 1
        self.pen_client.call_async(req)
        self.pen_configured = True

    # ------------------------------------------------------------------
    # Control
    # ------------------------------------------------------------------
    def control_loop(self):
        """Calcula distancia y orientacion relativa y publica /turtle2/cmd_vel."""
        t = self.now()
        if not self.ensure_follower_exists(t):
            return
        self.configure_pen()
        if self.leader_pose is None or self.follower_pose is None:
            return

        dx = self.leader_pose.x - self.follower_pose.x
        dy = self.leader_pose.y - self.follower_pose.y
        distance = math.hypot(dx, dy)
        bearing = math.atan2(dy, dx)
        error = wrap_angle(bearing - self.follower_pose.theta)

        cmd = Twist()
        if distance > self.safe_dist:
            v = min(self.v_max, self.k_lin * (distance - self.safe_dist))
            cmd.linear.x = v * max(0.0, math.cos(error))
            cmd.angular.z = max(-self.w_max, min(self.w_max, self.k_ang * error))
            self.was_moving = True
            self.cmd_pub.publish(cmd)
        elif self.was_moving:
            # Dentro de la distancia de seguridad: detenerse una sola vez.
            self.was_moving = False
            self.cmd_pub.publish(cmd)


def main(args=None):
    """Punto de entrada con finalizacion segura."""
    rclpy.init(args=args)
    node = TurtleFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:  # noqa: BLE001 - ExternalShutdownException, RCLError al cerrar
        # Al recibir SIGINT/SIGTERM rclpy invalida el contexto y spin() puede
        # lanzar ExternalShutdownException o RCLError: es un cierre normal.
        if rclpy.ok():
            raise
    finally:
        try:
            if rclpy.ok():
                node.cmd_pub.publish(Twist())
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
