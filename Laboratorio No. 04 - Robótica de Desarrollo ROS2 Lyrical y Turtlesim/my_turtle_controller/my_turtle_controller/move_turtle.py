#!/usr/bin/env python3
"""
move_turtle.py - Laboratorio No. 04, Robotica 2026-II (UNAL, LabSIR).

Nodo de ROS 2 Lyrical Luth que controla a ``turtle1`` en turtlesim desde el
teclado de la terminal donde se ejecuta. No usa ``turtle_teleop_key``.

Autores: Juan Diego Ruiz Trejo y Carlos Guzman Sandoval.

Teclas
------
  Flechas ↑ ↓ ← →  control manual (avanzar, retroceder, girar izq./der.)
  s                 dibujar un cuadrado
  t                 dibujar un triangulo equilatero
  r                 reiniciar la posicion de la tortuga (centro, theta = 0)
  p                 activar / desactivar el lapiz
  a                 trayectoria automatica que no sale de la ventana
  q                 detener completamente la tortuga
  w                 ir (sin dibujar) al inicio del renglon de escritura
  J D C G           letras de las iniciales (tambien en minuscula: j d c g)
  Shift+R / Shift+T / Shift+S   letras R, T y S (en minuscula son acciones)
  h                 mostrar la ayuda
  Ctrl+C            salir de forma segura

Modo demostracion (opcional, para grabar o capturar evidencias):
  ros2 run my_turtle_controller move_turtle --ros-args -p demo:=true
  recorre todas las funciones llamando a handle_key() con la misma
  secuencia de teclas que usaria una persona (ver DEMO_SEQUENCE).

Iniciales del equipo:
  Juan Diego Ruiz Trejo     -> J, D, R, T
  Carlos Guzman Sandoval    -> C, G, S

Arquitectura (resumen)
----------------------
  Publica:     /turtle1/cmd_vel          (geometry_msgs/msg/Twist)
  Se suscribe: /turtle1/pose             (turtlesim_msgs/msg/Pose)
  Clientes:    /turtle1/set_pen          (turtlesim_msgs/srv/SetPen)
               /turtle1/teleport_absolute (turtlesim_msgs/srv/TeleportAbsolute)
               /clear                    (std_srvs/srv/Empty)

Todo el comportamiento corre dentro de un unico timer (50 Hz por defecto).
Las figuras y letras se descomponen en una cola de "pasos" (Step) que el timer
ejecuta poco a poco, de modo que ninguna funcion automatica bloquea el nodo:
el teclado se sigue leyendo mientras la tortuga dibuja, y cualquier flecha o
la tecla q interrumpe la rutina en curso.
"""

import math
import os
import random
import select
import sys
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_srvs.srv import Empty

try:
    # ROS 2 Lyrical (y Kilted): las interfaces de turtlesim viven en turtlesim_msgs.
    from turtlesim_msgs.msg import Pose
    from turtlesim_msgs.srv import SetPen, TeleportAbsolute
except ImportError:  # pragma: no cover - compatibilidad con Jazzy/Humble
    from turtlesim.msg import Pose
    from turtlesim.srv import SetPen, TeleportAbsolute

try:
    import termios
    import tty
except ImportError:  # pragma: no cover - solo existe en Linux/macOS
    termios = None
    tty = None


# ---------------------------------------------------------------------------
# Constantes del mundo de turtlesim
# ---------------------------------------------------------------------------
WORLD_MIN = 0.0
WORLD_MAX = 11.088889          # tamano de la ventana de turtlesim [unidades]
CENTER = WORLD_MAX / 2.0       # 5.544445, posicion inicial de turtle1
SAFE_MARGIN = 0.6              # distancia minima a los bordes al planear figuras


def wrap_angle(angle):
    """Normaliza un angulo al intervalo (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, low, high):
    """Satura ``value`` entre ``low`` y ``high``."""
    return max(low, min(high, value))


def arc(cx, cy, rx, ry, start_deg, end_deg, step_deg=15.0):
    """
    Genera puntos de un arco eliptico en coordenadas normalizadas de la letra.

    Recorre de ``start_deg`` a ``end_deg`` (sentido antihorario si end > start,
    horario si end < start). Los puntos intermedios son de "paso" (no exigen
    precision) y el ultimo es preciso, para que la tortuga trace curvas suaves
    sin detenerse en cada punto.
    """
    span = end_deg - start_deg
    n = max(2, int(math.ceil(abs(span) / step_deg)))
    pts = []
    for i in range(1, n + 1):
        a = math.radians(start_deg + span * i / n)
        pts.append((cx + rx * math.cos(a), cy + ry * math.sin(a), i == n))
    return pts


def line(*points):
    """Lista de vertices rectos (todos precisos) en coordenadas de la letra."""
    return [(u, v, True) for (u, v) in points]


# ---------------------------------------------------------------------------
# Lectura de teclado no bloqueante
# ---------------------------------------------------------------------------
class KeyboardReader:
    """
    Lee el teclado de la terminal sin bloquear.

    Pone la terminal en modo *cbreak* (sin esperar Enter y sin eco) y traduce
    las secuencias de escape ANSI de las flechas (ESC [ A ... ESC [ D) a los
    nombres 'UP', 'DOWN', 'RIGHT' y 'LEFT'. Ctrl+C sigue funcionando porque
    cbreak conserva las senales. ``restore()`` deja la terminal como estaba.
    """

    ARROWS = {'A': 'UP', 'B': 'DOWN', 'C': 'RIGHT', 'D': 'LEFT'}

    def __init__(self):
        self.enabled = termios is not None and sys.stdin.isatty()
        self.fd = sys.stdin.fileno() if self.enabled else None
        self.old_settings = None
        self.buffer = ''
        if self.enabled:
            self.old_settings = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)

    def read_keys(self):
        """Devuelve la lista de teclas pulsadas desde la ultima llamada."""
        if not self.enabled:
            return []
        while select.select([self.fd], [], [], 0.0)[0]:
            data = os.read(self.fd, 64)
            if not data:
                break
            self.buffer += data.decode('utf-8', errors='ignore')
        return self._parse()

    def _parse(self):
        keys = []
        buf = self.buffer
        while buf:
            if buf[0] != '\x1b':
                keys.append(buf[0])
                buf = buf[1:]
                continue
            # Secuencia de escape: ESC [ ... final  o  ESC O final
            if len(buf) < 2:
                break  # falta el resto de la secuencia, esperar al proximo ciclo
            if buf[1] not in '[O':
                buf = buf[1:]  # ESC suelto: se descarta
                continue
            end = None
            for i in range(2, len(buf)):
                if '@' <= buf[i] <= '~':
                    end = i
                    break
            if end is None:
                break  # secuencia incompleta
            final = buf[end]
            if final in self.ARROWS:
                keys.append(self.ARROWS[final])
            buf = buf[end + 1:]
        self.buffer = buf
        return keys

    def restore(self):
        """Restaura la configuracion original de la terminal."""
        if self.enabled and self.old_settings is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)
            self.old_settings = None


# ---------------------------------------------------------------------------
# Pasos de la cola de movimiento
# ---------------------------------------------------------------------------
class Step:
    """
    Paso elemental de una rutina automatica.

    kind:
      'timed'    publica (v, w) durante ``duration`` segundos (lazo abierto)
      'goto'     va a (x, y) usando la pose como realimentacion (lazo cerrado)
      'turn_to'  gira en el sitio hasta el angulo absoluto ``theta``
      'pen'      fija el lapiz: on=True/False, o on=None para el estado del usuario
      'service'  llama un servicio asincrono y espera su respuesta
      'wander'   trayectoria automatica infinita dentro de la ventana
      'log'      imprime un mensaje
      'call'     ejecuta una funcion sin argumentos
    """

    def __init__(self, kind, **params):
        self.kind = kind
        self.started = False
        self.t0 = 0.0
        for key, value in params.items():
            setattr(self, key, value)


# ---------------------------------------------------------------------------
# Modo demostracion (opcional): recorre todas las funciones sin teclado
# ---------------------------------------------------------------------------
# Cada evento es una tupla. Las teclas pasan por el MISMO metodo handle_key()
# que usa el teclado real, asi que la demostracion ejecuta exactamente el
# mismo codigo que una persona presionando las teclas.
#   ('key', k)          pulsa la tecla k una vez
#   ('hold', k, s)      mantiene la tecla k presionada s segundos (repite cada 0.1 s)
#   ('wait', s)         espera s segundos
#   ('idle',)           espera a que termine la rutina en curso
#   ('checkpoint', n)   avisa al script de evidencias y espera su confirmacion
#   ('log', texto)      imprime un mensaje
DEMO_SEQUENCE = [
    ('log', 'DEMO: inicio. turtle2 se acerca a turtle1.'),
    ('wait', 4.0),
    ('log', 'DEMO 1/7: control manual con flechas'),
    ('hold', 'UP', 1.2), ('hold', 'LEFT', 0.6), ('hold', 'UP', 1.0),
    ('hold', 'RIGHT', 1.4), ('hold', 'UP', 0.8), ('hold', 'DOWN', 0.6),
    ('wait', 1.5),
    ('checkpoint', '01_movimiento_manual'),
    ('log', 'DEMO 2/7: tecla r y tecla s (cuadrado)'),
    ('key', 'r'), ('idle',), ('key', 's'), ('idle',), ('wait', 0.5),
    ('checkpoint', '02_cuadrado'),
    ('log', 'DEMO 3/7: tecla r y tecla t (triangulo)'),
    ('key', 'r'), ('idle',), ('key', 't'), ('idle',), ('wait', 0.5),
    ('checkpoint', '03_triangulo'),
    ('log', 'DEMO 4/7: tecla a (trayectoria automatica) durante 25 s'),
    ('key', 'r'), ('idle',), ('key', 'a'), ('wait', 25.0),
    ('checkpoint', '04_trayectoria_automatica'),
    ('key', 'q'), ('wait', 1.0),
    ('log', 'DEMO 5/7: tecla r y tecla p (lapiz apagado y encendido)'),
    ('key', 'r'), ('idle',),
    ('hold', 'UP', 0.8), ('key', 'p'), ('hold', 'LEFT', 0.7), ('hold', 'UP', 0.8),
    ('key', 'p'), ('hold', 'LEFT', 0.7), ('hold', 'UP', 0.8), ('wait', 1.2),
    ('checkpoint', '05_reinicio_lapiz'),
    ('log', 'DEMO 6/7: tecla w y letras J D R T C G S'),
    ('key', 'r'), ('idle',), ('key', 'w'), ('idle',),
    ('key', 'J'), ('key', 'D'), ('key', 'R'), ('key', 'T'),
    ('key', 'C'), ('key', 'G'), ('key', 'S'), ('idle',), ('wait', 1.0),
    ('checkpoint', '06_letras'),
    ('log', 'DEMO 7/7: lider-seguidor (turtle1 en modo automatico)'),
    ('key', 'r'), ('idle',), ('key', 'a'), ('wait', 10.0),
    ('checkpoint', '07_lider_seguidor'),
    ('checkpoint', 'consola'),
    ('checkpoint', 'rqt'),
    ('key', 'q'), ('wait', 1.0),
    ('log', 'DEMO: fin.'),
    ('checkpoint', 'fin'),
]

# Secuencia corta: solo arquitectura (salidas de consola y rqt_graph).
DEMO_ARQUITECTURA = [
    ('log', 'DEMO arquitectura: turtle1 en modo automatico'),
    ('wait', 4.0), ('key', 'a'), ('wait', 3.0),
    ('checkpoint', 'consola'),
    ('checkpoint', 'rqt'),
    ('key', 'q'), ('wait', 1.0),
    ('checkpoint', 'fin'),
]


class DemoRunner:
    """
    Ejecuta DEMO_SEQUENCE dentro del timer del nodo (sin bloquear).

    En cada 'checkpoint' escribe su nombre en <demo_dir>/checkpoint y espera
    a que el script scripts/lab4_completo.sh escriba ese mismo nombre en
    <demo_dir>/ack (despues de tomar la captura). Si nadie confirma en 300 s,
    continua igual.
    """

    def __init__(self, node, events, signal_dir):
        self.node = node
        self.events = deque(events)
        self.dir = signal_dir
        os.makedirs(self.dir, exist_ok=True)
        for name in ('checkpoint', 'ack'):
            try:
                os.remove(os.path.join(self.dir, name))
            except FileNotFoundError:
                pass
        self.current = None
        self.t0 = 0.0
        self.started = False
        self.next_repeat = 0.0
        self.finished = False

    def _signal(self, name):
        try:
            os.remove(os.path.join(self.dir, 'ack'))
        except FileNotFoundError:
            pass
        tmp = os.path.join(self.dir, 'checkpoint.tmp')
        with open(tmp, 'w') as f:
            f.write(name + '\n')
        os.replace(tmp, os.path.join(self.dir, 'checkpoint'))

    def _acked(self, name):
        """True si el script confirmo ESTE checkpoint (ack contiene su nombre)."""
        try:
            with open(os.path.join(self.dir, 'ack')) as f:
                return f.read().strip() == name
        except OSError:
            return False

    def tick(self, t):
        """Avanza la secuencia; nunca bloquea."""
        for _ in range(50):
            if self.current is None:
                if not self.events:
                    if not self.finished:
                        self.finished = True
                        self.node.get_logger().info('Demostracion terminada.')
                    return
                self.current = self.events.popleft()
                self.t0 = t
                self.started = False
                self.next_repeat = t
            ev = self.current
            kind = ev[0]
            if kind == 'key':
                self.node.handle_key(ev[1])
            elif kind == 'log':
                self.node.get_logger().info(ev[1])
            elif kind == 'wait':
                if t - self.t0 < ev[1]:
                    return
            elif kind == 'hold':
                if t - self.t0 < ev[2]:
                    if t >= self.next_repeat:
                        self.node.handle_key(ev[1])
                        self.next_repeat = t + 0.1
                    return
            elif kind == 'idle':
                if t - self.t0 < 0.3 or (not self.node.is_idle() and t - self.t0 < 180.0):
                    return
            elif kind == 'checkpoint':
                if not self.started:
                    self.started = True
                    self._signal(ev[1])
                    self.node.get_logger().info('CHECKPOINT %s (esperando captura)' % ev[1])
                    return
                if not self._acked(ev[1]) and t - self.t0 < 300.0:
                    return
            self.current = None


# ---------------------------------------------------------------------------
# Nodo principal
# ---------------------------------------------------------------------------
class TurtleController(Node):
    """Nodo que mueve a turtle1 con el teclado y ejecuta rutinas automaticas."""

    HELP = (
        '\n'
        '================ Lab 04 - move_turtle ================\n'
        '  Flechas      : mover (↑ adelante, ↓ atras, ← izq, → der)\n'
        '  s / t        : cuadrado / triangulo equilatero\n'
        '  r            : reiniciar posicion       p : lapiz on/off\n'
        '  a            : trayectoria automatica   q : detener\n'
        '  w            : ir al inicio del renglon para escribir letras\n'
        '  J D C G      : letras (tambien j d c g)\n'
        '  Shift+R T S  : letras R, T, S (Bloq Mayus APAGADO)\n'
        '  h            : ayuda                Ctrl+C : salir\n'
        '  Escriba las teclas en ESTA terminal, no en la ventana\n'
        '  de turtlesim.\n'
        '======================================================\n'
    )

    def __init__(self):
        super().__init__('turtle_controller')

        # ---------------- Parametros (modificables con --ros-args -p) -------
        self.linear_speed = self.declare_parameter('linear_speed', 2.0).value
        self.angular_speed = self.declare_parameter('angular_speed', 1.5).value
        self.manual_hold = self.declare_parameter('manual_hold', 0.5).value
        self.figure_side = self.declare_parameter('figure_side', 3.0).value
        self.figure_linear = self.declare_parameter('figure_linear_speed', 1.5).value
        self.figure_angular = self.declare_parameter('figure_angular_speed', 1.0).value
        self.draw_speed = self.declare_parameter('draw_speed', 2.0).value
        self.letter_height = self.declare_parameter('letter_height', 2.0).value
        self.letter_width = self.declare_parameter('letter_width', 1.0).value
        self.letter_spacing = self.declare_parameter('letter_spacing', 0.4).value
        self.wander_speed = self.declare_parameter('wander_speed', 2.0).value
        rate = self.declare_parameter('control_rate', 50.0).value
        demo = self.declare_parameter('demo', False).value
        demo_dir = self.declare_parameter('demo_dir', '/tmp/lab4_demo').value
        demo_mode = self.declare_parameter('demo_mode', 'completo').value

        # ---------------- Comunicacion ROS 2 --------------------------------
        self.cmd_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.pose_sub = self.create_subscription(
            Pose, '/turtle1/pose', self.pose_callback, 10)
        self.pen_client = self.create_client(SetPen, '/turtle1/set_pen')
        self.teleport_client = self.create_client(
            TeleportAbsolute, '/turtle1/teleport_absolute')
        self.clear_client = self.create_client(Empty, '/clear')

        # ---------------- Estado interno ------------------------------------
        self.pose = None                 # ultima pose recibida de turtle1
        self.queue = deque()             # pasos pendientes de la rutina actual
        self.current = None              # paso en ejecucion
        self.job = None                  # nombre de la rutina actual
        self.manual_cmd = (0.0, 0.0)     # (v, w) del control manual
        self.manual_until = 0.0          # instante en que expira el comando manual
        self.manual_active = False
        self.pen_on = True               # estado del lapiz elegido por el usuario
        self.pen_rgb = (255, 255, 255)   # trazo blanco sobre el fondo azul
        self.pen_width = 3
        self.next_letter_origin = None   # origen de la siguiente letra encolada
        self.wander_turning = False
        self.wander_target = 0.0

        # Asignacion tecla -> metodo (cada accion es un metodo independiente)
        self.key_actions = {
            's': self.draw_square,
            't': self.draw_triangle,
            'r': self.reset_turtle,
            'p': self.toggle_pen, 'P': self.toggle_pen,
            'a': self.start_auto_trajectory, 'A': self.start_auto_trajectory,
            'q': self.stop_turtle, 'Q': self.stop_turtle,
            'w': self.go_to_writing_start, 'W': self.go_to_writing_start,
            'h': self.print_help, 'H': self.print_help, '?': self.print_help,
        }
        self.letter_actions = {
            'J': self.draw_letter_j, 'j': self.draw_letter_j,
            'D': self.draw_letter_d, 'd': self.draw_letter_d,
            'R': self.draw_letter_r,
            'T': self.draw_letter_t,
            'C': self.draw_letter_c, 'c': self.draw_letter_c,
            'G': self.draw_letter_g, 'g': self.draw_letter_g,
            'S': self.draw_letter_s,
        }
        self.manual_keys = {
            'UP': (self.linear_speed, 0.0),
            'DOWN': (-self.linear_speed, 0.0),
            'LEFT': (0.0, self.angular_speed),
            'RIGHT': (0.0, -self.angular_speed),
        }

        self.keyboard = KeyboardReader()
        seq = DEMO_ARQUITECTURA if demo_mode == 'arquitectura' else DEMO_SEQUENCE
        self.demo = DemoRunner(self, seq, demo_dir) if demo else None
        if self.demo is not None:
            self.get_logger().info('MODO DEMOSTRACION: se ejecutaran todas las funciones '
                                   'automaticamente (mismas teclas, sin teclado).')
        elif not self.keyboard.enabled:
            self.get_logger().warn(
                'La entrada estandar no es una terminal: el teclado esta '
                'deshabilitado. Ejecute el nodo con "ros2 run", no con launch.')

        # Lapiz inicial (se aplica cuando el servicio este disponible)
        self.queue.append(self._pen_step(None))
        self.timer = self.create_timer(1.0 / rate, self.control_loop)
        print(self.HELP, flush=True)
        self.get_logger().info('Nodo turtle_controller listo.')

    # =====================================================================
    # Callbacks basicos
    # =====================================================================
    def pose_callback(self, msg):
        """Guarda la pose de turtle1 (x, y, theta) publicada por turtlesim."""
        self.pose = msg

    def now(self):
        """Tiempo actual del reloj del nodo en segundos."""
        return self.get_clock().now().nanoseconds * 1e-9

    def publish_cmd(self, v, w):
        """Publica un Twist con velocidad lineal v [u/s] y angular w [rad/s]."""
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def control_loop(self):
        """Ciclo principal (timer): teclado, control manual y rutina automatica."""
        for key in self.keyboard.read_keys():
            self.handle_key(key)

        t = self.now()
        if self.demo is not None:
            self.demo.tick(t)
        if self.manual_active:
            if t < self.manual_until:
                self.publish_cmd(*self.manual_cmd)
                return
            self.manual_active = False
            self.publish_cmd(0.0, 0.0)

        self.run_queue(t)

    # =====================================================================
    # Teclado
    # =====================================================================
    def handle_key(self, key):
        """Despacha una tecla a la accion correspondiente."""
        if key in self.manual_keys:
            self.manual_move(key)
        elif key in self.key_actions:
            self.key_actions[key]()
        elif key in self.letter_actions:
            self.letter_actions[key]()

    def is_idle(self):
        """True si no hay rutina, paso en curso ni control manual activo."""
        return (self.job is None and self.current is None and not self.queue
                and not self.manual_active)

    def print_help(self):
        """Muestra la tabla de teclas en la terminal."""
        print(self.HELP, flush=True)

    # =====================================================================
    # 1) Control manual
    # =====================================================================
    def manual_move(self, key):
        """
        Movimiento manual con flechas.

        Cada pulsacion mantiene la velocidad durante ``manual_hold`` segundos;
        al dejar la tecla presionada, la repeticion del teclado renueva el
        comando y el movimiento es continuo. Cancela cualquier rutina activa.
        """
        if self.job is not None:
            self.cancel_job('control manual')
        self.manual_cmd = self.manual_keys[key]
        self.manual_until = self.now() + self.manual_hold
        self.manual_active = True

    # =====================================================================
    # 2) Acciones complementarias y trayectorias automaticas
    # =====================================================================
    def draw_square(self):
        """
        Tecla s: dibuja un cuadrado de lado ``figure_side`` en sentido antihorario.

        Lazo abierto por tiempo: cada lado se recorre a v = figure_linear_speed
        durante t = L / v, y cada esquina gira a w = figure_angular_speed
        durante t = (pi/2) / w. Con los valores por defecto: v = 1.5 u/s,
        t_lado = 2.0 s, w = 1.0 rad/s, t_giro = 1.571 s.
        """
        side = self.figure_side
        steps = self._figure_steps(side, 4, math.pi / 2.0)
        self.start_job('cuadrado', steps)

    def draw_triangle(self):
        """
        Tecla t: dibuja un triangulo equilatero de lado ``figure_side``.

        Igual que el cuadrado pero con 3 lados y giros exteriores de 120°
        (2*pi/3 rad): t_giro = (2*pi/3) / w = 2.094 s con w = 1.0 rad/s.
        """
        side = self.figure_side
        steps = self._figure_steps(side, 3, 2.0 * math.pi / 3.0)
        self.start_job('triangulo', steps)

    def _figure_steps(self, side, n_sides, turn_angle):
        """Construye los pasos de un poligono regular (lazo abierto por tiempo)."""
        v = self.figure_linear
        w = self.figure_angular
        t_side = side / v
        t_turn = turn_angle / w
        steps = self._ensure_polygon_fits(side, n_sides, turn_angle)
        for _ in range(n_sides):
            steps.append(Step('timed', v=v, w=0.0, duration=t_side))
            steps.append(Step('timed', v=0.0, w=w, duration=t_turn))
        steps.append(Step('log', text='Figura terminada (v=%.2f u/s, t_lado=%.2f s, '
                                      'w=%.2f rad/s, t_giro=%.2f s).'
                                      % (v, t_side, w, t_turn)))
        return steps

    def _ensure_polygon_fits(self, side, n_sides, turn_angle):
        """
        Verifica que el poligono quepa en la ventana desde la pose actual.

        Si algun vertice quedaria fuera, agrega pasos para llevar la tortuga
        (sin dibujar) a un punto de inicio seguro con theta = 0.
        """
        if self.pose is None:
            return []
        x, y, th = self.pose.x, self.pose.y, self.pose.theta
        lo, hi = SAFE_MARGIN, WORLD_MAX - SAFE_MARGIN
        fits = True
        for _ in range(n_sides):
            x += side * math.cos(th)
            y += side * math.sin(th)
            th += turn_angle
            if not (lo <= x <= hi and lo <= y <= hi):
                fits = False
                break
        if fits:
            return []
        start_x = CENTER - side / 2.0
        start_y = CENTER - side / 2.0
        self.get_logger().info('La figura no cabe desde aqui: me reubico en '
                               '(%.2f, %.2f).' % (start_x, start_y))
        return [self._pen_step(False),
                Step('goto', x=start_x, y=start_y, precise=True, vmax=2.5),
                Step('turn_to', theta=0.0),
                self._pen_step(None)]

    def reset_turtle(self):
        """
        Tecla r: reinicia la tortuga al centro con theta = 0 y borra el dibujo.

        Usa servicios: set_pen (levantar lapiz para no rayar), teleport_absolute
        (llevarla al centro), /clear (borrar trazos) y set_pen (restaurar).
        No se usa /reset porque eliminaria a turtle2.
        """
        req = TeleportAbsolute.Request()
        req.x = CENTER
        req.y = CENTER
        req.theta = 0.0
        steps = [
            self._pen_step(False),
            Step('service', client=self.teleport_client, request=req,
                 label='teleport_absolute'),
            Step('service', client=self.clear_client, request=Empty.Request(),
                 label='clear'),
            self._pen_step(None),
            Step('log', text='Tortuga reiniciada en el centro.'),
        ]
        self.start_job('reinicio', steps)

    def toggle_pen(self):
        """Tecla p: activa o desactiva el lapiz (servicio /turtle1/set_pen)."""
        self.pen_on = not self.pen_on
        self._call_set_pen(self.pen_on)
        self.get_logger().info('Lapiz %s.' % ('ACTIVADO' if self.pen_on else 'DESACTIVADO'))

    def start_auto_trajectory(self):
        """
        Tecla a: trayectoria automatica tipo "billar" dentro de la ventana.

        La tortuga avanza en linea recta a ``wander_speed``. En cada ciclo se
        proyecta un punto 1.2 unidades adelante; si ese punto sale del
        rectangulo seguro [0.6, 10.49], la tortuga se detiene, gira en el sitio
        hacia el centro (con una desviacion aleatoria de +-45°) y continua.
        Asi nunca toca los bordes. Sigue hasta pulsar q, una flecha u otra rutina.
        """
        self.wander_turning = False
        self.start_job('trayectoria automatica', [Step('wander')])

    def stop_turtle(self):
        """Tecla q: cancela cualquier rutina y detiene la tortuga (v = w = 0)."""
        self.cancel_job('tecla q')
        self.manual_active = False
        self.publish_cmd(0.0, 0.0)
        self.get_logger().info('Tortuga detenida.')

    # =====================================================================
    # 3) Letras personalizadas
    # =====================================================================
    # Cada letra se define en un recuadro normalizado [0, 1] x [0, 1]
    # (u hacia la derecha, v hacia arriba) que luego se escala a
    # letter_width x letter_height. Un "trazo" es una lista de puntos
    # (u, v, preciso); entre trazos el lapiz se levanta.

    def draw_letter_j(self):
        """
        Letra J (Juan): barra superior, asta vertical y gancho inferior.

        Trazo: (0.25,1) -> (1,1) -> regreso a (0.7,1) -> baja a (0.7,0.3) ->
        semicirculo horario con centro (0.35,0.3) que termina en (0,0.3).
        """
        strokes = [line((0.25, 1.0), (1.0, 1.0), (0.7, 1.0), (0.7, 0.3))
                   + arc(0.35, 0.3, 0.35, 0.3, 0.0, -180.0)]
        self._plan_letter('J', strokes)

    def draw_letter_d(self):
        """
        Letra D (Diego): asta vertical cerrada por un semicirculo a la derecha.

        Trazo: (0,0) -> (0,1) -> (0.4,1) -> media elipse horaria con centro
        (0.4,0.5) y radios (0.6, 0.5) -> (0.4,0) -> (0,0).
        """
        strokes = [line((0.0, 0.0), (0.0, 1.0), (0.4, 1.0))
                   + arc(0.4, 0.5, 0.6, 0.5, 90.0, -90.0)
                   + line((0.0, 0.0))]
        self._plan_letter('D', strokes)

    def draw_letter_r(self):
        """
        Letra R (Ruiz): asta, bucle superior y pierna diagonal.

        Trazo: (0,0) -> (0,1) -> (0.5,1) -> media elipse horaria con centro
        (0.5,0.75) -> (0,0.5) -> (0.45,0.5) -> pierna hasta (1,0).
        Se activa con Shift+R porque la r minuscula reinicia la tortuga.
        """
        strokes = [line((0.0, 0.0), (0.0, 1.0), (0.5, 1.0))
                   + arc(0.5, 0.75, 0.45, 0.25, 90.0, -90.0)
                   + line((0.0, 0.5), (0.45, 0.5), (1.0, 0.0))]
        self._plan_letter('R', strokes)

    def draw_letter_t(self):
        """
        Letra T (Trejo): barra superior y asta central.

        Trazo: (0,1) -> (1,1) -> regreso a (0.5,1) -> (0.5,0).
        Se activa con Shift+T porque la t minuscula dibuja el triangulo.
        """
        strokes = [line((0.0, 1.0), (1.0, 1.0), (0.5, 1.0), (0.5, 0.0))]
        self._plan_letter('T', strokes)

    def draw_letter_c(self):
        """
        Letra C (Carlos): arco de elipse abierto a la derecha.

        Arco antihorario con centro (0.5,0.5), radios (0.5,0.5), de 45° a 315°.
        """
        strokes = [[(0.5 + 0.5 * math.cos(math.radians(45.0)),
                     0.5 + 0.5 * math.sin(math.radians(45.0)), True)]
                   + arc(0.5, 0.5, 0.5, 0.5, 45.0, 315.0)]
        self._plan_letter('C', strokes)

    def draw_letter_g(self):
        """
        Letra G (Guzman): arco como la C que se cierra hasta la derecha y barra.

        Arco antihorario con centro (0.5,0.5) de 45° a 360° (termina en
        (1,0.5)) y luego barra horizontal hacia adentro hasta (0.55,0.5).
        """
        strokes = [[(0.5 + 0.5 * math.cos(math.radians(45.0)),
                     0.5 + 0.5 * math.sin(math.radians(45.0)), True)]
                   + arc(0.5, 0.5, 0.5, 0.5, 45.0, 360.0)
                   + line((0.55, 0.5))]
        self._plan_letter('G', strokes)

    def draw_letter_s(self):
        """
        Letra S (Sandoval): dos semielipses encadenadas.

        Arco superior antihorario con centro (0.5,0.75) de 30° a 270°
        (termina en el centro (0.5,0.5)) y arco inferior horario con centro
        (0.5,0.25) de 90° a -150°. Se activa con Shift+S porque la s
        minuscula dibuja el cuadrado.
        """
        start = (0.5 + 0.5 * math.cos(math.radians(30.0)),
                 0.75 + 0.25 * math.sin(math.radians(30.0)), True)
        strokes = [[start]
                   + arc(0.5, 0.75, 0.5, 0.25, 30.0, 270.0)
                   + arc(0.5, 0.25, 0.5, 0.25, 90.0, -150.0)]
        self._plan_letter('S', strokes)

    def go_to_writing_start(self):
        """
        Tecla w: lleva la tortuga, sin dibujar, al inicio del renglon de escritura.

        El renglon empieza en la esquina superior izquierda (x = 0.6, y = 7.49)
        con theta = 0. Con letras de 1.0 x 2.0 y separacion 0.4, las siete
        iniciales J D R T C G S caben en una sola linea.
        """
        x = SAFE_MARGIN
        y = WORLD_MAX - SAFE_MARGIN - self.letter_height - 1.0
        steps = [self._pen_step(False),
                 Step('goto', x=x, y=y, precise=True, vmax=2.5),
                 Step('turn_to', theta=0.0),
                 self._pen_step(None),
                 Step('log', text='Lista para escribir en (%.2f, %.2f).' % (x, y))]
        self.start_job('inicio de escritura', steps)

    def _plan_letter(self, name, strokes):
        """
        Convierte los trazos normalizados en pasos 'goto' en coordenadas reales.

        Si ya se esta dibujando una letra, la nueva se encola a la derecha
        (permite escribir palabras, p. ej. J D R T). Si no hay espacio en la
        linea, continua en un renglon mas abajo. El lapiz se levanta para ir
        al inicio de cada trazo y al final se deja la tortuga lista para la
        siguiente letra.
        """
        if self.pose is None:
            self.get_logger().warn('Aun no hay pose de turtle1; intente de nuevo.')
            return
        w, h, gap = self.letter_width, self.letter_height, self.letter_spacing
        lo = SAFE_MARGIN
        hi_x = WORLD_MAX - SAFE_MARGIN - w
        hi_y = WORLD_MAX - SAFE_MARGIN - h

        appending = self.job == 'letras' and self.next_letter_origin is not None
        if appending:
            ox, oy = self.next_letter_origin
        else:
            ox, oy = self.pose.x, self.pose.y
        if ox > hi_x:                       # salto de linea
            ox, oy = lo, oy - (h + gap)
        if oy < lo:                         # sin espacio abajo: volver arriba
            oy = hi_y
        ox, oy = clamp(ox, lo, hi_x), clamp(oy, lo, hi_y)

        steps = [Step('log', text='Dibujando la letra %s en (%.2f, %.2f).'
                                  % (name, ox, oy))]
        for stroke in strokes:
            first = True
            for (u, v, precise) in stroke:
                x, y = ox + u * w, oy + v * h
                if first:
                    steps += [self._pen_step(False),
                              Step('goto', x=x, y=y, precise=True, vmax=2.5),
                              self._pen_step(None)]
                    first = False
                else:
                    steps.append(Step('goto', x=x, y=y, precise=precise,
                                      vmax=self.draw_speed))
        nxt = (ox + w + gap, oy)
        steps += [self._pen_step(False),
                  Step('goto', x=min(nxt[0], WORLD_MAX - SAFE_MARGIN), y=oy,
                       precise=True, vmax=2.5),
                  Step('turn_to', theta=0.0),
                  self._pen_step(None),
                  Step('log', text='Letra %s terminada.' % name)]
        self.next_letter_origin = nxt

        if appending:
            self.queue.extend(steps)
        else:
            self.start_job('letras', steps)

    # =====================================================================
    # Gestion de rutinas (cola de pasos no bloqueante)
    # =====================================================================
    def start_job(self, name, steps):
        """Cancela la rutina actual (si la hay) e inicia una nueva."""
        if self.job is not None:
            self.cancel_job('nueva rutina: %s' % name)
        self.manual_active = False
        self.job = name
        if name != 'letras':
            self.next_letter_origin = None
        self.queue.extend(steps)
        self.queue.append(Step('call', fn=self._finish_job))
        self.get_logger().info('Iniciando: %s.' % name)

    def _finish_job(self):
        self.job = None
        self.next_letter_origin = None

    def cancel_job(self, reason=''):
        """Vacia la cola, detiene la tortuga y restaura el lapiz del usuario."""
        had_job = self.job is not None or self.current is not None
        self.queue.clear()
        self.current = None
        self.job = None
        self.next_letter_origin = None
        self.publish_cmd(0.0, 0.0)
        if had_job:
            self._call_set_pen(self.pen_on)
            self.get_logger().info('Rutina cancelada (%s).' % reason)

    def run_queue(self, t):
        """Ejecuta un ciclo del paso actual y avanza la cola cuando termina."""
        # Se procesan en el mismo ciclo los pasos instantaneos (log, call, pen
        # ya respondido) para no perder tiempo entre segmentos de movimiento.
        for _ in range(20):
            if self.current is None:
                if not self.queue:
                    return
                self.current = self.queue.popleft()
            step = self.current
            if not step.started:
                step.started = True
                step.t0 = t
            done = self.execute_step(step, t)
            if not done:
                return
            self.current = None

    def execute_step(self, step, t):
        """Ejecuta un paso. Devuelve True cuando el paso termino."""
        kind = step.kind
        if kind == 'timed':
            if t - step.t0 >= step.duration:
                self.publish_cmd(0.0, 0.0)
                return True
            self.publish_cmd(step.v, step.w)
            return False
        if kind == 'goto':
            return self._step_goto(step)
        if kind == 'turn_to':
            return self._step_turn_to(step)
        if kind == 'service':
            return self._step_service(step, t)
        if kind == 'pen':
            if step.request is None:
                value = self.pen_on if step.on is None else step.on
                step.request = self._pen_request(value)
            return self._step_service(step, t)
        if kind == 'wander':
            self._step_wander()
            return False
        if kind == 'log':
            self.get_logger().info(step.text)
            return True
        if kind == 'call':
            step.fn()
            return True
        self.get_logger().error('Paso desconocido: %s' % kind)
        return True

    # ------------------------- Controladores ------------------------------
    def _step_goto(self, step):
        """
        Lleva la tortuga al punto (x, y) con un controlador proporcional.

        - Si el error de orientacion es grande (esquina), primero gira en el
          sitio hasta alinearse (|error| < 0.02 rad) y luego avanza.
        - Mientras avanza corrige el rumbo con w = Kw * error.
        - Puntos "precisos" (vertices) frenan al llegar (tolerancia 0.05);
          puntos "de paso" (curvas) se atraviesan sin frenar (tolerancia 0.12).
        """
        if self.pose is None:
            return False
        dx = step.x - self.pose.x
        dy = step.y - self.pose.y
        dist = math.hypot(dx, dy)
        tol = 0.05 if step.precise else 0.12
        if dist < tol:
            if step.precise:
                self.publish_cmd(0.0, 0.0)
            return True
        err = wrap_angle(math.atan2(dy, dx) - self.pose.theta)

        if not hasattr(step, 'aligning'):
            step.aligning = abs(err) > (0.25 if step.precise else 0.6)
        if step.aligning:
            if abs(err) < 0.02:
                step.aligning = False
            else:
                w = clamp(8.0 * err, -3.0, 3.0)
                if abs(w) < 0.4:
                    w = math.copysign(0.4, err)
                self.publish_cmd(0.0, w)
                return False
        if dist > 0.2 and abs(err) > 1.0:
            step.aligning = True        # se desvio demasiado: realinear
            self.publish_cmd(0.0, 0.0)
            return False

        if step.precise:
            v = clamp(4.0 * dist, 0.4, step.vmax)
        else:
            v = step.vmax
        v *= max(0.0, math.cos(err))
        w = clamp(6.0 * err, -3.0, 3.0)
        self.publish_cmd(v, w)
        return False

    def _step_turn_to(self, step):
        """Gira en el sitio hasta el angulo absoluto ``theta`` (P con saturacion)."""
        if self.pose is None:
            return False
        err = wrap_angle(step.theta - self.pose.theta)
        if abs(err) < 0.01:
            self.publish_cmd(0.0, 0.0)
            return True
        w = clamp(8.0 * err, -3.0, 3.0)
        if abs(w) < 0.3:
            w = math.copysign(0.3, err)
        self.publish_cmd(0.0, w)
        return False

    def _step_wander(self):
        """Un ciclo de la trayectoria automatica (ver start_auto_trajectory)."""
        if self.pose is None:
            return
        x, y, th = self.pose.x, self.pose.y, self.pose.theta
        lo, hi = SAFE_MARGIN, WORLD_MAX - SAFE_MARGIN
        if self.wander_turning:
            err = wrap_angle(self.wander_target - th)
            if abs(err) < 0.03:
                self.wander_turning = False
            else:
                self.publish_cmd(0.0, clamp(5.0 * err, -3.0, 3.0))
                return
        look = 1.2
        lx, ly = x + look * math.cos(th), y + look * math.sin(th)
        if not (lo <= lx <= hi and lo <= ly <= hi):
            to_center = math.atan2(CENTER - y, CENTER - x)
            self.wander_target = wrap_angle(
                to_center + random.uniform(-math.pi / 4, math.pi / 4))
            self.wander_turning = True
            self.publish_cmd(0.0, 0.0)
            return
        self.publish_cmd(self.wander_speed, 0.0)

    # ------------------------- Servicios ---------------------------------
    def _step_service(self, step, t):
        """Llama un servicio de forma asincrona y espera (sin bloquear) la respuesta."""
        if not hasattr(step, 'future'):
            if not step.client.service_is_ready():
                if t - step.t0 > 3.0:
                    self.get_logger().error(
                        'Servicio %s no disponible; se omite.' % step.label)
                    return True
                return False
            step.future = step.client.call_async(step.request)
            step.t_call = t
            return False
        if step.future.done():
            if step.future.exception() is not None:
                self.get_logger().error('Error en %s: %s'
                                        % (step.label, step.future.exception()))
            return True
        if t - step.t_call > 3.0:
            self.get_logger().error('Sin respuesta de %s; se continua.' % step.label)
            return True
        return False

    def _pen_request(self, on):
        req = SetPen.Request()
        req.r, req.g, req.b = self.pen_rgb
        req.width = self.pen_width
        req.off = 0 if on else 1
        return req

    def _pen_step(self, on):
        """
        Paso que fija el lapiz mediante /turtle1/set_pen.

        on=True/False fuerza el estado; on=None aplica el estado elegido por el
        usuario con la tecla p (se evalua justo al ejecutar el paso).
        """
        return Step('pen', on=on, client=self.pen_client, request=None,
                    label='set_pen')

    def _call_set_pen(self, on):
        """Llamada directa (sin esperar respuesta) a /turtle1/set_pen."""
        if self.pen_client.service_is_ready():
            self.pen_client.call_async(self._pen_request(on))
        else:
            self.get_logger().warn('Servicio /turtle1/set_pen no disponible.')


def main(args=None):
    """Punto de entrada: crea el nodo y garantiza una salida segura."""
    rclpy.init(args=args)
    node = TurtleController()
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
        # Finalizacion segura: detener la tortuga y devolver la terminal.
        try:
            if rclpy.ok():
                node.publish_cmd(0.0, 0.0)
        except Exception:  # noqa: BLE001
            pass
        node.keyboard.restore()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print('\nmove_turtle finalizado. La tortuga quedo detenida.', flush=True)


if __name__ == '__main__':
    main()
