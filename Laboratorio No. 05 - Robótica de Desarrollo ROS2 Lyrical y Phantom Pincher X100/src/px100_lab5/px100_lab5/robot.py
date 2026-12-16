"""Interfaz común con el robot: ROS 2 (simulado en RViz o real) u offline.

Todos los programas del laboratorio hablan con esta clase y nunca escriben
directamente en /pincher/command. Así cada comando pasa por las mismas
verificaciones de seguridad y por la corrección de cero de la Actividad 5.

* RobotROS: publica en /pincher/command (sensor_msgs/JointState, radianes) a
  una tasa fija y lee /joint_states. Sirve igual con use_hardware:=false
  (RViz) y con use_hardware:=true (robot real).
* RobotOffline: modelo sencillo de servo en tiempo virtual, sin ROS. Sirve
  para probar los programas y generar gráficas de referencia en cualquier PC.
"""

from __future__ import annotations

import csv
import math
import threading
import time
from pathlib import Path
from typing import Callable, List, Optional, Sequence

import numpy as np

from px100_lab5.config import Config
from px100_lab5.kinematics import cinematica_directa
from px100_lab5.safety import FueraDeLimites, Seguridad
from px100_lab5 import trajectories as tr


class Registro:
    """Historial de una ejecución: deseado, enviado y medido (grados)."""

    def __init__(self, nombres: Sequence[str]) -> None:
        self.nombres = list(nombres)
        self.t: List[float] = []
        self.des: List[np.ndarray] = []
        self.cmd: List[np.ndarray] = []
        self.med: List[np.ndarray] = []
        self.etiquetas: List[str] = []

    def agregar(self, t, des, cmd, med, etiqueta: str = '') -> None:
        self.t.append(float(t))
        self.des.append(np.asarray(des, float))
        self.cmd.append(np.asarray(cmd, float))
        self.med.append(np.full(len(self.nombres), np.nan) if med is None else np.asarray(med, float))
        self.etiquetas.append(etiqueta)

    def extender(self, otro: 'Registro', desfase: Optional[float] = None) -> None:
        if not otro.t:
            return
        if desfase is None:
            desfase = (self.t[-1] if self.t else 0.0) - otro.t[0]
        for k in range(len(otro.t)):
            self.agregar(otro.t[k] + desfase, otro.des[k], otro.cmd[k], otro.med[k], otro.etiquetas[k])

    def arrays(self):
        return (np.asarray(self.t), np.vstack(self.des), np.vstack(self.cmd), np.vstack(self.med))

    def __len__(self) -> int:
        return len(self.t)

    def guardar_csv(self, ruta: Path) -> Path:
        ruta = Path(ruta)
        ruta.parent.mkdir(parents=True, exist_ok=True)
        with open(ruta, 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['t'] + [f'des_{n}' for n in self.nombres] + [f'cmd_{n}' for n in self.nombres]
                       + [f'med_{n}' for n in self.nombres] + ['etiqueta'])
            for k in range(len(self.t)):
                w.writerow([f'{self.t[k]:.4f}'] + [f'{v:.3f}' for v in self.des[k]]
                           + [f'{v:.3f}' for v in self.cmd[k]] + [f'{v:.3f}' for v in self.med[k]]
                           + [self.etiquetas[k]])
        return ruta

    @classmethod
    def leer_csv(cls, ruta: Path) -> 'Registro':
        with open(ruta, encoding='utf-8') as f:
            filas = list(csv.reader(f))
        cab = filas[0]
        nombres = [c[4:] for c in cab if c.startswith('des_')]
        n = len(nombres)
        reg = cls(nombres)
        for fila in filas[1:]:
            v = [float(x) for x in fila[1:1 + 3 * n]]
            reg.agregar(float(fila[0]), v[:n], v[n:2 * n], v[2 * n:3 * n], fila[-1] if len(fila) > 3 * n + 1 else '')
        return reg


class Detenido(Exception):
    """La ejecución se interrumpió a pedido del usuario."""


class RobotBase:
    modo = 'base'

    def __init__(self, cfg: Config) -> None:
        self.cfg = cfg
        self.seg = Seguridad(cfg)
        self.nombres = cfg.nombres
        self.joint_names = cfg.joint_names
        self.offsets = np.asarray(cfg.offsets_deg, float)
        self.dt = 1.0 / float(cfg.ejecucion['frecuencia_hz'])
        self.v_max = float(cfg.ejecucion['velocidad_max'])
        self.v_limite = float(cfg.ejecucion.get('velocidad_limite', 120.0))
        self.t_min = float(cfg.ejecucion.get('duracion_min', 1.0))
        self.tol = float(cfg.ejecucion.get('tolerancia_llegada', 2.0))
        self.t_espera = float(cfg.ejecucion.get('tiempo_espera_llegada', 4.0))
        self.ultimo_deseado: Optional[np.ndarray] = None
        self._detener = threading.Event()
        self.usar_correccion = True

    # ---- a implementar por cada backend ----------------------------------
    def ahora(self) -> float:
        raise NotImplementedError

    def dormir_hasta(self, t: float) -> None:
        raise NotImplementedError

    def _publicar(self, q_cmd_deg: np.ndarray) -> None:
        raise NotImplementedError

    def medir(self) -> Optional[np.ndarray]:
        """Última posición reportada por /joint_states (grados) o None."""
        raise NotImplementedError

    def cerrar(self) -> None:
        pass

    # ---- utilidades comunes ----------------------------------------------
    def info(self, texto: str) -> None:
        print(texto, flush=True)

    def detener(self) -> None:
        self._detener.set()

    def reanudar(self) -> None:
        self._detener.clear()

    def comando_corregido(self, q_des: Sequence[float]) -> np.ndarray:
        q = np.asarray(q_des, float).copy()
        if self.usar_correccion:
            q = q + self.offsets[: len(q)]
        return q

    def medir_corregido(self) -> Optional[np.ndarray]:
        """Posición reportada por los servos, comparable con la deseada.

        La corrección de cero actúa sobre el comando (q_enviado = q_deseado +
        offset) para que la posición reportada coincida con la deseada; por eso
        la lectura se compara directamente con q_deseado.
        """
        return self.medir()

    def q_referencia(self) -> np.ndarray:
        """Último valor deseado (sin ruido de medición) o, si no hay, el medido."""
        if self.ultimo_deseado is not None:
            return self.ultimo_deseado.copy()
        return self.q_actual()

    def punto_de_partida(self) -> np.ndarray:
        """Inicio de un movimiento: lo último comandado si el robot está ahí.

        Partir de lo comandado (y no de la lectura con ruido) evita que el
        primer tramo herede errores de medición. Si el robot está lejos de lo
        último comandado (por ejemplo, tras desactivar el torque) se parte de
        la posición medida, recortada a los límites seguros.
        """
        medido = self.q_actual()
        if self.ultimo_deseado is not None and np.all(np.abs(medido - self.ultimo_deseado) < 5.0):
            return self.ultimo_deseado.copy()
        inf, sup = self.cfg.limites_deg
        return np.clip(medido, inf, sup)

    def q_actual(self) -> np.ndarray:
        m = self.medir_corregido()
        if m is not None and np.all(np.isfinite(m)):
            return m
        if self.ultimo_deseado is not None:
            return self.ultimo_deseado.copy()
        return np.asarray(self.cfg.home_deg, float)

    def enviar(self, q_des: Sequence[float], verificar: bool = True) -> np.ndarray:
        q_des = np.asarray(q_des, float)
        if verificar:
            self.seg.exigir(q_des)
        q_cmd = self.comando_corregido(q_des)
        self._publicar(q_cmd)
        self.ultimo_deseado = q_des.copy()
        return q_cmd

    def ejecutar(self, tray: tr.Trayectoria, etiqueta: str = '', verificar: bool = True,
                 registro: Optional[Registro] = None,
                 al_paso: Optional[Callable[[float, np.ndarray], None]] = None) -> Registro:
        """Envía la trayectoria muestra a muestra en tiempo real (o virtual)."""
        if verificar:
            self.seg.exigir_trayectoria(tray.q, etiqueta or tray.nombre)
            self.seg.exigir_velocidad(tray.t, tray.q, self.v_limite, etiqueta or tray.nombre)
        reg = registro if registro is not None else Registro(self.nombres)
        t0 = self.ahora()
        for k in range(len(tray.t)):
            if self._detener.is_set():
                raise Detenido(etiqueta)
            self.dormir_hasta(t0 + tray.t[k])
            q_cmd = self.enviar(tray.q[k], verificar=False)
            med = self.medir_corregido()
            reg.agregar(self.ahora() - t0, tray.q[k], q_cmd, med, etiqueta)
            if al_paso is not None:
                al_paso(tray.t[k], tray.q[k])
        return reg

    def mover_a(self, q_obj: Sequence[float], metodo: str = 'quintica', T: Optional[float] = None,
                etiqueta: str = '', registro: Optional[Registro] = None,
                esperar: bool = True) -> Registro:
        q_obj = np.asarray(q_obj, float)
        self.seg.exigir(q_obj, etiqueta or 'destino')
        q0 = self.punto_de_partida()
        tray = tr.entre(q0, q_obj, metodo, self.dt, self.v_max, T, self.t_min)
        reg = self.ejecutar(tray, etiqueta, registro=registro)
        if esperar:
            self.esperar_llegada(q_obj, registro=reg, etiqueta=etiqueta)
        return reg

    def mantener(self, q: Sequence[float], T: float, etiqueta: str = '',
                 registro: Optional[Registro] = None) -> Registro:
        return self.ejecutar(tr.parada(q, T, self.dt), etiqueta, registro=registro)

    def esperar_llegada(self, q_obj: Sequence[float], tol: Optional[float] = None,
                        timeout: Optional[float] = None, registro: Optional[Registro] = None,
                        etiqueta: str = '') -> bool:
        tol = self.tol if tol is None else tol
        timeout = self.t_espera if timeout is None else timeout
        q_obj = np.asarray(q_obj, float)
        t0 = self.ahora()
        t_reg0 = registro.t[-1] if registro is not None and len(registro) else 0.0
        while True:
            m = self.medir_corregido()
            if registro is not None:
                registro.agregar(t_reg0 + self.ahora() - t0 + self.dt, q_obj,
                                 self.comando_corregido(q_obj), m, etiqueta)
            if m is not None and np.all(np.abs(m - q_obj) <= tol):
                return True
            if self.ahora() - t0 > timeout:
                if m is not None:
                    err = np.abs(m - q_obj)
                    peor = int(np.argmax(err))
                    self.info(f'  aviso: {self.nombres[peor]} no llegó (error {err[peor]:.1f}°)')
                return False
            self.dormir_hasta(self.ahora() + self.dt)

    def home(self, etiqueta: str = 'HOME', registro: Optional[Registro] = None) -> Registro:
        return self.mover_a(self.cfg.home_deg, etiqueta=etiqueta, registro=registro)

    def tcp(self, q_deg: Optional[Sequence[float]] = None) -> dict:
        q = self.q_actual() if q_deg is None else np.asarray(q_deg, float)
        return cinematica_directa(np.radians(q[:4]), self.cfg.geometria)

    def captura(self, nombre: str) -> None:
        """Toma una captura de RViz si PX100_LAB5_CAPTURA define el comando.

        Lo usa scripts/lab5_simulacion.sh; en uso normal no hace nada.
        """
        import os
        import subprocess
        plantilla = os.environ.get('PX100_LAB5_CAPTURA')
        if not plantilla or self.modo != 'ros':
            return
        time.sleep(0.4)  # que RViz alcance a dibujar la pose
        try:
            subprocess.run(plantilla.format(nombre=nombre), shell=True, timeout=30)
        except Exception as exc:  # noqa: BLE001 - la captura es opcional
            self.info(f'  (captura {nombre} falló: {exc})')

    # opcionales (solo ROS)
    def tf_tcp(self):
        return None

    def publicar_trazo(self, deseado: Optional[np.ndarray], real: Optional[np.ndarray]) -> None:
        pass

    def servicio_torque(self, activo: bool) -> bool:
        return True


# ============================================================================
class RobotOffline(RobotBase):
    """Modelo de servo en tiempo virtual (sin ROS)."""

    modo = 'offline'

    def __init__(self, cfg: Config) -> None:
        super().__init__(cfg)
        s = cfg.simulacion
        self.v_servo = float(s.get('velocidad_servo', 133.0))
        self.tau = float(s.get('constante_tiempo', 0.06))
        self.res = float(s.get('resolucion', 0.293))
        self.ruido = float(s.get('ruido', 0.1))
        self.sesgo = np.asarray(s.get('sesgo_cero', [0.0] * 5), float)
        self.rng = np.random.default_rng(int(s.get('semilla', 0)))
        self._t = 0.0
        self._x = np.asarray(cfg.home_deg, float) - self.sesgo   # posición reportada interna
        self._obj = self._x.copy()

    def ahora(self) -> float:
        return self._t

    def dormir_hasta(self, t: float) -> None:
        h = 0.002
        while self._t + 1e-12 < t:
            paso = min(h, t - self._t)
            # retardo de primer orden con saturación de velocidad
            deseo = (self._obj - self._x) / max(self.tau, 1e-6)
            v = np.clip(deseo, -self.v_servo, self.v_servo)
            self._x = self._x + v * paso
            self._t += paso

    def _publicar(self, q_cmd_deg: np.ndarray) -> None:
        # el servo llega al comando menos su error de cero propio
        self._obj = np.asarray(q_cmd_deg, float) - self.sesgo

    def medir(self) -> Optional[np.ndarray]:
        lect = self._x + self.rng.normal(0.0, self.ruido, self._x.shape)
        return np.round(lect / self.res) * self.res


# ============================================================================
class RobotROS(RobotBase):
    """Cliente ROS 2 del controlador pincher_control."""

    modo = 'ros'

    def __init__(self, cfg: Config, nombre_nodo: str, modelo: str = 'ax12a',
                 con_tf: bool = False) -> None:
        super().__init__(cfg)
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from std_msgs.msg import UInt32

        self._rclpy = rclpy
        self._JointState = JointState
        if not rclpy.ok():
            rclpy.init()
        self.node: Node = Node(nombre_nodo)
        self.pub = self.node.create_publisher(JointState, '/pincher/command', 10)
        self.pub_vel = self.node.create_publisher(UInt32, '/pincher/profile_velocity', 10)
        self._lock = threading.Lock()
        self._medido: Optional[np.ndarray] = None
        self._t_medido = 0.0
        self.node.create_subscription(JointState, '/joint_states', self._cb_estado, 20)
        self._tf_buffer = None
        if con_tf:
            from tf2_ros import Buffer, TransformListener
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self.node)
        self._pub_marker = None
        self._ejecutor = SingleThreadedExecutor()
        self._ejecutor.add_node(self.node)
        self._hilo = threading.Thread(target=self._spin, daemon=True)
        self._hilo.start()

        # esperar el primer /joint_states para conocer la posición actual
        t0 = time.monotonic()
        while self._medido is None and time.monotonic() - t0 < 6.0:
            time.sleep(0.05)
        if self._medido is None:
            raise RuntimeError(
                'No llega /joint_states. ¿Está corriendo '
                '"ros2 launch px100_lab5 lab5.launch.py"?'
            )
        vel = cfg.ejecucion.get('velocidad_servo', {}).get(modelo)
        if vel:
            msg = UInt32()
            msg.data = int(vel)
            for _ in range(3):
                self.pub_vel.publish(msg)
                time.sleep(0.05)

    def _spin(self) -> None:
        try:
            self._ejecutor.spin()
        except Exception:  # noqa: BLE001 - el contexto se cerró al salir
            pass

    def _cb_estado(self, msg) -> None:
        mapa = dict(zip(msg.name, msg.position))
        if not all(n in mapa for n in self.joint_names):
            return
        with self._lock:
            self._medido = np.degrees([mapa[n] for n in self.joint_names])
            self._t_medido = time.monotonic()

    def info(self, texto: str) -> None:
        print(texto, flush=True)

    def ahora(self) -> float:
        return time.monotonic()

    def dormir_hasta(self, t: float) -> None:
        resto = t - time.monotonic()
        if resto > 0:
            time.sleep(resto)

    def _publicar(self, q_cmd_deg: np.ndarray) -> None:
        msg = self._JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = list(self.joint_names[: len(q_cmd_deg)])
        msg.position = [math.radians(float(v)) for v in q_cmd_deg]
        self.pub.publish(msg)

    def medir(self) -> Optional[np.ndarray]:
        with self._lock:
            return None if self._medido is None else self._medido.copy()

    def tf_tcp(self, marco_base: str = 'world', marco_tcp: str = 'tcp', espera: float = 2.0):
        if self._tf_buffer is None:
            return None
        from rclpy.duration import Duration
        from rclpy.time import Time
        t0 = time.monotonic()
        while time.monotonic() - t0 < espera:
            try:
                tf = self._tf_buffer.lookup_transform(marco_base, marco_tcp, Time(),
                                                      timeout=Duration(seconds=0.2))
                p = tf.transform.translation
                r = tf.transform.rotation
                return {'x': p.x, 'y': p.y, 'z': p.z, 'q': (r.x, r.y, r.z, r.w)}
            except Exception:  # noqa: BLE001 - todavía no hay TF
                time.sleep(0.1)
        return None

    def publicar_trazo(self, deseado, real, marco: str = 'world') -> None:
        from geometry_msgs.msg import Point
        from visualization_msgs.msg import Marker
        if self._pub_marker is None:
            self._pub_marker = self.node.create_publisher(Marker, '/lab5/trazo', 10)
        for ident, puntos, color, ancho in (
            (0, deseado, (0.1, 0.8, 0.2), 0.003),
            (1, real, (0.95, 0.2, 0.1), 0.004),
        ):
            if puntos is None or len(puntos) < 2:
                continue
            m = Marker()
            m.header.frame_id = marco
            m.header.stamp = self.node.get_clock().now().to_msg()
            m.ns = 'trazo'
            m.id = ident
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale.x = ancho
            m.color.r, m.color.g, m.color.b = color
            m.color.a = 1.0
            m.pose.orientation.w = 1.0
            m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in puntos]
            self._pub_marker.publish(m)

    def borrar_trazo(self) -> None:
        from visualization_msgs.msg import Marker
        if self._pub_marker is None:
            self._pub_marker = self.node.create_publisher(Marker, '/lab5/trazo', 10)
        m = Marker()
        m.header.frame_id = 'world'
        m.action = Marker.DELETEALL
        self._pub_marker.publish(m)

    def servicio_torque(self, activo: bool) -> bool:
        from std_srvs.srv import SetBool
        cli = self.node.create_client(SetBool, '/pincher/torque_enable')
        if not cli.wait_for_service(timeout_sec=2.0):
            return False
        req = SetBool.Request()
        req.data = bool(activo)
        fut = cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 3.0:
            time.sleep(0.05)
        return bool(fut.done() and fut.result().success)

    def cerrar(self) -> None:
        try:
            self._ejecutor.shutdown(timeout_sec=1.0)
        except Exception:  # noqa: BLE001
            pass
        try:
            self.node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        if self._rclpy.ok():
            self._rclpy.shutdown()


# ============================================================================
def argumentos_comunes(parser) -> None:
    parser.add_argument('--offline', action='store_true',
                        help='Ejecutar sin ROS con el modelo de servo (pruebas y gráficas).')
    parser.add_argument('--modelo', default=None, choices=['ax12a', 'xl430'],
                        help='Modelo de servo (define la velocidad del perfil).')
    parser.add_argument('--sin-correccion', action='store_true',
                        help='No aplicar los offsets de cero de la Actividad 5.')
    parser.add_argument('--resultados', default=None,
                        help='Carpeta de resultados (por defecto resultados/<modo>/).')


def parsear(parser):
    import sys
    try:
        from rclpy.utilities import remove_ros_args
        argv = remove_ros_args(sys.argv)[1:]
    except Exception:  # noqa: BLE001 - sin ROS
        argv = [a for a in sys.argv[1:]]
        if '--ros-args' in argv:
            argv = argv[: argv.index('--ros-args')]
    return parser.parse_args(argv)


def crear_robot(args, nombre_nodo: str, con_tf: bool = False, cfg: Optional[Config] = None) -> RobotBase:
    cfg = cfg or Config()
    modelo = args.modelo or cfg.robot.get('modelo', 'ax12a')
    if args.offline:
        robot: RobotBase = RobotOffline(cfg)
    else:
        robot = RobotROS(cfg, nombre_nodo, modelo, con_tf=con_tf)
    robot.usar_correccion = not args.sin_correccion
    robot.info(f'[{nombre_nodo}] modo={robot.modo} | límites: {cfg.origen_limites} | '
               f'offsets: {cfg.origen_offsets} {np.round(robot.offsets, 2).tolist()}°'
               + ('' if robot.usar_correccion else ' (corrección desactivada)'))
    return robot


def carpeta_resultados(args, robot: RobotBase, sub: str) -> Path:
    from px100_lab5.config import dir_resultados
    if args.resultados:
        ruta = Path(args.resultados).expanduser() / sub
        ruta.mkdir(parents=True, exist_ok=True)
        return ruta
    if robot.modo == 'offline':
        modo = 'offline'
    else:
        modo = 'robot' if _hay_hardware() else 'rviz'
    return dir_resultados(f'{modo}/{sub}')


def modo_de(carpeta: Path) -> str:
    """'offline', 'rviz' o 'robot' según la carpeta de resultados."""
    nombre = Path(carpeta).parent.name
    return nombre if nombre in ('offline', 'rviz', 'robot') else 'rviz'


def _hay_hardware() -> bool:
    """Consulta el parámetro use_hardware del controlador (si responde)."""
    import subprocess
    try:
        salida = subprocess.run(
            ['ros2', 'param', 'get', '/pincher_controller', 'use_hardware'],
            capture_output=True, text=True, timeout=6.0,
        ).stdout
        return 'True' in salida
    except Exception:  # noqa: BLE001
        return False


def ejecutar_programa(funcion, robot: RobotBase) -> int:
    """Corre un programa y garantiza el cierre ordenado (Ctrl+C incluido)."""
    try:
        funcion()
        return 0
    except FueraDeLimites as exc:
        robot.info(f'\n[RECHAZADO] {exc}')
        return 2
    except Detenido:
        robot.info('\nEjecución detenida.')
        return 1
    except KeyboardInterrupt:
        robot.info('\nInterrumpido (Ctrl+C). El robot queda en la última posición enviada.')
        return 1
    finally:
        robot.cerrar()
