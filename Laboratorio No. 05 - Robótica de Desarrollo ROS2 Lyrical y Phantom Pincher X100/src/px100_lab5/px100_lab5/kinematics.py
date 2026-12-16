"""Cinemática directa e inversa del PhantomX Pincher X100.

Convención de ángulos: la misma del controlador del KIT, de ``/joint_states`` y
de RViz (radianes). Con q = 0 (servos en 512) el brazo queda RECTO hacia arriba.
El parámetro ``codo_cero`` de la geometría fija la convención del codo:
pi/2 = brazo recto en q = 0 (KIT), 0 = antebrazo horizontal en q = 0 (PX100). Un valor positivo de hombro, codo o muñeca
inclina el eslabón hacia adelante/abajo; un valor positivo de base gira el
brazo en sentido antihorario visto desde arriba (eje +z).

Parámetros Denavit–Hartenberg estándar (distal):

    i | theta_i        | d_i | a_i | alpha_i
    1 | q1             | d1  | 0   | -pi/2
    2 | q2 - beta      | 0   | La  | 0
    3 | q3 + beta - c  | 0   | L3  | 0      (c = codo_cero)
    4 | q4             | 0   | L4  | 0

con La = sqrt(L2^2 + Lm^2) y beta = atan2(L2, Lm). Al final se aplica una
rotación fija Rx(+90°) para que el marco del TCP coincida con el marco base
cuando q = 0 (x hacia donde apunta la pinza, z hacia arriba).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence

import numpy as np


@dataclass(frozen=True)
class Geometria:
    """Dimensiones en metros: PhantomX Pincher del KIT, medidas en la Actividad 3.

    z = 0 es la superficie de la placa del KIT, debajo del eje de la base.
    """

    d1: float = 0.1267    # placa -> eje del hombro (47.2 pedestal + 79.5)
    L2: float = 0.1060    # hombro -> codo (brazo recto)
    Lm: float = 0.0       # el codo queda exactamente sobre el hombro
    L3: float = 0.1060    # codo -> muñeca
    L4: float = 0.0885    # muñeca -> TCP (centro de los dedos)
    codo_cero: float = math.pi / 2   # pi/2: q = 0 es el brazo recto (convención del KIT)

    @property
    def La(self) -> float:
        return math.hypot(self.L2, self.Lm)

    @property
    def beta(self) -> float:
        return math.atan2(self.L2, self.Lm)

    @classmethod
    def desde_dict(cls, data: Optional[dict]) -> 'Geometria':
        if not data:
            return cls()
        campos = {k: float(v) for k, v in data.items() if k in cls.__dataclass_fields__}
        return cls(**campos)


def tabla_dh(g: Geometria) -> List[dict]:
    """Tabla DH simbólica/numérica para documentación."""
    return [
        {'i': 1, 'theta': 'q1', 'offset': 0.0, 'd': g.d1, 'a': 0.0, 'alpha': -math.pi / 2},
        {'i': 2, 'theta': 'q2', 'offset': -g.beta, 'd': 0.0, 'a': g.La, 'alpha': 0.0},
        {'i': 3, 'theta': 'q3', 'offset': g.beta - g.codo_cero, 'd': 0.0, 'a': g.L3, 'alpha': 0.0},
        {'i': 4, 'theta': 'q4', 'offset': 0.0, 'd': 0.0, 'a': g.L4, 'alpha': 0.0},
    ]


def matriz_dh(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array([
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ])


R_TCP = np.array([  # Rx(+90°)
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 0.0, -1.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
])


def transformadas(q: Sequence[float], g: Geometria = Geometria()) -> List[np.ndarray]:
    """Devuelve [T01, T02, T03, T04, T0TCP] para q = (q1..q4) en radianes."""
    T = np.eye(4)
    salida = []
    for fila, qi in zip(tabla_dh(g), q[:4]):
        T = T @ matriz_dh(qi + fila['offset'], fila['d'], fila['a'], fila['alpha'])
        salida.append(T.copy())
    salida.append(T @ R_TCP)
    return salida


def rpy_desde_matriz(R: np.ndarray) -> tuple:
    """Ángulos roll, pitch, yaw (convención ZYX, la misma de RViz/tf2)."""
    pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
    if abs(math.cos(pitch)) < 1e-9:
        roll = 0.0
        yaw = math.atan2(-R[0, 1], R[1, 1])
    else:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    return roll, pitch, yaw


def cinematica_directa(q: Sequence[float], g: Geometria = Geometria()) -> dict:
    """x, y, z [m] y roll, pitch, yaw [rad] del TCP."""
    T = transformadas(q, g)[-1]
    roll, pitch, yaw = rpy_desde_matriz(T[:3, :3])
    return {
        'x': float(T[0, 3]), 'y': float(T[1, 3]), 'z': float(T[2, 3]),
        'roll': roll, 'pitch': pitch, 'yaw': yaw, 'T': T,
    }


def puntos_brazo(q: Sequence[float], g: Geometria = Geometria()) -> np.ndarray:
    """Puntos base, hombro, codo, muñeca y TCP (para graficar y revisar choques)."""
    Ts = transformadas(q, g)
    base = np.zeros(3)
    return np.vstack([base] + [T[:3, 3] for T in Ts[:4]])


@dataclass
class SolucionIK:
    q: List[float]          # radianes (q1..q4)
    codo: str               # 'arriba' o 'abajo'
    base: str               # 'frente' o 'atras'
    valida: bool = True
    motivo: str = ''


def cinematica_inversa(x: float, y: float, z: float, theta: float,
                       g: Geometria = Geometria()) -> List[SolucionIK]:
    """Todas las soluciones (hasta 4) para el TCP en (x, y, z) con pitch theta.

    theta es el ángulo de la pinza respecto a la horizontal, positivo hacia
    abajo, medido en el plano vertical que contiene al TCP y al eje de la base,
    con theta = 0 apuntando hacia afuera (lejos del eje). Con la base al
    frente theta = q2 + q3 + q4 - codo_cero; con la base girada 180°
    theta = π - (q2 + q3 + q4 - codo_cero).
    Devuelve una lista vacía si el punto no es alcanzable geométricamente.
    """
    soluciones: List[SolucionIK] = []
    r_xy = math.hypot(x, y)
    if r_xy < 1e-9:
        bases = [(0.0, 0.0, 'frente')]
    else:
        q1 = math.atan2(y, x)
        q1_atras = q1 - math.pi if q1 > 0 else q1 + math.pi
        bases = [(q1, r_xy, 'frente'), (q1_atras, -r_xy, 'atras')]

    for q1, r, nombre_base in bases:
        # θ se mide hacia afuera del eje de la base; con la base girada 180° la
        # pinza debe apuntar hacia -u en el plano del brazo: ángulo π - θ.
        th = theta if nombre_base == 'frente' else math.pi - theta
        # centro de la muñeca en el plano del brazo (u hacia adelante, v hacia arriba)
        u = r - g.L4 * math.cos(th)
        v = z + g.L4 * math.sin(th) - g.d1
        c = (u * u + v * v - g.La ** 2 - g.L3 ** 2) / (2.0 * g.La * g.L3)
        if c > 1.0 + 1e-12 or c < -1.0 - 1e-12:
            continue
        c = max(-1.0, min(1.0, c))
        for signo in (+1.0, -1.0):
            delta = signo * math.acos(c)        # ángulo relativo antebrazo/brazo
            gamma1 = math.atan2(v, u) - math.atan2(g.L3 * math.sin(delta),
                                                    g.La + g.L3 * math.cos(delta))
            q2 = g.beta - gamma1
            q3 = -(gamma1 + delta) - q2 + g.codo_cero
            q4 = th - q2 - q3 + g.codo_cero
            q = [_envolver(q1), _envolver(q2), _envolver(q3), _envolver(q4)]
            codo = 'arriba' if _codo_arriba(q, g) else 'abajo'
            if any(np.allclose(s.q, q, atol=1e-9) for s in soluciones):
                continue  # c = ±1: codo arriba y abajo coinciden
            soluciones.append(SolucionIK(q=q, codo=codo, base=nombre_base))
    return soluciones


def _envolver(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _codo_arriba(q: Sequence[float], g: Geometria) -> bool:
    """El codo está por encima de la recta hombro–muñeca."""
    p = puntos_brazo(list(q) + [0.0], g)
    hombro, codo, muneca = p[1], p[2], p[3]
    d = muneca - hombro
    long = np.linalg.norm(d)
    if long < 1e-12:
        return True
    # componente del codo perpendicular a hombro-muñeca, comparada con la vertical
    t = np.dot(codo - hombro, d) / long ** 2
    proy = hombro + t * d
    return bool(codo[2] >= proy[2] - 1e-12)


def theta_mundo(q: Sequence[float], g: Geometria = Geometria()) -> float:
    """θ (convención de cinematica_inversa) de una configuración dada."""
    f = cinematica_directa(q, g)
    paso = q[1] + q[2] + q[3] - g.codo_cero
    # ¿el TCP está del lado hacia donde mira la base?
    adelante = f['x'] * math.cos(q[0]) + f['y'] * math.sin(q[0])
    return _envolver(paso if adelante >= 0 else math.pi - paso)


def distancia_articular(qa: Sequence[float], qb: Sequence[float],
                        pesos: Sequence[float] = (1.0, 1.0, 1.0, 1.0)) -> float:
    return float(math.sqrt(sum(w * (a - b) ** 2 for a, b, w in zip(qa, qb, pesos))))


def alcance_maximo(g: Geometria = Geometria()) -> float:
    return g.La + g.L3 + g.L4


def fk_urdf(q: Sequence[float], L1: float = 0.0350, d1: float = 0.1267, L2: float = 0.1060,
            Lm: float = 0.0, L3: float = 0.1060, L4: float = 0.0885,
            codo_cero: float = math.pi / 2) -> np.ndarray:
    """Cadena de transformaciones copiada de robot.xacro (validación del DH).

    Reproduce joint a joint los <origin xyz rpy> del Xacro, tal como lo hace
    robot_state_publisher, y añade el TCP (L4 sobre x de link4 y Rx(90°)).
    """
    def rot_rpy(r, p, y):
        cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                                  math.cos(y), math.sin(y))
        return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                         [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                         [-sp, cp * sr, cp * cr]])

    def T(xyz, rpy=(0.0, 0.0, 0.0)):
        M = np.eye(4)
        M[:3, :3] = rot_rpy(*rpy)
        M[:3, 3] = xyz
        return M

    b = math.atan2(L2, Lm)
    M = T((0, 0, d1 - L1)) @ T((0, 0, 0), (0, 0, q[0]))
    M = M @ T((0, 0, L1), (-math.pi / 2, 0, 0)) @ T((0, 0, 0), (0, 0, q[1]))
    M = M @ T((Lm, -L2, 0), (0, 0, -b)) @ T((0, 0, 0), (0, 0, q[2]))
    c = b - codo_cero
    M = M @ T((L3 * math.cos(c), L3 * math.sin(c), 0), (0, 0, c)) @ T((0, 0, 0), (0, 0, q[3]))
    return M @ T((L4, 0, 0), (math.pi / 2, 0, 0))
