"""Generación de trayectorias articulares (todas en grados y segundos)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence

import numpy as np

# Pico de velocidad de cada perfil relativo a la velocidad media (Δq / T).
FACTOR_PICO = {'lineal': 1.0, 'cubica': 1.5, 'quintica': 1.875}


@dataclass
class Trayectoria:
    t: np.ndarray        # (N,)
    q: np.ndarray        # (N, n) posiciones
    qd: np.ndarray       # (N, n) velocidades
    qdd: np.ndarray      # (N, n) aceleraciones
    nombre: str = ''

    @property
    def duracion(self) -> float:
        return float(self.t[-1]) if len(self.t) else 0.0

    def concatenar(self, otra: 'Trayectoria') -> 'Trayectoria':
        """Pega otra trayectoria a continuación (su primera muestra se omite)."""
        return Trayectoria(
            t=np.concatenate([self.t, otra.t[1:] - otra.t[0] + self.t[-1]]),
            q=np.vstack([self.q, otra.q[1:]]),
            qd=np.vstack([self.qd, otra.qd[1:]]),
            qdd=np.vstack([self.qdd, otra.qdd[1:]]),
            nombre=self.nombre or otra.nombre,
        )


def _tiempos(T: float, dt: float) -> np.ndarray:
    n = max(2, int(math.ceil(T / dt)) + 1)
    return np.linspace(0.0, T, n)


def duracion_minima(q0: Sequence[float], qf: Sequence[float], v_max: float,
                    metodo: str = 'quintica', t_min: float = 0.5) -> float:
    """Duración para que el pico de velocidad no supere v_max (°/s)."""
    delta = float(np.max(np.abs(np.asarray(qf) - np.asarray(q0))))
    return max(t_min, FACTOR_PICO[metodo] * delta / max(v_max, 1e-6))


def lineal(q0, qf, T: float, dt: float) -> Trayectoria:
    """Velocidad constante: posición continua, velocidad con saltos en los extremos."""
    q0, qf = np.asarray(q0, float), np.asarray(qf, float)
    t = _tiempos(T, dt)
    s = (t / T)[:, None]
    q = q0 + (qf - q0) * s
    qd = np.repeat(((qf - q0) / T)[None, :], len(t), axis=0)
    qd[0] = qd[-1] = 0.0          # parte y termina en reposo: salto de velocidad
    qdd = np.zeros_like(q)
    # aceleración impulsiva aproximada en los extremos
    qdd[0] = (qf - q0) / T / dt
    qdd[-1] = -(qf - q0) / T / dt
    return Trayectoria(t, q, qd, qdd, 'lineal')


def cubica(q0, qf, T: float, dt: float, v0=None, vf=None) -> Trayectoria:
    q0, qf = np.asarray(q0, float), np.asarray(qf, float)
    v0 = np.zeros_like(q0) if v0 is None else np.asarray(v0, float)
    vf = np.zeros_like(q0) if vf is None else np.asarray(vf, float)
    t = _tiempos(T, dt)[:, None]
    a0, a1 = q0, v0
    a2 = (3 * (qf - q0) - (2 * v0 + vf) * T) / T ** 2
    a3 = (-2 * (qf - q0) + (v0 + vf) * T) / T ** 3
    q = a0 + a1 * t + a2 * t ** 2 + a3 * t ** 3
    qd = a1 + 2 * a2 * t + 3 * a3 * t ** 2
    qdd = 2 * a2 + 6 * a3 * t
    return Trayectoria(t[:, 0], q, qd, qdd, 'cubica')


def quintica(q0, qf, T: float, dt: float) -> Trayectoria:
    """Velocidad y aceleración nulas en ambos extremos."""
    q0, qf = np.asarray(q0, float), np.asarray(qf, float)
    t = _tiempos(T, dt)
    s = (t / T)[:, None]
    d = qf - q0
    q = q0 + d * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)
    qd = d * (30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4) / T
    qdd = d * (60 * s - 180 * s ** 2 + 120 * s ** 3) / T ** 2
    return Trayectoria(t, q, qd, qdd, 'quintica')


GENERADORES = {'lineal': lineal, 'cubica': cubica, 'quintica': quintica}


def entre(q0, qf, metodo: str, dt: float, v_max: float, T: Optional[float] = None,
          t_min: float = 0.5) -> Trayectoria:
    if T is None:
        T = duracion_minima(q0, qf, v_max, metodo, t_min)
    return GENERADORES[metodo](q0, qf, T, dt)


def sinusoide(q_base: Sequence[float], indice: int, A: float, f: float, T: float,
              dt: float) -> Trayectoria:
    """q_i(t) = q0 + A sin(2π f t); las demás articulaciones quietas."""
    q_base = np.asarray(q_base, float)
    t = _tiempos(T, dt)
    q = np.repeat(q_base[None, :], len(t), axis=0)
    qd = np.zeros_like(q)
    qdd = np.zeros_like(q)
    w = 2 * math.pi * f
    q[:, indice] = q_base[indice] + A * np.sin(w * t)
    qd[:, indice] = A * w * np.cos(w * t)
    qdd[:, indice] = -A * w * w * np.sin(w * t)
    return Trayectoria(t, q, qd, qdd, f'seno A={A:g} f={f:g}')


def por_puntos(puntos: List[Sequence[float]], tiempos: List[float], dt: float,
               metodo: str = 'quintica') -> Trayectoria:
    """Une configuraciones en instantes absolutos con tramos del método elegido."""
    tray = None
    for k in range(1, len(puntos)):
        T = tiempos[k] - tiempos[k - 1]
        if T <= 0:
            raise ValueError(f'Los tiempos deben ser crecientes (tramo {k}).')
        tramo = GENERADORES[metodo](puntos[k - 1], puntos[k], T, dt)
        tray = tramo if tray is None else tray.concatenar(tramo)
    if tray is None:
        raise ValueError('Se necesitan al menos dos puntos.')
    tray.t = tray.t + tiempos[0]
    return tray


def parada(q: Sequence[float], T: float, dt: float) -> Trayectoria:
    """Mantener una configuración durante T segundos."""
    q = np.asarray(q, float)
    t = _tiempos(T, dt)
    Q = np.repeat(q[None, :], len(t), axis=0)
    return Trayectoria(t, Q, np.zeros_like(Q), np.zeros_like(Q), 'espera')


def jerk_rms(tray: Trayectoria) -> np.ndarray:
    """Medida de suavidad: valor RMS de la derivada de la aceleración por articulación."""
    if len(tray.t) < 3:
        return np.zeros(tray.q.shape[1])
    j = np.gradient(tray.qdd, tray.t, axis=0)
    return np.sqrt(np.mean(j ** 2, axis=0))
