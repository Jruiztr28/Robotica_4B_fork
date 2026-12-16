"""Verificaciones de seguridad: límites articulares y revisión geométrica.

Ningún programa del laboratorio recorta en silencio un valor fuera de rango:
la configuración se rechaza con un mensaje que indica qué articulación falla.
"""

from __future__ import annotations

import math
from typing import List, Sequence

import numpy as np

from px100_lab5.config import Config
from px100_lab5.kinematics import puntos_brazo


class FueraDeLimites(Exception):
    """Configuración o trayectoria no permitida."""


class Seguridad:
    def __init__(self, cfg: Config) -> None:
        self.cfg = cfg
        self.inf, self.sup = cfg.limites_deg
        self.nombres = cfg.nombres
        self.g = cfg.geometria
        r = cfg.robot
        self.z_min_tcp = float(r.get('z_min_tcp', 0.0))
        self.z_min_art = float(r.get('z_min_articulaciones', 0.0))
        self.radio_base = float(r.get('radio_base', 0.0))
        self.altura_base = float(r.get('altura_base', 0.0))

    def problemas(self, q_deg: Sequence[float], geometrica: bool = True) -> List[str]:
        """Lista de motivos por los que q (grados, 5 valores) no es segura."""
        motivos = []
        for i, valor in enumerate(q_deg[: len(self.inf)]):
            if not math.isfinite(valor):
                motivos.append(f'{self.nombres[i]}: valor no numérico')
            elif valor < self.inf[i] - 1e-6 or valor > self.sup[i] + 1e-6:
                motivos.append(
                    f'{self.nombres[i]} = {valor:.1f}° fuera de '
                    f'[{self.inf[i]:.1f}, {self.sup[i]:.1f}]°'
                )
        if geometrica and len(q_deg) >= 4:
            motivos += self.problemas_geometricos(q_deg)
        return motivos

    def problemas_geometricos(self, q_deg: Sequence[float]) -> List[str]:
        p = puntos_brazo(np.radians(q_deg[:4]), self.g)
        motivos = []
        nombres = ['codo', 'muñeca']
        for nombre, punto in zip(nombres, p[2:4]):
            if punto[2] < self.z_min_art:
                motivos.append(f'el {nombre} queda a z = {punto[2]*1000:.0f} mm (mín. '
                               f'{self.z_min_art*1000:.0f} mm)')
        tcp = p[4]
        if tcp[2] < self.z_min_tcp:
            motivos.append(f'el TCP queda a z = {tcp[2]*1000:.0f} mm (mín. '
                           f'{self.z_min_tcp*1000:.0f} mm)')
        if math.hypot(tcp[0], tcp[1]) < self.radio_base and tcp[2] < self.altura_base:
            motivos.append('el TCP invade la base del robot')
        return motivos

    def es_segura(self, q_deg: Sequence[float]) -> bool:
        return not self.problemas(q_deg)

    def exigir(self, q_deg: Sequence[float], contexto: str = '') -> None:
        motivos = self.problemas(q_deg)
        if motivos:
            pref = f'{contexto}: ' if contexto else ''
            raise FueraDeLimites(pref + '; '.join(motivos))

    def exigir_trayectoria(self, q_deg: np.ndarray, contexto: str = '') -> None:
        """Revisa cada muestra (N x 5) antes de enviar nada al robot."""
        for k in range(q_deg.shape[0]):
            motivos = self.problemas(q_deg[k])
            if motivos:
                pref = f'{contexto}: ' if contexto else ''
                raise FueraDeLimites(f'{pref}muestra {k} de {q_deg.shape[0]}: ' + '; '.join(motivos))

    def exigir_velocidad(self, t: np.ndarray, q_deg: np.ndarray, v_lim: float,
                         contexto: str = '') -> None:
        """Rechaza trayectorias cuya velocidad articular supere v_lim (°/s)."""
        if len(t) < 2:
            return
        v = np.abs(np.diff(q_deg, axis=0)) / np.maximum(np.diff(t), 1e-9)[:, None]
        k, i = np.unravel_index(int(np.argmax(v)), v.shape)
        if v[k, i] > v_lim + 1e-6:
            pref = f'{contexto}: ' if contexto else ''
            raise FueraDeLimites(f'{pref}{self.nombres[i]} alcanzaría {v[k, i]:.0f} °/s '
                                 f'(máx. {v_lim:.0f} °/s) en t = {t[k]:.2f} s')

    def margenes(self) -> List[dict]:
        finf, fsup = self.cfg.limites_fisicos_deg
        return [
            {'articulacion': n, 'inferior': lo, 'superior': hi,
             'margen_inf': lo - fi, 'margen_sup': fs - hi}
            for n, lo, hi, fi, fs in zip(self.nombres, self.inf, self.sup, finf, fsup)
        ]
