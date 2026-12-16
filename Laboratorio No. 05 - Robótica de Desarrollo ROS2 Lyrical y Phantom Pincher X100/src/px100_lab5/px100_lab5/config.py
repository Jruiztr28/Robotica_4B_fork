"""Carga de la configuración del laboratorio y rutas de resultados."""

from __future__ import annotations

import copy
import math
import os
from pathlib import Path
from typing import List, Optional

import yaml

from px100_lab5.kinematics import Geometria

PAQUETE = 'px100_lab5'


def _dir_config_instalado() -> Optional[Path]:
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory(PAQUETE)) / 'config'
    except Exception:  # noqa: BLE001 - sin ROS (modo offline o pruebas)
        return None


def dir_config() -> Path:
    """Carpeta config del código fuente (si se compiló con --symlink-install).

    Con --symlink-install los YAML instalados son enlaces al código fuente, así
    que se resuelven para escribir los resultados en el repositorio.
    """
    env = os.environ.get('PX100_LAB5_CONFIG')
    if env:
        return Path(env).expanduser()
    local = Path(__file__).resolve().parent.parent / 'config'
    if (local / 'lab5.yaml').is_file():
        return local
    instalado = _dir_config_instalado()
    if instalado is not None:
        real = (instalado / 'lab5.yaml').resolve()
        if real.is_file():
            return real.parent
        return instalado
    return local


def raiz_repositorio() -> Path:
    """Raíz del repositorio RoboticaLab5 (dos niveles sobre el paquete)."""
    paquete = dir_config().parent
    candidato = paquete.parent.parent
    if (candidato / 'README.md').is_file() or (candidato / '.git').exists():
        return candidato
    return Path.home() / 'px100_lab5_resultados'


def dir_resultados(subcarpeta: str = '') -> Path:
    base = Path(os.environ.get('PX100_LAB5_RESULTADOS', raiz_repositorio() / 'resultados'))
    ruta = base / subcarpeta if subcarpeta else base
    ruta.mkdir(parents=True, exist_ok=True)
    return ruta


class Config:
    """Configuración combinada: lab5.yaml + limites.yaml + calibracion.yaml."""

    def __init__(self, carpeta: Optional[Path] = None) -> None:
        self.carpeta = Path(carpeta) if carpeta else dir_config()
        with open(self.carpeta / 'lab5.yaml', encoding='utf-8') as f:
            self.datos = yaml.safe_load(f)
        self.origen_limites = 'lab5.yaml (provisionales)'
        self.origen_offsets = 'lab5.yaml'
        lim = self._leer('limites.yaml')
        if lim and 'limites_seguros' in lim:
            self.datos['robot']['limites_seguros'] = lim['limites_seguros']
            self.origen_limites = 'limites.yaml (Actividad 6)'
        cal = self._leer('calibracion.yaml')
        if cal and 'offsets_cero' in cal:
            self.datos['robot']['offsets_cero'] = cal['offsets_cero']
            self.origen_offsets = 'calibracion.yaml (Actividad 5)'

    def _leer(self, nombre: str) -> Optional[dict]:
        ruta = self.carpeta / nombre
        if not ruta.is_file():
            return None
        with open(ruta, encoding='utf-8') as f:
            return yaml.safe_load(f)

    def guardar(self, nombre: str, contenido: dict, encabezado: str = '') -> Path:
        ruta = self.carpeta / nombre
        with open(ruta, 'w', encoding='utf-8') as f:
            if encabezado:
                for linea in encabezado.strip().splitlines():
                    f.write(f'# {linea}\n')
            yaml.safe_dump(contenido, f, allow_unicode=True, sort_keys=False)
        return ruta

    # ---- accesos cómodos -------------------------------------------------
    @property
    def robot(self) -> dict:
        return self.datos['robot']

    @property
    def ejecucion(self) -> dict:
        return self.datos['ejecucion']

    @property
    def simulacion(self) -> dict:
        return self.datos.get('simulacion', {})

    @property
    def joint_names(self) -> List[str]:
        return list(self.robot['joint_names'])

    @property
    def nombres(self) -> List[str]:
        return list(self.robot.get('nombres', self.joint_names))

    @property
    def geometria(self) -> Geometria:
        return Geometria.desde_dict(self.robot.get('geometria'))

    @property
    def home_deg(self) -> List[float]:
        return [float(v) for v in self.robot['home']]

    @property
    def limites_deg(self):
        lim = self.robot['limites_seguros']
        return [float(v) for v in lim['inferior']], [float(v) for v in lim['superior']]

    @property
    def limites_fisicos_deg(self):
        lim = self.robot['limites_fisicos']
        return [float(v) for v in lim['inferior']], [float(v) for v in lim['superior']]

    @property
    def offsets_deg(self) -> List[float]:
        return [float(v) for v in self.robot.get('offsets_cero', [0.0] * 5)]

    def copia(self) -> 'Config':
        nuevo = object.__new__(Config)
        nuevo.carpeta = self.carpeta
        nuevo.datos = copy.deepcopy(self.datos)
        nuevo.origen_limites = self.origen_limites
        nuevo.origen_offsets = self.origen_offsets
        return nuevo


def deg(valores) -> List[float]:
    return [math.degrees(v) for v in valores]


def rad(valores) -> List[float]:
    return [math.radians(v) for v in valores]
