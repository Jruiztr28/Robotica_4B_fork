#!/usr/bin/env python3
"""Marca el inicio de cada sección de la canción para la coreografía.

Reproduce la canción (en el PC o en el celular), presiona Enter justo cuando
empiece y luego la barra espaciadora en cada cambio de sección (en el orden
de config/coreografia.yaml). La última pulsación marca el fin. Los tiempos se
escriben en el YAML; los comentarios del archivo se conservan.

Uso:
  ros2 run px100_lab5 marcar_tiempos [archivo.yaml]
"""

import argparse
import re
import time
from pathlib import Path

import yaml

from px100_lab5.config import dir_config
from px100_lab5.interfaz import Teclado


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Marcar tiempos de la canción')
    parser.add_argument('archivo', nargs='?', default=None)
    a, _ = parser.parse_known_args()
    ruta = Path(a.archivo).expanduser() if a.archivo else dir_config() / 'coreografia.yaml'
    texto = ruta.read_text(encoding='utf-8')
    datos = yaml.safe_load(texto)
    nombres = [s['nombre'] for s in datos['secciones']]
    print(f'Secciones: {", ".join(nombres)} + fin')
    input('Presiona Enter exactamente cuando empiece la canción...')
    t0 = time.monotonic()
    marcas = {nombres[0]: 0.0}
    pendientes = nombres[1:] + ['fin']
    with Teclado() as tecl:
        print(f'  0.00 s  {nombres[0]}  (espacio para marcar "{pendientes[0]}", q para cancelar)')
        while pendientes:
            c = tecl.leer(0.05)
            if c == 'q':
                print('Cancelado, no se modificó el archivo.')
                return
            if c == ' ':
                t = time.monotonic() - t0
                nombre = pendientes.pop(0)
                marcas[nombre] = round(t, 2)
                sig = f'(siguiente: "{pendientes[0]}")' if pendientes else ''
                print(f'  {t:6.2f} s  {nombre}  {sig}')
    for nombre, t in marcas.items():
        if nombre == 'fin':
            texto = re.sub(r'^fin:\s*[-0-9.]+', f'fin: {t}', texto, flags=re.M)
        else:
            texto = re.sub(r'(\{nombre:\s*' + re.escape(nombre) + r',\s*inicio:\s*)[-0-9.]+',
                           lambda m: m.group(1) + str(t), texto)
    ruta.write_text(texto, encoding='utf-8')
    print(f'Tiempos guardados en {ruta}. Valida con: ros2 run px100_lab5 coreografia --validar')


if __name__ == '__main__':
    main()
