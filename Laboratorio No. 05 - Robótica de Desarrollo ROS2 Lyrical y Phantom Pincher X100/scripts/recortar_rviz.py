#!/usr/bin/env python3
"""Recorta una captura de RViz a su vista 3D (fondo 222,226,230 de lab5.rviz).

La captura de Windows incluye el marco de la ventana y lo que haya alrededor;
aquí se deja solo el área 3D para el README.
  python3 recortar_rviz.py entrada.png salida.png
"""
import sys

import numpy as np
from PIL import Image

im = Image.open(sys.argv[1]).convert('RGB')
a = np.asarray(im).astype(int)
fondo = (np.abs(a[:, :, 0] - 222) < 8) & (np.abs(a[:, :, 1] - 226) < 8) & (np.abs(a[:, :, 2] - 230) < 8)


def tramo_mas_largo(mascara):
    """Inicio y fin del tramo contiguo más largo de valores True."""
    mejor, inicio = (0, -1, -1), None
    for k, v in enumerate(list(mascara) + [False]):
        if v and inicio is None:
            inicio = k
        elif not v and inicio is not None:
            if k - inicio > mejor[0]:
                mejor = (k - inicio, inicio, k - 1)
            inicio = None
    return mejor[1], mejor[2]


c0, c1 = tramo_mas_largo(fondo.mean(axis=0) > 0.15)
r0, r1 = tramo_mas_largo(fondo[:, max(c0, 0):c1 + 1].mean(axis=1) > 0.15)
if c1 - c0 < 100 or r1 - r0 < 100:
    im.save(sys.argv[2])  # no se reconoció la vista 3D: se deja completa
else:
    im.crop((c0 + 40, r0 + 30, c1, r1)).save(sys.argv[2])
