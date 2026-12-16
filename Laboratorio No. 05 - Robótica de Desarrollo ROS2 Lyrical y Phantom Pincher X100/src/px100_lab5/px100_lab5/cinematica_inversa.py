#!/usr/bin/env python3
"""Actividad 12: cinemática inversa (x, y, z, θ) -> (q1, q2, q3, q4).

θ es el ángulo de la pinza respecto a la horizontal, positivo hacia abajo
(θ = 90° apunta hacia la mesa). Para cada punto se calculan todas las
soluciones (base al frente o girada 180°, codo arriba o abajo), se descartan
las que violan los límites seguros o chocan con la mesa/base, se informa si el
punto no es alcanzable y se ejecuta la solución válida más cercana a la
configuración actual.

Uso:
  ros2 run px100_lab5 cinematica_inversa 200 0 100 30 [--ejecutar]   # mm, mm, mm, °
  ros2 run px100_lab5 cinematica_inversa --pruebas                   # puntos de prueba
"""

import argparse
import math
from typing import List, Optional

import numpy as np

from px100_lab5.interfaz import tabla, tabla_md
from px100_lab5.kinematics import (alcance_maximo, cinematica_directa, cinematica_inversa,
                                   distancia_articular)
from px100_lab5.robot import (argumentos_comunes, carpeta_resultados, crear_robot,
                              ejecutar_programa, modo_de, parsear)

PUNTOS_PRUEBA = [  # x, y, z [mm], θ [°], descripción (robot del KIT, límites de la Act. 6, v2)
    (180.0, 0.0, 200.0, 0.0, 'al frente, pinza horizontal'),
    (150.0, 90.0, 120.0, 45.0, 'izquierda, pinza a 45°'),
    (130.0, -100.0, 60.0, 60.0, 'derecha, cerca de la mesa'),
    (0.0, 150.0, 200.0, 20.0, 'lateral, base a 90°'),
    (130.0, 30.0, 80.0, 90.0, 'pinza vertical hacia la mesa'),
    (80.0, 0.0, 340.0, -45.0, 'alto, pinza apuntando arriba'),
    (100.0, 0.0, 350.0, -15.0, 'codo arriba y codo abajo válidos'),
    (380.0, 0.0, 100.0, 0.0, 'fuera del alcance (no alcanzable)'),
    (-170.0, 0.0, 120.0, 0.0, 'detrás del robot'),
]


def resolver(robot, x, y, z, theta_deg, q_actual: Optional[np.ndarray] = None, verbose=True):
    """Devuelve (mejor_q_5 en grados o None, lista de filas para imprimir, mensaje)."""
    g = robot.cfg.geometria
    sols = cinematica_inversa(x / 1000, y / 1000, z / 1000, math.radians(theta_deg), g)
    q_ref = robot.q_referencia() if q_actual is None else q_actual
    filas, validas = [], []
    for s in sols:
        q_deg = [math.degrees(v) for v in s.q] + [float(q_ref[4])]
        problemas = robot.seg.problemas(q_deg)
        s.valida = not problemas
        s.motivo = '; '.join(problemas)
        d = distancia_articular(q_deg[:4], q_ref[:4])
        filas.append([s.base, s.codo] + [f'{v:7.1f}' for v in q_deg[:4]]
                     + [f'{d:6.1f}', 'sí' if s.valida else 'no', s.motivo[:60]])
        if s.valida:
            validas.append((d, q_deg, s))
    if not sols:
        r = math.hypot(x, y) / 1000
        msg = (f'NO ALCANZABLE: el centro de la muñeca queda fuera del anillo de alcance '
               f'(alcance máximo del TCP {alcance_maximo(g)*1000:.0f} mm; r = {r*1000:.0f} mm).')
        return None, filas, msg
    if not validas:
        return None, filas, 'ALCANZABLE GEOMÉTRICAMENTE, pero todas las soluciones violan límites.'
    d, q_mejor, s = min(validas, key=lambda v: v[0])
    return np.asarray(q_mejor), filas, f'Solución elegida: base {s.base}, codo {s.codo} (Δq = {d:.1f}°)'


def imprimir(filas: List, msg: str) -> None:
    if filas:
        print(tabla(filas, ['base', 'codo', 'q1', 'q2', 'q3', 'q4', 'Δq', 'válida', 'motivo']))
    print('  ' + msg)


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Actividad 12 - cinemática inversa')
    parser.add_argument('punto', nargs='*', type=float, help='x y z [mm] θ [°]')
    parser.add_argument('--ejecutar', action='store_true', help='mover el robot a la solución')
    parser.add_argument('--pruebas', action='store_true', help='recorrer los puntos de prueba')
    argumentos_comunes(parser)
    a = parsear(parser)
    if not a.pruebas and len(a.punto) != 4:
        parser.error('Escribe x y z θ, o usa --pruebas.')
    robot = crear_robot(a, 'lab5_cinematica_inversa')

    def programa():
        g = robot.cfg.geometria
        if not a.pruebas:
            x, y, z, th = a.punto
            q, filas, msg = resolver(robot, x, y, z, th)
            print(f'\nObjetivo: x={x:g} y={y:g} z={z:g} mm, θ={th:g}°')
            imprimir(filas, msg)
            if q is not None and a.ejecutar:
                robot.mover_a(q, etiqueta='IK')
                f = cinematica_directa(np.radians(robot.q_actual()[:4]), g)
                print(f"  TCP alcanzado: ({f['x']*1000:.1f}, {f['y']*1000:.1f}, {f['z']*1000:.1f}) mm")
            return
        carpeta = carpeta_resultados(a, robot, 'act12_cinematica_inversa')
        robot.home()
        resumen = []
        for k, (x, y, z, th, desc) in enumerate(PUNTOS_PRUEBA, 1):
            print(f'\n[{k}] {desc}: x={x:g} y={y:g} z={z:g} mm, θ={th:g}°')
            q, filas, msg = resolver(robot, x, y, z, th)
            imprimir(filas, msg)
            fila = [k, desc, f'{x:g}, {y:g}, {z:g}', f'{th:g}', len(filas),
                    sum(1 for f in filas if f[-2] == 'sí')]
            if q is None:
                resumen.append(fila + ['—', msg.split(':')[0], '—'])
                continue
            robot.mover_a(q, etiqueta=f'IK {k}')
            robot.mantener(q, 0.8)
            robot.captura(f'act12_punto{k}')
            f = cinematica_directa(np.radians(robot.q_actual()[:4]), g)
            err = math.dist((f['x'] * 1000, f['y'] * 1000, f['z'] * 1000), (x, y, z))
            print(f"  TCP medido: ({f['x']*1000:.1f}, {f['y']*1000:.1f}, {f['z']*1000:.1f}) mm "
                  f"| error {err:.1f} mm")
            resumen.append(fila + [' '.join(f'{v:.1f}' for v in q[:4]), msg.split(':')[1].split('(')[0].strip(),
                                   f'{err:.1f}'])
        robot.home()
        cab = ['#', 'Descripción', 'x, y, z [mm]', 'θ [°]', 'Soluciones', 'Válidas',
               'q elegida [°]', 'Resultado', 'Error TCP [mm]']
        (carpeta / 'tabla.md').write_text(tabla_md(resumen, cab) + '\n', encoding='utf-8')
        print(f'\nTabla en {carpeta / "tabla.md"} (modo {modo_de(carpeta)})')

    raise SystemExit(ejecutar_programa(programa, robot))


if __name__ == '__main__':
    main()
