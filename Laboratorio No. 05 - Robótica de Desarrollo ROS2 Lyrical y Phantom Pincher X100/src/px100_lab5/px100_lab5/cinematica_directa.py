#!/usr/bin/env python3
"""Actividad 11: cinemática directa (DH) y comparación con RViz.

Uso:
  ros2 run px100_lab5 cinematica_directa 25 25 20 -20         # q1..q4 en grados
  ros2 run px100_lab5 cinematica_directa --actividad7          # 5 configuraciones
  ros2 run px100_lab5 cinematica_directa --actividad7 --offline

Con --actividad7 y ROS en marcha, mueve el robot (o el modelo en RViz) a cada
configuración y compara la posición calculada con la transformación world ->
tcp que publica robot_state_publisher (la misma que dibuja RViz). Sin ROS
compara contra una cadena de transformaciones construida directamente desde
el URDF.
"""

import argparse
import math
import os

import numpy as np

from px100_lab5.interfaz import tabla, tabla_md
from px100_lab5.kinematics import (cinematica_directa, fk_urdf, rpy_desde_matriz, tabla_dh)
from px100_lab5.movimientos import CONFIGURACIONES, revisar_configuraciones
from px100_lab5.robot import (argumentos_comunes, carpeta_resultados, crear_robot,
                              ejecutar_programa, modo_de, parsear)


def imprimir_dh(g) -> None:
    filas = []
    for f in tabla_dh(g):
        off = math.degrees(f['offset'])
        theta = f"{f['theta']}" + (f' {off:+.2f}°' if abs(off) > 1e-9 else '')
        filas.append([f['i'], theta, f"{f['d']*1000:.2f}", f"{f['a']*1000:.2f}",
                      f"{math.degrees(f['alpha']):.0f}°"])
    print(tabla(filas, ['i', 'θ_i', 'd_i [mm]', 'a_i [mm]', 'α_i']))
    print('TCP: T_04 · Rx(90°)  (x del TCP en la dirección de la pinza, z hacia arriba con q = 0)')


def formatear(f) -> str:
    return (f"x = {f['x']*1000:8.2f} mm   y = {f['y']*1000:8.2f} mm   z = {f['z']*1000:8.2f} mm\n"
            f"roll = {math.degrees(f['roll']):7.2f}°   pitch = {math.degrees(f['pitch']):7.2f}°   "
            f"yaw = {math.degrees(f['yaw']):7.2f}°")


def rpy_desde_cuaternion(x, y, z, w):
    R = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    return rpy_desde_matriz(R)


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Actividad 11 - cinemática directa')
    parser.add_argument('q', nargs='*', type=float, help='q1 q2 q3 q4 en grados')
    parser.add_argument('--actividad7', action='store_true')
    argumentos_comunes(parser)
    a = parsear(parser)

    from px100_lab5.config import Config
    cfg = Config()
    g = cfg.geometria
    print('Parámetros DH (estándar):')
    imprimir_dh(g)
    if not a.actividad7:
        if len(a.q) != 4:
            parser.error('Escribe q1 q2 q3 q4 en grados o usa --actividad7.')
        print('\nq = ' + str(a.q) + ' °')
        f = cinematica_directa(np.radians(a.q), g)
        print(formatear(f))
        print('\nT_0,TCP =\n' + np.array2string(f['T'], precision=4, suppress_small=True))
        return

    robot = crear_robot(a, 'lab5_cinematica_directa', con_tf=True)
    carpeta = carpeta_resultados(a, robot, 'act11_cinematica_directa')

    def programa():
        filas, filas_md = [], []
        robot.home()
        configs = (revisar_configuraciones(robot) if robot.modo == 'ros'
                   else [(k, q, '') for k, q in enumerate(CONFIGURACIONES, 1)])
        for k, q, _ in configs:
            f = cinematica_directa(np.radians(q[:4]), g)
            if robot.modo == 'ros':
                robot.mover_a(q, etiqueta=f'config {k}')
                robot.mantener(q, 1.0)
                if os.environ.get('LAB5_PAUSA') == '1':
                    input(f'  Configuración {k} {[round(v, 1) for v in q]}: tomen la foto y presionen Enter... ')
                robot.captura(f'act11_config{k}')
                tf = robot.tf_tcp()
                if tf is None:
                    print('  No se encontró la TF world -> tcp (¿se lanzó lab5.launch.py?)')
                    ref = {'x': math.nan, 'y': math.nan, 'z': math.nan}
                    rpy_ref = (math.nan,) * 3
                else:
                    ref = tf
                    rpy_ref = rpy_desde_cuaternion(*tf['q'])
                fuente = 'TF de RViz'
            else:
                T = fk_urdf(np.radians(q[:4]))
                ref = {'x': T[0, 3], 'y': T[1, 3], 'z': T[2, 3]}
                rpy_ref = rpy_desde_matriz(T[:3, :3])
                fuente = 'cadena URDF'
            # diferencia del modelo: DH evaluado en la posición medida vs referencia
            q_med = robot.q_actual()[:4] if robot.modo == 'ros' else np.asarray(q[:4])
            f_med = cinematica_directa(np.radians(q_med), g)
            err = math.sqrt(sum((f_med[c] - ref[c]) ** 2 for c in 'xyz')) * 1000
            err_total = math.sqrt(sum((f[c] - ref[c]) ** 2 for c in 'xyz')) * 1000
            print(f'\nConfiguración {k}: q = {q[:4]} °')
            print('  DH        : ' + formatear(f).replace('\n', '\n              '))
            print(f"  {fuente:10s}: x = {ref['x']*1000:8.2f} mm   y = {ref['y']*1000:8.2f} mm   "
                  f"z = {ref['z']*1000:8.2f} mm")
            print(f'  diferencia: modelo {err:.3f} mm | deseado vs referencia {err_total:.3f} mm')
            fila = [k, ' '.join(f'{v:g}' for v in q[:4]), f"{f['x']*1000:.1f}", f"{f['y']*1000:.1f}",
                    f"{f['z']*1000:.1f}", f"{math.degrees(f['roll']):.1f}",
                    f"{math.degrees(f['pitch']):.1f}", f"{math.degrees(f['yaw']):.1f}",
                    f"{ref['x']*1000:.1f}", f"{ref['y']*1000:.1f}", f"{ref['z']*1000:.1f}",
                    f"{math.degrees(rpy_ref[1]):.1f}", f'{err:.3f}', f'{err_total:.2f}']
            filas.append(fila)
        robot.home()
        cab = ['#', 'q1..q4 [°]', 'x', 'y', 'z', 'roll', 'pitch', 'yaw', f'x {fuente}',
               f'y {fuente}', f'z {fuente}', f'pitch {fuente}', 'dif. modelo [mm]',
               'dif. deseado [mm]']
        md = ('Posiciones en mm y ángulos en grados. DH = modelo propio evaluado en q deseado; '
              f'{fuente} = referencia. "dif. modelo" compara el DH evaluado en la posición '
              'medida con la referencia; "dif. deseado" incluye además el error de '
              'posicionamiento de los servos.\n\n' + tabla_md(filas, cab))
        (carpeta / 'tabla.md').write_text(md + '\n', encoding='utf-8')
        print(f'\nTabla en {carpeta / "tabla.md"} (modo {modo_de(carpeta)})')

    raise SystemExit(ejecutar_programa(programa, robot))


if __name__ == '__main__':
    main()
