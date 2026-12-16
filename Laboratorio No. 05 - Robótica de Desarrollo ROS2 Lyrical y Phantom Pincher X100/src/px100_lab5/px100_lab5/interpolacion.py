#!/usr/bin/env python3
"""Actividad 9: interpolación lineal, cúbica y quíntica entre dos configuraciones.

Las tres trayectorias usan la misma duración para comparar la suavidad: la
lineal tiene velocidad constante y saltos de velocidad (aceleración impulsiva)
al arrancar y al frenar; la cúbica parte y llega con velocidad cero pero con
saltos de aceleración; la quíntica tiene velocidad y aceleración nulas en los
extremos.

Uso:
  ros2 run px100_lab5 interpolacion [--duracion 4] [--metodos lineal cubica quintica]
"""

import argparse
import json

import numpy as np

from px100_lab5 import graficas
from px100_lab5 import trajectories as tr
from px100_lab5.interfaz import tabla, tabla_md
from px100_lab5.robot import (argumentos_comunes, carpeta_resultados, crear_robot,
                              ejecutar_programa, modo_de, parsear)

Q_A = [-75.0, -25.0, 45.0, 35.0, -20.0]
Q_B = [75.0, 20.0, -35.0, 50.0, 25.0]


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Actividad 9 - interpolación')
    parser.add_argument('--duracion', type=float, default=4.0, help='s por movimiento')
    parser.add_argument('--metodos', nargs='+', default=['lineal', 'cubica', 'quintica'],
                        choices=['lineal', 'cubica', 'quintica'])
    argumentos_comunes(parser)
    a = parsear(parser)
    robot = crear_robot(a, 'lab5_interpolacion')
    carpeta = carpeta_resultados(a, robot, 'act09_interpolacion')

    def programa():
        robot.seg.exigir(Q_A, 'configuración A')
        robot.seg.exigir(Q_B, 'configuración B')
        resultados, resumen = {}, []
        for metodo in a.metodos:
            robot.mover_a(Q_A, etiqueta='hacia A')
            robot.mantener(Q_A, 0.8)
            tray = tr.GENERADORES[metodo](Q_A, Q_B, a.duracion, robot.dt)
            print(f'  {metodo}: A -> B en {a.duracion:.1f} s')
            reg = robot.ejecutar(tray, metodo)
            robot.mantener(Q_B, 0.8, metodo, reg)
            reg.guardar_csv(carpeta / f'{metodo}.csv')
            t, des, _, med = reg.arrays()
            # derivadas analíticas para la gráfica (la lineal tiene impulsos)
            resultados[metodo] = {'t': tray.t, 'q': tray.q, 'qd': tray.qd, 'qdd': tray.qdd,
                                  't_med': t, 'q_med': med}
            vmax = np.max(np.abs(tray.qd), axis=0)
            amax = np.max(np.abs(tr.GENERADORES[metodo](Q_A, Q_B, a.duracion, 0.001).qdd[1:-1]),
                          axis=0) if metodo != 'lineal' else np.full(5, np.inf)
            n = min(len(t), len(tray.t))
            err = np.nanmax(np.abs(des[:n] - med[:n]), axis=0)
            jerk = tr.jerk_rms(tray)
            resumen.append({'metodo': metodo, 'v_max': vmax.tolist(), 'a_max': amax.tolist(),
                            'error_seguimiento_max': err.tolist(), 'jerk_rms': jerk.tolist()})
        robot.home()
        j = int(np.argmax(np.abs(np.asarray(Q_B) - np.asarray(Q_A))))
        for i in range(5):
            graficas.interpolacion(resultados, i, robot.nombres[i],
                                   carpeta / f'act09_{robot.joint_names[i]}.png', modo_de(carpeta))
        filas = [[r['metodo'], f"{r['v_max'][j]:.1f}",
                  'impulso' if not np.isfinite(r['a_max'][j]) else f"{r['a_max'][j]:.1f}",
                  f"{r['error_seguimiento_max'][j]:.2f}"] for r in resumen]
        cab = ['Método', f'Vel. máx {robot.nombres[j]} [°/s]', f'Acel. máx {robot.nombres[j]} [°/s²]',
               f'Error máx. seguimiento {robot.nombres[j]} [°]']
        print('\n' + tabla(filas, cab))
        (carpeta / 'tabla.md').write_text(tabla_md(filas, cab) + '\n', encoding='utf-8')
        with open(carpeta / 'resumen.json', 'w', encoding='utf-8') as f:
            json.dump({'A': Q_A, 'B': Q_B, 'duracion': a.duracion, 'resumen': resumen}, f,
                      indent=2, ensure_ascii=False, default=lambda x: None)
        print(f'Resultados en {carpeta}')

    raise SystemExit(ejecutar_programa(programa, robot))


if __name__ == '__main__':
    main()
