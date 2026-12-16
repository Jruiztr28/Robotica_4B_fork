#!/usr/bin/env python3
"""Actividad 10: trayectoria sinusoidal q(t) = q0 + A sin(2πft) en una articulación.

Cuatro pruebas (dos amplitudes x dos frecuencias). Antes de mover se revisa que
q0 ± A esté dentro de los límites seguros y que la velocidad pico A·2πf no
supere la velocidad configurada. Se calcula el error máximo y el RMSE entre la
posición deseada y la medida.

Uso:
  ros2 run px100_lab5 sinusoidal [--articulacion codo] [--q0 20]
       [--amplitudes 10 25] [--frecuencias 0.2 0.5] [--ciclos 3]
"""

import argparse
import json
import math

import numpy as np

from px100_lab5 import graficas
from px100_lab5 import trajectories as tr
from px100_lab5.interfaz import tabla, tabla_md
from px100_lab5.robot import (argumentos_comunes, carpeta_resultados, crear_robot,
                              ejecutar_programa, modo_de, parsear)
from px100_lab5.safety import FueraDeLimites

ALIAS = {'base': 0, 'waist': 0, 'hombro': 1, 'shoulder': 1, 'codo': 2, 'elbow': 2,
         'muneca': 3, 'muñeca': 3, 'wrist': 3, 'pinza': 4, 'gripper': 4}


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Actividad 10 - sinusoide')
    parser.add_argument('--articulacion', default='codo', choices=sorted(ALIAS))
    parser.add_argument('--q0', type=float, default=20.0)
    parser.add_argument('--amplitudes', type=float, nargs=2, default=[10.0, 25.0])
    parser.add_argument('--frecuencias', type=float, nargs=2, default=[0.2, 0.5])
    parser.add_argument('--ciclos', type=float, default=3.0)
    parser.add_argument('--v-max', type=float, default=100.0, help='°/s pico permitido')
    argumentos_comunes(parser)
    a = parsear(parser)
    robot = crear_robot(a, 'lab5_sinusoidal')
    carpeta = carpeta_resultados(a, robot, 'act10_sinusoidal')
    i = ALIAS[a.articulacion]

    def programa():
        q_base = np.asarray(robot.cfg.home_deg, float)
        q_base[i] = a.q0
        pruebas = []
        for A in a.amplitudes:
            for f in a.frecuencias:
                T = max(a.ciclos / f, 6.0)
                tray = tr.sinusoide(q_base, i, A, f, T, robot.dt)
                v_pico = abs(A) * 2 * math.pi * f
                if v_pico > a.v_max:
                    raise FueraDeLimites(f'A={A}, f={f}: velocidad pico {v_pico:.0f}°/s > {a.v_max}°/s')
                robot.seg.exigir_trayectoria(tray.q, f'A={A} f={f}')
                pruebas.append((A, f, tray))
        resultados = []
        for A, f, tray in pruebas:
            robot.mover_a(q_base, etiqueta='q0')
            robot.mantener(q_base, 0.8)
            print(f'  {robot.nombres[i]}: q0 = {a.q0:g}°, A = {A:g}°, f = {f:g} Hz '
                  f'({tray.duracion:.1f} s)')
            reg = robot.ejecutar(tray, f'A={A} f={f}')
            t, des, _, med = reg.arrays()
            e = des[:, i] - med[:, i]
            ok = np.isfinite(e)
            emax = float(np.max(np.abs(e[ok])))
            rmse = float(np.sqrt(np.mean(e[ok] ** 2)))
            # retardo estimado por correlación cruzada (informativo)
            d = des[ok, i] - np.mean(des[ok, i])
            m = med[ok, i] - np.mean(med[ok, i])
            lag = int(np.argmax(np.correlate(m, d, 'full')) - (len(d) - 1))
            retardo = lag * robot.dt
            reg.guardar_csv(carpeta / f'A{A:g}_f{f:g}.csv')
            resultados.append({'A': A, 'f': f, 'emax': emax, 'rmse': rmse, 'retardo_s': retardo,
                               't': t, 'des': des[:, i], 'med': med[:, i]})
        robot.home()
        graficas.sinusoides(resultados, f'{robot.nombres[i]} (q0 = {a.q0:g}°)',
                            carpeta / 'act10_sinusoidal.png', modo_de(carpeta))
        filas = [[f"{r['A']:g}", f"{r['f']:g}", f"{r['A']*2*math.pi*r['f']:.1f}",
                  f"{r['emax']:.2f}", f"{r['rmse']:.2f}", f"{r['retardo_s']*1000:.0f}"]
                 for r in resultados]
        cab = ['A [°]', 'f [Hz]', 'Vel. pico [°/s]', 'Error máx. [°]', 'RMSE [°]', 'Retardo [ms]']
        print('\n' + tabla(filas, cab))
        (carpeta / 'tabla.md').write_text(
            f'Articulación: {robot.nombres[i]}, q0 = {a.q0:g}°\n\n' + tabla_md(filas, cab) + '\n',
            encoding='utf-8')
        with open(carpeta / 'resumen.json', 'w', encoding='utf-8') as fjs:
            json.dump([{k: v for k, v in r.items() if k not in ('t', 'des', 'med')}
                       for r in resultados], fjs, indent=2)
        print(f'Resultados en {carpeta}')

    raise SystemExit(ejecutar_programa(programa, robot))


if __name__ == '__main__':
    main()
