#!/usr/bin/env python3
"""Actividad 5: calibración de cero y error articular.

Para cada articulación envía cinco posiciones dentro del rango seguro (las
demás en HOME), espera a que se estabilice y promedia la posición reportada.
Calcula e = q_deseado - q_medido, el error máximo, el error promedio y el
desplazamiento de cero (promedio de e). Guarda la corrección en
config/calibracion.yaml y, con --verificar, repite la prueba con la corrección
aplicada.

Uso:
  ros2 run px100_lab5 calibracion [--verificar] [--no-guardar]
"""

import argparse
import datetime
import json

import numpy as np

from px100_lab5 import graficas
from px100_lab5.interfaz import tabla, tabla_md
from px100_lab5.robot import (Registro, argumentos_comunes, carpeta_resultados, crear_robot,
                              ejecutar_programa, modo_de, parsear)

POSICIONES = [
    [-60.0, -30.0, 0.0, 30.0, 60.0],   # base
    [-30.0, -15.0, 0.0, 15.0, 30.0],   # hombro (con +40° el TCP queda a ~5 mm de la mesa)
    [-40.0, -20.0, 0.0, 20.0, 40.0],   # codo
    [-60.0, -30.0, 0.0, 30.0, 60.0],   # muñeca
    [-30.0, -15.0, 0.0, 15.0, 30.0],   # pinza
]
T_ESTABLE = 1.2     # s de espera tras llegar
T_PROMEDIO = 0.6    # s finales que se promedian


def medir_estable(robot, q, reg, etiqueta):
    robot.mover_a(q, etiqueta=etiqueta, registro=reg)
    robot.mantener(q, T_ESTABLE - T_PROMEDIO, etiqueta, reg)
    lecturas = []
    t_fin = robot.ahora() + T_PROMEDIO
    while robot.ahora() < t_fin:
        m = robot.medir()          # posición reportada por el servo
        if m is not None:
            lecturas.append(m)
        robot.mantener(q, robot.dt, etiqueta, reg)
    return np.mean(lecturas, axis=0)


def barrido(robot, reg, corregido: bool):
    robot.usar_correccion = corregido
    datos = []
    home = np.asarray(robot.cfg.home_deg, float)
    for i, posiciones in enumerate(POSICIONES):
        des, med = [], []
        for v in posiciones:
            q = home.copy()
            q[i] = v
            if not robot.seg.es_segura(q):
                print(f'  {robot.nombres[i]} {v:g}° omitida: ' + '; '.join(robot.seg.problemas(q)))
                continue
            lectura = medir_estable(robot, q, reg, f'{robot.nombres[i]} {v:g}')
            m = lectura[i]      # posición reportada por el servo
            des.append(v)
            med.append(float(m))
            print(f'  {robot.nombres[i]:7s} deseada {v:7.2f}°  medida {m:7.2f}°  e = {v - m:+.2f}°')
        robot.home(etiqueta=f'{robot.nombres[i]} HOME', registro=reg)
        datos.append({'des': des, 'med': med})
    return datos


def resumen(datos, nombres):
    filas = []
    for n, d in zip(nombres, datos):
        e = np.asarray(d['des']) - np.asarray(d['med'])
        filas.append({'articulacion': n, 'e_max': float(np.max(np.abs(e))),
                      'e_prom': float(np.mean(np.abs(e))), 'offset': float(np.mean(e)),
                      'e': [float(v) for v in e]})
    return filas


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Actividad 5 - calibración de cero')
    parser.add_argument('--verificar', action='store_true',
                        help='repetir el barrido aplicando la corrección calculada')
    parser.add_argument('--no-guardar', action='store_true',
                        help='no escribir config/calibracion.yaml')
    argumentos_comunes(parser)
    a = parsear(parser)
    robot = crear_robot(a, 'lab5_calibracion')
    reg = Registro(robot.nombres)
    carpeta = carpeta_resultados(a, robot, 'act05_calibracion')

    def programa():
        print('\n== Barrido sin corrección (lectura cruda del servo) ==')
        robot.usar_correccion = False
        robot.home(registro=reg)
        datos = barrido(robot, reg, corregido=False)
        res = resumen(datos, robot.nombres)
        offsets = [round(r['offset'], 3) for r in res]
        print('\n' + tabla([[r['articulacion'], f"{r['e_max']:.2f}", f"{r['e_prom']:.2f}",
                             f"{r['offset']:+.2f}"] for r in res],
                           ['articulación', 'error máx [°]', 'error prom |e| [°]',
                            'desplazamiento de cero [°]']))
        verif = None
        if a.verificar:
            print('\n== Barrido con corrección q_enviado = q_deseado + offset ==')
            robot.offsets = np.asarray(offsets, float)
            verif = barrido(robot, reg, corregido=True)
            res_v = resumen(verif, robot.nombres)
            print('\n' + tabla([[r['articulacion'], f"{r['e_max']:.2f}", f"{r['e_prom']:.2f}",
                                 f"{r['offset']:+.2f}"] for r in res_v],
                               ['articulación', 'error máx [°]', 'error prom |e| [°]',
                                'error medio [°]']))
            for d, v in zip(datos, verif):
                d['med_corr'] = v['med']
        robot.usar_correccion = True
        robot.home(registro=reg)

        reg.guardar_csv(carpeta / 'registro.csv')
        with open(carpeta / 'resultados.json', 'w', encoding='utf-8') as f:
            json.dump({'sin_correccion': res, 'datos': datos,
                       'con_correccion': resumen(verif, robot.nombres) if verif else None},
                      f, indent=2, ensure_ascii=False)
        filas_md = [[r['articulacion'], f"{r['e_max']:.2f}", f"{r['e_prom']:.2f}",
                     f"{r['offset']:+.2f}"] for r in res]
        md = tabla_md(filas_md, ['Articulación', 'Error máx. [°]', 'Error prom. |e| [°]',
                                 'Desplazamiento de cero [°]'])
        if verif:
            rv = resumen(verif, robot.nombres)
            md += '\n\nCon la corrección aplicada:\n\n' + tabla_md(
                [[r['articulacion'], f"{r['e_max']:.2f}", f"{r['e_prom']:.2f}"] for r in rv],
                ['Articulación', 'Error máx. [°]', 'Error prom. |e| [°]'])
        (carpeta / 'tabla.md').write_text(md + '\n', encoding='utf-8')
        graficas.calibracion(datos, robot.nombres, carpeta / 'act05_calibracion.png',
                             modo_de(carpeta))
        if not a.no_guardar:
            ruta = robot.cfg.guardar(
                'calibracion.yaml', {'offsets_cero': offsets, 'errores': res},
                f'Generado por la Actividad 5 ({datetime.datetime.now():%Y-%m-%d %H:%M}), '
                f'modo {modo_de(carpeta)}.\nq_enviado = q_deseado + offsets_cero (grados).')
            print(f'\nCorrección guardada en {ruta}')
        print(f'Resultados en {carpeta}')

    raise SystemExit(ejecutar_programa(programa, robot))


if __name__ == '__main__':
    main()
