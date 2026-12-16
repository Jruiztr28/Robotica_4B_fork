#!/usr/bin/env python3
"""Actividades 7 y 8: movimiento simultáneo y secuencial.

Uso:
  ros2 run px100_lab5 movimientos simultaneo          # las 5 configuraciones
  ros2 run px100_lab5 movimientos secuencial --config 2
  ros2 run px100_lab5 movimientos comparar --config 2 # ambos + tabla y gráficas
"""

import argparse
import json

import numpy as np

from px100_lab5 import graficas
from px100_lab5 import trajectories as tr
from px100_lab5.interfaz import tabla, tabla_md
from px100_lab5.kinematics import cinematica_directa
from px100_lab5.robot import (Registro, argumentos_comunes, carpeta_resultados, crear_robot,
                              ejecutar_programa, modo_de, parsear)

CONFIGURACIONES = [
    [0.0, 0.0, 0.0, 0.0, 0.0],
    [25.0, 25.0, 20.0, -20.0, 0.0],
    [-35.0, 35.0, -30.0, 30.0, 0.0],
    [85.0, -20.0, 55.0, 25.0, 0.0],
    [80.0, -35.0, 55.0, -45.0, 0.0],
]
ORDEN = ['Base', 'Hombro', 'Codo', 'Muñeca', 'Pinza']


def revisar_configuraciones(robot):
    """Devuelve las configuraciones a ejecutar, ajustando y justificando las inseguras."""
    finales = []
    for k, q in enumerate(CONFIGURACIONES, 1):
        problemas = robot.seg.problemas(q)
        if not problemas:
            finales.append((k, list(q), ''))
            continue
        inf, sup = robot.cfg.limites_deg
        ajustada = [float(v) for v in np.clip(q, inf, sup)]
        # si sigue sin ser segura por la mesa, se reduce el hombro hacia atrás
        while robot.seg.problemas(ajustada) and ajustada[1] > inf[1]:
            ajustada[1] -= 1.0
        motivo = '; '.join(problemas)
        print(f'  Configuración {k} {q} no es segura ({motivo}).\n'
              f'    -> se usa {np.round(ajustada, 1).tolist()}')
        finales.append((k, ajustada, motivo))
    return finales


def camino_tcp(robot, Q):
    g = robot.cfg.geometria
    return np.array([[cinematica_directa(np.radians(q[:4]), g)[c] for c in 'xyz'] for q in Q])


def simultaneo_tray(robot, q0, qf):
    return tr.entre(q0, qf, 'quintica', robot.dt, robot.v_max, None, robot.t_min)


def secuencial_tray(robot, q0, qf):
    q = np.asarray(q0, float).copy()
    tray = None
    for i in range(5):
        if abs(qf[i] - q[i]) < 1e-9:
            continue
        sig = q.copy()
        sig[i] = qf[i]
        tramo = tr.entre(q, sig, 'quintica', robot.dt, robot.v_max, None, robot.t_min)
        tray = tramo if tray is None else tray.concatenar(tramo)
        q = sig
    return tray


def metricas(robot, reg_t, des, med):
    P = camino_tcp(robot, np.where(np.isfinite(med), med, des))
    largo = float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)))
    directo = float(np.linalg.norm(P[-1] - P[0]))
    v = np.gradient(des, reg_t, axis=0)
    a = np.gradient(v, reg_t, axis=0)
    j = np.gradient(a, reg_t, axis=0)
    return {'tiempo': float(reg_t[-1] - reg_t[0]), 'largo_tcp_mm': largo * 1000,
            'distancia_directa_mm': directo * 1000, 'jerk_rms': float(np.sqrt(np.mean(j ** 2))),
            'paradas': None}, P


def ejecutar_simultaneo(robot, configs, carpeta):
    reg = Registro(robot.nombres)
    robot.home(registro=reg)
    marcas = []
    for k, q, _ in configs:
        print(f'  Configuración {k}: {q}')
        marcas.append((reg.t[-1], f'C{k}'))
        robot.mover_a(q, etiqueta=f'config {k}', registro=reg)
        robot.mantener(q, 1.0, f'config {k}', reg)
        robot.captura(f'act07_config{k}')
        f = cinematica_directa(np.radians(q[:4]), robot.cfg.geometria)
        print(f"    TCP = ({f['x']*1000:.1f}, {f['y']*1000:.1f}, {f['z']*1000:.1f}) mm")
    robot.home(registro=reg)
    reg.guardar_csv(carpeta / 'simultaneo.csv')
    t, des, _, med = reg.arrays()
    graficas.articulaciones_tiempo(t, des, med, robot.nombres,
                                   'Actividad 7 - movimiento simultáneo (configuraciones 1 a 5)',
                                   carpeta / 'act07_simultaneo.png', modo_de(carpeta), marcas)
    return reg


def comparar(robot, q_obj, k, carpeta):
    resultados = {}
    caminos = {}
    for modo, generador in (('simultáneo', simultaneo_tray), ('secuencial', secuencial_tray)):
        robot.home()
        robot.mantener(robot.cfg.home_deg, 0.5)
        q0 = np.asarray(robot.cfg.home_deg, float)
        tray = generador(robot, q0, q_obj)
        print(f'  {modo}: HOME -> configuración {k} ({tray.duracion:.2f} s planificados)')
        reg = robot.ejecutar(tray, modo)
        robot.esperar_llegada(q_obj, registro=reg, etiqueta=modo)
        reg.guardar_csv(carpeta / f'{modo.replace("á", "a")}_config{k}.csv')
        t, des, _, med = reg.arrays()
        m, P = metricas(robot, t, des, med)
        m['jerk_rms_planificado'] = float(np.mean(tr.jerk_rms(tray)))
        resultados[modo] = m
        caminos[modo] = P
        graficas.articulaciones_tiempo(t, des, med, robot.nombres,
                                       f'Movimiento {modo} HOME → configuración {k}',
                                       carpeta / f'act08_{modo.replace("á", "a")}_articulaciones.png',
                                       modo_de(carpeta))
    robot.home()
    graficas.trayectorias_tcp(caminos, carpeta / 'act08_trayectoria_tcp.png',
                              f'Trayectoria del TCP: simultáneo vs secuencial (configuración {k})',
                              modo_de(carpeta))
    filas = [[modo, f"{m['tiempo']:.2f}", f"{m['largo_tcp_mm']:.0f}",
              f"{m['distancia_directa_mm']:.0f}", f"{m['jerk_rms']:.0f}"]
             for modo, m in resultados.items()]
    cab = ['Modo', 'Tiempo [s]', 'Recorrido TCP [mm]', 'Distancia directa [mm]',
           'Jerk RMS [°/s³]']
    print('\n' + tabla(filas, cab))
    (carpeta / 'comparacion.md').write_text(tabla_md(filas, cab) + '\n', encoding='utf-8')
    with open(carpeta / 'comparacion.json', 'w', encoding='utf-8') as f:
        json.dump(resultados, f, indent=2, ensure_ascii=False)


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Actividades 7 y 8')
    parser.add_argument('modo', choices=['simultaneo', 'secuencial', 'comparar'])
    parser.add_argument('--config', type=int, default=2, help='configuración (1-5) para 8')
    argumentos_comunes(parser)
    a = parsear(parser)
    robot = crear_robot(a, 'lab5_movimientos')

    def programa():
        configs = revisar_configuraciones(robot)
        if a.modo == 'simultaneo':
            carpeta = carpeta_resultados(a, robot, 'act07_simultaneo')
            ejecutar_simultaneo(robot, configs, carpeta)
        else:
            carpeta = carpeta_resultados(a, robot, 'act08_secuencial')
            k, q, _ = configs[a.config - 1]
            if a.modo == 'secuencial':
                robot.home()
                print(f'  Secuencial HOME -> configuración {k}: ' + ' → '.join(ORDEN))
                reg = robot.ejecutar(secuencial_tray(robot, robot.cfg.home_deg, q), 'secuencial')
                robot.esperar_llegada(q, registro=reg)
                robot.mantener(q, 1.0, 'secuencial', reg)
                robot.home(registro=reg)
                reg.guardar_csv(carpeta / f'secuencial_config{k}_solo.csv')
            else:
                comparar(robot, q, k, carpeta)
        print(f'Resultados en {carpeta}')

    raise SystemExit(ejecutar_programa(programa, robot))


if __name__ == '__main__':
    main()
