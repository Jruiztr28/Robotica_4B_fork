#!/usr/bin/env python3
"""Actividad 4: movimiento individual de articulaciones.

Uso:
  ros2 run px100_lab5 articular            # menú interactivo
  ros2 run px100_lab5 articular --demo     # 3 posiciones por articulación y HOME
"""

import argparse


from px100_lab5 import graficas
from px100_lab5.interfaz import preguntar, preguntar_float, tabla
from px100_lab5.robot import (FueraDeLimites, Registro, argumentos_comunes, carpeta_resultados,
                              crear_robot, ejecutar_programa, modo_de, parsear)

# Tres posiciones por articulación (°), dentro de los límites seguros y sin
# acercar ningún punto del brazo a la mesa (las demás articulaciones en HOME).
POSICIONES_DEMO = [
    [45.0, -45.0, 90.0],     # base
    [30.0, -30.0, 15.0],     # hombro
    [45.0, -45.0, 30.0],     # codo
    [60.0, -60.0, 30.0],     # muñeca
    [-30.0, -90.0, -50.0],   # pinza (-100 cerrada, -15 abierta)
]


def estado(robot) -> None:
    q = robot.q_actual()
    inf, sup = robot.cfg.limites_deg
    filas = [[i + 1, n, f'{q[i]:7.1f}', f'[{inf[i]:.0f}, {sup[i]:.0f}]']
             for i, n in enumerate(robot.nombres)]
    print('\n' + tabla(filas, ['#', 'articulación', 'actual [°]', 'límite seguro [°]']))


def mover_articulacion(robot, i: int, valor: float, reg: Registro) -> None:
    q_obj = robot.q_referencia()
    q_obj[i] = valor
    robot.seg.exigir(q_obj, robot.nombres[i])
    print(f'  -> {robot.nombres[i]} a {valor:.1f}°')
    robot.mover_a(q_obj, etiqueta=f'{robot.nombres[i]} {valor:g}', registro=reg)


def demo(robot, reg: Registro) -> None:
    robot.home(registro=reg)
    for i, posiciones in enumerate(POSICIONES_DEMO):
        print(f'\n== {robot.nombres[i]} ==')
        for k, v in enumerate(posiciones):
            mover_articulacion(robot, i, v, reg)
            robot.mantener(robot.ultimo_deseado, 0.6, f'{robot.nombres[i]} {v:g}', reg)
            if k == 0:
                robot.captura(f'act04_{robot.joint_names[i]}')
        print('  -> regreso a la posición de referencia')
        robot.home(etiqueta=f'{robot.nombres[i]} HOME', registro=reg)


def interactivo(robot, reg: Registro) -> None:
    print('\nMovimiento individual. Elige una articulación y escribe el ángulo en grados.')
    print('Comandos: 1-5 articulación | h HOME | e estado | q salir')
    while True:
        estado(robot)
        op = preguntar('\nArticulación (1-5), h, e o q', 'e').lower()
        if op == 'q':
            break
        if op == 'h':
            robot.home(registro=reg)
            continue
        if op == 'e':
            continue
        if op not in {'1', '2', '3', '4', '5'}:
            print('  Opción no válida.')
            continue
        i = int(op) - 1
        valor = preguntar_float(f'Ángulo para {robot.nombres[i]} [°]')
        if valor is None:
            continue
        try:
            mover_articulacion(robot, i, valor, reg)
        except FueraDeLimites as exc:
            print(f'  [RECHAZADO] {exc}')
    if preguntar('¿Volver a HOME antes de salir? (s/n)', 's').lower().startswith('s'):
        robot.home(registro=reg)


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Actividad 4 - movimiento individual')
    parser.add_argument('--demo', action='store_true', help='secuencia automática')
    argumentos_comunes(parser)
    a = parsear(parser)
    robot = crear_robot(a, 'lab5_articular')
    reg = Registro(robot.nombres)

    def programa():
        try:
            (demo if a.demo else interactivo)(robot, reg)
        finally:
            if len(reg) > 1:
                carpeta = carpeta_resultados(a, robot, 'act04_individual')
                reg.guardar_csv(carpeta / 'registro.csv')
                t, des, _, med = reg.arrays()
                graficas.articulaciones_tiempo(
                    t, des, med, robot.nombres, 'Actividad 4 - movimiento individual',
                    carpeta / 'act04_individual.png', modo_de(carpeta))
                print(f'\nRegistro y gráfica en {carpeta}')

    raise SystemExit(ejecutar_programa(programa, robot))


if __name__ == '__main__':
    main()
