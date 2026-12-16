#!/usr/bin/env python3
"""Actividad 14: trazado de una figura definida por puntos cartesianos.

La figura se define en el plano de dibujo (z constante) con puntos en
milímetros; cada muestra de la trayectoria cartesiana se resuelve con la
cinemática inversa (solución válida más cercana a la anterior, para que el
brazo no cambie de configuración a mitad del trazo). Entre trazos la pinza
sube a una altura segura. En RViz se dibuja la trayectoria deseada (verde) y
la recorrida por el TCP (rojo) en el tópico /lab5/trazo.

Uso:
  ros2 run px100_lab5 trazado --figura cuadrado|triangulo|circulo|iniciales
       [--centro 100 0] [--tam 80] [--z 30] [--theta 60] [--vel 25]
"""

import argparse
import json
import math
from typing import List

import numpy as np

from px100_lab5 import graficas
from px100_lab5 import trajectories as tr
from px100_lab5.kinematics import cinematica_directa, cinematica_inversa, distancia_articular
from px100_lab5.robot import (Registro, argumentos_comunes, carpeta_resultados, crear_robot,
                              ejecutar_programa, modo_de, parsear)
from px100_lab5.safety import FueraDeLimites


def _arco(cx, cy, r, a0, a1, n=48):
    a = np.radians(np.linspace(a0, a1, n))
    return np.column_stack([cx + r * np.cos(a), cy + r * np.sin(a)])


def figura_local(nombre: str) -> List[np.ndarray]:
    """Trazos en coordenadas de texto (u a la derecha, v hacia arriba), caja de 1x1."""
    if nombre == 'cuadrado':
        return [np.array([[-.5, -.5], [.5, -.5], [.5, .5], [-.5, .5], [-.5, -.5]])]
    if nombre == 'triangulo':
        h = math.sqrt(3) / 2
        return [np.array([[-.5, -h / 2], [.5, -h / 2], [0, h / 2], [-.5, -h / 2]])]
    if nombre == 'circulo':
        return [_arco(0, 0, .5, 0, 360, 73)]  # 72 segmentos (círculo aproximado por puntos)
    if nombre == 'iniciales':  # "JC" (Juan y Carlos)
        j = np.vstack([np.array([[-.42, .5], [-.02, .5]]),       # barra superior
                       np.array([[-.22, .5], [-.22, -.28]]),
                       _arco(-.37, -.28, .15, 0, -180, 20)])
        c = _arco(.27, 0, .22, 50, 310, 40)
        return [j, c]
    raise ValueError(f'Figura desconocida: {nombre}')


def a_plano(trazos, centro, tam):
    """Texto en el plano de la mesa: 'arriba' del texto = +x, 'derecha' = -y."""
    salida = []
    for t in trazos:
        x = centro[0] + t[:, 1] * tam
        y = centro[1] - t[:, 0] * tam
        salida.append(np.column_stack([x, y]) / 1000.0)  # m
    return salida


def muestrear(polilinea: np.ndarray, vel: float, dt: float):
    """Muestras a paso dt con perfil quíntico sobre la longitud de arco."""
    seg = np.linalg.norm(np.diff(polilinea, axis=0), axis=1)
    s_acum = np.concatenate([[0.0], np.cumsum(seg)])
    L = s_acum[-1]
    if L < 1e-9:
        return polilinea[:1]
    T = max(0.6, 1.875 * L / vel)
    t = np.linspace(0, T, max(2, int(math.ceil(T / dt)) + 1))
    s = t / T
    s = L * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)
    return np.column_stack([np.interp(s, s_acum, polilinea[:, k]) for k in range(polilinea.shape[1])])


def plan_cartesiano(trazos, z, z_alto, vel, vel_viaje, dt, inicio_xyz):
    """Lista de muestras (x, y, z, dibujando) incluyendo aproximaciones y retiros."""
    puntos, dibuja = [], []
    actual = np.asarray(inicio_xyz, float)
    for t in trazos:
        p0 = np.array([t[0, 0], t[0, 1], z])
        arriba = np.array([t[0, 0], t[0, 1], z_alto])
        for destino, v, d in ((arriba, vel_viaje, False), (p0, vel_viaje / 2, False)):
            m = muestrear(np.vstack([actual, destino]), v, dt)
            puntos.append(m[1:])
            dibuja += [d] * (len(m) - 1)
            actual = destino
        m = muestrear(np.column_stack([t, np.full(len(t), z)]), vel, dt)
        puntos.append(m[1:])
        dibuja += [True] * (len(m) - 1)
        actual = m[-1]
        fin = np.array([actual[0], actual[1], z_alto])
        m = muestrear(np.vstack([actual, fin]), vel_viaje / 2, dt)
        puntos.append(m[1:])
        dibuja += [False] * (len(m) - 1)
        actual = fin
    return np.vstack(puntos), np.array(dibuja)


def resolver_camino(robot, P, theta, q_inicio):
    """IK de cada muestra, eligiendo la solución válida más cercana a la anterior."""
    g = robot.cfg.geometria
    Q = []
    q_prev = np.asarray(q_inicio, float)
    for k, p in enumerate(P):
        sols = cinematica_inversa(p[0], p[1], p[2], math.radians(theta), g)
        mejores = []
        for s in sols:
            q = np.degrees(s.q).tolist() + [float(q_prev[4])]
            if robot.seg.es_segura(q):
                mejores.append((distancia_articular(q[:4], q_prev[:4]), q))
        if not mejores:
            motivo = 'no alcanzable' if not sols else 'solo soluciones fuera de límites'
            raise FueraDeLimites(f'punto {k} ({p[0]*1000:.0f}, {p[1]*1000:.0f}, {p[2]*1000:.0f}) mm: '
                                 f'{motivo}. Cambia --centro, --tam, --z o --theta.')
        d, q = min(mejores, key=lambda v: v[0])
        if k > 0 and d > 15.0:
            raise FueraDeLimites(f'salto articular de {d:.0f}° en el punto {k}: la figura cruza '
                                 'un límite; reduce el tamaño o cambia θ.')
        Q.append(q)
        q_prev = np.asarray(q)
    return np.asarray(Q)


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Actividad 14 - trazado de figuras')
    parser.add_argument('--figura', default='cuadrado',
                        choices=['cuadrado', 'triangulo', 'circulo', 'iniciales'])
    parser.add_argument('--centro', type=float, nargs=2, default=[120.0, 0.0],
                        help='mm (por defecto, centro de la zona blanca del KIT)')
    parser.add_argument('--tam', type=float, default=80.0, help='lado/diámetro en mm')
    parser.add_argument('--z', type=float, default=90.0, help='altura del TCP al dibujar (mm)')
    parser.add_argument('--levantar', type=float, default=25.0, help='mm sobre el plano entre trazos')
    parser.add_argument('--theta', type=float, default=75.0, help='inclinación de la pinza (°)')
    parser.add_argument('--vel', type=float, default=25.0, help='mm/s al dibujar')
    parser.add_argument('--solo-plan', action='store_true', help='validar sin mover')
    argumentos_comunes(parser)
    a = parsear(parser)
    robot = crear_robot(a, 'lab5_trazado')
    carpeta = carpeta_resultados(a, robot, 'act14_trazado')

    def programa():
        g = robot.cfg.geometria
        trazos = a_plano(figura_local(a.figura), a.centro, a.tam)
        z, z_alto = a.z / 1000, (a.z + a.levantar) / 1000
        # pose inicial: sobre el primer punto, resuelta con IK desde HOME
        p_ini = np.array([trazos[0][0, 0], trazos[0][0, 1], z_alto])
        q_home = np.asarray(robot.cfg.home_deg, float)
        q_ini = resolver_camino(robot, p_ini[None, :], a.theta, q_home)[0]
        P, dibuja = plan_cartesiano(trazos, z, z_alto, a.vel / 1000, 2 * a.vel / 1000,
                                    robot.dt, p_ini)
        Q = resolver_camino(robot, P, a.theta, q_ini)
        print(f'Figura "{a.figura}": {len(P)} puntos cartesianos resueltos con IK '
              f'({len(P) * robot.dt:.1f} s). Rango articular:')
        for i in range(4):
            print(f'  {robot.nombres[i]:7s} [{Q[:, i].min():7.1f}, {Q[:, i].max():7.1f}]°')
        deseado = P[dibuja]
        if a.solo_plan:
            return
        if hasattr(robot, 'borrar_trazo'):
            robot.borrar_trazo()
        robot.publicar_trazo(deseado, None)
        reg = Registro(robot.nombres)
        robot.home(registro=reg)
        robot.mover_a(q_ini, T=2.5, etiqueta='aproximación', registro=reg)
        t = np.arange(len(Q)) * robot.dt
        qd = np.gradient(Q, t, axis=0)
        tray = tr.Trayectoria(t, Q, qd, np.gradient(qd, t, axis=0), a.figura)
        real = []

        def al_paso(tk, q):
            m = robot.medir()
            q_m = m if m is not None else q
            f = cinematica_directa(np.radians(q_m[:4]), g)
            real.append([f['x'], f['y'], f['z']])
            if len(real) % 6 == 0:
                robot.publicar_trazo(None, np.asarray(real))

        robot.ejecutar(tray, 'trazado', registro=reg, al_paso=al_paso)
        robot.publicar_trazo(deseado, np.asarray(real))
        robot.captura(f'act14_{a.figura}')
        robot.mover_a(q_ini, T=1.5, etiqueta='retiro', registro=reg)
        robot.home(registro=reg)
        real = np.asarray(real)
        # error de trazo: distancia de cada punto real (al dibujar) a la trayectoria deseada
        en_trazo = real[dibuja[: len(real)]]
        dist = np.min(np.linalg.norm(en_trazo[:, None, :] - deseado[None, :, :], axis=2), axis=1)
        reg.guardar_csv(carpeta / f'{a.figura}.csv')
        np.savetxt(carpeta / f'{a.figura}_cartesiano.csv',
                   np.column_stack([P * 1000, dibuja, real * 1000]), delimiter=',', fmt='%.3f',
                   header='x_des,y_des,z_des,dibujando,x_real,y_real,z_real (mm)', comments='')
        graficas.trazado(P, real, dibuja, carpeta / f'act14_{a.figura}.png',
                         f'Actividad 14 - {a.figura} (centro {a.centro[0]:g}, {a.centro[1]:g} mm, '
                         f'z = {a.z:g} mm, θ = {a.theta:g}°)', modo_de(carpeta))
        resumen = {'figura': a.figura, 'puntos': int(len(P)), 'duracion_s': float(len(P) * robot.dt),
                   'error_medio_mm': float(np.mean(dist) * 1000), 'error_max_mm': float(np.max(dist) * 1000)}
        with open(carpeta / f'{a.figura}.json', 'w', encoding='utf-8') as f:
            json.dump(resumen, f, indent=2, ensure_ascii=False)
        print(f"Error de trazo: medio {resumen['error_medio_mm']:.2f} mm, "
              f"máximo {resumen['error_max_mm']:.2f} mm\nResultados en {carpeta}")

    raise SystemExit(ejecutar_programa(programa, robot))


if __name__ == '__main__':
    main()
