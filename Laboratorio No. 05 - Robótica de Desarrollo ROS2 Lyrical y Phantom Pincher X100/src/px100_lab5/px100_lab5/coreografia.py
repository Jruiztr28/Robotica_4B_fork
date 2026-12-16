#!/usr/bin/env python3
"""Actividad 15: coreografía sincronizada con una canción.

Lee config/coreografia.yaml, arma la línea de tiempo (secciones marcadas en la
canción + keyframes por fracción de sección), la valida completa (límites,
mesa, velocidad, duración >= 45 s, inicio y fin en HOME, uso de las cinco
articulaciones) y la ejecuta sin intervención. Con --audio reproduce la
canción al mismo tiempo; si no, hace una cuenta regresiva para dar play
manualmente.

Uso:
  ros2 run px100_lab5 coreografia --validar
  ros2 run px100_lab5 coreografia [--audio ~/cancion.mp3] [--cuenta 3]
"""

import argparse
import shutil
import subprocess
import time
from pathlib import Path

import numpy as np
import yaml

from px100_lab5 import graficas
from px100_lab5 import trajectories as tr
from px100_lab5.interfaz import tabla
from px100_lab5.robot import (Registro, argumentos_comunes, carpeta_resultados, crear_robot,
                              ejecutar_programa, modo_de, parsear)
from px100_lab5.safety import FueraDeLimites

DURACION_MINIMA = 45.0


def cargar(ruta: Path) -> dict:
    return yaml.safe_load(ruta.read_text(encoding='utf-8'))


def linea_de_tiempo(datos: dict):
    """Devuelve (tiempos, poses [N x 5], notas, secciones[(t, nombre)])."""
    secciones = datos['secciones']
    inicios = {s['nombre']: float(s['inicio']) for s in secciones}
    orden = [s['nombre'] for s in secciones]
    finales = {n: (inicios[orden[k + 1]] if k + 1 < len(orden) else float(datos['fin']))
               for k, n in enumerate(orden)}
    desfase = float(datos.get('desfase', 0.0))
    poses = datos['poses']
    filas = []
    for kf in datos['keyframes']:
        sec = kf['seccion']
        if sec not in inicios:
            raise ValueError(f'Sección desconocida: {sec}')
        if 'f' in kf:
            t = inicios[sec] + float(kf['f']) * (finales[sec] - inicios[sec])
        else:
            t = inicios[sec] + float(kf['t'])
        pose = kf['pose']
        q = poses[pose] if isinstance(pose, str) else pose
        filas.append((t + desfase, [float(v) for v in q], kf.get('nota', pose if isinstance(pose, str) else '')))
    filas.sort(key=lambda f: f[0])
    return ([f[0] for f in filas], np.asarray([f[1] for f in filas]), [f[2] for f in filas],
            [(inicios[n] + desfase, n) for n in orden])


def validar(robot, datos, tiempos, Q) -> tr.Trayectoria:
    home = np.asarray(robot.cfg.home_deg, float)
    errores = []
    if not np.allclose(Q[0], home) or not np.allclose(Q[-1], home):
        errores.append('debe iniciar y terminar en HOME')
    if tiempos[-1] - tiempos[0] < DURACION_MINIMA:
        errores.append(f'dura {tiempos[-1] - tiempos[0]:.1f} s (< {DURACION_MINIMA:.0f} s)')
    rango = Q.max(axis=0) - Q.min(axis=0)
    for i, r in enumerate(rango):
        if r < 10.0:
            errores.append(f'{robot.nombres[i]} casi no se mueve ({r:.0f}°)')
    if any(np.diff(tiempos) <= 0.05):
        errores.append('hay keyframes con el mismo tiempo')
    if errores:
        raise FueraDeLimites('coreografía inválida: ' + '; '.join(errores))
    tray = tr.por_puntos(list(Q), list(np.asarray(tiempos) - tiempos[0]), robot.dt, 'quintica')
    robot.seg.exigir_trayectoria(tray.q, 'coreografía')
    robot.seg.exigir_velocidad(tray.t, tray.q, float(datos.get('velocidad_limite', 110.0)),
                               'coreografía')
    return tray


def reproductor(audio: Path):
    for cmd in (['ffplay', '-nodisp', '-autoexit', '-loglevel', 'quiet'], ['mpg123', '-q'],
                ['paplay']):
        if shutil.which(cmd[0]):
            return cmd + [str(audio)]
    return None


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Actividad 15 - coreografía')
    parser.add_argument('archivo', nargs='?', default=None, help='YAML de la coreografía')
    parser.add_argument('--validar', action='store_true', help='solo validar y mostrar')
    parser.add_argument('--audio', default=None, help='archivo de audio a reproducir')
    parser.add_argument('--cuenta', type=int, default=3, help='cuenta regresiva (s)')
    argumentos_comunes(parser)
    a = parsear(parser)
    if a.validar:
        a.offline = True
    robot = crear_robot(a, 'lab5_coreografia')
    ruta = Path(a.archivo).expanduser() if a.archivo else robot.cfg.carpeta / 'coreografia.yaml'

    def programa():
        datos = cargar(ruta)
        tiempos, Q, notas, secciones = linea_de_tiempo(datos)
        tray = validar(robot, datos, tiempos, Q)
        v_pico = np.max(np.abs(np.diff(tray.q, axis=0)) / robot.dt, axis=0)
        print(f'Coreografía "{datos.get("cancion", "")}" - {len(tiempos)} keyframes, '
              f'{tray.duracion:.1f} s')
        print(tabla([[f'{t:6.2f}', s] for t, s in secciones], ['inicio [s]', 'sección']))
        print('Rango por articulación [°]: ' + ', '.join(
            f'{n} {Q[:, i].min():.0f}..{Q[:, i].max():.0f}' for i, n in enumerate(robot.nombres)))
        print('Velocidad pico [°/s]: ' + ', '.join(f'{n} {v:.0f}' for n, v in zip(robot.nombres, v_pico)))
        print('Validación OK.')
        carpeta = carpeta_resultados(a, robot, 'act15_coreografia')
        marcas = [(t - tiempos[0], s) for t, s in secciones]
        if a.validar:
            graficas.articulaciones_tiempo(tray.t, tray.q, None, robot.nombres,
                                           'Actividad 15 - coreografía planificada',
                                           carpeta / 'act15_plan.png', 'offline', marcas)
            print(f'Gráfica del plan en {carpeta}')
            return
        robot.home()
        robot.mantener(robot.cfg.home_deg, 0.5)
        cmd = reproductor(Path(a.audio).expanduser()) if a.audio else None
        if a.audio and cmd is None:
            print('No se encontró ffplay/mpg123/paplay: se usará la cuenta regresiva.')
        if robot.modo == 'ros':
            for k in range(a.cuenta, 0, -1):
                print(f'  {k}...', flush=True)
                time.sleep(1.0)
            print('  ¡PLAY!' if cmd is None else '  Reproduciendo audio', flush=True)
        proceso = subprocess.Popen(cmd) if cmd and robot.modo == 'ros' else None
        estado = {'s': -1}
        tiempos_sec = [t - tiempos[0] for t, _ in secciones]

        def al_paso(t, q):
            k = int(np.searchsorted(tiempos_sec, t, side='right')) - 1
            if k != estado['s'] and k >= 0:
                estado['s'] = k
                print(f'  [{t:6.2f} s] {secciones[k][1]}', flush=True)

        try:
            reg = robot.ejecutar(tray, 'coreografía', verificar=False, al_paso=al_paso)
        finally:
            if proceso is not None:
                proceso.terminate()
        reg2 = Registro(robot.nombres)
        robot.esperar_llegada(robot.cfg.home_deg, registro=reg2)
        reg.guardar_csv(carpeta / 'coreografia.csv')
        t, des, _, med = reg.arrays()
        graficas.articulaciones_tiempo(t, des, med, robot.nombres,
                                       f'Actividad 15 - coreografía ({datos.get("cancion", "")})',
                                       carpeta / 'act15_coreografia.png', modo_de(carpeta), marcas)
        print(f'Coreografía terminada en HOME. Resultados en {carpeta}')

    raise SystemExit(ejecutar_programa(programa, robot))


if __name__ == '__main__':
    main()
