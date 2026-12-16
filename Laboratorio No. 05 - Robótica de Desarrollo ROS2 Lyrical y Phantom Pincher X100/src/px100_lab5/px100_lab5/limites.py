#!/usr/bin/env python3
"""Actividad 6: determinación experimental de límites seguros.

Modo interactivo (robot real): se acerca cada articulación paso a paso hacia
cada extremo, observando el robot, y se marca el último ángulo que se
considera libre (antes del tope mecánico, de un choque con la base o de la
mesa). El límite seguro es ese ángulo menos un margen. Los resultados se
guardan en config/limites.yaml, que todos los programas usan para rechazar
valores fuera de rango.

Comandos del modo interactivo:
  j N     elegir articulación (1-5)        +X / -X  mover X grados (p. ej. +5, -1)
  i       marcar extremo inferior          s        marcar extremo superior
  m X     margen de seguridad en grados    h        volver a HOME
  t       ver tabla                        g        guardar y salir
  q       salir sin guardar

Modo --estimar (sin robot): recorre cada articulación desde HOME en pasos de
1° hasta el primer choque con la mesa o la base según el modelo geométrico, o
hasta el tope del servo (±150°). Sirve como punto de partida; los topes
reales (cables, piezas de la base) solo se ven en el robot.
"""

import argparse
import datetime

import numpy as np

from px100_lab5.config import Config
from px100_lab5.interfaz import preguntar, tabla, tabla_md
from px100_lab5.robot import (argumentos_comunes, carpeta_resultados, crear_robot,
                              ejecutar_programa, parsear)
from px100_lab5.safety import Seguridad

MARGEN_DEFECTO = 10.0


def estimar(cfg: Config, margen: float):
    """Exploración virtual con el modelo geométrico (sin límites articulares)."""
    seg = Seguridad(cfg)
    finf, fsup = cfg.limites_fisicos_deg
    home = np.asarray(cfg.home_deg, float)
    filas = []
    for i in range(5):
        extremos = []
        for signo, tope in ((-1, finf[i]), (+1, fsup[i])):
            q = home.copy()
            ultimo = 0.0
            motivo = 'tope del servo'
            for v in np.arange(0.0, signo * (abs(tope) + 1e-9), signo * 1.0):
                q[i] = v
                p = seg.problemas_geometricos(q) if i < 4 else []
                if p:
                    motivo = p[0]
                    break
                ultimo = float(v)
            extremos.append((ultimo, motivo))
        (lo, mlo), (hi, mhi) = extremos
        filas.append({'articulacion': cfg.nombres[i], 'extremo_inf': lo, 'extremo_sup': hi,
                      'margen': margen, 'inferior': lo + margen, 'superior': hi - margen,
                      'motivo_inf': mlo, 'motivo_sup': mhi})
    return filas


def guardar(cfg: Config, filas, modo: str, carpeta) -> None:
    contenido = {
        'limites_seguros': {
            'inferior': [round(f['inferior'], 1) for f in filas],
            'superior': [round(f['superior'], 1) for f in filas],
        },
        'medicion': filas,
    }
    ruta = cfg.guardar('limites.yaml', contenido,
                       f'Generado por la Actividad 6 ({datetime.datetime.now():%Y-%m-%d %H:%M}), '
                       f'modo {modo}.\nLos programas rechazan cualquier valor fuera de '
                       'limites_seguros (grados).')
    md = tabla_md([[f['articulacion'], f"{f['inferior']:.1f}", f"{f['superior']:.1f}",
                    f"{f['margen']:.1f}", f"{f['extremo_inf']:.0f} / {f['extremo_sup']:.0f}"]
                   for f in filas],
                  ['Articulación', 'Límite inferior [°]', 'Límite superior [°]',
                   'Margen de seguridad [°]', 'Extremos libres medidos [°]'])
    (carpeta / 'tabla.md').write_text(md + '\n', encoding='utf-8')
    print(f'\nLímites guardados en {ruta}\nTabla en {carpeta / "tabla.md"}')


def interactivo(robot, carpeta) -> None:
    cfg = robot.cfg
    finf, fsup = cfg.limites_fisicos_deg
    margen = MARGEN_DEFECTO
    marcas = [[None, None] for _ in range(5)]
    actual = 0
    # durante la exploración se permite salir de los límites provisionales,
    # pero nunca de los del servo ni de la revisión geométrica
    robot.seg.inf, robot.seg.sup = list(finf), list(fsup)
    robot.home()
    print(__doc__.split('Comandos del modo interactivo:')[1].split('Modo --estimar')[0])
    while True:
        q = robot.q_referencia()
        op = preguntar(f'[{cfg.nombres[actual]} = {q[actual]:.1f}°] comando', 't').lower()
        try:
            if op.startswith('j'):
                actual = int(op.split()[1]) - 1
                assert 0 <= actual < 5
            elif op[0] in '+-':
                destino = q.copy()
                destino[actual] += float(op)
                robot.mover_a(destino, etiqueta='exploración')
            elif op == 'i':
                marcas[actual][0] = float(q[actual])
            elif op == 's':
                marcas[actual][1] = float(q[actual])
            elif op.startswith('m'):
                margen = float(op.split()[1])
            elif op == 'h':
                robot.home()
            elif op == 't':
                print(tabla([[cfg.nombres[k], marcas[k][0], marcas[k][1]] for k in range(5)],
                            ['articulación', 'extremo inf.', 'extremo sup.']) + f'\nmargen = {margen}°')
            elif op == 'g':
                faltan = [cfg.nombres[k] for k in range(5) if None in marcas[k]]
                if faltan:
                    print('  Faltan extremos de: ' + ', '.join(faltan))
                    continue
                filas = [{'articulacion': cfg.nombres[k], 'extremo_inf': marcas[k][0],
                          'extremo_sup': marcas[k][1], 'margen': margen,
                          'inferior': marcas[k][0] + margen, 'superior': marcas[k][1] - margen}
                         for k in range(5)]
                robot.home()
                guardar(cfg, filas, 'robot', carpeta)
                return
            elif op == 'q':
                robot.home()
                return
            else:
                print('  Comando no reconocido.')
        except Exception as exc:  # noqa: BLE001 - mostrar y seguir explorando
            print(f'  {exc}')


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Actividad 6 - límites seguros')
    parser.add_argument('--estimar', action='store_true',
                        help='estimación con el modelo geométrico, sin robot')
    parser.add_argument('--margen', type=float, default=MARGEN_DEFECTO)
    parser.add_argument('--no-guardar', action='store_true')
    argumentos_comunes(parser)
    a = parsear(parser)
    if a.estimar:
        cfg = Config()
        filas = estimar(cfg, a.margen)
        print(tabla([[f['articulacion'], f"{f['extremo_inf']:.0f}", f['motivo_inf'],
                      f"{f['extremo_sup']:.0f}", f['motivo_sup'],
                      f"{f['inferior']:.0f}", f"{f['superior']:.0f}"] for f in filas],
                    ['articulación', 'ext. inf', 'motivo', 'ext. sup', 'motivo', 'seguro inf',
                     'seguro sup']))
        from px100_lab5.config import dir_resultados
        carpeta = dir_resultados('offline/act06_limites')
        md = tabla_md([[f['articulacion'], f"{f['extremo_inf']:.0f}", f['motivo_inf'],
                        f"{f['extremo_sup']:.0f}", f['motivo_sup']] for f in filas],
                      ['Articulación', 'Extremo inf. [°]', 'Motivo', 'Extremo sup. [°]', 'Motivo'])
        (carpeta / 'estimacion_geometrica.md').write_text(md + '\n', encoding='utf-8')
        if not a.no_guardar:
            print('\n(La estimación no se guarda en limites.yaml: los límites deben medirse en '
                  'el robot. Se guardó la tabla en ' + str(carpeta) + ')')
        return
    robot = crear_robot(a, 'lab5_limites')
    carpeta = carpeta_resultados(a, robot, 'act06_limites')
    raise SystemExit(ejecutar_programa(lambda: interactivo(robot, carpeta), robot))


if __name__ == '__main__':
    main()
