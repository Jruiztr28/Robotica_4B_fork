#!/usr/bin/env python3
"""Actividad 13: enseñanza y repetición de poses (archivo YAML).

Teclas del modo enseñanza:
  1-5            elegir articulación         ← / →  mover -paso / +paso
  ↑ / ↓          cambiar el paso (1, 2, 5, 10, 20°)
  g              guardar la configuración actual con un nombre
  l              listar poses                  b      borrar la última pose
  t              tiempo de transición entre poses (s)
  p              reproducir en el orden registrado (espacio o x: detener)
  h              HOME                          q      guardar el YAML y salir

Uso:
  ros2 run px100_lab5 ensenanza [--archivo poses.yaml]
  ros2 run px100_lab5 ensenanza --reproducir [--archivo poses.yaml] [--transicion 1.5]
  ros2 run px100_lab5 ensenanza --demo      # enseña 8 poses, las reproduce y prueba la parada
"""

import argparse
import datetime
from pathlib import Path

import numpy as np
import yaml

from px100_lab5 import graficas
from px100_lab5 import trajectories as tr
from px100_lab5.interfaz import Teclado, tabla
from px100_lab5.robot import (Detenido, FueraDeLimites, Registro, argumentos_comunes,
                              carpeta_resultados, crear_robot, ejecutar_programa, modo_de,
                              parsear)

PASOS = [1.0, 2.0, 5.0, 10.0, 20.0]

# Poses usadas por --demo (se "enseñan" moviendo el robot a cada una y guardándola).
POSES_DEMO = [
    ('reposo', [0, 0, 0, 0, 0]),
    ('mirar_izquierda', [60, -10, 110, 10, -57.6]),
    ('recoger_izq', [60, 5, 110, 40, -27.6]),
    ('cerrar_pinza', [60, 5, 110, 40, -77.6]),
    ('levantar', [30, -15, 100, -10, -77.6]),
    ('mirar_derecha', [-50, 0, 115, 20, -77.6]),
    ('soltar_der', [-50, 5, 110, 40, -27.6]),
    ('saludo', [0, -30, 50, -20, -32.6]),
]


class Ensenanza:
    def __init__(self, robot, archivo: Path) -> None:
        self.robot = robot
        self.archivo = archivo
        self.poses = []
        self.transicion = 2.0
        self.pausa = 0.4
        if archivo.is_file():
            datos = yaml.safe_load(archivo.read_text(encoding='utf-8')) or {}
            self.poses = [{'nombre': p['nombre'], 'q': [float(v) for v in p['q']]}
                          for p in datos.get('poses', [])]
            self.transicion = float(datos.get('tiempo_transicion', self.transicion))
            self.pausa = float(datos.get('pausa', self.pausa))

    # ---- archivo -----------------------------------------------------------
    def guardar_yaml(self) -> None:
        self.archivo.parent.mkdir(parents=True, exist_ok=True)
        datos = {'tiempo_transicion': self.transicion, 'pausa': self.pausa,
                 'unidades': 'grados', 'articulaciones': self.robot.joint_names,
                 'poses': [{'nombre': p['nombre'], 'q': [round(v, 2) for v in p['q']]}
                           for p in self.poses]}
        with open(self.archivo, 'w', encoding='utf-8') as f:
            f.write(f'# Poses enseñadas - Actividad 13 ({datetime.datetime.now():%Y-%m-%d %H:%M})\n')
            yaml.safe_dump(datos, f, allow_unicode=True, sort_keys=False)
        print(f'  {len(self.poses)} poses guardadas en {self.archivo}')

    def agregar(self, nombre: str) -> None:
        q = [round(float(v), 2) for v in self.robot.q_referencia()]
        nombre = nombre.strip().replace(' ', '_') or f'pose_{len(self.poses) + 1}'
        self.poses.append({'nombre': nombre, 'q': q})
        print(f'  Pose {len(self.poses)} "{nombre}" = {q}')

    def listar(self) -> None:
        if not self.poses:
            print('  (sin poses)')
            return
        print(tabla([[k + 1, p['nombre']] + [f'{v:.1f}' for v in p['q']]
                     for k, p in enumerate(self.poses)],
                    ['#', 'nombre'] + self.robot.nombres))
        print(f'  transición = {self.transicion:g} s, pausa = {self.pausa:g} s')

    # ---- reproducción --------------------------------------------------------
    def trayectoria(self, transicion=None) -> tr.Trayectoria:
        T = self.transicion if transicion is None else transicion
        puntos = [self.robot.q_referencia()] + [p['q'] for p in self.poses]
        tray = None
        for k in range(1, len(puntos)):
            tramo = tr.quintica(puntos[k - 1], puntos[k], T, self.robot.dt)
            espera = tr.parada(puntos[k], self.pausa, self.robot.dt)
            tramo = tramo.concatenar(espera)
            tray = tramo if tray is None else tray.concatenar(tramo)
        return tray

    def reproducir(self, teclado=None, transicion=None, detener_en=None,
                   registro: Registro = None) -> bool:
        """Reproduce las poses. Devuelve False si se detuvo."""
        if not self.poses:
            print('  No hay poses para reproducir.')
            return True
        for p in self.poses:
            self.robot.seg.exigir(p['q'], p['nombre'])
        tray = self.trayectoria(transicion)
        try:
            self.robot.seg.exigir_velocidad(tray.t, tray.q, self.robot.v_limite, 'reproducción')
        except FueraDeLimites as exc:
            raise FueraDeLimites(f'{exc}. Aumenta el tiempo de transición (tecla t).') from None
        T = self.transicion if transicion is None else transicion
        hitos = np.cumsum([0.0] + [T + self.pausa] * len(self.poses))
        print(f'  Reproduciendo {len(self.poses)} poses (transición {T:g} s, '
              f'{tray.duracion:.1f} s). Espacio o x para detener.')
        estado = {'k': -1}

        def al_paso(t, q):
            k = int(np.searchsorted(hitos, t, side='right')) - 1
            if k != estado['k'] and 0 <= k < len(self.poses):
                estado['k'] = k
                print(f'    -> {k + 1}. {self.poses[k]["nombre"]}')
            if teclado is not None and teclado.leer(0.0) in (' ', 'x', 'X'):
                self.robot.detener()
            if detener_en is not None and t >= detener_en:
                self.robot.detener()

        try:
            self.robot.ejecutar(tray, 'reproducción', registro=registro, al_paso=al_paso)
            return True
        except Detenido:
            q = self.robot.q_referencia()
            print(f'  Reproducción DETENIDA en {np.round(q, 1).tolist()}')
            self.robot.reanudar()
            # el robot se queda quieto en la última posición enviada
            self.robot.mantener(q, 0.5, 'detenido', registro)
            return False


def modo_interactivo(ens: Ensenanza) -> None:
    robot = ens.robot
    actual, paso_i = 0, 2
    print(__doc__.split('Uso:')[0])
    robot.home()
    with Teclado() as tecl:
        while True:
            q = robot.q_referencia()
            print(f'\r[{robot.nombres[actual]} = {q[actual]:7.1f}° | paso {PASOS[paso_i]:g}° | '
                  f'{len(ens.poses)} poses] ', end='', flush=True)
            c = tecl.leer(0.2)
            if c is None:
                continue
            print()
            try:
                if c in '12345' and len(c) == 1:
                    actual = int(c) - 1
                elif c in ('LEFT', 'RIGHT'):
                    destino = q.copy()
                    destino[actual] += PASOS[paso_i] * (1 if c == 'RIGHT' else -1)
                    robot.mover_a(destino, T=max(0.3, PASOS[paso_i] / 40.0), etiqueta='jog')
                elif c == 'UP':
                    paso_i = min(paso_i + 1, len(PASOS) - 1)
                elif c == 'DOWN':
                    paso_i = max(paso_i - 1, 0)
                elif c == 'g':
                    with tecl.modo_linea():
                        nombre = input('  Nombre de la pose: ')
                    ens.agregar(nombre)
                    ens.guardar_yaml()
                elif c == 'l':
                    ens.listar()
                elif c == 'b' and ens.poses:
                    print(f'  Borrada "{ens.poses.pop()["nombre"]}"')
                    ens.guardar_yaml()
                elif c == 't':
                    with tecl.modo_linea():
                        valor = input(f'  Tiempo de transición [{ens.transicion:g}] s: ').strip()
                    if valor:
                        ens.transicion = max(0.3, float(valor.replace(',', '.')))
                        ens.guardar_yaml()
                elif c == 'p':
                    ens.reproducir(tecl)
                elif c == 'h':
                    robot.home()
                elif c == 'q':
                    ens.guardar_yaml()
                    break
            except (FueraDeLimites, ValueError) as exc:
                print(f'  [RECHAZADO] {exc}')
    robot.home()


def modo_demo(ens: Ensenanza, carpeta: Path) -> None:
    robot = ens.robot
    reg = Registro(robot.nombres)
    robot.home(registro=reg)
    ens.poses = []
    print('== Enseñanza: mover a cada pose y guardarla ==')
    for nombre, q in POSES_DEMO:
        robot.mover_a(q, T=2.5, etiqueta=f'enseñar {nombre}', registro=reg)
        ens.agregar(nombre)
    ens.transicion = 2.5
    ens.guardar_yaml()
    ens.listar()
    marcas = [(reg.t[-1], 'rep. 2.5 s')]
    print('\n== Reproducción con transición de 2.5 s ==')
    robot.home(registro=reg)
    ens.reproducir(registro=reg)
    print('\n== Reproducción con transición de 2.0 s ==')
    robot.home(registro=reg)
    marcas.append((reg.t[-1], 'rep. 2.0 s'))
    ens.reproducir(transicion=2.0, registro=reg)
    print('\n== Reproducción detenida a los 5 s ==')
    robot.home(registro=reg)
    marcas.append((reg.t[-1], 'parada'))
    ens.reproducir(transicion=2.5, detener_en=5.0, registro=reg)
    robot.home(registro=reg)
    reg.guardar_csv(carpeta / 'registro.csv')
    t, des, _, med = reg.arrays()
    graficas.articulaciones_tiempo(t, des, med, robot.nombres,
                                   'Actividad 13 - enseñanza y reproducción de poses',
                                   carpeta / 'act13_ensenanza.png', modo_de(carpeta), marcas)


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Actividad 13 - enseñanza de poses')
    parser.add_argument('--archivo', default=None, help='YAML de poses')
    parser.add_argument('--reproducir', action='store_true')
    parser.add_argument('--transicion', type=float, default=None)
    parser.add_argument('--demo', action='store_true')
    argumentos_comunes(parser)
    a = parsear(parser)
    robot = crear_robot(a, 'lab5_ensenanza')
    carpeta = carpeta_resultados(a, robot, 'act13_ensenanza')
    archivo = Path(a.archivo).expanduser() if a.archivo else robot.cfg.carpeta / 'poses.yaml'
    if a.demo and not a.archivo:
        archivo = carpeta / 'poses_demo.yaml'
    ens = Ensenanza(robot, archivo)

    def programa():
        if a.demo:
            modo_demo(ens, carpeta)
        elif a.reproducir:
            robot.home()
            ens.listar()
            with Teclado() as tecl:
                ens.reproducir(tecl, transicion=a.transicion)
            robot.home()
        else:
            modo_interactivo(ens)
        print(f'Resultados en {carpeta}')

    raise SystemExit(ejecutar_programa(programa, robot))


if __name__ == '__main__':
    main()
