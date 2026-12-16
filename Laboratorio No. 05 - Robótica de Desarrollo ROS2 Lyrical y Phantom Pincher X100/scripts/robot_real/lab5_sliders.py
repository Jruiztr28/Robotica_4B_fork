#!/usr/bin/env python3
"""Sliders seguros para mover el PhantomX real y ver el resultado en RViz (v2).

Protecciones:
- Antes de cada comando se lee la posición real (/joint_states) y el slider parte de ella.
- Solo se envía la articulación que se movió; las demás no reciben comando.
- Anti-tope: si un motor no llega al objetivo en 2 s y dejó de moverse, se le ordena quedarse
  donde está (deja de empujar) y el slider vuelve a la posición medida.
- Pinza: su mecanismo de biela no se tranca (pasado el máximo vuelve a cerrar), así que la
  posición ABIERTA y CERRADA se marcan a mano con dos botones y se guardan en
  lab5_evidencias/pinza_limites.json; desde entonces el slider queda limitado entre ellas.
- Velocidad baja (Moving Speed = 50, ~33 °/s).
"""
import json
import math
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String, UInt32
from std_srvs.srv import SetBool, Trigger

JUNTAS = ['waist', 'shoulder', 'elbow', 'wrist', 'gripper']
LIMITES = {'waist': (-150.0, 150.0), 'shoulder': (-100.0, 100.0), 'elbow': (-110.0, 110.0),
           'wrist': (-110.0, 110.0), 'gripper': (-100.0, 100.0)}
VELOCIDAD = 50
MARGEN_PINZA = 3.0      # grados que se dejan antes de cada tope aprendido
TOL_LLEGADA = 2.5       # grados
T_REVISION = 2.0        # s después del comando para revisar si llegó
ARCHIVO_PINZA = Path(__file__).resolve().parents[2] / 'evidencias' / 'robot' / 'pinza_limites.json'


class Puente(Node):
    def __init__(self):
        super().__init__('sliders_robot')
        self.medido = None
        self.t_medido = 0.0
        self.estado = ''
        self.create_subscription(JointState, '/joint_states', self._js, 10)
        self.create_subscription(String, '/pincher/status', self._st, 10)
        self.pub = self.create_publisher(JointState, '/pincher/command', 10)
        self.pub_vel = self.create_publisher(UInt32, '/pincher/profile_velocity', 10)
        self.cli_torque = self.create_client(SetBool, '/pincher/torque_enable')
        self.cli_stop = self.create_client(Trigger, '/pincher/software_stop')
        self.cli_home = self.create_client(Trigger, '/pincher/home')

    def _js(self, msg):
        d = dict(zip(msg.name, msg.position))
        if all(j in d for j in JUNTAS):
            self.medido = {j: math.degrees(d[j]) for j in JUNTAS}
            self.t_medido = time.time()

    def _st(self, msg):
        self.estado = msg.data

    def enviar(self, articulacion, grados):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [articulacion]
        msg.position = [math.radians(grados)]
        self.pub.publish(msg)

    def velocidad(self, v):
        self.pub_vel.publish(UInt32(data=int(v)))


class Ventana:
    def __init__(self, nodo):
        self.n = nodo
        self.limites = dict(LIMITES)
        self.topes_pinza = self._cargar_topes()
        self._aplicar_topes_pinza()
        self.root = tk.Tk()
        self.root.title('Sliders PhantomX (robot real) - v2 seguro')
        self.root.minsize(680, 460)
        self.vars, self.escalas, self.lbl = {}, {}, {}
        self.pendiente = {}      # articulacion -> (objetivo, hora, medido_al_enviar)
        f = ttk.LabelFrame(self.root, text='Articulaciones (grados) - se envía al soltar el slider', padding=10)
        f.pack(fill='both', expand=True, padx=10, pady=8)
        f.columnconfigure(1, weight=1)
        for r, j in enumerate(JUNTAS):
            ttk.Label(f, text=j, width=9).grid(row=r, column=0, sticky='w')
            v = tk.DoubleVar(value=0.0)
            s = ttk.Scale(f, from_=self.limites[j][0], to=self.limites[j][1], variable=v,
                          orient='horizontal', state='disabled')
            s.grid(row=r, column=1, sticky='ew', pady=6)
            s.bind('<ButtonPress-1>', lambda e, art=j: self._leer_antes(art))
            s.bind('<ButtonRelease-1>', lambda e, art=j: self.enviar(art))
            self.vars[j], self.escalas[j] = v, s
            self.lbl[j] = ttk.Label(f, text='cmd --  | medido --', width=28)
            self.lbl[j].grid(row=r, column=2, padx=8)
        self.lbl_pinza = ttk.Label(f, text=self._texto_topes())
        self.lbl_pinza.grid(row=len(JUNTAS), column=0, columnspan=3, sticky='w', pady=(6, 0))
        b = ttk.Frame(self.root, padding=(10, 0)); b.pack(fill='x')
        ttk.Button(b, text='Leer robot (sincronizar)', command=self.sincronizar).pack(side='left', padx=3)
        ttk.Button(b, text='Torque ON', command=lambda: self.torque(True)).pack(side='left', padx=3)
        ttk.Button(b, text='Torque OFF (sostén el brazo)', command=lambda: self.torque(False)).pack(side='left', padx=3)
        ttk.Button(b, text='HOME (recto)', command=self.home).pack(side='left', padx=3)
        bp = ttk.Frame(self.root, padding=(10, 4)); bp.pack(fill='x')
        ttk.Label(bp, text='Pinza:').pack(side='left')
        ttk.Button(bp, text='Marcar posición actual como ABIERTA (máx.)', command=lambda: self.marcar('abierta')).pack(side='left', padx=3)
        ttk.Button(bp, text='Marcar como CERRADA', command=lambda: self.marcar('cerrada')).pack(side='left', padx=3)
        ttk.Button(bp, text='Olvidar', command=self.olvidar_topes).pack(side='left', padx=3)
        tk.Button(self.root, text='PARADA', bg='#c62828', fg='white', font=('TkDefaultFont', 12, 'bold'),
                  command=self.parar).pack(fill='x', padx=10, pady=8)
        self.msg = tk.StringVar(value='Esperando /joint_states del controlador...')
        ttk.Label(self.root, textvariable=self.msg, wraplength=650).pack(anchor='w', padx=10, pady=(0, 8))
        self.listo = False
        self.root.after(20, self._spin)
        self.root.after(200, self._refrescar)

    # ---------- topes de la pinza ----------
    def _cargar_topes(self):
        try:
            return json.loads(ARCHIVO_PINZA.read_text())
        except Exception:
            return {}

    def _guardar_topes(self):
        try:
            ARCHIVO_PINZA.write_text(json.dumps(self.topes_pinza, indent=2))
        except Exception as exc:
            self.msg.set(f'No se pudo guardar {ARCHIVO_PINZA.name}: {exc}')

    def _aplicar_topes_pinza(self):
        if 'abierta' in self.topes_pinza and 'cerrada' in self.topes_pinza:
            self.limites['gripper'] = tuple(sorted((self.topes_pinza['abierta'], self.topes_pinza['cerrada'])))
        else:
            self.limites['gripper'] = LIMITES['gripper']

    def _texto_topes(self):
        a = self.topes_pinza.get('abierta'); c = self.topes_pinza.get('cerrada')
        fa = f'{a:+.1f}°' if a is not None else 'sin aprender'
        fc = f'{c:+.1f}°' if c is not None else 'sin aprender'
        lo, hi = self.limites['gripper']
        return f'Pinza: abierta {fa}, cerrada {fc}  ->  slider de {lo:+.1f}° a {hi:+.1f}°'

    def _actualizar_escala_pinza(self):
        self._aplicar_topes_pinza()
        lo, hi = self.limites['gripper']
        self.escalas['gripper'].configure(from_=lo, to=hi)
        self.lbl_pinza.config(text=self._texto_topes())

    def marcar(self, lado):
        m = self.n.medido
        if m is None:
            return
        self.topes_pinza[lado] = round(m['gripper'], 1)
        self._guardar_topes(); self._actualizar_escala_pinza()
        falta = {'abierta', 'cerrada'} - set(self.topes_pinza)
        extra = ' El slider ya quedó limitado entre los dos.' if not falta else f' Falta marcar: {falta.pop()}.'
        self.msg.set(f'Pinza {lado} guardada en {self.topes_pinza[lado]:+.1f}°.{extra}')

    def olvidar_topes(self):
        self.topes_pinza = {}
        self._guardar_topes()
        self._actualizar_escala_pinza()
        self.msg.set('Topes de la pinza borrados. Se volverán a aprender al topar.')

    # ---------- ciclo ----------
    def _spin(self):
        rclpy.spin_once(self.n, timeout_sec=0.0)
        self.root.after(20, self._spin)

    def _refrescar(self):
        m = self.n.medido
        if m is not None and not self.listo:
            self.n.velocidad(VELOCIDAD)
            self.sincronizar()
            for s in self.escalas.values():
                s.state(['!disabled'])
            self.listo = True
            self.msg.set('Listo. Mueve un slider y suéltalo: solo se envía esa articulación.')
        if m is not None:
            for j in JUNTAS:
                self.lbl[j].config(text=f'cmd {self.vars[j].get():+6.1f} | medido {m[j]:+6.1f}')
            self._revisar_llegada()
        if self.n.estado:
            self.msg.set(self.n.estado); self.n.estado = ''
        self.root.after(200, self._refrescar)

    def _leer_antes(self, art):
        """Al tocar un slider: parte de la posición REAL del motor."""
        m = self.n.medido
        if m is None:
            return
        self._incluir_medido(art, m[art])
        self.vars[art].set(m[art])

    def _incluir_medido(self, art, valor):
        """Si el robot está fuera del rango del slider, el rango se amplía hasta su posición real
        (nunca se fuerza el slider a un valor distinto del medido)."""
        lo, hi = self.limites[art]
        if valor < lo or valor > hi:
            self.limites[art] = (min(lo, valor), max(hi, valor))
            self.escalas[art].configure(from_=self.limites[art][0], to=self.limites[art][1])
            if art == 'gripper':
                self.lbl_pinza.config(text=self._texto_topes())

    def sincronizar(self):
        m = self.n.medido
        if m is None:
            return
        for j in JUNTAS:
            self._incluir_medido(j, m[j])
            self.vars[j].set(m[j])

    def enviar(self, art):
        if not self.listo or self.n.medido is None:
            return
        if time.time() - self.n.t_medido > 1.0:
            self.msg.set('Sin lecturas recientes del robot: no se envió nada.'); return
        lo, hi = self.limites[art]
        objetivo = max(lo, min(hi, self.vars[art].get()))
        self.vars[art].set(objetivo)
        self.n.enviar(art, objetivo)
        self.pendiente[art] = (objetivo, time.time(), self.n.medido[art])
        self.msg.set(f'{art} -> {objetivo:+.1f}° enviado (desde {self.n.medido[art]:+.1f}° medido).')

    def _revisar_llegada(self):
        m = self.n.medido
        for art, (obj, t0, inicio) in list(self.pendiente.items()):
            if abs(m[art] - obj) <= TOL_LLEGADA:
                del self.pendiente[art]
                self.msg.set(f'{art} llegó a {m[art]:+.1f}° (objetivo {obj:+.1f}°).')
                continue
            if time.time() - t0 < T_REVISION:
                continue
            # No llegó: se queda donde está para no seguir empujando contra el tope.
            del self.pendiente[art]
            quieto = m[art]
            self.n.enviar(art, quieto)
            self.vars[art].set(quieto)
            texto = f'{art}: no llegó a {obj:+.1f}° (se detuvo en {quieto:+.1f}°). Se le ordenó quedarse ahí.'
            self.msg.set(texto)

    # ---------- servicios ----------
    def _llamar(self, cli, req, nombre, despues=None):
        if not cli.service_is_ready():
            self.msg.set(f'{nombre} no disponible todavía.'); return
        fut = cli.call_async(req)
        def fin(f):
            self.msg.set(getattr(f.result(), 'message', '') or f'{nombre} OK')
            if despues:
                despues()
        fut.add_done_callback(fin)

    def torque(self, on):
        self.pendiente.clear()
        self._llamar(self.n.cli_torque, SetBool.Request(data=on), 'Torque', despues=self.sincronizar)

    def home(self):
        self.pendiente.clear()
        self._llamar(self.n.cli_home, Trigger.Request(), 'HOME')
        for j in JUNTAS:
            self.vars[j].set(0.0)

    def parar(self):
        self.pendiente.clear()
        self._llamar(self.n.cli_stop, Trigger.Request(), 'Parada')


def main():
    rclpy.init()
    nodo = Puente()
    try:
        Ventana(nodo).root.mainloop()
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
