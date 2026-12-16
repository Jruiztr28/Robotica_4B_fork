"""Gráficas de las actividades (matplotlib, sin ventana)."""

from __future__ import annotations

from pathlib import Path
from typing import Dict, List

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

COLORES = ['#1f4e9c', '#d9480f', '#2b8a3e', '#7048e8', '#c2255c']
plt.rcParams.update({
    'figure.dpi': 110, 'savefig.dpi': 130, 'axes.grid': True, 'grid.alpha': 0.3,
    'axes.spines.top': False, 'axes.spines.right': False, 'font.size': 9,
})


def _guardar(fig, ruta: Path) -> Path:
    ruta = Path(ruta)
    ruta.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(ruta)
    plt.close(fig)
    return ruta


def nota_modo(fig, modo: str) -> None:
    texto = {
        'offline': 'Modelo de servo offline (sin robot): reemplazar con datos del robot real',
        'rviz': 'ROS 2 + RViz con use_hardware:=false (medido = comandado)',
        'robot': 'Robot real (use_hardware:=true)',
    }.get(modo, modo)
    fig.text(0.995, 0.005, texto, ha='right', va='bottom', fontsize=7, color='#666666')


def articulaciones_tiempo(t, des, med, nombres, titulo, ruta, modo, marcas=None):
    n = des.shape[1]
    fig, ejes = plt.subplots(n, 1, figsize=(8, 1.55 * n + 0.6), sharex=True)
    for i in range(n):
        ax = ejes[i]
        ax.plot(t, des[:, i], color=COLORES[i], lw=1.6, label='deseada')
        if med is not None and np.isfinite(med[:, i]).any():
            ax.plot(t, med[:, i], color='k', lw=0.9, ls='--', label='medida')
        ax.set_ylabel(f'{nombres[i]} [°]')
        for (tm, txt) in (marcas or []):
            ax.axvline(tm, color='#999999', lw=0.6, ls=':')
            if i == 0:
                ax.text(tm, ax.get_ylim()[1], txt, fontsize=6, rotation=90, va='top', ha='right')
    ejes[0].legend(loc='upper right', fontsize=7, ncol=2)
    ejes[-1].set_xlabel('tiempo [s]')
    fig.suptitle(titulo)
    nota_modo(fig, modo)
    return _guardar(fig, ruta)


def calibracion(datos: List[dict], nombres, ruta, modo, titulo='Calibración de cero'):
    """datos[i] = {'des': [...], 'med': [...], 'med_corr': [...] opcional}"""
    n = len(datos)
    fig, ejes = plt.subplots(2, n, figsize=(3.0 * n, 5.6))
    for i, d in enumerate(datos):
        des, med = np.asarray(d['des']), np.asarray(d['med'])
        ax = ejes[0, i]
        lo, hi = min(des.min(), med.min()) - 5, max(des.max(), med.max()) + 5
        ax.plot([lo, hi], [lo, hi], color='#aaaaaa', lw=0.8, label='ideal')
        ax.plot(des, med, 'o', color=COLORES[i], label='medida')
        if d.get('med_corr') is not None:
            ax.plot(des, d['med_corr'], 'x', color='k', label='corregida')
        ax.set_title(nombres[i])
        ax.set_xlabel('deseada [°]')
        if i == 0:
            ax.set_ylabel('medida [°]')
            ax.legend(fontsize=7)
        ax2 = ejes[1, i]
        e = des - med
        ax2.bar(np.arange(len(des)) - 0.18, e, width=0.36, color=COLORES[i], label='sin corrección')
        if d.get('med_corr') is not None:
            ax2.bar(np.arange(len(des)) + 0.18, des - np.asarray(d['med_corr']), width=0.36,
                    color='#555555', label='con corrección')
        ax2.axhline(np.mean(e), color=COLORES[i], ls='--', lw=0.8)
        ax2.set_xticks(range(len(des)))
        ax2.set_xticklabels([f'{v:g}' for v in des], fontsize=7)
        ax2.set_xlabel('posición deseada [°]')
        if i == 0:
            ax2.set_ylabel('error e = q_des − q_med [°]')
            ax2.legend(fontsize=7)
    fig.suptitle(titulo)
    nota_modo(fig, modo)
    return _guardar(fig, ruta)


def interpolacion(resultados: Dict[str, dict], indice: int, nombre: str, ruta, modo):
    """resultados[metodo] = {'t','q','qd','qdd','t_med','q_med'} para una articulación."""
    fig, ejes = plt.subplots(3, 1, figsize=(8, 7), sharex=True)
    colores = {'lineal': COLORES[1], 'cubica': COLORES[0], 'quintica': COLORES[2]}
    for metodo, r in resultados.items():
        c = colores.get(metodo, 'k')
        ejes[0].plot(r['t'], r['q'][:, indice], color=c, lw=1.6, label=f'{metodo} (deseada)')
        if r.get('q_med') is not None:
            ejes[0].plot(r['t_med'], r['q_med'][:, indice], color=c, lw=0.8, ls='--',
                         label=f'{metodo} (medida)')
        ejes[1].plot(r['t'], r['qd'][:, indice], color=c, lw=1.4, label=metodo)
        ejes[2].plot(r['t'], np.clip(r['qdd'][:, indice], -600, 600), color=c, lw=1.4, label=metodo)
    ejes[0].set_ylabel('posición [°]')
    ejes[1].set_ylabel('velocidad [°/s]')
    ejes[2].set_ylabel('aceleración [°/s²]')
    ejes[2].set_xlabel('tiempo [s]')
    ejes[0].legend(fontsize=7, ncol=3)
    ejes[2].text(0.01, 0.95, 'lineal: impulsos de aceleración recortados a ±600 °/s²',
                 transform=ejes[2].transAxes, fontsize=7, va='top', color='#666666')
    fig.suptitle(f'Interpolación articular - {nombre}')
    nota_modo(fig, modo)
    return _guardar(fig, ruta)


def sinusoides(pruebas: List[dict], nombre: str, ruta, modo):
    n = len(pruebas)
    fig, ejes = plt.subplots(n, 1, figsize=(8, 1.9 * n + 0.6))
    for k, p in enumerate(pruebas):
        ax = ejes[k]
        ax.plot(p['t'], p['des'], color=COLORES[k % 5], lw=1.6, label='deseada')
        ax.plot(p['t'], p['med'], color='k', lw=0.9, ls='--', label='medida')
        ax.set_ylabel('[°]')
        ax.set_title(f"A = {p['A']:g}°, f = {p['f']:g} Hz | error máx = {p['emax']:.2f}° | "
                     f"RMSE = {p['rmse']:.2f}°", fontsize=8)
        if k == 0:
            ax.legend(fontsize=7, loc='upper right')
    ejes[-1].set_xlabel('tiempo [s]')
    fig.suptitle(f'Trayectoria sinusoidal - {nombre}')
    nota_modo(fig, modo)
    return _guardar(fig, ruta)


def trayectorias_tcp(caminos: Dict[str, np.ndarray], ruta, titulo, modo, puntos=None):
    fig = plt.figure(figsize=(10, 4.4))
    ax3 = fig.add_subplot(1, 2, 1, projection='3d')
    ax2 = fig.add_subplot(1, 2, 2)
    for k, (nombre, P) in enumerate(caminos.items()):
        c = COLORES[k % 5]
        ax3.plot(P[:, 0] * 1000, P[:, 1] * 1000, P[:, 2] * 1000, color=c, lw=1.5, label=nombre)
        ax2.plot(P[:, 0] * 1000, P[:, 1] * 1000, color=c, lw=1.5, label=nombre)
    if puntos is not None:
        P = np.asarray(puntos)
        ax3.scatter(P[:, 0] * 1000, P[:, 1] * 1000, P[:, 2] * 1000, color='k', s=12)
    ax3.set_xlabel('x [mm]')
    ax3.set_ylabel('y [mm]')
    ax3.set_zlabel('z [mm]')
    ax2.set_xlabel('x [mm]')
    ax2.set_ylabel('y [mm]')
    ax2.set_aspect('equal', adjustable='datalim')
    ax2.set_title('vista superior')
    ax2.legend(fontsize=7)
    fig.suptitle(titulo)
    nota_modo(fig, modo)
    return _guardar(fig, ruta)


def trazado(deseado: np.ndarray, real: np.ndarray, dibuja: np.ndarray, ruta, titulo, modo):
    """deseado y real: (N, 3) en m sobre la misma línea de tiempo; dibuja: (N,) bool.

    Vista superior con el texto derecho: horizontal = -y, vertical = x.
    """
    n = min(len(deseado), len(real), len(dibuja))
    D, R, m = deseado[:n] * 1000, real[:n] * 1000, np.asarray(dibuja[:n], bool)

    def cortar(P, mascara):
        Q = P.copy()
        Q[~mascara] = np.nan
        return Q

    fig, ejes = plt.subplots(1, 2, figsize=(10, 4.4))
    ax = ejes[0]
    ax.plot(-R[:, 1], R[:, 0], color='#bbbbbb', lw=0.8, ls=':', label='desplazamiento (pinza arriba)')
    Dd, Rd = cortar(D, m), cortar(R, m)
    ax.plot(-Dd[:, 1], Dd[:, 0], color=COLORES[2], lw=2.4, label='deseada')
    ax.plot(-Rd[:, 1], Rd[:, 0], color=COLORES[1], lw=1.0, label='TCP (medido)')
    ax.set_aspect('equal', adjustable='datalim')
    ax.set_xlabel('−y [mm]')
    ax.set_ylabel('x [mm]')
    ax.legend(fontsize=7, loc='best')
    ax.set_title('plano de dibujo (vista superior, robot abajo)')
    ax = ejes[1]
    t = np.arange(n)
    ax.plot(t, D[:, 2], color=COLORES[2], lw=1.6, label='deseada')
    ax.plot(t, R[:, 2], color=COLORES[0], lw=0.9, label='medida')
    ax.set_xlabel('muestra')
    ax.set_ylabel('z del TCP [mm]')
    ax.legend(fontsize=7)
    ax.set_title('altura del TCP (trazo y desplazamientos)')
    fig.suptitle(titulo)
    nota_modo(fig, modo)
    return _guardar(fig, ruta)
