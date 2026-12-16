#!/usr/bin/env python3
"""Genera las figuras de docs/figuras: diagrama geométrico, marcos DH,
espacio de trabajo y plano de planta.  python3 scripts/figuras_documentacion.py"""

import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, FancyBboxPatch, Polygon, Rectangle, Wedge  # noqa: E402

RAIZ = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(RAIZ / 'src' / 'px100_lab5'))
from px100_lab5.config import Config  # noqa: E402
from px100_lab5.kinematics import (Geometria, cinematica_inversa, puntos_brazo,  # noqa: E402
                                   transformadas)
from px100_lab5.safety import Seguridad  # noqa: E402

OUT = RAIZ / 'docs' / 'figuras'
OUT.mkdir(parents=True, exist_ok=True)
G = Geometria()
AZUL, NAR, VERDE, GRIS, MORADO = '#1f4e9c', '#d9480f', '#2b8a3e', '#555555', '#7048e8'
plt.rcParams.update({'font.size': 9, 'savefig.dpi': 150})


def cota(ax, p0, p1, texto, desfase=(0, 0), color=GRIS, lado='centro', fs=8):
    p0, p1 = np.asarray(p0, float) + desfase, np.asarray(p1, float) + desfase
    ax.annotate('', xy=p1, xytext=p0, arrowprops=dict(arrowstyle='<->', color=color, lw=0.9))
    m = (p0 + p1) / 2
    ha = {'centro': 'center', 'izq': 'right', 'der': 'left'}[lado]
    ax.text(m[0], m[1], texto, color=color, fontsize=fs, ha=ha, va='center',
            bbox=dict(boxstyle='round,pad=0.15', fc='white', ec='none', alpha=0.9))


def eje_perpendicular(ax, p, nombre, color):
    ax.add_patch(Circle(p, 6, fc='white', ec=color, lw=1.6, zorder=5))
    ax.add_patch(Circle(p, 1.8, fc=color, ec=color, zorder=6))
    ax.text(p[0] - 9, p[1] + 9, nombre, color=color, fontsize=8, ha='right', zorder=7)


# ---------------------------------------------------------------- diagrama
def diagrama_geometrico():
    fig, ax = plt.subplots(figsize=(10, 6.6))
    d1, L1 = G.d1 * 1000, 44.5
    L2, Lm, L3, L4 = G.L2 * 1000, G.Lm * 1000, G.L3 * 1000, G.L4 * 1000
    hombro = np.array([0, d1])
    codo = hombro + [Lm, L2]
    muneca = codo + [L3, 0]
    tcp = muneca + [L4, 0]
    # mesa y base
    ax.add_patch(Rectangle((-140, -12), 470, 12, fc='#e9ecef', ec='none'))
    ax.add_patch(Rectangle((-130, 0), 190, 45, fc='#ced4da', ec=GRIS, lw=0.8))
    ax.text(-122, 22, 'base\n190 × 120 mm', fontsize=7, va='center', color=GRIS)
    ax.add_patch(Rectangle((-21, 45), 42, d1 - 45 + 8, fc='#dee2e6', ec=GRIS, lw=0.8))
    # eslabones
    for a, b, c in ((hombro, codo, AZUL), (codo, muneca, NAR), (muneca, tcp, VERDE)):
        ax.plot([a[0], b[0]], [a[1], b[1]], color=c, lw=9, solid_capstyle='round', alpha=0.85)
    ax.plot([hombro[0], hombro[0], codo[0]], [hombro[1], codo[1], codo[1]], color=AZUL, lw=0.8, ls='--')
    # pinza
    ax.add_patch(Polygon([tcp + [-20, 10], tcp + [3, 4], tcp + [3, -4], tcp + [-20, -10]],
                         fc='#adb5bd', ec=GRIS, lw=0.8))
    ax.plot(*tcp, marker='x', color='k', ms=9, mew=2, zorder=8)
    ax.text(tcp[0] + 6, tcp[1] + 8, 'TCP', fontsize=9, weight='bold')
    # ejes
    ax.annotate('', xy=(0, d1 - 28), xytext=(0, 0), arrowprops=dict(arrowstyle='->', color=MORADO, lw=1.6))
    ax.text(5, 22, 'z₀ (eje de la base)', color=MORADO, fontsize=8)
    ax.annotate('', xy=(70, -26), xytext=(0, -26), arrowprops=dict(arrowstyle='->', lw=1.4))
    ax.text(74, -28, 'x₀', fontsize=9, va='center')
    ax.plot(0, -26, 'ko', ms=3)
    ax.text(-4, -36, 'y₀ ⊙', fontsize=8, ha='right')
    eje_perpendicular(ax, hombro, '', AZUL)
    ax.text(hombro[0] + 10, hombro[1] - 12, 'hombro', color=AZUL, fontsize=8)
    eje_perpendicular(ax, codo, 'codo', NAR)
    eje_perpendicular(ax, muneca, 'muñeca', VERDE)
    # cotas (verticales a la izquierda de la base)
    cota(ax, (0, 0), (0, d1 - L1), f'{d1 - L1:.2f}', desfase=(-150, 0), lado='izq')
    cota(ax, (0, d1 - L1), (0, d1), f'{L1:.1f}', desfase=(-150, 0), lado='izq')
    cota(ax, (0, 0), (0, d1), f'd₁ = {d1:.2f}', desfase=(-195, 0), lado='izq')
    for yy in (0, d1 - L1, d1):
        ax.plot([-200, -22 if yy else -130], [yy, yy], color='#bbbbbb', lw=0.6, ls=':')
    cota(ax, hombro, (0, codo[1]), f'L₂ = {L2:.1f}', desfase=(-40, 0), lado='izq')
    ax.plot([-45, 0], [codo[1], codo[1]], color='#bbbbbb', lw=0.6, ls=':')
    cota(ax, (0, codo[1] + 26), (Lm, codo[1] + 26), '', desfase=(0, 0))
    ax.text(-4, codo[1] + 26, f'Lm = {Lm:.1f}', ha='right', va='center', fontsize=8, color=GRIS)
    cota(ax, codo, muneca, f'L₃ = {L3:.1f}', desfase=(0, 26))
    cota(ax, muneca, tcp, f'L₄ = {L4:.1f}', desfase=(0, 26))
    ax.text(20, 140, f'La = √(L₂² + Lm²)\n     = {math.hypot(L2, Lm):.1f}', fontsize=7.5, color=AZUL)
    cota(ax, (0, -58), (tcp[0], -58), f'alcance horizontal con q = 0: {tcp[0]:.1f}')
    cota(ax, (tcp[0] + 40, 0), (tcp[0] + 40, tcp[1]), f'{tcp[1]:.2f}', lado='der')
    ax.text(codo[0] + 8, codo[1] - 18, f'β = atan2(L₂, Lm) = {math.degrees(G.beta):.2f}°',
            fontsize=7.5, color=AZUL)
    ax.text(-215, 300, 'Vista lateral en HOME (q = 0) - medidas en mm\n'
            '(URDF del curso, contrastado con las mallas STL)\n'
            '⊙ eje perpendicular al plano (paralelo a y₀)\n'
            'q > 0 en hombro, codo y muñeca: el eslabón baja hacia adelante',
            fontsize=8, va='top')
    ax.set_xlim(-225, 345)
    ax.set_ylim(-72, 305)
    ax.set_aspect('equal')
    ax.axis('off')
    fig.tight_layout()
    fig.savefig(OUT / 'diagrama_geometrico.png')
    plt.close(fig)


# ---------------------------------------------------------------- marcos DH
def marcos_dh():
    q = np.radians([30, 20, 35, 25])
    Ts = transformadas(q, G)
    fig = plt.figure(figsize=(7.5, 6.5))
    ax = fig.add_subplot(projection='3d')
    P = puntos_brazo(q, G) * 1000
    ax.plot(P[:, 0], P[:, 1], P[:, 2], '-o', color='#495057', lw=4, ms=5)
    marcos = [np.eye(4)] + Ts
    nombres = ['0', '1', '2', '3', '4', 'TCP']
    for T, n in zip(marcos, nombres):
        o = T[:3, 3] * 1000
        for k, c in enumerate(('#d00000', '#2b8a3e', '#1f4e9c')):
            v = T[:3, k] * 35
            ax.quiver(*o, *v, color=c, lw=1.6, arrow_length_ratio=0.2)
        ax.text(*(o + [6, 6, 6]), f'{{{n}}}', fontsize=9)
    ax.set_xlabel('x [mm]')
    ax.set_ylabel('y [mm]')
    ax.set_zlabel('z [mm]')
    ax.set_title('Marcos DH en q = (30°, 20°, 35°, 25°)   x rojo · y verde · z azul', fontsize=9)
    ax.set_box_aspect((1, 1, 0.9))
    ax.set_xlim(-20, 260)
    ax.set_ylim(-40, 240)
    ax.set_zlim(0, 250)
    ax.view_init(22, -62)
    fig.tight_layout()
    fig.savefig(OUT / 'marcos_dh.png')
    plt.close(fig)


# ---------------------------------------------------------------- espacio de trabajo
def espacio_trabajo():
    seg = Seguridad(Config(RAIZ / 'src' / 'px100_lab5' / 'config'))
    fig, ax = plt.subplots(figsize=(7.5, 5.5))
    for th, color in ((0, AZUL), (45, NAR), (90, VERDE)):
        pts = []
        for r in np.arange(0, 340, 4):
            for z in np.arange(-10, 420, 4):
                sols = cinematica_inversa(r / 1000, 0, z / 1000, math.radians(th), G)
                if any(seg.es_segura(list(np.degrees(s.q)) + [0]) for s in sols):
                    pts.append((r, z))
        pts = np.asarray(pts)
        ax.scatter(pts[:, 0], pts[:, 1], s=3, color=color, alpha=0.35,
                   label=f'θ = {th}°  ({len(pts)} puntos)')
    ax.axhline(0, color='k', lw=0.8)
    ax.add_patch(Rectangle((-60, 0), 120, 45, fc='#ced4da', ec=GRIS))
    ax.set_xlabel('r = √(x² + y²) [mm]')
    ax.set_ylabel('z [mm]')
    ax.set_title('Puntos alcanzables y seguros del TCP según la inclinación θ de la pinza\n'
                 '(IK + límites provisionales + revisión de mesa)', fontsize=9)
    ax.legend(markerscale=4, fontsize=8)
    ax.set_aspect('equal')
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(OUT / 'espacio_trabajo.png')
    plt.close(fig)


# ---------------------------------------------------------------- plano de planta
def plano_planta():
    fig, ax = plt.subplots(figsize=(9, 8))
    # mesa
    ax.add_patch(Rectangle((-250, -420), 720, 840, fc='#f8f9fa', ec='#adb5bd', lw=1.2))
    ax.text(-240, 405, 'Mesa de trabajo (≈ 720 × 840 mm)', fontsize=8, color=GRIS, va='top')
    # alcance
    alc = (G.La + G.L3 + G.L4) * 1000
    ax.add_patch(Wedge((0, 0), alc, -140, 140, fc='#e7f5ff', ec=AZUL, lw=1, alpha=0.8))
    ax.add_patch(Wedge((0, 0), 210, -140, 140, fc='none', ec=AZUL, lw=0.8, ls='--'))
    ax.text(alc * math.cos(math.radians(35)) + 8, alc * math.sin(math.radians(35)),
            f'alcance máx. TCP\nr = {alc:.0f} mm', color=AZUL, fontsize=8)
    ax.text(140, 105, 'zona cómoda de\ntrabajo r ≤ 210 mm', color=AZUL, fontsize=7)
    for ang in (-140, 140):
        a = math.radians(ang)
        ax.plot([0, alc * math.cos(a)], [0, alc * math.sin(a)], color=NAR, lw=1, ls='--')
    ax.text(-238, 248, 'límite seguro\nde la base ±140°', color=NAR, fontsize=8)
    # base del robot (malla: 190 × 120 mm, se extiende 130 mm hacia atrás)
    ax.add_patch(FancyBboxPatch((-130, -60), 190, 120, boxstyle='round,pad=0,rounding_size=8',
                                fc='#ced4da', ec=GRIS, lw=1))
    ax.add_patch(Circle((0, 0), 21, fc='#868e96', ec='k'))
    ax.text(-125, -52, 'base PhantomX\n190 × 120 mm', fontsize=7)
    ax.add_patch(Rectangle((-200, -30), 45, 60, fc='#ffe066', ec=GRIS))
    ax.text(-178, 0, 'U2D2 /\nfuente', fontsize=6.5, ha='center', va='center')
    ax.plot([-155, -130], [0, 0], color='k', lw=1.5)
    # brazo en HOME
    ax.plot([0, 251.5], [0, 0], color='#495057', lw=6, alpha=0.6, solid_capstyle='round')
    ax.plot(251.5, 0, 'kx', ms=8, mew=2)
    ax.text(255, -14, 'TCP en HOME\n(251.5, 0) mm', fontsize=7)
    # área de dibujo (Actividad 14)
    ax.add_patch(Rectangle((150, -40), 80, 80, fc='#d3f9d8', ec=VERDE, lw=1.4))
    ax.text(190, -52, 'figura Act. 14\n80 × 80 mm, centro (190, 0)', color=VERDE, fontsize=7,
            ha='center', va='top')
    ax.add_patch(Rectangle((140, -150), 148.5, 210, fc='none', ec=VERDE, lw=0.8, ls=':'))
    ax.text(214, 63, 'hoja A5', color=VERDE, fontsize=7, ha='center')
    # operador y zona de seguridad
    ax.add_patch(Rectangle((-250, -420), 720, 70, fc='#fff5f5', ec='none'))
    ax.text(110, -395, 'Operador: frente al robot, fuera del alcance (mín. 400 mm del eje)\n'
            'parada de emergencia / desconexión de la fuente al alcance de la mano',
            fontsize=7.5, ha='center', color='#c92a2a')
    # ejes
    ax.annotate('', xy=(80, -250), xytext=(0, -250), arrowprops=dict(arrowstyle='->', lw=1.5))
    ax.annotate('', xy=(0, -170), xytext=(0, -250), arrowprops=dict(arrowstyle='->', lw=1.5))
    ax.text(84, -253, 'x₀', fontsize=10)
    ax.text(4, -168, 'y₀', fontsize=10)
    ax.text(-16, -262, 'z₀ ⊙', fontsize=8)
    cota(ax, (0, 300), (alc, 300), f'{alc:.0f} mm')
    ax.set_xlim(-260, 480)
    ax.set_ylim(-430, 430)
    ax.set_aspect('equal')
    ax.set_title('Plano de planta de la estación de trabajo (vista superior, mm)')
    ax.set_xlabel('x [mm]')
    ax.set_ylabel('y [mm]')
    ax.grid(alpha=0.2)
    fig.tight_layout()
    fig.savefig(OUT / 'plano_planta.png')
    plt.close(fig)


if __name__ == '__main__':
    diagrama_geometrico()
    marcos_dh()
    espacio_trabajo()
    plano_planta()
    print('Figuras en', OUT)
