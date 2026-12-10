# -*- coding: utf-8 -*-
"""
Plano de planta (vista superior) de la celda del EPSON T3-401S para el Lab 3.
Origen = eje J1 en la base del robot, ejes = sistema Mundo del robot (mm).

Datos usados:
  - Puntos del Pallet 1 en codigo/Junior03/robot1.pts (Origin, PointX, PointY).
  - Cubeta: cad/cubeta_referencia_T30.wrl -> 298 x 253 mm, paso entre alvéolos 48 mm;
    el centro del alvéolo 1 queda a 29 mm / 30.5 mm de los bordes.
  - Brazos 225 + 175 mm, J1 ±132°, J2 ±141° (hoja de datos T3-401S).
  - Gripper: cad/GripperEA_RC7.stp -> centro de la ventosa a ~68 mm del eje J4.
La silueta de la base del robot es aproximada (borde punteado).
"""
import re
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Wedge, Circle, Rectangle, FancyArrowPatch

RAIZ = Path(__file__).resolve().parents[1]
pts_txt = (RAIZ / "codigo/Junior03/robot1.pts").read_text(encoding="latin-1")
P = {}
for blk in re.findall(r"Point\d+ \{(.*?)\n\}", pts_txt, re.S):
    lab = re.search(r'sLabel="(\w+)"', blk).group(1)
    P[lab] = np.array([float(re.search(rf"r{a}=([-\d.]+)", blk).group(1)) for a in "XYZ"])
O, PX, PY = P["Origin"][:2], P["PointX"][:2], P["PointY"][:2]
ux = (PX - O) / 5      # paso entre columnas
uy = (PY - O) / 4      # paso entre filas
ex, ey = ux / np.linalg.norm(ux), uy / np.linalg.norm(uy)


def celda(n):
    c, f = (n - 1) % 6, (n - 1) // 6
    return O + c * ux + f * uy


fig, ax = plt.subplots(figsize=(11, 10))
# espacio de trabajo
L1, L2 = 225, 175
rmin = np.sqrt(L1**2 + L2**2 + 2 * L1 * L2 * np.cos(np.radians(141)))
ax.add_patch(Wedge((0, 0), L1 + L2, -132, 132, width=L1 + L2 - rmin, color="#2e86c1", alpha=0.08))
ax.add_patch(Wedge((0, 0), L1 + L2, -132, 132, width=L1 + L2 - rmin, fill=False, ec="#2e86c1", ls="--", lw=1))
ax.text(-300, -330, f"Área alcanzable por el eje J4\nR = {L1+L2} mm, r ≈ {rmin:.0f} mm, J1 ±132°",
        color="#2e86c1", fontsize=9)
# base del robot (aprox.)
ax.add_patch(Rectangle((-180, -80), 230, 160, fill=True, fc="#eeeeee", ec="#555", ls=":", lw=1.2))
ax.text(-65, -60, "Base T3-401S\n(controlador integrado)", ha="center", fontsize=8, color="#555")
# brazo en la posición de pulsos 0 (X=400, Y=0)
ax.plot([0, 225, 400], [0, 0, 0], color="#555", lw=6, solid_capstyle="round", alpha=0.5)
ax.add_patch(Circle((0, 0), 9, color="#333")); ax.add_patch(Circle((225, 0), 7, color="#333"))
ax.text(400, -28, "Pulsos 0: (400, 0)", ha="center", fontsize=8, color="#555")
ax.annotate("", xy=(140, 0), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", color="red", lw=2))
ax.annotate("", xy=(0, 95), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", color="green", lw=2))
ax.text(145, 8, "+X", color="red", weight="bold"); ax.text(8, 80, "+Y", color="green", weight="bold")
# cubeta
c0 = O - 29 * ex - 30.5 * ey
esq = [c0, c0 + 298 * ex, c0 + 298 * ex + 253 * ey, c0 + 253 * ey]
ax.add_patch(Polygon(esq, closed=True, fc="#d9d6c3", ec="#6e6b5a", lw=1.5))
for n in range(1, 31):
    p = celda(n)
    ax.add_patch(Circle(p, 19, fc="#f4f2e8", ec="#a39f88", lw=0.8))
    ax.text(*p, str(n), ha="center", va="center", fontsize=8, color="#555")
for n, h, col in [(1, "Huevo 1\n(CAD_3)", "#1f5fa8"), (30, "Huevo 2\n(CAD_2)", "#d35400")]:
    p = celda(n)
    ax.add_patch(Circle(p, 21, fc=col, alpha=0.55, ec=col))
    ax.text(p[0] - 62 if n == 1 else p[0] + 62, p[1], h, ha="center", va="center", fontsize=8, color=col, weight="bold")
for lab, p in [("Origin", O), ("PointX", PX), ("PointY", PY)]:
    ax.plot(*p, "k+", ms=12)
    dx = {"Origin": (-110, -50), "PointX": (40, -45), "PointY": (-120, 20)}[lab]
    ax.text(p[0] + dx[0], p[1] + dx[1], f"{lab}\n({p[0]:.1f}, {p[1]:.1f})", fontsize=8)
ctr = np.mean(esq, axis=0)
ax.text(ctr[0], esq[2][1] + 14, "Cubeta 6 × 5 (298 × 253 mm) – Pallet 1", ha="center", fontsize=10, weight="bold")
ax.text(95, -250, f"Z de trabajo (Origin/PointX/PointY) = {P['Origin'][2]:.1f} mm\n"
        "Tool 1: TCP en el centro de la ventosa (≈ 68 mm del eje J4)\n"
        "Salida del gripper: DO_09 (bit 9)\n"
        "Coordenadas de los puntos = TCP con Tool 1", fontsize=9, va="top",
        bbox=dict(fc="white", ec="#999"))
ax.set_xlim(-450, 470); ax.set_ylim(-420, 470); ax.set_aspect("equal")
ax.grid(alpha=0.3); ax.set_xlabel("X mundo (mm)"); ax.set_ylabel("Y mundo (mm)")
ax.set_title("Plano de planta – celda EPSON T3-401S, Laboratorio 3 (vista superior)")
plt.tight_layout()
plt.savefig(RAIZ / "diagramas/plano_planta.png", dpi=120)
plt.savefig(RAIZ / "diagramas/plano_planta.svg")
print("rmin", rmin, "centro cubeta", ctr)
for n in (1, 6, 25, 30):
    print(n, celda(n).round(1), np.linalg.norm(celda(n)).round(1))
