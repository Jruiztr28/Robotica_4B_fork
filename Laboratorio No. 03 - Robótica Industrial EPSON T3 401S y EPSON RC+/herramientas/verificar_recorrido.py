# -*- coding: utf-8 -*-
"""
Lee codigo/Junior03/Main.prg, extrae las 28 llamadas MoverHuevo(huevo, salida, destino)
y verifica las reglas del laboratorio:
  - cada movimiento es un salto de caballo (1x2 o 2x1 casillas),
  - los huevos se mueven de forma alterna,
  - nunca se deja un huevo en la casilla ocupada por el otro,
  - entre los dos huevos se ocupan las 30 posiciones de la cubeta.
Genera diagramas/recorrido_caballo.png.

Numeración de Pallet 1 (Pallet 1, Origin, PointX, PointY, 6, 5):
  n = (fila - 1) * 6 + columna, columna 1..6 sobre Origin->PointX, fila 1..5 sobre Origin->PointY.
"""
import re
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

RAIZ = Path(__file__).resolve().parents[1]
src = (RAIZ / "codigo/Junior03/Main.prg").read_text(encoding="latin-1")
movs = [tuple(map(int, m)) for m in re.findall(r"Call MoverHuevo\((\d+),\s*(\d+),\s*(\d+)\)", src)]


def cf(n):
    return (n - 1) % 6 + 1, (n - 1) // 6 + 1


pos = {1: 1, 2: 30}
ruta = {1: [1], 2: [30]}
for k, (h, a, b) in enumerate(movs):
    assert pos[h] == a, f"mov {k+1}: el huevo {h} no está en {a}"
    assert b != pos[3 - h], f"mov {k+1}: destino ocupado"
    (c1, f1), (c2, f2) = cf(a), cf(b)
    assert sorted([abs(c1 - c2), abs(f1 - f2)]) == [1, 2], f"mov {k+1}: no es salto de caballo"
    if k:
        assert movs[k - 1][0] != h, f"mov {k+1}: no alterna"
    pos[h] = b
    ruta[h].append(b)

todas = set(ruta[1]) | set(ruta[2])
print(f"{len(movs)} movimientos, todos son saltos de caballo y alternan.")
print("Huevo 1:", " -> ".join(map(str, ruta[1])))
print("Huevo 2:", " -> ".join(map(str, ruta[2])))
print(f"Posiciones ocupadas entre los dos huevos: {len(todas)}/30")
assert todas == set(range(1, 31))

fig, ax = plt.subplots(figsize=(9, 7.8))
for n in range(1, 31):
    c, f = cf(n)
    ax.add_patch(plt.Circle((c, f), 0.42, fill=False, color="#bbb"))
    ax.text(c + 0.3, f - 0.33, str(n), fontsize=8, color="#777", ha="center")
colores = {1: "#1f5fa8", 2: "#d35400"}
for h in (1, 2):
    pts = [cf(n) for n in ruta[h]]
    for i in range(len(pts) - 1):
        (x1, y1), (x2, y2) = pts[i], pts[i + 1]
        ax.annotate("", xy=(x2, y2), xytext=(x1, y1),
                    arrowprops=dict(arrowstyle="-|>", color=colores[h], lw=1.6, shrinkA=9, shrinkB=9))
    for i, (x, y) in enumerate(pts):
        ax.text(x - 0.18 if h == 1 else x + 0.18, y + 0.12, str(i), fontsize=9, weight="bold",
                color=colores[h], ha="center")
    ax.add_patch(plt.Circle(pts[0], 0.3, color=colores[h], alpha=0.35))
ax.plot([], [], color=colores[1], lw=2, label="Huevo 1 (CAD_3): 1 → … → 12")
ax.plot([], [], color=colores[2], lw=2, label="Huevo 2 (CAD_2): 30 → … → 4")
ax.set_xlim(0.4, 6.6); ax.set_ylim(0.4, 5.6); ax.set_aspect("equal")
ax.set_xticks(range(1, 7)); ax.set_yticks(range(1, 6))
ax.set_xlabel("Columna (dirección Origin → PointX, +X del robot)")
ax.set_ylabel("Fila (dirección Origin → PointY, +Y del robot)")
ax.set_title("Recorrido con salto de caballo: 28 movimientos alternados\n"
             "(número en color = orden de llegada de cada huevo; número gris = índice del Pallet)")
ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=2, frameon=False)
plt.tight_layout()
plt.savefig(RAIZ / "diagramas/recorrido_caballo.png", dpi=120)
