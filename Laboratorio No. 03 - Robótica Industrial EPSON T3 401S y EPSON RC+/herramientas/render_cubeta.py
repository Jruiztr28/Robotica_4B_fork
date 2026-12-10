# Uso: python3 render_cubeta.py ../cad/cubeta_referencia_T30.wrl ../cad/huevo.wrl salida.png
import sys, numpy as np, matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
sys.path.insert(0, __import__('os').path.dirname(__file__)); from wrl import load
cub=load(sys.argv[1])[0]; hue=load(sys.argv[2])[0]
def tris(sh, off=(0,0,0), step=1):
    col,P,F=sh; P=P+np.array(off)
    return [P[f] for f in F[::step]], col
fig=plt.figure(figsize=(10,7)); ax=fig.add_subplot(111,projection='3d')
T,c=tris(cub,step=1)
ax.add_collection3d(Poly3DCollection(T,facecolors=[c]*len(T),edgecolor='none',alpha=1.0,shade=True,lightsource=matplotlib.colors.LightSource(315,45)))
for (cc,ff,lab) in [(1,1,'Huevo 1 (pos. 1)'),(6,5,'Huevo 2 (pos. 30)')]:
    x=29+48*(cc-1); y=30.5+48*(ff-1)
    T,c=tris(hue,(x,y,6))
    ax.add_collection3d(Poly3DCollection(T,facecolors=[c]*len(T),edgecolor='none',shade=True,lightsource=matplotlib.colors.LightSource(315,45)))
ax.set_xlim(0,298); ax.set_ylim(0,253); ax.set_zlim(0,70); ax.set_box_aspect((298,253,70))
ax.view_init(35,-120); ax.set_xlabel('X cubeta (mm)'); ax.set_ylabel('Y cubeta (mm)'); ax.set_zticks([0,35,63])
ax.text2D(0.02,0.02,'Huevo 1 en la posición 1 (esquina inferior izquierda) · Huevo 2 en la posición 30 (esquina opuesta)',transform=ax.transAxes,fontsize=9)
ax.set_title('Modelos del simulador: cubeta_referencia_T30.wrl (298 × 253 × 35 mm) y huevo.wrl (Ø42 × 57 mm)')
plt.tight_layout(); plt.savefig(sys.argv[3],dpi=110)
