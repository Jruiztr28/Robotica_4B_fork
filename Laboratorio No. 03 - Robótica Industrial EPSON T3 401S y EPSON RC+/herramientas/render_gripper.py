import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt, sys
from matplotlib.lines import Line2D
segs=np.load(sys.argv[1],allow_pickle=True)
parts={353:('#1f5fa8','Placa soporte con abrazadera Ø16 mm al eje del robot (112 × 52 × 23 mm)'),
       52:('#222222','Tubo roscado Ø12.7 mm (1/2"), 50.8 mm de largo'),
       3630:('#c0392b','Tuercas hexagonales 1/2" (fijan el tubo a la placa)'),4227:('#c0392b',None),
       4824:('#27ae60','Racor / adaptador a la ventosa'),
       5636:('#8e44ad','Ventosa de fuelle Ø46 mm')}
fig=plt.figure(figsize=(15,6))
views=[(22,-60,'Isométrica'),(0,-90,'Frontal (plano XZ)'),(90,-90,'Superior (plano XY)')]
for k,(el,az,t) in enumerate(views):
    ax=fig.add_subplot(1,3,k+1,projection='3d')
    for i,P in segs: ax.plot(P[:,0],P[:,1],P[:,2],color=parts[i][0],lw=0.9)
    ax.view_init(el,az); ax.set_title(t); ax.set_box_aspect((112,52,80))
    ax.set_xlabel('X (mm)'); ax.set_ylabel('Y (mm)'); ax.set_zlabel('Z (mm)')
    if k==1: ax.set_yticks([]); ax.set_ylabel('')
    if k==2: ax.set_zticks([]); ax.set_zlabel('')
h=[Line2D([0],[0],color=c,lw=3,label=l) for c,l in parts.values() if l]
fig.legend(handles=h,loc='lower center',ncol=3,fontsize=9,frameon=False)
fig.suptitle('GripperEA_RC7.stp – ensamble del gripper de vacío (eje del robot en X = 0, centro de la ventosa en X ≈ 68 mm)')
plt.tight_layout(rect=(0,0.08,1,0.95)); plt.savefig(sys.argv[2],dpi=110)
