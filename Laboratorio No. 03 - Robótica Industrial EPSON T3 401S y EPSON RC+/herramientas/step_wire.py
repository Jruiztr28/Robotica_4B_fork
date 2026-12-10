# Uso: python3 step_wire.py ../cad/GripperEA_RC7.stp aristas.npy  (luego render_gripper.py aristas.npy salida.png)
import re, sys, numpy as np
txt=open(sys.argv[1]).read()
body=txt.split('DATA;')[1]
ents={}
for m in re.finditer(r'#(\d+)\s*=\s*(.*?);\s*(?=#\d+\s*=|ENDSEC)', body, re.S):
    ents[int(m.group(1))]=' '.join(m.group(2).split())
def refs(s): return [int(x) for x in re.findall(r'#(\d+)',s)]
def typ(i): return re.match(r'\(?\s*([A-Z_0-9]+)',ents[i]).group(1)
def nums(s): return [float(x) for x in re.findall(r'[-+]?\d*\.?\d+(?:E[-+]?\d+)?',s)]
def pt(i): return np.array(nums(ents[i].split('(',2)[2])[:3])
def dirv(i): v=np.array(nums(ents[i].split('(',2)[2])[:3]); return v/np.linalg.norm(v)
def axis(i):
    r=refs(ents[i]); o=pt(r[0]); z=dirv(r[1]) if len(r)>1 else np.array([0,0,1.]); x=dirv(r[2]) if len(r)>2 else np.array([1,0,0.])
    x=x-z*np.dot(x,z); x/=np.linalg.norm(x); y=np.cross(z,x)
    T=np.eye(4); T[:3,0]=x;T[:3,1]=y;T[:3,2]=z;T[:3,3]=o; return T
# rep -> parent rep transform
parent={}
for i,s in ents.items():
    if 'REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION' in s:
        m=re.search(r"REPRESENTATION_RELATIONSHIP\('[^']*','[^']*',#(\d+),#(\d+)\)",s)
        tr=int(re.search(r'WITH_TRANSFORMATION\(#(\d+)\)',s).group(1))
        a,b=refs(ents[tr])[:2]
        parent[int(m.group(1))]=(int(m.group(2)), np.linalg.inv(axis(a))@axis(b))
def world(rep):
    T=np.eye(4)
    while rep in parent:
        p,M=parent[rep]; T=M@T; rep=p
    return T
segs=[]
for i,s in ents.items():
    if typ(i)!='ADVANCED_BREP_SHAPE_REPRESENTATION': continue
    T=world(i)
    brep=[r for r in refs(s) if typ(r)=='MANIFOLD_SOLID_BREP'][0]
    # collect edge curves by graph walk
    stack=[brep]; seen=set(); edges=[]
    while stack:
        k=stack.pop()
        if k in seen: continue
        seen.add(k); t=typ(k)
        if t=='EDGE_CURVE': edges.append(k); continue
        if t in ('MANIFOLD_SOLID_BREP','CLOSED_SHELL','ADVANCED_FACE','FACE_BOUND','FACE_OUTER_BOUND','EDGE_LOOP','ORIENTED_EDGE'):
            rr=refs(ents[k])
            if t=='ADVANCED_FACE': rr=rr[:-1]
            stack+=rr
    for e in edges:
        r=refs(ents[e]); v1=pt(refs(ents[r[0]])[0]); v2=pt(refs(ents[r[1]])[0]); c=r[2]
        if typ(c)=='SURFACE_CURVE' or typ(c)=='SEAM_CURVE': c=refs(ents[c])[0]
        if typ(c)=='CIRCLE':
            A=axis(refs(ents[c])[0]); R=nums(ents[c].split(',')[-1])[0]
            def ang(p):
                d=np.linalg.inv(A)@np.r_[p,1]; return np.arctan2(d[1],d[0])
            a1,a2=ang(v1),ang(v2)
            if np.allclose(v1,v2): a2=a1+2*np.pi
            while a2<=a1: a2+=2*np.pi
            th=np.linspace(a1,a2,24)
            P=(A@np.vstack([R*np.cos(th),R*np.sin(th),0*th,1+0*th]))[:3].T
        else:
            P=np.array([v1,v2])
        P=(T@np.c_[P,np.ones(len(P))].T)[:3].T
        segs.append((i,P))
np.save(sys.argv[2], np.array(segs,dtype=object), allow_pickle=True)
allp=np.vstack([p for _,p in segs]); print(len(segs),'edges; bounds',allp.min(0).round(1),allp.max(0).round(1))
from collections import Counter; print(Counter(k for k,_ in segs))
