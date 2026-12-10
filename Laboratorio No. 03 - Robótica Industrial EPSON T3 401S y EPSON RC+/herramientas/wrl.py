import re, sys, numpy as np
def load(path):
    txt=open(path).read()
    shapes=[]
    for m in re.finditer(r'diffuseColor\s+([\d.]+)\s+([\d.]+)\s+([\d.]+).*?point\s*\[(.*?)\].*?coordIndex\s*\[(.*?)\]', txt, re.S):
        col=tuple(float(x) for x in m.groups()[:3])
        pts=np.array([float(v) for v in m.group(4).replace(',',' ').split()]).reshape(-1,3)
        idx=[int(v) for v in m.group(5).replace(',',' ').split()]
        faces=[];cur=[]
        for i in idx:
            if i==-1:
                if cur: faces.append(cur); cur=[]
            else: cur.append(i)
        shapes.append((col,pts,faces))
    return shapes
if __name__=='__main__':
    for p in sys.argv[1:]:
        sh=load(p)
        allp=np.vstack([s[1] for s in sh])
        print(p, len(sh),'shapes', sum(len(s[2]) for s in sh),'faces', 'min',allp.min(0).round(2),'max',allp.max(0).round(2))
