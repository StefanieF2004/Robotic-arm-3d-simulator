import os; exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'geo.py')).read())
import sys
f=sys.argv[1]; ax=sys.argv[2] if len(sys.argv)>2 else 'z'
ai={'x':0,'y':1,'z':2}[ax]; pl=[i for i in range(3) if i!=ai]
t=load(M+f); V=t['v'].astype(np.float64); N=t['n']
nn=np.cross(V[:,1]-V[:,0],V[:,2]-V[:,0]); nl=np.linalg.norm(nn,axis=1)+1e-12; nn/= nl[:,None]
wall=np.abs(nn[:,ai])<0.05
W=V[wall]
# union-find on rounded vertices
key=lambda p: tuple(np.round(p,3))
parent={}
def find(a):
    while parent[a]!=a: parent[a]=parent[parent[a]]; a=parent[a]
    return a
for tri in W:
    ks=[key(p) for p in tri]
    for k in ks: parent.setdefault(k,k)
    for k in ks[1:]:
        ra,rb=find(ks[0]),find(k)
        if ra!=rb: parent[ra]=rb
groups={}
for k in parent: groups.setdefault(find(k),[]).append(k)
res=[]
for g in groups.values():
    P=np.array(g); Q=P[:,pl]
    if len(np.unique(np.round(Q,2),axis=0))<8: continue
    cx,cy,r=fit(Q); resid=np.abs(np.hypot(Q[:,0]-cx,Q[:,1]-cy)-r).max()
    if resid<0.3 and r<40: res.append((round(r,2),round(cx,2),round(cy,2),round(P[:,ai].min(),2),round(P[:,ai].max(),2)))
for x in sorted(set(res)): print('r=%.2f  c=(%.2f, %.2f)  %s:[%.2f..%.2f]'%(x[0],x[1],x[2],ax,x[3],x[4]))
