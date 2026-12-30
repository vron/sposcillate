"""Step 2: the high-frequency inductance of each half bridge's current loop: ceramic capacitor, both transistors, sense resistor
and back through the ground plane. The copper from copper.py becomes a mesh of 0.5 mm strips, and the current takes the way of
least inductance. Resistance is left out. The current inside a part is taken to run at a fixed height above the board.

Needs numpy and scipy. Run: python3 current_loop.py [ground plane depth] [height in transistor] [in capacitor] [in resistor], in mm.
Normal: .21 .5 .8 .6, unfavourable: .25 .9 1.5 1.0
"""
import json,sys,numpy as np
from scipy.linalg import cho_factor,cho_solve
M=json.load(open('copper.json'));g=M['g'];X0,Y0=M['x0'],M['y0']
H=float(sys.argv[1]) if len(sys.argv)>1 else .21      # B.Cu to the ground plane
hf=float(sys.argv[2]) if len(sys.argv)>2 else .5      # height of the current in a transistor
hc=float(sys.argv[3]) if len(sys.argv)>3 else .8      # ... in the 1210 capacitor
hr=float(sys.argv[4]) if len(sys.argv)>4 else .6      # ... in the 2512 resistor
ij=lambda x,y:(round((x-X0)/g),round((y-Y0)/g))
t,wt=np.polynomial.legendre.leggauss(24);t=(t+1)/2;wt=wt/2
def mutual(ds,dn,dz):   # nH, two strips g wide and g long
    out=0
    for a,w in zip(t,wt):
        for s in (1,-1):
            d=np.sqrt((dn*g+s*a*g)**2+dz**2)+1e-9
            f=lambda u:u*np.arcsinh(u/d)-np.sqrt(u*u+d*d)
            u=ds*g;out=out+w*(1-a)*.1*(f(u+g)+f(u-g)-2*f(u))     # mu0/4pi = 0.1 nH/mm
    return out
def loop(col,phase,verbose=False):
    qx={'A2':134.75,'A1':128.25,'B2':121.75,'B1':115.25}[col];rx={'A':131.5,'B':118.5}[phase]
    nodes={};fil=[]
    lo,hi=min(qx,rx-3)-7,max(qx,rx+3)+7
    def node(k): return nodes.setdefault(k,len(nodes))
    merge={}
    B=dict(M['copper']['B.Cu']);taken={tuple(p) for n in B if n!='GND' for p in B[n]};S={tuple(p) for p in B['GND']}
    for _ in range(2):      # thermal spokes are thinner than the mesh
        S|={(i,j) for i in range(M['nx']) for j in range(M['ny']) if (i,j) not in taken and (((i-1,j) in S and (i+1,j) in S) or ((i,j-1) in S and (i,j+1) in S))}
    B['GND']=S
    G=M['copper']['In2.Cu']['GND']
    lay=[('B',n,0.,{tuple(p) for p in B[n]}) for n in ('/VM','/MOT_'+col,'/SENSE_'+phase,'GND')]+[('G','GND',-H,{tuple(p) for p in G})]
    vias={ij(*v) for v in M['vias']}
    def nm(l,n,p): 
        if n=='GND' and p in vias: l='G'
        return (l,n,p)
    for l,n,z,S in lay:
        S={p for p in S if lo<=X0+p[0]*g<=hi}
        for (i,j) in S:
            for d,(a,b) in enumerate(((1,0),(0,1))):
                q=(i+a,j+b)
                if q in S:
                    fil.append((d,i,j,z,nm(l,n,(i,j)),nm(l,n,q)))
    def strip(d,cells,z,n1,n2):    # cells: list of lines; each line a run of grid points
        for r,line in enumerate(cells):
            for k in range(len(line)-1):
                a=nm('B',n1,line[0]) if k==0 else ('S',z,line[k]);b=nm('B',n2,line[-1]) if k==len(line)-2 else ('S',z,line[k+1])
                fil.append((d,line[k][0],line[k][1],z,a,b))
    for cy,n1,n2 in ((112.1,'/VM','/MOT_'+col),(120.5,'/MOT_'+col,'/SENSE_'+phase)):
        i0,j0=ij(qx,cy-.5);_,j1=ij(qx,cy+2.75)
        i0-=1
        strip(1,[[(i,j) for j in range(j0,j1+1)] for i in range(i0,i0+6)],hf,n1,n2)
    a,_=ij(rx-2.96,0);b,_=ij(rx+2.96,0);_,y=ij(0,127)
    strip(0,[[(i,j) for i in range(a,b+1)] for j in range(y-3,y+4)],hr,'GND','/SENSE_'+phase)
    a,_=ij(qx-1.47,0);b,_=ij(qx+1.47,0);_,y=ij(0,106.7)
    cap=len(fil)
    strip(0,[[(i,j) for i in range(a,b+1)] for j in range(y-2,y+3)],hc,'GND_CUT','/VM')
    # the source sits between the capacitor's ground end and the ground pad
    fil=[(d,i,j,z,'S' if a[1]=='GND_CUT' else a,'S' if b[1]=='GND_CUT' else b) for d,i,j,z,a,b in fil]
    pad={nm('B','GND',(a,j)) for j in range(y-2,y+3)}
    keep=[f for f in fil if f[4]!=f[5]]
    # connected part only
    idx={}
    for f in keep:
        for n in f[4:]:
            n='P' if n in pad else n
            idx.setdefault(n,len(idx))
    par=list(range(len(idx)))
    def fd(a):
        while par[a]!=a: par[a]=par[par[a]];a=par[a]
        return a
    E=[(idx['P' if f[4] in pad else f[4]],idx['P' if f[5] in pad else f[5]]) for f in keep]
    for a_,b_ in E: par[fd(a_)]=fd(b_)
    root=fd(idx['P']);assert fd(idx['S'])==root,'open loop '+col
    sel=[k for k in range(len(keep)) if fd(E[k][0])==root and E[k][0]!=E[k][1]]
    F=[keep[k] for k in sel];E=[E[k] for k in sel]
    used=sorted({n for e in E for n in e});ren={n:i for i,n in enumerate(used)};nn=len(used);gnd=ren[idx['P']]
    Y=np.zeros((nn,nn));zs=sorted({f[3] for f in F})
    for d in (0,1):
        k=[a for a in range(len(F)) if F[a][0]==d]
        i=np.array([F[a][1] for a in k]);j=np.array([F[a][2] for a in k]);z=np.array([zs.index(F[a][3]) for a in k])
        s,n=(i,j) if d==0 else (j,i)
        ds=abs(s[:,None]-s);dn=abs(n[:,None]-n);L=np.empty(ds.shape,dtype=float)
        I,J=np.meshgrid(np.arange(ds.max()+1),np.arange(dn.max()+1),indexing='ij')
        for p,zp in enumerate(zs):
            for q,zq in enumerate(zs):
                m=np.ix_(z==p,z==q)
                if L[m].size: L[m]=mutual(I,J,abs(zp-zq))[ds[m],dn[m]]
        A=np.zeros((nn,len(k)))
        for c,a in enumerate(k): A[ren[E[a][0]],c]+=1;A[ren[E[a][1]],c]-=1
        c=cho_factor(L);Y+=A@cho_solve(c,A.T)
    r=[x for x in range(nn) if x!=gnd];b=np.zeros(nn);b[ren[idx['S']]]=1
    v=np.linalg.solve(Y[np.ix_(r,r)],b[r]);return v[r.index(ren[idx['S']])],len(F)
if __name__=='__main__':
    for c in ('A2','A1','B2','B1'): print(c,'%.2f nH, %d filaments'%loop(c,c[0]),flush=True)
