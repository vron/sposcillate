"""Step 1 of the current loop's inductance: reads the copper around the motor transistors from the board.

Run it with the Python that comes with KiCad: python3 copper.py ../sposcillate-card.kicad_pcb copper.json
"""
import pcbnew as P,sys,json
b=P.LoadBoard(sys.argv[1]);g=.5;X0,Y0,NX,NY=108,103,60,58
N={}
def mark(net,poly,layer):
    for j in range(NY):
        for i in range(NX):
            if poly.Collide(P.VECTOR2I(P.FromMM(X0+i*g),P.FromMM(Y0+j*g)),0): N.setdefault(layer,{}).setdefault(net,set()).add((i,j))
want=('/VM','GND')
for z in b.Zones():
    if z.GetNetname() in want or 'MOT' in z.GetNetname() or 'SENSE' in z.GetNetname():
        for l in (P.B_Cu,P.In2_Cu):
            if z.IsOnLayer(l): mark(z.GetNetname(),z.GetFilledPolysList(l),b.GetLayerName(l))
for f in b.GetFootprints():
    for p in f.Pads():
        if p.IsOnLayer(P.B_Cu) and p.GetNetname():
            q=P.SHAPE_POLY_SET();p.TransformShapeToPolygon(q,P.B_Cu,0,P.FromMM(.01),P.ERROR_INSIDE);mark(p.GetNetname(),q,'B.Cu')
V=[(t.GetStart().x/1e6,t.GetStart().y/1e6) for t in b.GetTracks() if t.GetClass()=='PCB_VIA' and t.GetNetname()=='GND']
json.dump(dict(copper={l:{n:sorted(s) for n,s in d.items()} for l,d in N.items()},vias=V,g=g,x0=X0,y0=Y0,nx=NX,ny=NY),open(sys.argv[2],'w'))
print({l:{n:len(s) for n,s in d.items()} for l,d in N.items()})
