"""Rough layout of the card: existing 48 V supply, driver on the card, plug for the old driver as a bypass.
True-size placement, checks, heat and cost. mm, W, USD. Not a schematic, not routed. Run: python3 draft.py"""
import math, matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
W,H=100,94
# Plugs: green pluggable screw terminals; the screw half pulls off along the card, away from its edge. Board headers and loose plugs, JLCPCB numbers:
# 48 V: 2 poles, 5.08 mm, C441204 + C440880. Motor: 4 poles, 5.08 mm, C441206 + C440882.
# Height switches: 8 poles, 3.5 mm, C441177 + C440853. Old driver: 6 poles, 3.5 mm, C441175 + C440851.
# Every plug has its own number of poles, so none fits in another's place. Sizes from the matching Phoenix parts in KiCad; plug height by memory.
BACK_MAX=22  # room behind the card, in front of the supply
# Capacitors: 470 uF 63 V, 16 mm round and 16.5 high, JLCPCB C249935 (3035 in stock 2026-12-29, $0.835)
B=[("48 V in",55,0,12.2,13,15,"c"),("Fuse",79,14.5,12,11,4,"d"),("Motor",69.5,0,22.4,13,15,"c"),
("Motor transistors (8)",50,42,34,22,2,"d"),("Driver\nTMC5160A",33,48,14,12,2,"d"),("Sense",33,61.5,14,7,2,"d"),
("Cap\n470 µF",69,65,17,19,17,"d"),("Cap\n470 µF",51,65,17,19,17,"d"),("Overvoltage\nguard",29,70,20,12,3,"d"),
("5 V + 3.3 V\nsupply",60,25,18,16,5,"l"),("STM32",18,34,12,12,2,"l"),
("Height switches (8 wires)",9,0,29.4,11,11,"c"),("Old driver (bypass)",89,30,11,22.4,11,"c"),
("Switch filters",12,14,24,6,2,"l"),("Signal buffer",62,14.5,14,8,2,"l"),
("USB-C",0,36,9,10,4,"c"),("BOOT\nRESET",1,14,8,14,3,"l")]
# The owner's own parts, soldered from the front. Knob: Bourns PEC11H-4120F-S0020, exact pattern from the datasheet.
# Display: AZDelivery TM1637 6 digits. Holes 84 x 20 from the planer's lid; outline 90 x 26 and pin row scaled from a photo (+-0.5).
KX,KY=50,24; DY=(79,)
P=[("knob pins",KX-7.8,KY-8.5,15.6,16.5)]+[("display pins",5.7,y-5.1,3.4,10.2) for y in DY]
F=[("Display, 6 digits",5,DY[0]-13,90,26)]; knob=(KX,KY); KR_=40
dh=[(x,y+d) for x in (8,92) for y in DY for d in (-10,10)]
holes=[(4,4),(96,4)]+dh   # the display's own holes also carry the card's upper part
hit=lambda a,b,g=0:a[0]<b[0]+b[2]+g and b[0]<a[0]+a[2]+g and a[1]<b[1]+b[3]+g and b[1]<a[1]+a[3]+g
def check(R,gap):
    bad=[]
    for i,(n,r) in enumerate(R):
        if min(r[0],r[1])<0 or r[0]+r[2]>W or r[1]+r[3]>H: bad.append((n,"outside"))
        bad+=[(n,m) for m,s in R[i+1:] if hit(r,s,gap)]
        bad+=[(n,"hole",h) for h in holes if hit(r,(h[0]-3.2,h[1]-3.2,6.4,6.4))]
    return bad
def check_front(R): return [(n,m) for i,(n,r) in enumerate(R) for m,q in R[i+1:] if hit(r,q,.9)]+[(n,h) for n,r in R[1:] if n!="knob" for h in holes if hit(r,(h[0]-3.2,h[1]-3.2,6.4,6.4))]
back=[(b[0],b[1:5]) for b in B]+[(p[0],p[1:]) for p in P]
front=[(f[0],f[1:]) for f in F]+[("knob",(knob[0]-KR_,knob[1]-KR_,2*KR_,2*KR_))]
print("card %dx%d mm; back problems:"%(W,H),check(back,.9) or "none","; front problems:",check_front(front) or "none")
print("too high at the back:",[b[0] for b in B if b[5]>BACK_MAX] or "none")
print("depth back parts to display face: %.0f mm"%(max(b[5] for b in B)+1.6+3+1.6+8))
C=dict(d="#f4cf8a",l="#a9cdee",c="#a8d8b0")
fig,ax=plt.subplots(1,2,figsize=(15,7.2))
for a,t in zip(ax,("Back: everything the factory solders","Front: what you solder on")):
    a.add_patch(Rectangle((0,0),W,H,fc="#eef5ee",ec="#24573a",lw=2));a.set_xlim(-12,W+3);a.set_ylim(-18,H+3);a.set_aspect("equal");a.axis("off");a.set_title(t,loc="left",fontsize=15,fontweight="bold")
    a.annotate("",(0,-4),(W,-4),arrowprops=dict(arrowstyle="<->"));a.text(50,-10,"%d mm"%W,ha="center",fontsize=13)
    a.annotate("",(-4,0),(-4,H),arrowprops=dict(arrowstyle="<->"));a.text(-10,H/2,"%d mm"%H,rotation=90,va="center",fontsize=13)
    for h in holes:a.add_patch(Circle(h,1.6,fc="white",ec="#333",zorder=5))
for n,x,y,w,h,_,z in B:
    ax[0].add_patch(Rectangle((x,y),w,h,fc=C[z],ec="#333"));ax[0].text(x+w/2,y+h/2,n.replace(" (bypass)","\n(bypass)").replace(" (8 wires)","\n(8 wires)").replace("transistors (8)","transistors\n(8)"),ha="center",va="center",fontsize=9)
for n,x,y,w,h in P:
    ax[0].add_patch(Rectangle((x,y),w,h,fc="white",ec="#777",ls=":"));ax[0].text(x+w/2,y+h/2,n,ha="center",va="center",fontsize=8,color="#555",rotation=90 if w<6 else 0)
for n,x,y,w,h in F:
    X=W-x-w;ax[1].add_patch(Rectangle((X,y),w,h,fc="#3a3f45",ec="#111"));ax[1].add_patch(Rectangle((X+7,y+3.5),76,19,fc="#111"));ax[1].text(X+w/2,y+13,"8 8 8 8 8 8",color="#4aa3ff",ha="center",va="center",fontsize=30,family="monospace")
    ax[1].text(X+w/2,y+.5,n,color="white",ha="center",fontsize=9)
ax[1].add_patch(Circle((W-knob[0],knob[1]),KR_,fc="#ddd",ec="#333",alpha=.7));ax[1].text(W-knob[0],knob[1],"Knob, 80 mm\n(outside the lid)\nturn + push",ha="center",va="center",fontsize=12)
fig.tight_layout();fig.savefig("layout.png",dpi=130)
def heat(turns,nm,amps):  # .75 is assumed for the slow worm gearbox, no figure found; the supply's own heat is separate because it is not on the card
    mech=2*math.pi*turns*nm/.75;gear=mech*.25;cu=2*amps**2*1.1;iron=10 if turns else 0
    card=2*2*amps**2*.012*1.5+1+2*amps**2*.068+1.2+3
    out=mech+cu+iron+card;return dict(card=round(card,1),motor=round(cu+iron,1),gearbox=round(gear,1),supply=round(out*(1/.9-1),1),from_supply=round(out,0))
for n,a in dict(oscillating_4Nm_1turn=(1,4,2.5),hard_6Nm_2turns=(2,6,3),holding_half=(0,0,1.5)).items():print(n,heat(*a))
KR=3800/365
parts=dict(STM32F072=3.36,LM5164=4.15,USB_C=.19,TMC5160A=5.11,transistors=2.49,capacitors=1.67,connectors_e=1.5,buffer_fuse_e=.8,small_parts_e=6.0)
def order(board,ship,extra=0):
    p=sum(parts.values())+extra;fees=8.18+1.53+3.58+.45+18*3.07+2*(420*.0016+60*.0164)+2*1.64
    g=2*p+fees+board;duty=.037*(g+ship);return (g+ship+duty)*1.25+18
for n,a in dict(low=(12,20,-2),middle=(20,30),high=(45,40,4)).items():print(n,"$%.0f = %.0f kr"%(order(*a),order(*a)*KR))
print("parts per card $%.0f"%sum(parts.values()))
