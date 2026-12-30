# Draws the car interior, the expressway and the racers around the real firmware frames (gif/NNNN.ppm).
import numpy as np, sys, math, csv
from PIL import Image, ImageDraw, ImageFilter, ImageFont
G='gif/'
W,H,S=800,610,2; FPS=20
VX,HOR,F,CAM=214,92,430,1.15              # camera on the driver's seat (left-hand drive)
DW,DH=172,129; DX,DY=400-DW//2,134        # the display, standing on top of the dashboard
FT='/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf'
fnt=lambda s:ImageFont.truetype(FT,s)
def mix(a,b,t): return tuple(int(a[i]+(b[i]-a[i])*t) for i in range(3))
NEAR=1.0
def clip(p):
    o=[]
    for i in range(len(p)):
        a,b=p[i],p[(i+1)%len(p)]
        if a[2]>=NEAR: o.append(a)
        if (a[2]>=NEAR)!=(b[2]>=NEAR):
            t=(NEAR-a[2])/(b[2]-a[2]); o.append(tuple(a[k]+(b[k]-a[k])*t for k in range(3)))
    return o
def pr(p): return ((VX+F*p[0]/p[2])*S,(HOR+F*(CAM-p[1])/p[2])*S)
def poly(d,p,c,outline=None):
    q=clip(p)
    if len(q)>2: d.polygon([pr(v) for v in q],fill=c,outline=outline)
# ------------------------------------------------ cars: side profile (length from the rear, height), low-poly
CARS={
 # name: width, profile rear -> front over the top, index of first/last glass segment, light style
 'hatch':  (1.68,[(0,.32),(0,.80),(.10,.92),(.42,1.34),(1.9,1.37),(2.75,.94),(3.9,.80),(4.05,.32)],3,5,'corner'),
 'hatch2': (1.70,[(0,.32),(0,.88),(.12,1.00),(.55,1.37),(2.0,1.39),(2.85,.96),(4.0,.82),(4.15,.32)],3,5,'tall'),
 'crx':    (1.67,[(0,.32),(0,.86),(.25,.95),(1.35,1.24),(1.9,1.26),(2.6,.92),(3.6,.74),(3.75,.32)],3,5,'wide'),
 'coupe':  (1.70,[(0,.32),(0,.84),(.45,.92),(1.45,1.30),(2.2,1.31),(3.0,.92),(4.2,.74),(4.35,.32)],3,5,'bar'),
 'sedan':  (1.70,[(0,.32),(0,.90),(.70,.96),(1.35,1.36),(2.5,1.38),(3.3,.96),(4.3,.80),(4.45,.32)],3,5,'tall'),
}
def car(d,kind,X,z,col,stripe,num,brake,flash):
    wd,P,g0,g1,style=CARS[kind]; hw=wd/2
    if z+P[-1][0]<NEAR+.2 or z>95: return
    fog=min(.62,z/120); bg=(26,24,34); C=lambda c,k=1.: mix(tuple(min(255,int(v*k)) for v in c),bg,fog)
    wx=lambda y: hw if y<=.95 else hw-(y-.95)*.55
    # shadow
    poly(d,[(X-hw-.1,.01,z-.15),(X+hw+.1,.01,z-.15),(X+hw+.1,.01,z+P[-1][0]),(X-hw-.1,.01,z+P[-1][0])],(9,9,12))
    side=1 if X<0 else -1                      # the side facing the camera
    # top surfaces, far to near
    for i in range(len(P)-1,0,-1):
        (l0,y0),(l1,y1)=P[i-1],P[i]
        if y0<.4 and l0==0: continue
        glass=i in (g0,g1); k=.62 if i<g0 else .85
        c=C((18,22,32)) if glass else C(col,k)
        poly(d,[(X-wx(y0),y0,z+l0),(X+wx(y0),y0,z+l0),(X+wx(y1),y1,z+l1),(X-wx(y1),y1,z+l1)],c)
        if not glass and stripe and i!=g1: 
            for s in (-.24,.24): poly(d,[(X+s-.12,y0+.003,z+l0),(X+s+.12,y0+.003,z+l0),(X+s+.12,y1+.003,z+l1),(X+s-.12,y1+.003,z+l1)],C(stripe,k))
    # near side: body, window, wheels, stripe
    if abs(X)>hw*.7:
        poly(d,[(X+side*wx(y),y,z+l) for l,y in P],C(col,.50))
        a=[(l,y) for l,y in P if y>1.1]
        if len(a)>=2:
            l0,l1=a[0][0]-.12,a[-1][0]+.62; b=max(y for _,y in a)-.07
            poly(d,[(X+side*(hw+.004),.95,z+l0),(X+side*wx(b),b,z+l0+.30),(X+side*wx(b),b,z+l1-.58),(X+side*(hw+.004),.95,z+l1)],C((16,19,28)))
        if stripe: poly(d,[(X+side*(hw+.006),.46,z+.1),(X+side*(hw+.006),.58,z+.1),(X+side*(hw+.006),.58,z+P[-1][0]-.1),(X+side*(hw+.006),.46,z+P[-1][0]-.1)],C(stripe,.6))
        for wz in (.72,P[-1][0]-.78):
            for r,c in ((.31,(8,8,10)),(.21,(170,170,178)),(.07,(40,40,44))):
                poly(d,[(X+side*(hw+.012),.31+r*math.sin(a),z+wz+r*math.cos(a)) for a in np.linspace(0,2*math.pi,15)[:-1]],C(c))
    # rear face
    y1=P[1][1]; R=lambda x0,x1,ya,yb,c,dz=0: poly(d,[(X+x0,ya,z-dz),(X+x1,ya,z-dz),(X+x1,yb,z-dz),(X+x0,yb,z-dz)],c)
    for s in (-1,1): R(s*(hw-.05)-.09,s*(hw-.05)-.09+.18,.0,.34,C((8,8,10)))
    R(-hw,hw,.30,y1,C(col,.72)); R(-hw,hw,.24,.40,C((20,20,24))); 
    if stripe:
        for s in (-.24,.24): R(s-.12,s+.12,.42,y1,C(stripe,.72))
    red=(255,46,32) if brake else (172,16,16); amb=(196,96,20)
    ly=y1-.05
    for s in (-1,1):
        o=s*hw
        if style=='corner': R(min(o,o-s*.30),max(o,o-s*.30),ly-.17,ly,C(red)); R(min(o,o-s*.10),max(o,o-s*.10),ly-.17,ly,C(amb))
        elif style=='tall': R(min(o,o-s*.24),max(o,o-s*.24),ly-.28,ly,C(red)); R(min(o,o-s*.24),max(o,o-s*.24),ly-.28,ly-.19,C((200,190,180)))
        elif style=='wide': R(min(o,o-s*.44),max(o,o-s*.44),ly-.13,ly,C(red)); R(min(o-s*.44,o-s*.56),max(o-s*.44,o-s*.56),ly-.13,ly,C(amb))
        else: R(min(o,o-s*.60),max(o,o-s*.60),ly-.14,ly,C(red))
    if style=='bar': R(-.25,.25,ly-.14,ly,C((90,10,12)))
    R(-.17,.17,.44,.55,C((214,210,196)))         # blank plate
    R(hw-.52,hw-.36,.25,.34,C((150,150,158)),.03) # exhaust
    if flash: R(hw-.52,hw-.34,.24,.36,(255,176,60),.05)
    if kind in('coupe','hatch2','hatch'):         # rear wing
        yy=P[2][1]+.17 if kind=='coupe' else P[3][1]+.05; zz=z+(P[2][0]*.4 if kind=='coupe' else P[3][0]-.15)
        poly(d,[(X-hw+.12,yy,zz),(X+hw-.12,yy,zz),(X+hw-.12,yy+.05,zz+.22),(X-hw+.12,yy+.05,zz+.22)],C((24,24,28)))
        if kind=='coupe':
            for s in (-.55,.55): poly(d,[(X+s-.03,P[2][1]-.02,zz+.1),(X+s+.03,P[2][1]-.02,zz+.1),(X+s+.03,yy,zz+.1),(X+s-.03,yy,zz+.1)],C((24,24,28)))
    if num and z<22:
        sz=int(F*.30/z*S)
        if sz>7 and z>NEAR:
            x,y=pr((X-hw*.42,(P[2][1]+P[3][1])/2,z+(P[2][0]+P[3][0])/2)); d.text((x,y),num,font=fnt(sz),fill=C((236,236,240)),anchor='mm')
# the race: start, kind, colour, stripe, number, [(t, x, z)...] relative to our own car
L,M_,R_=-3.05,.35,3.75
RACE=[
 ('hatch', (232,232,236),(206,24,28),'11',[(1.0,L,-4),(2.2,L,5),(3.6,L,13),(4.8,M_,18),(6.6,M_,24),(8,L,34),(10,L,90)]),
 ('coupe', (236,176,16),None,'98',       [(1.9,L,-5),(3.2,L,5),(4.6,L,14),(5.6,L,23),(7,M_,30),(8.6,M_,44),(10.4,M_,95)]),
 ('crx',   (200,24,30),(240,240,240),'7',[(5.4,R_,-4),(6.6,R_,6),(7.6,R_,15),(8.6,M_,22),(9.8,L,27),(11.4,L,42),(13,L,95)]),
 ('hatch2',(26,28,34),(228,120,18),'36', [(9.6,L,-5),(10.8,L,4.6),(12.4,L,8.5),(13.8,M_,14),(15.2,M_,19),(16.8,R_,30),(18.6,R_,95)]),
 ('sedan', (60,92,178),None,'24',        [(10.9,L,-5),(12.3,L,3.4),(13.6,L,8),(14.8,L,15),(16.2,L,25),(18,M_,46),(19.6,M_,95)]),
 ('hatch', (112,48,150),(236,236,240),'5',[(16.6,L,-5),(17.8,L,4.6),(19.4,L,8.5),(20.8,L,14),(22.2,M_,18),(24,M_,30),(26,M_,60)]),
 ('crx',   (228,230,234),(24,60,170),'52',[(17.6,L,-6),(19.2,L,2.8),(20.6,L,6.5),(21.8,L,12),(23.4,L,21),(25.4,L,46)]),
]
def spl(ks,t,j):                              # smooth path through the points
    if t<=ks[0][0] or t>=ks[-1][0]: return None
    for i in range(len(ks)-1):
        if ks[i][0]<=t<=ks[i+1][0]:
            p0,p1,p2,p3=ks[max(i-1,0)],ks[i],ks[i+1],ks[min(i+2,len(ks)-1)]; h=p2[0]-p1[0]; u=(t-p1[0])/h
            m1=(p2[j]-p0[j])/(p2[0]-p0[0])*h; m2=(p3[j]-p1[j])/(p3[0]-p1[0])*h
            if j==1: m1=m2=0
            return (2*u**3-3*u*u+1)*p1[j]+(u**3-2*u*u+u)*m1+(-2*u**3+3*u*u)*p2[j]+(u**3-u*u)*m2
# ------------------------------------------------ static sky and skyline
rng=np.random.default_rng(11)
sky=np.zeros((H,W,3),'uint8')
for y in range(H): sky[y]=mix((7,8,20),(58,36,56),min(1,y/HOR)**2.2)
SKY=Image.fromarray(sky).resize((W*S,H*S)); d=ImageDraw.Draw(SKY)
x=-10
while x<W:
    w=int(rng.integers(20,52)); h=int(rng.integers(16,64)) if abs(x-VX)>60 else int(rng.integers(8,26)); b=mix((16,16,28),(26,24,38),rng.random())
    d.rectangle((x*S,(HOR-h)*S,(x+w)*S,(HOR+4)*S),fill=b)
    for wy in range(HOR-h+4,HOR-2,5):
        for q in range(x+3,x+w-3,5):
            if rng.random()<.36: d.rectangle((q*S,wy*S,(q+2)*S,(wy+2)*S),fill=[(214,176,104),(150,170,206),(230,206,150)][int(rng.integers(3))])
    if rng.random()<.3: d.rectangle(((x+4)*S,(HOR-h-6)*S,(x+w-4)*S,(HOR-h)*S),fill=[(196,30,60),(30,130,190),(30,160,110)][int(rng.integers(3))])
    x+=w+int(rng.integers(0,4))
# ------------------------------------------------ static interior (transparent windscreen)
I=Image.new('RGBA',(W*S,H*S),(0,0,0,0)); d=ImageDraw.Draw(I)
def curve(pts):
    xs=np.linspace(0,W,201); px=[p[0] for p in pts]; ys=np.interp(xs,px,[p[1] for p in pts]); k=np.hanning(31); k/=k.sum()
    return list(zip(xs*S,np.convolve(np.pad(ys,15,'edge'),k,'valid')*S))
top=curve([(0,232),(120,212),(400,200),(680,212),(800,230)])
d.polygon(top+[(W*S,H*S),(0,H*S)],fill=(40,42,50,255))
for i in range(60):                           # soft light on the top surface
    t=i/59; d.line([(x,y+(3+i*1.5)*S) for x,y in top],fill=mix((58,61,72),(36,38,46),t)+(255,),width=4*S)
d.line(top,fill=(16,17,21,255),width=3*S); d.line([(x,y+7*S) for x,y in top if 90*S<x<720*S],fill=(18,19,23,255),width=2*S)      # demister slit
rr=lambda b,r,f,o=None,w=2: d.rounded_rectangle([v*S for v in b],r*S,fill=f+(255,),outline=(o+(255,)) if o else None,width=w*S)
# passenger side: shallow tray and front face
rr((548,232,748,268),13,(29,31,37),(52,55,65),1)
front=curve([(0,300),(300,300),(520,292),(700,296),(800,312)])
d.polygon(front+[(W*S,H*S),(0,H*S)],fill=(33,35,42,255)); d.line(front,fill=(62,66,78,255),width=2*S)
for i in range(40): 
    y=(320+i*4); d.line([(505*S,y*S),(W*S,(y+6)*S)],fill=mix((36,38,46),(22,23,28),i/39)+(255,),width=6*S)
# ---- below the dashboard: footwells, carpet, pedals, glovebox
low=curve([(0,452),(200,462),(300,470),(500,470),(560,462),(800,446)])
d.polygon(low+[(W*S,H*S),(0,H*S)],fill=(7,7,9,255))
for i in range(30): y=540+i*2.4; d.line((0,y*S,W*S,y*S),fill=mix((9,9,11),(24,24,28),i/29)+(255,),width=3*S)            # floor
for x0,x1 in ((30,292),(534,784)):                                                             # floor mats
    d.polygon([(v[0]*S,v[1]*S) for v in ((x0+22,556),(x1-22,556),(x1,H),(x0,H))],fill=(29,30,35,255),outline=(48,50,58,255))
    for k in range(5): d.line(((x0+20-k*3)*S,(566+k*9)*S,(x1-20+k*3)*S,(566+k*9)*S),fill=(21,22,26,255),width=2*S)
d.line(low,fill=(60,64,75,255),width=2*S); d.line([(x,y+4*S) for x,y in low],fill=(3,3,4,255),width=4*S)
rr((556,404,776,448),8,(27,29,35),(54,57,67),1); rr((646,410,690,419),3,(12,12,15),(52,55,64),1)                # glovebox
d.polygon([(v[0]*S,v[1]*S) for v in ((112,440),(188,440),(174,488),(126,488))],fill=(17,18,22,255))              # steering column
for px,pw,ph,top_ in ((62,34,30,505),(140,40,30,503),(214,24,58,496)):                                              # clutch, brake, throttle
    d.line(((px+pw/2)*S,462*S,(px+pw/2)*S,(top_+6)*S),fill=(66,68,76,255),width=6*S)
    rr((px,top_,px+pw,top_+ph),4,(88,91,100),(142,146,158),1)
    for k in range(int(ph//8)): d.line(((px+5)*S,(top_+6+k*8)*S,(px+pw-5)*S,(top_+6+k*8)*S),fill=(34,35,40,255),width=3*S)
# top speaker/vent grille behind the display
rr((338,228,462,262),7,(18,19,23),(50,53,62),1)
for k in range(5): d.line((344*S,(234+k*6)*S,456*S,(234+k*6)*S),fill=(38,40,48,255),width=S)
def vent(x0,y0,x1,y1,dial=None):
    rr((x0,y0,x1,y1),5,(9,9,11),(48,50,58),1)
    n=5
    for k in range(n): 
        y=y0+6+k*(y1-y0-12)/(n-1); d.line(((x0+5)*S,y*S,(x1-5)*S,y*S),fill=(42,44,51,255),width=2*S)
    xm=(x0+x1)/2; d.rounded_rectangle(((xm-9)*S,((y0+y1)/2-3)*S,(xm+9)*S,((y0+y1)/2+3)*S),2*S,fill=(62,65,74,255))
rr((664,330,784,396),14,(20,21,25),(50,53,62),1); vent(690,340,774,386); rr((672,350,682,376),4,(44,46,54))
rr((-20,318,52,392),12,(20,21,25),(50,53,62),1); vent(-20,328,42,378)
# centre stack
d.polygon([(v[0]*S,v[1]*S) for v in ((296,292),(520,292),(512,470),(486,520),(486,H),(326,H),(326,520),(304,470))],fill=(21,22,26,255))
d.line([(v[0]*S,v[1]*S) for v in ((296,292),(304,470),(326,520),(326,H))],fill=(56,59,69,255),width=2*S); d.line([(v[0]*S,v[1]*S) for v in ((520,292),(512,470),(486,520),(486,H))],fill=(60,63,74,255),width=2*S)
rr((306,302,510,352),8,(12,12,15),(44,46,54),1); vent(332,308,403,346); vent(413,308,484,346)
for cx,c in ((319,(214,58,50)),(497,(40,42,49))):
    d.ellipse(((cx-9)*S,318*S,(cx+9)*S,336*S),fill=c+(255,),outline=(70,73,84,255),width=S)
d.polygon([(319*S,322*S),(314*S,331*S),(324*S,331*S)],outline=(255,220,210,255)); d.arc((491*S,322*S,503*S,332*S),200,340,fill=(170,174,186,255),width=S)
rr((308,360,440,398),4,(9,9,12),(52,55,64),1)            # radio
rr((336,366,412,384),2,(6,26,30)); d.text((374*S,375*S),'FM 91.6',font=fnt(11*S),fill=(70,226,214,255),anchor='mm')
for cx in (322,426): d.ellipse(((cx-7)*S,369*S,(cx+7)*S,383*S),fill=(38,40,47,255),outline=(82,85,96,255),width=S)
for k in range(6): rr((338+k*12.4,388,347+k*12.4,393),1,(46,48,56))
rr((446,360,508,398),4,(9,9,12),(52,55,64),1); d.text((477*S,375*S),'23:46',font=fnt(13*S),fill=(80,232,150,255),anchor='mm')      # clock
for k in range(3): d.ellipse(((459+k*16)*S,388*S,(463+k*16)*S,392*S),fill=(70,73,82,255))
rr((312,406,504,472),9,(13,13,16),(46,48,56),1)          # heater panel
for k in range(5): rr((330+k*22,412,349+k*22,421),2,(38,40,47),(66,69,79),1)
rr((452,412,471,421),2,(38,40,47),(66,69,79),1)
for k in range(110): d.line(((332+k)*S,436*S,(333+k)*S,436*S),fill=mix((40,90,230),(226,50,44),k/109)+(255,),width=3*S)
for k,c in enumerate('0 1 2 3 4'.split()): d.text(((456+k*10)*S,436*S),c,font=fnt(8*S),fill=(190,194,204,255),anchor='mm')
rr((330,448,444,454),2,(4,4,5)); rr((452,448,498,454),2,(4,4,5)); rr((400,443,407,461),2,(74,77,88)); rr((474,443,481,461),2,(74,77,88))
rr((340,482,474,516),6,(8,8,10),(40,42,49),1)
d.polygon([(v[0]*S,v[1]*S) for v in ((368,H),(384,566),(430,566),(446,H))],fill=(30,31,37,255)); d.line((407*S,572*S,405*S,548*S),fill=(150,153,164,255),width=5*S)      # gear lever
d.ellipse((391*S,526*S,419*S,554*S),fill=(196,196,202,255),outline=(90,92,100,255),width=2*S); d.text((405*S,540*S),'5',font=fnt(12*S),fill=(180,24,28,255),anchor='mm')
# instrument hood + own round gauges
hood=[(150+128*math.cos(a)*1.0,322-104*math.sin(a)**.8) for a in np.linspace(0,math.pi,60)]
d.polygon([(x*S,y*S) for x,y in hood]+[(20*S,400*S),(282*S,400*S)],fill=(38,40,48,255)); d.line([(x*S,y*S) for x,y in hood],fill=(66,70,82,255),width=3*S)
inn=[(150+108*math.cos(a),326-82*math.sin(a)**.8) for a in np.linspace(0,math.pi,60)]
d.polygon([(x*S,y*S) for x,y in inn]+[(42*S,390*S),(258*S,390*S)],fill=(6,6,8,255))
GA=[(110,310,33,7),(190,310,33,8)]
for cx,cy,r,n in GA:
    d.ellipse([(v)*S for v in (cx-r,cy-r,cx+r,cy+r)],fill=(12,12,15,255),outline=(60,60,66,255),width=S)
    for k in range(n+1):
        a=math.radians(220-k*260/n); d.line([((cx+q*math.cos(a))*S,(cy-q*math.sin(a))*S) for q in (r-7,r-2)],fill=(240,170,90,255),width=2*S)
# steering wheel (three spokes, no logo)
cx,cy=150,396
for r,w,c in ((152,27,(15,15,18)),(146,3,(44,46,54))): d.ellipse([(v)*S for v in (cx-r,cy-r,cx+r,cy+r)],outline=c+(255,),width=w*S)
d.arc([(v)*S for v in (cx-139,cy-139,cx+139,cy+139)],262,278,fill=(196,26,30,255),width=5*S)
for a in (-8,188): 
    q=math.radians(a); d.line([((cx+k*math.cos(q))*S,(cy-k*math.sin(q))*S) for k in (30,132)],fill=(30,31,37,255),width=26*S)
d.ellipse([(v)*S for v in (cx-46,cy-46,cx+46,cy+46)],fill=(22,23,28,255),outline=(50,53,62,255),width=2*S)
# pillars and roof edge
d.polygon([(0,0),(34*S,0),(0,190*S)],fill=(13,13,17,255)); d.polygon([(W*S,0),((W-34)*S,0),(W*S,190*S)],fill=(13,13,17,255)); d.rectangle((0,0,W*S,9*S),fill=(13,13,17,255))
# display on its stand
sh=Image.new('L',I.size,0); ImageDraw.Draw(sh).ellipse([v*S for v in (DX-26,DY+DH-2,DX+DW+26,DY+DH+34)],fill=190); sh=sh.filter(ImageFilter.GaussianBlur(9*S))
A=np.asarray(I)[:,:,3]; sh=Image.fromarray((np.asarray(sh)*(A>0)).astype('uint8')); I=Image.composite(Image.new('RGBA',I.size,(4,4,6,255)),I,sh); d=ImageDraw.Draw(I)
d.polygon([(v[0]*S,v[1]*S) for v in ((372,DY+DH+6),(428,DY+DH+6),(442,DY+DH+22),(358,DY+DH+22))],fill=(17,17,21,255))
rr((DX-11,DY-10,DX+DW+11,DY+DH+11),9,(60,63,72)); rr((DX-10,DY-9,DX+DW+10,DY+DH+11),8,(18,18,22)); rr((DX-2,DY-2,DX+DW+2,DY+DH+2),2,(3,3,4))
I=I.resize((W,H),Image.LANCZOS); IA=np.asarray(I,float); AL=IA[:,:,3:]/255; IC=IA[:,:,:3]
Yg,Xg=np.mgrid[0:H,0:W]; GL=np.exp(-(((Xg-400)/170.)**2+((Yg-(DY+DH+4))/64.)**2)*1.6)[:,:,None]*(AL>.5)
YB=242
def frame(i,pos,rpm,spd,shift):
    t=i/FPS; im=SKY.crop((0,0,W*S,YB*S)); d=ImageDraw.Draw(im)
    ZF=140; xl,xr=-5.0,5.7
    poly(d,[(xl-1,0,NEAR),(xr+1,0,NEAR),(xr+1,0,ZF),(xl-1,0,ZF)],(31,31,38))
    for x in (xl+.35,xr-.35): poly(d,[(x-.07,0,NEAR),(x+.07,0,NEAR),(x+.07,0,ZF),(x-.07,0,ZF)],(196,194,186))
    off=pos%12
    for k in range(12,-1,-1):
        for x in (-1.35,2.05): poly(d,[(x-.07,0,k*12-off),(x+.07,0,k*12-off),(x+.07,0,k*12+5-off),(x-.07,0,k*12+5-off)],mix((206,204,196),(70,68,72),min(1,k/9)))
    for s,x in ((-1,xl),(1,xr)):               # walls
        poly(d,[(x,0,NEAR),(x,.95,NEAR),(x,.95,ZF),(x,0,ZF)],(58,56,64)); poly(d,[(x,.95,NEAR),(x,1.05,NEAR),(x,1.05,ZF),(x,.95,ZF)],(112,106,108))
        o=pos%8
        for k in range(12,-1,-1): poly(d,[(x,0,k*8-o),(x,.95,k*8-o),(x,.95,k*8+.3-o),(x,0,k*8+.3-o)],(38,37,44))
    o=pos%32
    for k in range(5,-1,-1):                   # sodium lamps, alternating sides
        z=k*32+6-o
        if z<2.2: continue
        w=.09; x=xl-.3
        poly(d,[(x-w,1,z),(x+w,1,z),(x+w,7.4,z),(x-w,7.4,z)],(44,42,50)); poly(d,[(x,7.3,z),(x+2.2,7.7,z),(x+2.2,7.85,z),(x,7.5,z)],(44,42,50))
        poly(d,[(x+1.5,7.55,z),(x+2.7,7.75,z),(x+2.7,7.95,z),(x+1.5,7.75,z)],(255,190,96))
    z=230-(pos%460)
    if 5<z<140:                                # gantry with a made-up sign
        poly(d,[(xl-.3,5.6,z),(xr+.3,5.6,z),(xr+.3,5.9,z),(xl-.3,5.9,z)],(70,72,82)); poly(d,[(-2.6,4.7,z),(3.0,4.7,z),(3.0,6.6,z),(-2.6,6.6,z)],(16,104,72))
        sz=int(F*.8/z*S)
        if sz>7: d.text(pr((.2,5.65,z)),'LOOP LINE',font=fnt(sz),fill=(240,244,240),anchor='mm')
    cs=[]
    for n,(kind,col,st,num,ks) in enumerate(RACE):
        zz=spl(ks,t,2)
        if zz is None or zz<-4.2: continue
        xx=spl(ks,t,1); z2=spl(ks,t+.1,2) or zz; x2=spl(ks,t+.1,1) or xx
        cs.append((zz,kind,xx+.05*math.sin(t*3+n),col,st,num,(z2-zz)<.45 or abs(x2-xx)>.16,(z2-zz)>.9 and int(t*20)%7<2))
    for c in sorted(cs,key=lambda c:-c[0]): car(d,c[1],c[2],c[0],*c[3:])
    o=np.zeros((H,W,3)); o[:YB]=np.asarray(im.resize((W,YB),Image.LANCZOS),float)
    s=Image.open(f'{G}{i:04d}.ppm'); m=np.asarray(s,float).mean((0,1))
    o=o*(1-AL)+IC*AL+GL*(m*.55+(np.array([110,0,0]) if shift else 0))
    o=Image.fromarray(np.clip(o,0,255).astype('uint8'))
    ov=o.crop((60,262,240,352)).resize((360,180),Image.LANCZOS); q=ImageDraw.Draw(ov)      # car's own needles
    for (cx,cy,r,n),v in zip(GA,(spd/220,rpm/8000)):
        a=math.radians(220-260*min(1,v)); X,Y=(cx-60)*2,(cy-262)*2; q.line((X,Y,X+52*math.cos(a),Y-52*math.sin(a)),fill=(255,70,30),width=4); q.ellipse((X-7,Y-7,X+7,Y+7),fill=(40,40,46))
    o.paste(ov.resize((180,90),Image.LANCZOS),(60,262)); o.paste(s.resize((DW,DH),Image.LANCZOS),(DX,DY)); return o
if __name__=='__main__':
    rows=[list(map(float,r)) for r in csv.reader(open(G+'drive.csv'))]; pos=0; only=set(map(int,sys.argv[1:]))
    for r in rows:
        i=int(r[0]); pos+=r[2]/3.6/FPS
        if only and i not in only: continue
        frame(i,pos,r[1],r[2],r[4]).save(f'{G}s{i:04d}.png')
