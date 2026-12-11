"""Swaps the old parts in gd/m.pkl for the current ones -> gd/m2.pkl. Run after starter-bot-mount/build.py and clash-check.py."""
import sys;sys.path.insert(0,'C:/Users/Adamh/OneDrive/Desktop/FTC-Robot/Mechanical/starter-bot-mount')
import build as b,pickle,trimesh,numpy as np,cadquery as cq,math,re,xml.etree.ElementTree as ET
from shapely.geometry import Polygon,Point
from shapely.affinity import rotate
V=cq.Vector;LZ=b.HERE+'/laser/'
def tm(s,t=.06):
    v,f=s.tessellate(t,.2);m=trimesh.Trimesh(np.array([p.toTuple() for p in v]),np.array(f));m.merge_vertices();return m
def cc(q):return trimesh.util.concatenate(q)
A,B,PL=pickle.load(open('gd/m.pkl','rb'));P,H,_=pickle.load(open('sb/new.pkl','rb'))
A={k:trimesh.Trimesh(*m,process=False) for k,m in A.items()};B={k:trimesh.Trimesh(*m,process=False) for k,m in B.items()}
hexa=lambda p,d,rot,af,t:tm(cq.Workplane(cq.Plane(origin=tuple(p),xDir=tuple(rot),normal=tuple(d))).polygon(6,af/math.cos(math.pi/6)).extrude(t).val().cut(cq.Solid.makeCylinder(af*.28,t*3,V(*p)-V(*d).normalized()*t,V(*d))))
# --- shooter
wall,body=b.I('out-hood-wall'),b.I('out-hood-body')
for k,m in(('Hood wall (printed)',wall),('Hood body (printed)',body)):
    assert np.abs(tm(m).bounds-A[k].bounds).max()<6,(k,tm(m).bounds,A[k].bounds);A[k]=tm(m)
cs=b.holes_x(b.I('hood-wall'),4.,(-81,-72));js=b.holes_x(b.I('hood-body'),4.,(-70,-61))
old=[A[f'case screw {k}'].bounds.mean(0)[1:] for k in range(6)]
for k in range(6):
    y,z=min(cs,key=lambda c:math.dist(c,old[k]));assert math.dist((y,z),old[k])<1.5,(k,old[k],y,z)
    A[f'case insert {k}']=hexa((-76.3,y,z),(1,0,0),(0,1,0),5.5,2.4)
for k in range(4):
    c=A[f'joint insert {k}'].bounds.mean(0)[1:];y,z=min(js,key=lambda q:math.dist(q,c));r=math.hypot(y,z)
    A[f'joint insert {k}']=hexa((-66.75,y,z),(1,0,0),(0,y/r,z/r),5.5,2.4)
def svgp(f):
    R=[]
    for p in ET.parse(LZ+f).getroot().iter():
        t=p.tag.split('}')[-1]
        if t=='path':
            for s in re.split('[Mm]',p.get('d'))[1:]:
                q=[float(x) for x in re.findall(r'-?[\d.]+(?:e-?\d+)?',s)];R.append(Polygon(list(zip(q[::2],q[1::2]))))
        elif t=='circle':R.append(Point(float(p.get('cx')),float(p.get('cy'))).buffer(float(p.get('r')),32))
    R.sort(key=lambda p:-p.area);return R
def plate(f,x0,x1,oldk):
    R=svgp(f);assert all('A' not in p.get('d','') for p in ET.parse(LZ+f).getroot().iter()),'arcs';o=R[0]
    for h in R[1:]:o=o.difference(h)
    m=trimesh.creation.extrude_polygon(o,x1-x0)           # u,v,h -> y=u-53.3, z=39-v, x
    v=m.vertices.copy();u=R[0].bounds;m=trimesh.Trimesh(np.c_[x0+v[:,2],v[:,0]-u[0]-53.3,39.0-(v[:,1]-u[1])],m.faces);m.fix_normals()
    s=A[oldk].section([1,0,0],[(x0+x1)/2,0,0]);print(f,'bounds',m.bounds.round(1).tolist(),'old',A[oldk].bounds.round(1).tolist(),'area',round(o.area))
    sm=[h for h in R[1:] if h.area<math.pi*2.0**2];ps=[(h.centroid.x-u[0]-53.3,39.0-(h.centroid.y-u[1]),round(math.sqrt(h.area/math.pi)*2,2)) for h in sm];return m,ps
m1,p1=plate('shooter-side-plate-minus-x-4mm.svg',-105.9,-101.9,'Side plate -x');m2,p2=plate('shooter-side-plate-plus-x-3mm.svg',18.5,21.5,'Side plate +x');print('small holes -x',p1);print('small holes +x',p2)
xc=lambda x0,x1,y,z,r,ri=0:tm((lambda s:s.cut(cq.Solid.makeCylinder(ri,x1-x0+2,V(x0-1,y,z),V(1,0,0))) if ri else s)(cq.Solid.makeCylinder(r,x1-x0,V(x0,y,z),V(1,0,0))))
gp=A[[k for k in A if k.startswith('Guide pin')][0]].bounds.mean(0)[1:]
A['Side plate -x'],A['Side plate +x']=m1,m2
i=0
for y,z,d in p1:
    if d<3.95 and math.dist((y,z),gp)>2:A[f'dowel L{i}']=xc(-107.9,-101.9,y,z,2);i+=1
i=0
for y,z,d in p2:
    if d<3.95:A[f'dowel R{i}']=xc(18.5,24.5,y,z,2);i+=1
A['pin ring']=xc(-109.9,-105.9,*gp,4,1.95)
fb=[k for k in A if k.startswith('Bearing 1611-0514-4008 feed +x')][0];c=A[fb].bounds.mean(0)[1:];A['feed shim']=xc(21.5,22.5,*c,10,7);print('feed bearing',A[fb].bounds.round(2).tolist(),'dowels',sum(k.startswith('dowel') for k in A))
# --- Transfer
for k in list(B):
    if k in('pl','pr') or k[:2] in('ti','cs','ri','ss','bx','fx','po','mL','mR'):del B[k]
B.update(ml=P['transfer-main-left'],mr=P['transfer-main-right'],con=P['feed-connector'],fl=P['front-guide-left'],fr=P['front-guide-right'],pl=P['side-frame-left'],pr=P['side-frame-right'],gplate=P['gate-plate'],gfinger=P['gate-finger'])
for k in H:
    if k in B and not k.startswith(('ar','so')):B[k]=H[k]
for k in('soRr0','soRr1','soRg'):B[k]=H[k]
B['h150']=H['intake shaft 240']
MAP={'box scr ':'bx','box nut ':'bn','guide nut ':'gn','arm scr ':'po','motor scr ':'m','mount scr ':'ms','rail standoff ':'rs','standoff scr ':'rc','hub standoff ':'hs'}
for k,m in H.items():
    for o,n in MAP.items():
        if k.startswith(o):B[n+k[len(o):]]=m
B['mtL'],B['mtR'],B['ibL'],B['ibR']=H['mount L'],H['mount R'],H['intake brg L'],H['intake brg R']
for k in range(8):B[f'cs{k}']=H[f'conn scr {k}']
for k in range(10):B[f'ss{k}']=H[f'shooter rail scr {k}']
for o,n in(('gate block','gblock'),('gate hub','ghub'),('gate servo','gservo'),('gate so scr in','gsi'),('gate so scr out','gso')):B[n]=H[o]
for k in range(4):B[f'gbs{k}']=H[f'gate block scr {k}']
yc=lambda x,z,r,y0,y1:tm(b.ycyl(x,z,r,*sorted((y0,y1))))
scr=lambda x,z,y,d,l,hd=2.4,r=1.98,rh=3.6:cc([yc(x,z,r,y,y+d*l),yc(x,z,rh,y,y-d*hd)])
for k,(i,j) in enumerate([(i,j) for i in(-8,8) for j in(-8,8)]):B[f'gfs{k}']=scr(b.GP[0]+i,b.GP[1]+j,25.4,1,8)
for s,t in((-1,'L'),(1,'R')):
    pi=-98 if s<0 else 94;po=pi+s*b.SHEET
    for k,(x,z) in enumerate(b.FH):
        B[f'fx{t}{k}']=scr(x,z,po,-s,16);y=pi-s*5;B[f'fn{t}{k}']=hexa((x,y,z),(0,-s,0),(0,0,1),7,5)
    for k,(x,z) in enumerate(b.hub_holes(s)):      # M3x10 countersunk, flush inside
        B[f'hc{t}{k}']=cc([yc(x,z,1.5,pi,po+s*4),tm(cq.Solid.makeCone(2.9,1.5,1.7,V(x,pi,z),V(0,s,0)))])
for k,(x,y) in enumerate(b.SC):B[f'ti{k}']=hexa((x+b.DX,y,b.Z0-b.WEB),(0,0,-1),(0,1,0),7,5)
n=V(-b.s20,0,b.c20)
for k,q in enumerate(b.rail_holes()):B[f'ri{k}']=hexa((q-n*b.WEB).toTuple(),(-n).toTuple(),(0,1,0),7,5)
for k in B:
    if B[k].volume<0:B[k].invert()
pickle.dump(({k:(np.array(m.vertices),np.array(m.faces)) for k,m in A.items()},{k:(np.array(m.vertices),np.array(m.faces)) for k,m in B.items()},PL),open('gd/m2.pkl','wb'));print(len(A),len(B),sorted(B))
for t,q in(('L','ml'),('R','mr')):
    s=-1 if t=='L' else 1;x,z=b.FH[1];pi=-98 if s<0 else 94;mm=B[q]
    print('upper guide nut vs box',t,[(d,round(abs(trimesh.boolean.intersection([hexa((x,pi-s*5,z),(0,-s,0),(math.cos(math.radians(d)),0,math.sin(math.radians(d))),7,5),mm],engine='manifold',check_volume=False).volume),1)) for d in range(0,60,10)])
# nuts and new screws against the prints
def vol(a,c):
    try:return abs(trimesh.boolean.intersection([a.copy(),c.copy()],engine='manifold',check_volume=False).volume)
    except Exception as e:return str(e)[:40]
for k in B:
    if k[:2] in('ti','ri','bn','gn','fn','hc','fx') or k[:3]=='gfs':
        r={q:vol(B[k],B[q]) for q in('ml','mr','con','fl','fr','pl','pr','gfinger','ghub') if (B[k].bounds[0]<B[q].bounds[1]).all() and (B[q].bounds[0]<B[k].bounds[1]).all()}
        r={q:(round(v,1) if not isinstance(v,str) else v) for q,v in r.items() if isinstance(v,str) or v>.3}
        if r:print('overlap',k,r)
for k in A:
    if 'insert' in k:
        r={q[:10]:round(vol(A[k],A[q]),1) for q in('Hood wall (printed)','Hood body (printed)')};print(k,r)
