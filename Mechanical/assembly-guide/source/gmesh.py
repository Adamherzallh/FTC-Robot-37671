# every part as a mesh: 'A'=v6 frame, 'B'=world frame
import sys;sys.path.insert(0,'.')
from short import *
import trimesh,pickle,v6low as L,shapely
from shapely.geometry import Point,MultiPoint
from PIL import Image
def tm(s,t=.12):
    v,f=s.tessellate(t,.25);m=trimesh.Trimesh(np.array([p.toTuple() for p in v]),np.array(f));m.merge_vertices();return m
A={};B={}
for i,c,n,e in json.load(open('v6r/index.json')):A[n if n not in A else n+' #2']=tm(I(f'v6r/{i}.brep'))
xc=lambda x0,x1,y,z,r:tm(cq.Solid.makeCylinder(r,x1-x0,V(x0,y,z),V(1,0,0)))
# gear case from its print file, posed by matching its outline
g=trimesh.load('C:/Users/Adamh/OneDrive/Desktop/FTC-Robot/Mechanical/shooter-v2/print-v6/gear-case.stl');print('case stl',g.extents)
want=shapely.unary_union([Point(y,z).buffer(r) for y,z,r in((0,0,36.13),(19.73,52.78,30.13),(30.36,101.23,29.38),(49.06,131.23,15.88))])
from scipy.spatial.transform import Rotation as Ro
best=None
for up in(1,-1):
    for d in range(0,360):
        for mir in(1,):
            # print z -> +x (face on the bed is the -x face)
            M=np.array([[0,0,1],[1,0,0],[0,1,0]],float) if up==1 else np.array([[0,0,-1],[0,1,0],[1,0,0]],float)
            v=(Ro.from_euler('x',d,degrees=True).as_matrix()@M@g.vertices.T).T
            lo,hi=v[:,1:].min(0),v[:,1:].max(0);b=want.bounds;e=abs((hi-lo)-[b[2]-b[0],b[3]-b[1]]).sum()
            if e<3:
                t=np.array([b[0],b[1]])-lo;h=shapely.convex_hull(MultiPoint(v[::5,1:]+t));e+=h.symmetric_difference(want.convex_hull).area/100
                if best is None or e<best[0]:best=(e,up,d,np.c_[v[:,0],v[:,1:]+t])
print('case fit',best[:3]);v=best[3];v[:,0]+=(-100.5-v[:,0].min()) if best[1]==1 else (-100.5-v[:,0].min());A['Gear case (printed)']=trimesh.Trimesh(v,g.faces)
CS=[(-8.85,38.09),(31.67,22.94),(5.70,81.81),(44.63,73.27),(31.44,134.33),(59.61,116.77)]
for k,(y,z) in enumerate(CS):
    A[f'case screw {k}']=trimesh.util.concatenate([xc(-98.8,-74,y,z,1.5),xc(-100.5,-98.8,y,z,2.85)]);A[f'case insert {k}']=xc(-80.3,-74.6,y,z,2.2)
for k,(y,z) in enumerate([(120.45,11.53),(113.36,42.31),(98.54,70.21),(77.02,93.32)]):A[f'joint insert {k}']=xc(-69.4,-63.7,y,z,2.2)
for n in('ml','mr','pl','pr','con'):B[n]=tm(I(f'sh/{n}.brep'))
B['fl']=tm(I('front_left.brep').moved(mv));B['fr']=tm(I('front_right.brep').moved(mv))
ycy=lambda y0,y1,x,z,r,ri=0:tm(ycyl(x,z,r,y0,y1).cut(ycyl(x,z,ri,y0-1,y1+1)) if ri else ycyl(x,z,r,y0,y1))
for n,q,b in hardware():
    k=n.split()[0]
    if k in('50','108','135','162','51','52','57','104','158','276','295','329','364','82'):continue
    B['h'+k]=tm(q)
for k in('40','212','165','73'):  # 216 mm instead of 192
    m=B['h'+k];a=m.copy();a.apply_translation([0,-12.5,0]);b=m.copy();b.apply_translation([0,11.5,0]);B['h'+k]=trimesh.util.concatenate([a,b])
# intake shaft per the print list: hubs and wheels at their final y
hub=trimesh.load('C:/Users/Adamh/OneDrive/Desktop/FTC-Robot/Mechanical/onshape-imports/print/star-hub-6arm.stl');print('hub',hub.extents);hub.apply_translation(-hub.bounds.mean(0))
def star(x,y,z):
    a=hub.copy();a.apply_transform(trimesh.transformations.rotation_matrix(math.pi/2,[1,0,0]));a.apply_translation([x,y,z]);T=[]
    for k in range(6):
        t=tm(cq.Solid.makeCylinder(3,14,V(14,0,0),V(1,0,0)));
        t.apply_transform(trimesh.transformations.rotation_matrix(STARP+k*math.pi/3,[0,1,0]));t.apply_translation([x,y,z]);T.append(t)
    return a,trimesh.util.concatenate(T)
pk=[];r=np.hypot(*hub.vertices[:,:2].T);far=hub.vertices[r>r.max()-.6][:,:2];STARP=-math.atan2(*far[0][::-1]) ; STARP=-np.median(np.mod(np.arctan2(far[:,1],far[:,0]),math.pi/3))*-1
for i,y in enumerate((-39,-2,30)):a,t=star(-235.85,y,56.9);B[f'star{i}']=a;B[f'tube{i}']=t
IW=['h32','h109','h122','h1','h204','h105']
for k,y in zip(IW,(-75.6,-57,-20.5,14,50.4,80.4)):B[k].apply_translation([0,y-B[k].bounds.mean(0)[1],0])
for k in list(B):
    if k in('h305','h306','h307','h308','h311','h312','h313','h314','h319','h320','h321','h322'):del B[k]
for i,(y,l) in enumerate(((-67.6,2.6),(-49,3),(-32,3.5),(-12.5,3.5),(5,1),(22,1),(37,5.4),(58.4,14))):B[f'isp{i}']=ycy(y,y+l,-235.85,56.9,6,4.1)
B['h200']=trimesh.util.concatenate([B.pop(k) for k in('h200','h201','h202','h203')])
B['h150'].apply_translation([0,0,0])
# bearings, standoffs, spacers, screws, belts
bl=tm(I('brep2/35.brep'));br=tm(I('brep2/28.brep'))
S={'40':C40,'212':C212,'165':CB,'73':C73,'13':C13}
for k,(x,z) in S.items():
    for t,m in(('L',bl),('R',br)):
        q=m.copy();c=q.bounds.mean(0);q.apply_translation([x-c[0],0,z-c[2]]);B[f'brg{t}{k}']=q
for k,l in {'40':[(-90,-37),(25,83.5)],'212':[(-87.5,-19),(13,83.5)],'165':[(-87.5,-19),(13,93)],'73':[(-97,-9),(7,86)],'13':[(-97,87)]}.items():
    for i,(a,b) in enumerate(l):B[f'sp{k}_{i}']=ycy(a,b,*S[k],5,4.1);print('spacer',k,round(b-a,1))
BH=[(-162.4,.4),(-130.4,.4),(-162.4,32.4),(-130.4,32.4)];FH=[(-198.4,-21.6),(-198.4,54.4)]
def scr(y0,d,x,z,l,h=2.4):  # head at y0, pointing d
    a=ycy(min(y0,y0+d*l),max(y0,y0+d*l),x,z,2);b=ycy(min(y0,y0-d*h),max(y0,y0-d*h),x,z,3.6);return trimesh.util.concatenate([a,b])
for s,(pi,po,d) in {'L':(-98,-101.2,1),'R':(94,97.2,-1)}.items():
    for i,(x,z) in enumerate(BH):B[f'bx{s}{i}']=scr(po,d,x,z,10)
    for i,(x,z) in enumerate(FH):B[f'fx{s}{i}']=scr(po,d,x,z,8)
    for i,(x,z) in enumerate(RH):
        a=-42 if s=='L' else 38;B[f'so{s}r{i}']=ycy(min(pi,a),max(pi,a),x,z,3,1.6);B[f'po{s}r{i}']=scr(po,d,x,z,10);B[f'ar{s}r{i}']=scr(-12 if s=='L' else 8,-d,x,z,40)
    for i,(x,z) in enumerate(SH):
        a=-66.4 if s=='L' else 62.2;B[f'so{s}s{i}']=ycy(min(pi,a),max(pi,a),x,z,3,1.6);B[f'po{s}s{i}']=scr(po,d,x,z,10);B[f'ar{s}s{i}']=scr(-40.5 if s=='L' else 36,-d,x,z,35)
for i,(a,b) in enumerate([(i,j) for i in(-8,8) for j in(-8,8)]):B[f'mL{i}']=scr(-101.2,1,CM[0]+a,CM[1]+b,8);B[f'mR{i}']=scr(97.2,-1,-177.4+a,127.9+b,8)
def belt(y0,y1,c1,r1,c2,r2):
    h=shapely.unary_union([Point(c1).buffer(r1),Point(c2).buffer(r2)]).convex_hull;p=h.difference(h.buffer(-1.6));m=trimesh.creation.extrude_polygon(p,y1-y0)
    m.apply_transform(np.array([[1,0,0,0],[0,0,1,y0],[0,1,0,0],[0,0,0,1.]]));m.invert();return m
M9=(-177.4,127.9);IN=(-235.85,56.9);r24,r26,r28=8.4,9.0,9.7
B['belt80']=belt(-96,-91,IN,r28,C40,r28);B['belt70a']=belt(85,90,C40,r24,C212,r24);B['belt70b']=belt(-94,-89,C212,r24,CB,r24)
B['belt85']=belt(-108,-103,CM,r28,C13,r24);B['belt120']=belt(98,103,M9,r28,IN,r24)
SC=[(-3,-35),(-3,-19),(-3,15),(-3,31),(-42,57.6),(-64,57.6),(-64,-59),(-42,-59)]
zc=lambda x,y,z0,z1,r:tm(cq.Solid.makeCylinder(r,z1-z0,V(x,y,z0)))
for i,(x,y) in enumerate(SC):
    B[f'ti{i}']=zc(x+DX,y,Z0-8,Z0,2.9);B[f'cs{i}']=trimesh.util.concatenate([zc(x+DX,y,Z0-6,Z0+6,2),zc(x+DX,y,Z0+6,Z0+9,3.6)])
k=0
for yy in(-83.9,59.5):
    for a in(-16,0,64,96,120):
        p=L.at(a,-24);n=V(-L.s20,0,L.c20);q=V(L.rx(p[0]),yy,L.ZF+p[1])+V(DX,0,DZ)
        B[f'ri{k}']=tm(cq.Solid.makeCylinder(2.9,8,q,-n));s=q+n*2.5;B[f'ss{k}']=trimesh.util.concatenate([tm(cq.Solid.makeCylinder(2,10,s,-n)),tm(cq.Solid.makeCylinder(3.6,3,s,n))]);k+=1
PL=np.array([[0,-1,0,DX-52.5+L.CY],[1,0,0,30],[0,0,1,DZ+256],[0,0,0,1.]])
for d in(A,B):
    for n in d:d[n].visual=trimesh.visual.ColorVisuals()
pickle.dump(({n:(m.vertices,m.faces) for n,m in A.items()},{n:(m.vertices,m.faces) for n,m in B.items()},PL),open('gd/m.pkl','wb'));print(len(A),len(B));print(sorted(B))
# are the box holes open at the back?
for n,ys in(('ml',(-89,-86,-80)),('mr',(85,82,76))):
    s=I(f'sh/{n}.brep')
    for x,z in BH:print(n,x,z,[s.isInside(V(x,y,z)) for y in ys],end=' ')
