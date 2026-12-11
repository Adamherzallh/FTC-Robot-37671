import sys;sys.path.insert(0,'C:/Users/Adamh/OneDrive/Desktop/FTC-Robot/Mechanical/starter-bot-mount')
import build as b,pickle,trimesh,numpy as np,cadquery as cq,math
from collections import defaultdict
def tm(s):
    v,f=s.tessellate(.06,.2);m=trimesh.Trimesh(np.array([p.toTuple() for p in v]),np.array(f));m.merge_vertices();return m
P={n:tm(cq.importers.importBrep(f'{b.HERE}/src/out-{n}.brep').val()) for n in('transfer-main-left','transfer-main-right','feed-connector','front-guide-left','front-guide-right','side-frame-left','side-frame-right','gate-plate','gate-finger')}
A,B,PL=pickle.load(open('gd/m.pkl','rb'));H={}
drop=('ml','mr','pl','pr','con','fl','fr','h150')
for n,m in B.items():
    if n in drop or n[:2] in('bx','fx','ti','cs','ri','ss','po','mL','mR') :continue
    t=trimesh.Trimesh(*m)
    if n=='h180':t.apply_translation([0,4,0])
    if n=='h69':t.apply_translation([0,-4,0])
    H[n]=t
for n,m in A.items():
    if n.startswith(('case insert','joint insert')):continue
    t=trimesh.Trimesh(*m);t.apply_transform(PL);H['S:'+n]=t
yc=lambda x,z,r,y0,y1:tm(b.ycyl(x,z,r,*sorted((y0,y1))))
cc=trimesh.util.concatenate
H['intake shaft 240']=yc(*b.IN,4.04,-122,118)
L=pickle.load(open('sb/l.pkl','rb'));i=[i for i,p,n,bb in L if n.startswith('1201-0043')][1]
mt=cq.importers.importBrep(f'sb/{i}.brep').val();c=mt.BoundingBox().center
mt=tm(mt);mt.apply_translation([-c.x,-mt.bounds[0][1],-c.z])   # web at y 0..4, posts to 12
lo=mt.bounds;web=[mt.section([0,1,0],[0,y,0]).area if 0 else 0 for y in(1,11)]
a1=mt.section([0,1,0],[0,1,0]).to_2D()[0].area;a2=mt.section([0,1,0],[0,11,0]).to_2D()[0].area;print('mount section near/far',a1,a2)
if a1<a2: mt.apply_transform(np.diag([-1,-1,1,1.]));mt.apply_translation([0,-mt.bounds[0][1],0])
q=mt.copy();q.apply_translation([b.CM[0],-98,b.CM[1]]);H['mount L']=q
q=mt.copy();q.apply_transform(np.diag([-1,-1,1,1.]));q.apply_translation([b.M9[0],94,b.M9[1]]);H['mount R']=q
def scr(x,z,y,d,l,hd=2.4):return cc([yc(x,z,1.98,y,y+d*l),yc(x,z,3.6,y,y-d*hd)])
def hexy(x,z,y0,y1,rot=0):
    s=cq.Workplane('XZ',origin=(x,y1,z)).polygon(6,7/math.cos(math.pi/6)).circle(2).extrude(y1-y0).rotate((x,0,z),(x,1,z),rot);return tm(s.val())
for s,t in((-1,'L'),(1,'R')):
    po=-98-b.SHEET if s<0 else 94+b.SHEET;pi=-98 if s<0 else 94;rail=b.YL if s<0 else b.YR
    for k,(x,z) in enumerate(b.BH):
        H[f'box scr {t}{k}']=scr(x,z,po,-s,16);y=sorted((pi-s*3.3,pi-s*8.3));H[f'box nut {t}{k}']=hexy(x,z,*y,30)
    for k,(x,z) in enumerate(b.FH):H[f'guide-frame scr {t}{k}']=scr(x,z,po,-s,12)
    for k,(x,z) in enumerate(b.RH+b.SH):H[f'arm scr {t}{k}']=scr(x,z,po,-s,12)
    for k,(x,z) in enumerate(b.STAND):
        H[f'rail standoff {t}{k}']=tm(b.ycyl(x,z,3,*sorted((po,rail))).cut(b.ycyl(x,z,1.98,-200,200)))
        H[f'standoff scr {t}{k}']=scr(x,z,pi,s,12);H[f'rail scr {t}{k}']=scr(x,z,rail+s*2.5,-s,8)
    for k,(x,z) in enumerate([(x,z) for x in(-274.4,-258.4) for z in(b.ZLO,b.ZHI)]):
        H[f'guide rail scr {t}{k}']=scr(x,z,rail+s*2.5,-s,14);e=rail-s*.5-s*4.1;H[f'guide nut {t}{k}']=hexy(x,z,*sorted((e,e-s*5)))
    cx=b.CM if s<0 else b.M9
    for k,(a,d) in enumerate([(i,j) for i in(-1,1) for j in(-1,1)]):
        H[f'motor scr {t}{k}']=scr(cx[0]+8*a,cx[1]+8*d,pi,-s,8);H[f'mount scr {t}{k}']=scr(cx[0]+16*a,cx[1]+16*d,po,-s,12)
    br=trimesh.Trimesh(*B['brg'+t+'40']);c=br.bounds.mean(0);br.apply_translation([b.IN[0]-c[0],(s*116.5-2)-(s*(br.bounds[:,1]*s).max()-s*1),b.IN[1]-c[2]]);H['intake brg '+t]=br
    if s<0:print('intake brg y',br.bounds[:,1])
zc=lambda x,y,z0,z1,r:tm(cq.Solid.makeCylinder(r,z1-z0,cq.Vector(x,y,z0)))
for k,(x,y) in enumerate(b.SC):
    x+=b.DX;H[f'conn scr {k}']=cc([zc(x,y,b.Z0+6-14,b.Z0+6,1.98),zc(x,y,b.Z0+6,b.Z0+8.4,3.6)])
n_=cq.Vector(-b.s20,0,b.c20)
for k,q in enumerate(b.rail_holes()):
    s0=q+n_*2.5;H[f'shooter rail scr {k}']=cc([tm(cq.Solid.makeCylinder(1.98,12,s0,-n_)),tm(cq.Solid.makeCylinder(3.6,2.4,s0,n_))])
# gate
H['gate block']=cc([tm(b.box(b.GP[0]-21.5,b.GP[0]+21.5,41,53.2,b.GP[1]-45.5,b.GP[1]+21.5)),yc(*b.GP,7,36,41)])
H['gate hub']=yc(*b.GP,16,30.5,35.5)
H['gate servo']=tm(b.box(b.GP[0]-10.3,b.GP[0]+10.3,53.3,83.5,b.GP[1]-44,b.GP[1]+10.5))
for k,(x,z) in enumerate(b.GS):H[f'gate block scr {k}']=scr(x,z,38,1,10)
H['soRg']=tm(b.ycyl(*b.GATE3,3,41,94).cut(b.ycyl(*b.GATE3,1.98,0,200)));H['gate so scr in']=scr(*b.GATE3,38,1,10);H['gate so scr out']=scr(*b.GATE3,94+b.SHEET,-1,12)
for k in(0,1):
    del H[f'soRr{k}'];H[f'soRr{k}']=tm(b.ycyl(*b.RH[k],3,41,94).cut(b.ycyl(*b.RH[k],1.98,0,200)))
# parts outside the frames move out with the sheet
dS=b.SHEET-3
for n in('h7','h181','belt85'):H[n].apply_translation([0,-dS,0])
for n in('h77','h133','belt120'):H[n].apply_translation([0,dS,0])
for n in('40','212','165','73','13'):
    H['brgL'+n].apply_translation([0,-dS,0]);H['brgR'+n].apply_translation([0,dS,0])
    v=H['h'+n].vertices.copy();v[v[:,1]>90,1]+=dS;v[v[:,1]<-90,1]-=dS;H['h'+n].vertices=v
# REV hubs on M3 standoffs outside the frames
for t,s in(('L',-1),('R',1)):
    po=(-98-b.SHEET) if s<0 else 94+b.SHEET;a,z=b.HUB[s];q=po+s*b.HUBS
    H['hub '+t]=tm(b.box(a-71.5,a+71.5,*sorted((q,q+s*29.5)),z-51.5,z+51.5))
    for k,(x,zz) in enumerate(b.hub_holes(s)):
        H[f'hub standoff {t}{k}']=yc(x,zz,3,po,q);H[f'hub scr {t}{k}']=yc(x,zz,1.5,po-s*b.SHEET,po+s*4)  # M3x10 countersunk, flush
# chassis
K=pickle.load(open('sb/our.pkl','rb'));C={}
gone=('1117','1120-0002','1120-0008','1120-0010','1121-0001','1121-0005','1143','1309','1310','1501','1502','1516','1522','2000','2106','2302','2303','2807','2920','3613','3618','3626','1120-0001','5203-2402-0051','1611-0514-4008','2320')
for i,t,n,lo,hi,v,f in K:
    if t.startswith(gone) or hi[1]<-190 or lo[1]>186:continue
    C[f'{i} {t[:20]}|{n[:16]}']=(lo,hi,v,f)
pickle.dump((P,H,b.IN),open('sb/new.pkl','wb'))
MM=[(n,m,m.bounds) for n,m in list(P.items())+list(H.items())]
def vol(a,c):
    try:
        for m in(a,c):
            if m.volume<0:m.invert()
        r=trimesh.boolean.intersection([a,c],engine='manifold',check_volume=False);return abs(r.volume)
    except Exception as e:return -1
print('--- new parts and hardware vs everything of ours');
seen=0
newh=lambda n:n[:3]=='hub' or n in P or n[:3] in('brg','bel') or n in('h7','h181','h77','h133','h13','h40','h73','h165','h212') or n[:4] in('gate','soRr','soRg') or n[:6] in('intake','mount ','box sc','box nu','guide-','arm sc','rail s','stando','guide ','motor ','conn s','shoote') or n in('h180','h69')
for i,(n,m,bb) in enumerate(MM):
    for n2,m2,b2 in MM[i+1:]:
        if not(newh(n) or newh(n2)) or (bb[0]>b2[1]).any() or (b2[0]>bb[1]).any():continue
        v=vol(m.copy(),m2.copy())
        if v>.5 or v<0:print(f'{n:28} x {n2:34} {v:8.1f}')
print('--- ours vs chassis')
for n,m,bb in MM:
    for k,(lo,hi,v,f) in C.items():
        if (bb[0]>hi).any() or (lo>bb[1]).any():continue
        mm=trimesh.Trimesh(v,f);mm.merge_vertices();r=vol(m.copy(),mm)
        if r>.5 or r<0:
            if r<0:
                cm=trimesh.collision.CollisionManager();cm.add_object('a',m);r='touch' if cm.in_collision_single(mm) else None
            if r:print(f'{n:28} x {k:44}',r if isinstance(r,str) else round(r,1))

print('--- where the chassis leftovers are')
for k,(lo,hi,v,f) in C.items():
    if k.split()[0] in('867','872','875','896','928','988','989','1013','1016','1046','1059','1061','1078','1079','1105','1107','1133','1224','1232','1233','1243','1245','1247'):print(k,lo.round(),hi.round())
for a,d in(('transfer-main-left','side-frame-left'),('front-guide-left','side-frame-left')):
    r=trimesh.boolean.intersection([P[a],P[d]],engine='manifold',check_volume=False);print(a,d,r.bounds.round(2).tolist() if len(r.vertices) else 0)

print('--- gate swing')
for d in range(0,b.GATE_OPEN+1,2):
    f=tm(b.gate_finger(d));r=[]
    for n,m in list(P.items())+list(H.items()):
        if n in('gate-finger','gate hub'):continue
        if (m.bounds[0]>f.bounds[1]).any() or (f.bounds[0]>m.bounds[1]).any():continue
        v=vol(f.copy(),m.copy())
        if v>.3:r.append((n,round(v,1)))
    print(d,r)
print('--- ball in the bend, finger closed / open: overlap mm3')
f0,f1=tm(b.gate_finger(0)),tm(b.gate_finger(b.GATE_OPEN))
for a in range(-90,5,6):
    x,z=b.CB[0]+49.5*math.cos(math.radians(a)),b.CB[1]+49.5*math.sin(math.radians(a))
    q=trimesh.creation.icosphere(4,35.55);q.apply_translation([x,-2,z]);print(a,round(vol(q.copy(),f0.copy())),round(vol(q.copy(),f1.copy())),end=' | ')
