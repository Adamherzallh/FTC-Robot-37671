from steps import *
import vtk,re,json,sys,os
from vtk.util.numpy_support import numpy_to_vtk,numpy_to_vtkIdTypeArray,vtk_to_numpy
from PIL import Image
IW={'h32':1,'h109':1,'h122':1,'h1':1,'h204':1,'h105':1,'h27':1,'h58':1,'h199':1};W32=('h206','h87','h228','h95','h20')
def info(k):
    """label, colour"""
    OR=(.93,.45,.08);BL=(.13,.42,.83);GR=(.16,.62,.33);YE=(.95,.74,.08);DK=(.17,.18,.21);MT=(.60,.64,.70);BR=(.83,.6,.2);RD=(.82,.15,.15);PU=(.5,.3,.72);TE=(.05,.58,.6)
    if k in A:
        T=[('joint insert','M3 nut',BR),('case insert','M3 nut',BR),('dowel','Dowel, 4 x 6 mm',RD),('pin ring','Guide pin ring, 8 mm (cut)',PU),('feed shim','Shim 14 x 20 x 1',OR),('case screw','M3 x 25 button head',DK),('Gear case','Gear case (printed)',PU),('Hood wall','Hood wall (printed)',BL),('Hood body','Hood body (printed)',BL),('Gear 42T','42T gear',YE),('Gear 33T m1.5 idler 1','33T gear, lower (idler 1)',YE),('Gear 33T m1.5 idler 2','33T gear, upper (idler 2)',YE),('Gear 14T','14T gear',YE),('Shaft 8mm REX 172','8 mm REX shaft, 172.9 mm',MT),('Shaft 8mm REX feed','8 mm REX shaft, 171.4 mm',MT),('Shaft 8mm REX upper','8 mm REX shaft, 115 mm',MT),('Rhino','96 mm Rhino wheel',DK),('Sonic','Sonic hub 1309-0016-4008',MT),('Wheel sleeve','Wheel sleeve (printed)',OR),('E-clip Ø8','E-clip, 8 mm pin',RD),('E-clip','E-clip, 8 mm REX',RD),('Sprocket','14T sprocket 3302-4008-0014',YE),('Bearing 1611','Bearing 1611-0514-4008',MT),('Bearing MR148','Bearing MR148ZZ',MT),('Gecko','32 mm Gecko wheel',GR),('Chain 32','Chain, 32 links',DK),('Chain 56','Chain, 56 links',DK),('5203-2402','Motor 5203-2402-0001',YE),('5203 output',None,MT),('Motor rear','Motor sleeve (printed)',OR),('Screw ISO','M3 x 14 socket head',DK),('Upper wheel','48 mm top wheel (printed, TPU tyre)',GR),('Shim Ø10x0.7','Shim 10 x 0.7',TE),('Shim Ø10x0.4','Shim 10 x 0.4',TE),('Servo pinion','27T servo gear (printed)',YE),('Hub-shaft','Servo hub 1910-0025-0812',MT),('M4x8','M4 x 8',DK),('Servo block','Servo block 1805-0043-0001',MT),('Servo 2000','Servo 2000-0025-0003',DK),('Feed backstop','Feed backstop (printed)',OR),('M5 hex','M5 hex standoff, 120.4 mm',MT),('Guide pin','Guide pin, 4 x 30 dowel',RD),('M5x12','M5 x 12',DK),('M5x10','M5 x 10 + washer',DK),('Side plate -x','Left side plate, 4 mm (cut)',TE),('Side plate +x','Right side plate, 3 mm (cut)',TE),('goBILDA 1121-0009','U-channel 1121-0009-0240',MT),('goBILDA 1121-0007','U-channel 1121-0007-0192',MT)]
        if k.startswith('Spacer'):return 'Spacer '+re.search(r'[\d.]+',k).group()+' mm (printed)',OR
        if k.startswith('Pin '):return 'Steel pin 8 x 26.9, grooved',MT
        for p,l,c in T:
            if k.startswith(p):return l,c
        raise KeyError(k)
    X={'ml':('Left box (printed)',BL),'mr':('Right box (printed)',BL),'fl':('Left front guide (printed)',GR),'fr':('Right front guide (printed)',GR),'pl':('Left side frame, with standoffs from F3',TE),'pr':('Right side frame, with standoffs from F3',TE),'con':('Connector (printed)',OR),'h180':('Motor, 1620 rpm',YE),'h69':('Motor, 1620 rpm',YE),'h150':('8 mm REX shaft, 240 mm',MT),'h13':('8 mm REX shaft, 222 mm',MT),'h200':('Star hub (printed) + 6 tubes',GR),'h25':('36T gear',YE),'h99':('36T gear',YE),'belt80':('Belt, shaft 1 to intake',DK),'belt70a':('Belt 70T, shaft 1 to 2',DK),'belt70b':('Belt 70T, shaft 2 to 3',DK),'belt85':('Belt 85T, motor to shaft 5',DK),'belt120':('Belt, motor to intake',DK)}
    X.update(gplate=('Gate plate, 3 mm (cut)',TE),gblock=('Servo block kit 3217-0001-2501',MT),gservo=('goBILDA 2000 servo',DK),ghub=('Servo hub (in the block kit)',MT),gfinger=('Gate finger (printed)',RD),gsi=('M4 x 10',DK),gso=('M4 x 12',DK),mtL=('Motor mount 1201-0043-0002',GR),mtR=('Motor mount 1201-0043-0002',GR),ibL=('8x14x5 flanged bearing',MT),ibR=('8x14x5 flanged bearing',MT))
    if k in X:return X[k]
    if k[:2] in('rs','rc','hs','hc'):return None,{'rs':OR,'rc':DK,'hs':BR,'hc':DK}[k[:2]]
    if k[:2] in('bn','gn','fn'):return 'M4 nut',BR
    if k[:3]=='gbs':return 'M4 x 10',DK
    if k[:3]=='gfs':return 'M4 x 8',DK
    if k[:2]=='ms':return 'M4 x 12',DK
    if k in('h40','h212','h165','h73'):return '8 mm REX shaft, 222 mm',MT
    if k in IW:return '48 mm Gecko wheel',DK
    if k in W32:return '32 mm Gecko wheel',GR
    if k in('h181','h133','h182','h219'):return '28T GT2 pulley',MT
    if k in('h7','h12','h77','h91','h226','h230'):return '24T GT2 pulley',MT
    if k[:2] in('ti','ri'):return 'M4 nut',BR
    if k[:2]=='cs':return 'M4 x 14',DK
    if k[:2]=='ss':return 'M4 x 12',DK
    if k[:3]=='isp':
        v=np.array(B[k][0]);return f'Intake spacer {np.ptp(v[:,1]):.1f} mm',OR
    if k[:2]=='sp':v=np.array(B[k][0]);return f'Spacer, about {np.ptp(v[:,1]):.0f} mm',OR
    if k[:3]=='brg':return '8x14x5 bearing',MT
    if k[:2]=='so':v=np.array(B[k][0]);return f'M4 standoff {np.ptp(v[:,1]):.0f} mm',MT
    if k[:2]=='po':return 'M4 x 12',DK
    if k[:2]=='ar':return ('M4, about 40 long' if k[3]=='r' else 'M4 button head, about 35'),DK
    if k[:2]=='bx':return 'M4 x 16',DK
    if k[:2]=='fx':return 'M4 x 16 + washer',DK
    if k[0]=='m':return 'M4 x 8',DK
    if k[:4]=='star':return 'Star hub (printed)',GR
    if k[:4]=='tube':return 'Set of 6 tubes, 6 mm OD',RD
    raise KeyError(k)
PD={}
def pd(k):
    if k not in PD:
        v,f=(A if k in A else B)[k];v=np.ascontiguousarray(v,float);f=np.asarray(f);d=vtk.vtkPolyData();p=vtk.vtkPoints();p.SetData(numpy_to_vtk(v,deep=1));d.SetPoints(p)
        c=vtk.vtkCellArray();c.SetCells(len(f),numpy_to_vtkIdTypeArray(np.c_[np.full(len(f),3),f].astype(np.int64).ravel(),deep=1));d.SetPolys(c)
        cl=vtk.vtkCleanPolyData();cl.SetInputData(d);cl.SetTolerance(1e-6);cl.Update()
        nn=vtk.vtkPolyDataNormals();nn.SetInputData(cl.GetOutput());nn.SetFeatureAngle(32);nn.SplittingOn();nn.ConsistencyOn();nn.Update()
        e=vtk.vtkFeatureEdges();e.SetInputData(cl.GetOutput());e.SetFeatureAngle(32);e.BoundaryEdgesOff();e.NonManifoldEdgesOff();e.ManifoldEdgesOff();e.ColoringOff();e.Update()
        PD[k]=(nn.GetOutput(),e.GetOutput(),v.min(0),v.max(0))
    return PD[k]
PT=vtk.vtkMatrix4x4()
for i in range(4):
    for j in range(4):PT.SetElement(i,j,PL[i,j])
def actors(k,off,strong,join=0):
    d,e,lo,hi=pd(k);c=np.array(info(k)[1]);out=[]
    if not strong:c=c*.22+np.array([.83,.85,.88])*.78
    for q,col,w in((d,c,0),(e,(.12,.13,.16) if strong else (.5,.53,.58),1.3 if strong else .8)):
        m=vtk.vtkPolyDataMapper();m.SetInputData(q);m.ScalarVisibilityOff();a=vtk.vtkActor();a.SetMapper(m);P=a.GetProperty();P.SetColor(*c if w==0 else col)
        if w:P.SetLineWidth(w);P.LightingOff();m.SetResolveCoincidentTopologyToPolygonOffset()
        else:P.SetAmbient(.32);P.SetDiffuse(.72);P.SetSpecular(.08)
        t=vtk.vtkTransform();t.Translate(*off)
        if join and k in A:t.Concatenate(PT)
        a.SetUserTransform(t);out.append(a)
    if join and k in A:
        cs=np.array([[x,y,z] for x in(lo[0],hi[0]) for y in(lo[1],hi[1]) for z in(lo[2],hi[2])])@PL[:3,:3].T+PL[:3,3];lo,hi=cs.min(0),cs.max(0)
    return out,(np.array(lo),np.array(hi))
def shot(items,cam,size,arrows=(),up=(0,0,1),zoom=1.0):
    w=vtk.vtkRenderWindow();w.SetOffScreenRendering(1);w.SetMultiSamples(8);w.SetSize(*size);w.SetNumberOfLayers(2)
    r=vtk.vtkRenderer();r.SetBackground(1,1,1);w.AddRenderer(r);bb=[]
    for k,off,strong,join in items:
        a,(lo,hi)=actors(k,off,strong,join);bb+=[lo+off,hi+off]
        for q in a:r.AddActor(q)
    bb=np.array(bb);lo,hi=bb.min(0),bb.max(0);c=r.GetActiveCamera();c.ParallelProjectionOn();mid=(lo+hi)/2;d=np.array(cam,float);d/=np.linalg.norm(d)
    c.SetFocalPoint(*mid);c.SetPosition(*(mid+d*3000));c.SetViewUp(*up)
    rt=np.cross(np.array(up,float),d);rt/=np.linalg.norm(rt);u=np.cross(d,rt);P=np.array([np.array(b) for b in bb]).reshape(-1,2,3)
    co=np.concatenate([np.array([[x,y,z] for x in(p[0][0],p[1][0]) for y in(p[0][1],p[1][1]) for z in(p[0][2],p[1][2])]) for p in P]);a_,b_=co@rt,co@u
    ctr=mid+rt*((a_.min()+a_.max())/2-mid@rt)+u*((b_.min()+b_.max())/2-mid@u);c.SetFocalPoint(*ctr);c.SetPosition(*(ctr+d*3000))
    s=max(np.ptp(b_)/2,np.ptp(a_)/2*size[1]/size[0])*1.04/zoom;c.SetParallelScale(s);r.ResetCameraClippingRange()
    l=vtk.vtkLightKit();l.SetKeyLightIntensity(.85);l.AddLightsToRenderer(r)
    if arrows:
        r2=vtk.vtkRenderer();r2.SetLayer(1);r2.SetActiveCamera(c);w.AddRenderer(r2);th=s/size[1]*2*3.2
        for p0,p1 in arrows:
            p0,p1=np.array(p0),np.array(p1);L=np.linalg.norm(p1-p0)
            if L<1:continue
            hl=min(th*7,L*.45);di=(p1-p0)/L
            for kind in(0,1):
                if kind==0:
                    g=vtk.vtkLineSource();g.SetPoint1(*p0);g.SetPoint2(*(p1-di*hl*.8));t=vtk.vtkTubeFilter();t.SetInputConnection(g.GetOutputPort());t.SetRadius(th*.7);t.SetNumberOfSides(12)
                else:
                    t=vtk.vtkConeSource();t.SetCenter(*(p1-di*hl/2));t.SetDirection(*di);t.SetHeight(hl);t.SetRadius(hl*.42);t.SetResolution(20)
                m=vtk.vtkPolyDataMapper();m.SetInputConnection(t.GetOutputPort());a=vtk.vtkActor();a.SetMapper(m);a.GetProperty().SetColor(.9,.08,.1);a.GetProperty().LightingOff();r2.AddActor(a)
    w.Render();i=vtk.vtkWindowToImageFilter();i.SetInput(w);i.ReadFrontBufferOff();i.Update();o=i.GetOutput();x,y,_=o.GetDimensions()
    im=Image.fromarray(vtk_to_numpy(o.GetPointData().GetScalars()).reshape(y,x,-1)[::-1,:,:3].copy());w.Finalize();return im
def trim(im,pad=14):
    from PIL import ImageChops
    b=ImageChops.difference(im,Image.new('RGB',im.size,(255,255,255))).getbbox();return im.crop((max(0,b[0]-pad),max(0,b[1]-pad),min(im.width,b[2]+pad),min(im.height,b[3]+pad))) if b else im
def names(g):return g[1] if isinstance(g,tuple) else g
def cen(g,join):
    L=[];H_=[]
    for k in g:
        _,(lo,hi)=actors(k,(0,0,0),1,join);L.append(lo);H_.append(hi)
    return np.min(L,0),np.max(H_,0)
def step(i):
    s=S[i];j=s.get('join',0);base=names(s['base']);it=[(k,(0,0,0),bool(s.get('final')) or k in s['fresh'],j) for k in base];fin=list(it);ar=[]
    for g,pull in s['new']:
        g=names(g);pull=tuple(map(float,pull));still=not any(pull)
        it+=[(k,pull,True,j) for k in g];fin+=[(k,(0,0,0),True,j) for k in g]
        if s.get('final') or still:continue
        cl=[[k] for k in g] if 1<len(g)<=10 and all(max(pd(k)[3]-pd(k)[2])<45 for k in g) else [g]
        if len(cl)>1:
            seen=[];cc=[]
            d=np.array(pull)/np.linalg.norm(pull)
            for q in cl:
                lo,hi=cen(q,j);c=(lo+hi)/2;pr=c-d*(c@d)
                if all(np.linalg.norm(pr-z)>4 for z in seen):seen.append(pr);cc.append(q)
            cl=cc
        for q in cl:
            lo,hi=cen(q,j);c=(lo+hi)/2;d=np.array(pull);n_=d/np.linalg.norm(d);h=abs(n_)@(hi-lo)/2
            # arrow runs in the gap: from the near side of the pulled part toward its seat
            a0=c+d-n_*h;a1=c+n_*h*(1 if h<np.linalg.norm(d)/2 else 0)
            if (a0-a1)@n_<8:a0=c+d;a1=c+d*.25
            ar.append((a0,a1))
    shot(it,s['cam'],(1800,1180),ar).save(f'gd/img/s{i+1}.jpg',quality=90)
    if not s.get('final'):
        shot(fin,s.get('twin',s['cam']),(700,520)).save(f'gd/img/f{i+1}.jpg',quality=88)
def thumb(k):
    l=info(k)[0]
    if l is None:return
    f='gd/img/t_'+re.sub(r'\W+','_',l)+'.png'
    if os.path.exists(f):return f
    e=pd(k);dz=e[3]-e[2];cam=(-1,-.8,.6) if k in A else(-.8,-1,.6);trim(shot([(k,(0,0,0),True,0)],cam,(360,300))).save(f);return f
if __name__=='__main__':
    sel=[int(x)-1 for x in sys.argv[1:]] or range(len(S))
    for i in sel:
        if S[i].get('shafts'):continue
        step(i)
        for g,_ in S[i]['new']:
            for k in names(g)+S[i]['fresh']:thumb(k)
    print('ok')
