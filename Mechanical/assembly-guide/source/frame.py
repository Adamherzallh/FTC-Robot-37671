"""Pictures and steps for 'Into the robot frame' (F1..). Needs fr.pkl = (printed, hardware, chassis) made by framemesh.py."""
import draw,pickle,sys,numpy as np
from draw import B,shot,trim,Image
P,H,K=pickle.load(open('fr.pkl','rb'))
TE=(.05,.58,.6);BL=(.13,.42,.83);GR=(.16,.62,.33);OR=(.93,.45,.08);MT=(.60,.64,.70);DK=(.17,.18,.21);YE=(.95,.74,.08);RD=(.82,.15,.15);PU=(.5,.3,.72)
C={}
def put(d,f):
    for k,(v,t) in d.items():B['@'+k]=(v,t);C['@'+k]=f(k)
def hc(k):
    if k.startswith(('rail scr','guide rail scr')):return RD
    if k.startswith('hub scr'):return RD
    if k.startswith('hub standoff'):return YE
    if k.startswith('rail standoff'):return OR
    if k.startswith('standoff scr'):return DK
    if k.startswith('hub'):return PU
    if k in('h180','h69') or k.startswith('gate'):return YE
    if k.startswith(('belt','h1','h2','h3','h5','h8','h9')):return DK
    return MT
put(P,lambda k:TE if 'side-frame' in k else OR if k=='feed-connector' else GR if 'guide' in k or 'gate' in k else BL)
put(H,hc);put(K,lambda k:RD if k.startswith('gone') else DK if k.startswith('wheel') else YE if 'motor' in k else MT)
old=draw.info;draw.info=lambda k:('',C[k]) if k in C else old(k)
p=lambda s:['@'+k for k in H if k.startswith(s)]
rail=['@rail L','@rail R','@cross','@motor drive','@small'];wheels=[k for k in C if k.startswith('@wheel')];gone=[k for k in C if k.startswith('@gone')]
HUB=p('hub L')+p('hub R')
late=set(p('rail scr')+p('guide rail scr')+HUB)
mod=['@'+k for k in P]+[k for k in ('@'+q for q in H) if k not in late]
L=(-1,-.95,.75)
S=[]
def st(title,base,new,cam,note,parts,**k):S.append(dict(title=title,base=base,new=new,cam=cam,note=note,parts=parts,**k))
X=lambda d:(d,0,0);Y=lambda d:(0,d,0);Z=lambda d:(0,0,d)
st('Strip the Starter Bot',rail+wheels,[(gone,Z(0))],L,'Red parts come off: the whole intake with its short channels on top of the rails, the 264 mm roller shaft, and the shooter with both uprights and the ramp sheets. The rails and both cross channels stay.',[])
st('Wheels off, then measure the gap',rail,[([k for k in wheels if k.endswith('L')],Y(-170)),([k for k in wheels if k.endswith('R')],Y(170))],L,'Measure between the inner faces of the rails at the front, middle and back. Standoff length = (gap minus 204) / 2, then about 0.1 less. A 264.0 gap gives 30.0.',[(4,'Wheel (comes off)','@wheel 0L')],gap=1)
fr=['@side-frame-left'];s=p('rail standoff L');hs=p('hub standoff L')
st('Standoffs on both side frames',fr,[(s+hs,Y(-45)),(p('standoff scr L')+p('hub scr L'),Y(60))],(-.75,-1,.45),'Do this before step @Left frame@. All screws go in from the inside. Countersink the 4 hub holes on the inside face so the M3 heads sit flush. The box covers some of them.',
  [(12,'M4 round standoff, 6 mm OD, length from F2','@rail standoff L0'),(12,'M4 x 12','@standoff scr L0'),(8,'M3 standoff, 15 mm (for the hubs)','@hub standoff L0'),(8,'M3 x 10 countersunk','@hub scr L0')],other='One side shown')
st('Find the rail holes',['@rail L'],[],(.35,1,.35),'Use the 4 mm holes in the inner face. Measure from the front end of the rail to the middle of the hole; the first hole is 8 mm in. Mark the same holes on both rails.',[],dots=1)
st('Lower the Transfer in',rail,[(mod,Z(170))],L,'Two people. Keep it level and go straight down over the flat cross channel. Keep wires and belts clear. If it binds, stop and do not force it: the standoffs may be too long.',[(1,'Transfer, steps @8 M4 nuts into the left@ to @Connector on@','MOD')])
on=rail+mod
st('Screw the side frames to the rails',on,[(p('rail scr L'),Y(-75))],(-.6,-1,.35),'Put each screw in by hand from inside the rail. The key reaches it through the matching hole in the outer face. Start all 12, 6 on each side, before you tighten any. The picture shows them outside the rail so you can see them.',[(12,'M4 x 8','@rail scr L0')])
on=on+p('rail scr')
st('Screw the front guides to the rails',on,[(p('guide rail scr L'),Y(-75))],(-1,-.8,.35),'Same way as F6, 4 on each side. The nuts are already in the guides. Now tighten everything, frames first.',[(8,'M4 x 14','@guide rail scr L0'),(8,'M4 nut, already in the guides','@guide nut L0')])
on=on+p('guide rail scr')
st('Hubs, then the wheels',on,[(p('hub R')[:1],Y(90)),(p('hub L')[:1],Y(-90))],(-.8,1,.5),'Control Hub on the right, Expansion Hub on the left, USB side up. Both hubs have the same 128 x 88 mm holes. Put the wheels back last.',[(2,'REV hub','@hub R'),(8,'M3 x 14 + washer','@hub scr R0'),(4,'Wheel','@wheel 0L')],final=wheels)
for q_ in S:q_['note']=draw.fill(q_['note']);q_['parts']=[(n_,draw.fill(l_),k_) for n_,l_,k_ in q_['parts']]
TB={1:['Where to measure',('Rail inner face','to inner face'),('CAD gap','264.0 mm'),('Standoff','30.0 mm')],3:['From the rail front|Height above floor',('Guide: 16, 32','36 and 68'),('Frame: 200, 352','36 and 68'),('Frame: 248','36 only'),('Frame: 264','68 only')]}
def draw_all(sel):
    for i in sel:
        s=S[i];fin=[(k,(0,0,0),True,0) for k in s['base']];it=[(k,(0,0,0),k in gone,0) for k in s['base']];ar=[]
        for g,pull in s['new']:
            it+=[(k,pull,True,0) for k in g]
            if i==0:continue
            fin+=[(k,(0,0,0),True,0) for k in g];d=np.array(pull,float);n=d/np.linalg.norm(d)
            sm=all(max(draw.pd(k)[3]-draw.pd(k)[2])<70 for k in g);cl=[[k] for k in g] if sm else [g]
            if i in(5,6):cl=[[k] for k in g]
            for q in cl:
                lo=np.min([draw.pd(k)[2] for k in q],0);hi=np.max([draw.pd(k)[3] for k in q],0);c=(lo+hi)/2;h=abs(n)@(hi-lo)/2
                a,b=c+d-n*h,c+n*h*(1 if h<np.linalg.norm(d)/2 else 0)
                if i==0:a,b=b,a          # this one comes off
                if i==1:a,b=c+n*h*.4,c+d-n*h
                if i!=1 and (b-a)@(a-b)>-64:a,b=c+d,c+d*.25
                if i==4:
                    for y in(-114,110):ar.append(((-245,y,140),(-245,y,50)))
                    continue
                ar.append((a,b))
        if s.get('dots'):
            for k in('rail scr L','guide rail scr L'):
                for q in p(k):
                    v=B[q][0];c=(v.min(0)+v.max(0))/2;import trimesh
                    m=trimesh.creation.cylinder(4.5,segment=[[c[0],-134,c[2]],[c[0],-131,c[2]]]);n_='dot'+q;B[n_]=(m.vertices,m.faces);C[n_]=OR if q.startswith('@guide') else TE
                    it.append((n_,(0,0,0),True,0))
        if s.get('gap'):ar+=[((x,-2,41),(x,y,41)) for x in(-280,-110,60) for y in(-134,130)]
        shot(it,s['cam'],(1800,1180),ar).save(f'gd/img/rf{i+1}.jpg',quality=90)
        if i==0:fin=[(k,(0,0,0),True,0) for k in rail+wheels]
        if i==1:fin=[(k,(0,0,0),True,0) for k in rail]
        if s.get('final'):fin+=[(k,(0,0,0),True,0) for k in s['final']]+[(k,(0,0,0),True,0) for k in HUB]
        if not s.get('dots'):shot(fin,s['cam'],(700,520)).save(f'gd/img/rfd{i+1}.jpg',quality=88)
    if 7 in sel:shot([(k,(0,0,0),True,0) for k in on+HUB+wheels],L,(1800,1180)).save('gd/img/hero_frame.jpg',quality=90)
    for s in S:
        for _,l,k in s['parts']:
            if k=='MOD':shot([(q,(0,0,0),True,0) for q in mod],L,(360,300)).save('gd/img/t_MOD.png')
            else:trim(shot([(k,(0,0,0),True,0)],(-.8,-1,.6),(360,300))).save(tn(k))
def tn(k):return 'gd/img/t_'+k.replace('@','F_').replace(' ','_')+'.png'
if __name__=='__main__':draw_all([int(x)-1 for x in sys.argv[1:]] or range(len(S)))
