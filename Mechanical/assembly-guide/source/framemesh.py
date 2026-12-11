"""Collects the meshes frame.py draws: run after starter-bot-mount/build.py and the clash check (new.pkl, our.pkl)."""
import pickle,trimesh,numpy as np
P,H,_=pickle.load(open('sb/new.pkl','rb'));K=pickle.load(open('sb/our.pkl','rb'));hv,hf=pickle.load(open('hubmesh.pkl','rb'))
a=lambda m:(np.array(m.vertices),np.array(m.faces))
H={k:m for k,m in H.items() if not k.startswith('S:')}
# REV hub model: 103 along x, 29.5 along y, 143 along z
for t in'LR':
    lo,hi=H['hub '+t].bounds;c=(lo+hi)/2;s=-1 if t=='L' else 1
    R=np.array([[0,0,s],[0,s,0],[-1,0,0]],float)      # x=hub length, y=outward, z=hub width
    v=hv@R.T
    if np.linalg.det(R)<0:print('mirror!',t)
    v+=c-(v.min(0)+v.max(0))/2;H['hub '+t]=trimesh.Trimesh(v,hf,process=False)
CH={}
def add(n,v,f):
    q=CH.setdefault(n,[[],[],0]);q[0].append(np.array(v));q[1].append(np.array(f)+q[2]);q[2]+=len(v)
shooter=range(863,929);bat=list(range(852,863))+[929]
for i,t,n,lo,hi,v,f in K:
    side='L' if (lo[1]+hi[1])/2<0 else 'R'
    if i in bat or t in('Hardware','Zip Ties'):continue
    if t.startswith('1120-0015'):add('rail '+side,v,f)
    elif t.startswith('1121-0010'):add('cross',v,f)
    elif t.startswith(('3625','2110')):add(f"wheel {0 if lo[0]<-100 else 1}{side}",v,f)
    elif t.startswith('5203-2402-0019') and i<200:add('motor drive',v,f)
    elif t.startswith(('1222','2320','1611-0514-0006','1611-0514-0008')) or i in(2,3,4,5,10,11):add('small',v,f)
    elif i in shooter or t.startswith(('1117','1501')):add('gone shooter',v,f)
    else:add('gone intake',v,f)
CH={k:(np.concatenate(a_),np.concatenate(b_)) for k,(a_,b_,_) in CH.items()}
r=CH['rail L'][0];print({k:(v[0].min(0).round(),v[0].max(0).round()) for k,v in CH.items()})
pickle.dump(({k:a(m) for k,m in P.items()},{k:a(m) for k,m in H.items()},CH),open('fr.pkl','wb'))
