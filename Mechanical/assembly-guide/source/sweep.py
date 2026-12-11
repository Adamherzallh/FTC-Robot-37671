from steps import *
import trimesh,manifold3d as mf
Ms={}
def man(n):
    if n not in Ms:
        v,f=(A if n in A else B)[n];M=mf.Manifold(mf.Mesh(np.asarray(v,np.float32),np.asarray(f,np.uint32)))
        Ms[n]=(M,M.status()==mf.Error.NoError,np.array([np.min(v,0),np.max(v,0)]))
    return Ms[n]
bad=set()
for i,s in enumerate(S):
    if s.get('join') or s.get('shafts'):continue
    placed=list(s['base']);rep={}
    for grp,pull in s['new']:
        pull=np.array(pull)
        for n in grp:
            M,ok,bb=man(n)
            if not ok:bad.add(n);continue
            for o in placed:
                O,k2,b2=man(o)
                if not k2:bad.add(o);continue
                for t in (0,.04,.1,.2,.35,.5,.7,.9):
                    d=pull*t
                    if (bb[1]+d<b2[0]).any() or (bb[0]+d>b2[1]).any():continue
                    v=(M.translate(tuple(d))^O).volume()
                    if v>3:rep.setdefault((n[:26],o[:26]),[]).append((t,round(v)))
        placed+=grp
    print(f"== {i+1} {s['part']} {s['title']}")
    for k,v in sorted(rep.items(),key=lambda q:-max(x[1] for x in q[1]))[:14]:print('   ',k,v)
print('not manifold',bad)
