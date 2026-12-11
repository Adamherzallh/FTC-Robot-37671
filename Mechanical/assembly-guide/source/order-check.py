import pickle,numpy as np,trimesh,manifold3d as mf
A,B,PL=pickle.load(open('gd/m2.pkl','rb'))
C={}
def M(k):
    if k not in C:
        v,f=B[k];m=trimesh.Trimesh(v,f);m.merge_vertices()
        if m.volume<0:m.invert()
        q=mf.Manifold(mf.Mesh(np.asarray(m.vertices,np.float32),np.asarray(m.faces,np.uint32)))
        if q.status()!=mf.Error.NoError or q.is_empty():q=mf.Manifold.hull_points(np.asarray(m.vertices,np.float32));print('hull',k)
        C[k]=q
    return C[k]
g=lambda *p:[k for k in B if any(k==q or(q[-1]=='*' and k.startswith(q[:-1])) for q in p)]
def sw(name,mv,fx,d,far=160,step=3):
    d=np.array(d,float);worst={}
    for t in np.arange(0,far,step):
        for a in mv:
            q=M(a).translate(tuple(d*t));b=np.array(q.bounding_box())
            for c in fx:
                e=np.array(M(c).bounding_box())
                if (b[:3]>e[3:]-.02).any() or (e[:3]>b[3:]-.02).any():continue
                v=(q^M(c)).volume()
                if v>1:worst[(a,c)]=max(worst.get((a,c),(0,0)),(round(v),float(t)))
    print(name,worst or 'clear',flush=True)
st=lambda s:g('p'+s.lower(),f'brg{s}*',f'so{s}*',f'po{s}*',f'rs{s}*',f'rc{s}*',f'hs{s}*',f'hc{s}*')
gu=g('gplate','gblock','gbs*','gservo')
sw('box L onto frame+guide',g('ml','ti0','ti1','ti6','ti7','bnL*'),st('L')+g('fl','gnL*','fxL*','fnL*'),(0,1,0))
sw('box R onto frame+guide+gate plate,hub',g('mr','ti2','ti3','ti4','ti5','bnR*'),st('R')+g('fr','gnR*','fxR*','fnR*')+gu+g('ghub','gsi'),(0,-1,0))
sw('box R with finger on',g('mr'),g('gfinger','gfs*'),(0,-1,0))
sw('finger after box',g('gfinger','gfs*'),g('mr','arR*','gsi')+st('R')+gu,(0,-1,0))
sw('gate unit onto standoffs',gu+g('ghub'),st('R'),(0,-1,0))
sw('motor L',g('h180','mtL','mL*'),st('L')+g('ml','bxL*','arL*','fl'),(0,1,0))
sw('motor R',g('h69','mtR','mR*'),st('R')+g('mr','bxR*','arR*','fr','fnR*')+gu+g('ghub','gfinger','gsi'),(0,-1,0))
sw('servo out of block',g('gservo'),g('gblock','gplate'),(0,1,0),60)
left=st('L')+g('ml','fl','mL*','mtL','h180','arL*','h181')+sum([g(k) for k in('h40','h182','sp40_0','h200','h27','h58','h199','sp40_1','h230','h212','h12','sp212_0','h206','h87','sp212_1','h91','h165','h226','sp165_0','h228','h95','sp165_1','h73','sp73_0','h20','sp73_1','h13','sp13_0','h25','belt70b')],[])
sw('right half on',st('R')+g('mr','fr','arR*','mR*','mtR','h69','gfinger','gservo','gblock','gplate','h99'),left,(0,1,0),240,4)
