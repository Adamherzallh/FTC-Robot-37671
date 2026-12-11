import pickle,numpy as np
A,B,PL=pickle.load(open('gd/m2.pkl','rb'))
AN=list(A);R=lambda a,b:list(range(a,b+1))
def a(*k):
    o=[]
    for i in k:
        if isinstance(i,(list,range)):o+=a(*i)
        elif isinstance(i,str):o+=[n for n in AN if n.startswith(i)]
        else:o.append(AN[i])
    return o
def b(*k):
    o=[]
    for i in k:o+=[n for n in B if n==i or(i.endswith('*') and n.startswith(i[:-1]))]
    assert o,k;return o
X=lambda d:(d,0,0);Y=lambda d:(0,d,0);Z=lambda d:(0,0,d)
n=np.array([0,.342,.94]);N=lambda d:tuple(n*d)
m=(-1,-.75,.55);p=(1,-.75,.55);q=(-1,.9,.5)
U=np.array([0,55.0,129]);U/=np.linalg.norm(U)
S=[]
import copy
def st(part,title,base,new,cam,note='',**k):S.append(dict(part=part,title=title,base=copy.deepcopy(base),new=copy.deepcopy(new),cam=cam,note=note,**k))
W=a(42);BO=a(43)
rad=lambda k,d:(0,)+tuple(d*q/np.hypot(*c_) for q in c_) if (c_:=np.mean([A[k][0].min(0)[1:],A[k][0].max(0)[1:]],0)) is not None else 0
st('A','4 M3 nuts into the hood body',BO,[([k],rad(k,45)) for k in a('joint insert')],(-1,-.2,.9),'Slide each nut into its slot from the curved outer edge until the screw hole lines up.')
st('A','6 M3 nuts into the hood wall',W,[(a('case insert'),X(35))],(1,-.75,.55),'Press them into the six-sided pockets on the inside face. These hold the gear case.')
wall=W+a('case insert');body=BO+a('joint insert')
st('A','Bearings and gear pins into the wall',wall,[(a(44,54),X(-30)),(a(45,55),X(35)),(a(62,68),X(-60)),(a(63,69),X(-30))],m,'One bearing from each side, flanges facing out. Press each pin in 7.8 mm, then slide its 0.7 shim on.')
wall+=a(44,54,45,55,62,68,63,69)
st('A','Bearings into the body',body,[(a(46,56),X(-35)),(a(47,57),X(35))],p,'Two from the inside, two from the outside. They snap in.')
body+=a(46,56,47,57)
st('A','Screw the wall to the body',body,[(wall,X(-60)),(a([48,49,50,51]),X(-110))],m)
H=wall+body+a([48,49,50,51])
st('A','Small top wheel and its shaft',H,[(a(53),tuple(U*95)),(a(52),X(130)),(a(59),X(155))],p,'Drop the wheel in from the outside of the hood, hold it, then push the shaft through. Clip on the right end.')
H+=a(53,52,59)
st('A','Small 14T gear',H,[(a(41),X(-40)),(a(58),X(-65))],m,'Clip goes on last.')
H+=a(41,58)
st('A','Bearings into the two 33T gears',a(39,40),[(a(61,67),X(-25)),(a(60,66),X(25))],m,'One bearing in each side of each gear.')
st('A','33T gears onto the pins',H,[(a(39,60,61,40,66,67),X(-45)),(a(64,70),X(-70)),(a(65,71),X(-90))],m,'Gear, 0.4 shim, then clip. Both gears must spin freely.')
H+=a(39,60,61,40,66,67,64,70,65,71)
st('A','Build the flywheel',a(7),[(a(6),X(-40)),(a(9),X(-130)),(a(8),X(45))],p,'Wheel bolts are not in the CAD. Their heads have only 1.5 mm to the hood on each side, so check that first.')
fw=a(6,7,8,9)
st('A','Flywheel into the hood, then the shaft',H,[(fw+a(13),(0,-150,-60)),(a(5),X(190))],(1,-1,.5),'Flywheel and 1.5 spacer in from the open side. Push the long shaft through. Long end sticks out on the gear side.')
H+=fw+a(13,5)
st('A','Big 42T gear',H,[(a(4),X(-60))],m,'Slides onto the shaft and meshes with the lower 33T gear.')
H+=a(4)
st('A','Gear case',H,[(a('Gear case'),X(-50)),(a('case screw'),X(-95))],m,'The two pins slide into the case. Spin the flywheel: the small wheel must turn the other way.')
H+=a('Gear case','case screw')
st('A','8.4 spacer',H,[(a(12),X(-50))],m,'Goes through the hole in the case.')
H+=a(12)
P=a(2)
st('A','Left plate: guide pin, 4 dowels and feed bearing',P,[(a(83),X(45)),(a('dowel L'),X(-45)),(a('pin ring'),X(-30)),(a(30),X(-60))],m,'The cut plate is 4 mm. Glue the dowels flush with the inside face, so 2 mm sticks out on the channel side. Glue the 8 mm ring and the pin.',twin=p)
P+=a(83,30)+a('dowel L','pin ring')
st('A','Left plate onto the long channel',P,[(a(0),X(-60))],m,'The dowels go into the channel holes.')
P+=a(0)
st('A','Motor',P,[(a(33,35),X(60)),(a(34),X(110)),(a(88,89,90,91),X(-50))],m,'Slide the printed sleeve over the back of the motor.',twin=p)
P+=a(33,35,34,88,89,90,91)
st('A','Two long standoffs',P,[(a(81,82),X(60)),(a(84,86),X(-50))],q,'The M5 x 10 and its washer go on the standoff away from the motor.')
P+=a(81,82,84,86)
st('A','Left side onto the hood',H,[(P,X(-110)),(a(19),X(-160))],m,'The guide pin goes into the curved groove in the hood. Then press the shaft bearing in from outside.')
H+=P+a(19)
fs=a(25,22,23,26)
st('A','Feed wheels and their shaft',H,[(fs,X(90)),(a(21),X(220))],p,'Order from the left: 54.9 spacer, two wheels, 35.5 spacer.')
H+=fs+a(21)
st('A','Feed backstop',H,[(a(80),X(90))],(1,-.5,.35),'Its hooks click into the left plate.')
H+=a(80)
st('A','Servo into its block',a(79),[(a(78),X(60)),(a([95,96,97,98]),X(95)),(a(73),X(-40))],p,'Set the servo to the middle of its travel before the hub goes on.')
sv=a(79,78,73)+a([95,96,97,98]);Q=a(1)
st('A','Servo block onto the short channel',Q,[(sv,N(60)),(a(92,93,94),N(-26))],(1,-.8,.25),'Screws go up from inside the channel. Use a short hex key.')
Q+=sv+a(92,93,94)
st('A','Right plate',Q,[(a('dowel R'),X(-95)),(a(3),X(-50))],m,'Press the 4 dowels flush into the 3 mm plate, then put them into the channel holes. Do this after the servo block.')
Q+=a(3)+a('dowel R')
st('A','Servo gear and feed bearing',Q,[(a('feed shim'),X(30)),(a(31),X(55)),(a(72),X(-35)),(a([74,75,76,77]),X(-60))],m,'Also press the feed bearing in from the outside, with the 14 x 20 x 1 shim under its flange.',twin=p)
Q+=a(31,72)+a('feed shim')+a([74,75,76,77])
st('A','Right side on',H,[(a(14),X(40)),(Q,X(120))],p,'4.5 spacer first. Turn the hood until its teeth mesh with the servo gear.')
H+=a(14)+Q
st('A','Lock the right side',H,[(a(20),X(40)),(a(85,87),X(70)),(a(16,28),X(80))],p,'Stop here: the chains go on last. To test the shooter alone, do steps @Motor chain@ and @Feed chain@ now, then take them off again before step @Shooter onto@.')
H+=a(20,85,87,16,28)
# ---- Transfer
T='B'
ti=lambda *i:b(*[f'ti{j}' for j in i])
st(T,'8 M4 nuts into the left box',b('ml'),[(ti(1),Y(34)),(ti(0,6,7),Y(-34)),(b('bnL2','bnL3'),Z(45)),(b('bnL0','bnL1'),Z(-45))],(.75,.9,.5),'Slide each nut in until the screw hole lines up. 4 hold the connector, 4 hold the side frame. Do it now: you cannot reach them later.')
st(T,'8 M4 nuts into the right box',b('mr'),[(ti(2),Y(-34)),(ti(3,4,5),Y(34)),(b('bnR2','bnR3'),Z(45)),(b('bnR0','bnR1'),Z(-45))],(.75,-.9,.5),'Same as the left box.')
st(T,'10 M4 nuts into the connector',b('con'),[(b('ri0','ri1','ri2','ri3','ri4'),Y(-40)),(b('ri5','ri6','ri7','ri8','ri9'),Y(40))],(-.75,-.9,.7),'5 in each rail, from the outside. These hold the shooter.')
for s,pl,fr,ml,tt,d,mot,pul,sc,mt,c1,c2,nm in(('L','pl','fl','ml',ti(0,1,6,7),1,'h180','h181','mL*','mtL',(-.7,1,.5),(-.7,-1,.4),'Left'),('R','pr','fr','mr',ti(2,3,4,5),-1,'h69','h133','mR*','mtR',(-.7,-1,.5),(-.7,1,.4),'Right')):
    PP=b(pl)+b(f'rs{s}*',f'rc{s}*',f'hs{s}*',f'hc{s}*');ks=('40','212','165','73','13');bg=b(*[f'brg{s}{k}' for k in ks])
    so=b(f'so{s}*');ot=b(f'po{s}*')+(b('gso') if s=='R' else [])
    st(T,nm+' frame: 5 bearings and '+('5' if s=='L' else '6')+' standoffs',PP,[(bg,Y(-d*35)),(so,Y(d*45)),(ot,Y(-d*50))],c2,'Start with the frame from step F3. Bearing flanges on the outside. '+('Long standoffs at the back, two short ones in the middle.' if s=='L' else 'Three 53 mm standoffs are for the servo gate. No gate: use 56 mm for the upper two and leave out the third.'),twin=c1)
    PP+=bg+so+ot
    if s=='R':
        G=b('gplate');gu=b('gblock','gbs*','gservo')
        st(T,'Servo gate on its plate',G,[(b('gblock'),Y(45)),(b('gservo'),Y(110)),(b('gbs*'),Y(-30)),(b('ghub'),Y(-60))],(-.8,-1,.45),'Servo into the block, block onto the plate, then the hub. Do not fit the finger yet.',twin=(-.8,1,.45))
        st(T,'Gate onto the right frame',PP,[(G+gu+b('ghub'),Y(-75)),(b('gsi'),Y(-130))],c1,'Only the third standoff gets its screw now. The other two are clamped by the long arm screws in step @Right box@.')
        PP+=G+gu+b('ghub','gsi')
    st(T,nm+' front guide',PP,[(b(f'gn{s}0',f'gn{s}1'),X(-35)),(b(f'gn{s}2',f'gn{s}3'),X(35)),(b(fr),Y(0)),(b(f'fx{s}*'),Y(-d*40)),(b(f'fn{s}*'),Y(d*30))],c2,'First put the 4 rail nuts in the guide. Then 2 screws from the outside, with a washer under each head and a nut behind. They sit close to the edge of the wood: do not overtighten.',twin=c1)
    PP+=b(f'gn{s}*',fr,f'fx{s}*',f'fn{s}*')
    fin=[(b('gfinger'),Y(-100)),(b('gfs*'),Y(-135))] if s=='R' else []
    st(T,nm+' box',PP,[(b(ml)+tt+b(f'bn{s}*'),Y(0)),(b(f'bx{s}*'),Y(-d*45)),(b(f'ar{s}*'),Y(d*70))]+fin,c1,('The finger goes on last. Set the servo to closed and the finger level, then screw it to the hub. ' if s=='R' else "The front guide's thin flange sits under the box. ")+'Use low button heads on the two middle arm screws: a ball passes 3 mm away.',twin=c2)
    PP+=b(ml)+tt+b(f'bn{s}*',f'bx{s}*',f'ar{s}*')+(b('gfinger','gfs*') if s=='R' else [])
    st(T,nm+' motor',PP,[(b(mt),Y(d*55)),(b(mot),Y(d*(150 if s=='L' else 120))),(b(sc),Y(-d*30)),(b(f'ms{s}*'),Y(-d*55)),(b(pul),Y(-d*85))],(.95,-.75,.4) if s=='L' else c2,'Motor onto its goBILDA mount first (M4 x 8), then the mount onto the frame (M4 x 12), then the pulley.',twin=c1)
    PP+=b(mt,mot,sc,f'ms{s}*',pul)
    if s=='L':LL=PP
    else:RR=PP
SH5={'1':b('h40','h182','sp40_0','h200','h27','h58','h199','sp40_1','h230'),'2':b('h212','h12','sp212_0','h206','h87','sp212_1','h91'),'3':b('h165','h226','sp165_0','h228','h95','sp165_1'),'4':b('h73','sp73_0','h20','sp73_1'),'5':b('h13','sp13_0')}
st(T,'Build the 5 shafts',[],[],None,'',shafts=1)
al=sum(SH5.values(),[])
st(T,'Shafts into the left half',LL,[(al+b('belt70b','belt80'),Y(170))],(-.8,1,.55),'Lay the left half flat. The 2-3 belt goes on first; the intake belt hangs loose on shaft 1.')
LL=LL+al+b('belt70b','belt80')
st(T,'Right half on',LL,[(b('belt70a'),Y(110)),(b('h99','h25'),Y(235)),(RR,Y(260))],(-.8,1,.5),'Put the 1-2 belt on first. Hold both loose 36T gears against the right frame so shafts 4 and 5 slide through them: they cannot pass the gate.')
LL+=b('belt70a','h99','h25')+RR
st(T,'Left outside belt',LL,[(b('h7'),Y(-40)),(b('belt85'),Y(-70))],(.5,-1,.35),'')
LL+=b('h7','belt85')
it=b('h219','h77','h32','h109','h122','h1','h204','h105','isp*','star*','tube*')
st(T,'Intake shaft and its belts',LL,[(it,(-60,0,130)),(b('h150'),Y(300)),(b('ibL'),Y(-60)),(b('ibR'),Y(60)),(b('belt120'),Y(95))],(-1,-.8,.6),'Hook the loose belt on the left pulley and the long belt on the right one. Hold the rollers between the guides, push the shaft through, then put a flanged bearing in each guide from the rail side.',twin=(-1,.8,.6))
LL+=it+b('h150','ibL','ibR','belt120')
st(T,'Connector on top',LL,[(b('con','ri*'),Z(70)),(b('cs*'),Z(125))],(-1,-.8,.6),'Do this before the shooter goes on. You cannot reach these 8 screws afterwards.')
LL+=b('con','ri*','cs*')
C='C'
st(C,'Shooter onto the connector',('B',LL),[(('A',H),Z(130)),(b('ss*'),Z(60))],(-1,-.8,.5),'',join=1)
H2=a(11,36,17,37,38);H3=a(10,24,18,29,32,15,27)
st(C,'Motor chain (56 links)',H,[(a(11,36),X(-35)),(a(17,37,38),X(-75))],m,'Chain goes onto both sprockets first, then slide everything on together.')
st(C,'Feed chain (32 links) and the last 2 clips',H+H2,[(a(10,24),X(-35)),(a(18,29,32),X(-80)),(a(15,27),X(-110))],m,'')
H+=H2+H3
st(C,'Done',('B',LL+b('ss*')),[(('A',H),Z(0))],(-1,-.8,.45),'',join=1,final=1)

import re
def no(t):
    k=[i+1 for i,q in enumerate(S) if q['title'].startswith(t)];assert len(k)==1,(t,k);return k[0]
fill=lambda x:re.sub('@([^@]+)@',lambda m_:str(no(m_.group(1))),x)
for q_ in S:q_['note']=fill(q_['note'])
seen={}
for i,s_ in enumerate(S):
    if s_.get('shafts'):
        for k in sum(SH5.values(),[]):seen.setdefault(k,i)
        s_['fresh']=[];continue
    nb=s_['base'][1] if isinstance(s_['base'],tuple) else s_['base']
    s_['fresh']=[k for k in nb if k not in seen]
    s_['old']={k:seen[k] for g,_ in s_['new'] for k in(g[1] if isinstance(g,tuple) else g) if k in seen}
    for k in list(nb)+[k for g,_ in s_['new'] for k in(g[1] if isinstance(g,tuple) else g)]:seen.setdefault(k,i)
