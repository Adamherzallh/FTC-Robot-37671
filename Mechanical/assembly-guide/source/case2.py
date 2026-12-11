exec(open('sweep.py').read().split('bad=set()')[0])
import math
c=man(AN[60])[2].mean(0);ang=math.atan2(c[2],c[1])-math.atan2(52.78,19.73);print(math.degrees(ang))
gs=[man(n) for n in AN if n.startswith('Gear ') and 'case' not in n]
R=np.array([[1,0,0],[0,math.cos(ang),-math.sin(ang)],[0,math.sin(ang),math.cos(ang)]])
for n in AN:
    if n.startswith(('Gear case','case screw','case insert')):A[n]=(np.array(A[n][0])@R.T,np.array(A[n][1]))
Ms.clear();m=man('Gear case (printed)')[0];print([round((m^q[0]).volume(),1) for q in gs])
w=man(AN[42])[0];print([round((man(f'case insert {k}')[0]^w).volume()) for k in range(6)])
pickle.dump((A,B,PL),open('gd/m.pkl','wb'))
