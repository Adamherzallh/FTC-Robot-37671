from draw import *
import subprocess,html,framepages
from collections import Counter
OUT='C:/Users/Adamh/OneDrive/Desktop/FTC-Robot/Mechanical/assembly-guide/';os.makedirs(OUT,exist_ok=True)
IMG='file:///'+os.path.abspath('gd/img').replace('\\','/')+'/'
E=html.escape;rows=[]
for n in '12345':
    ks=sorted(SH5[n],key=lambda k:(0 if 'shaft' in info(k)[0] else 1,np.array(B[k][0])[:,1].mean()))
    trim(shot([(k,(0,0,0),True,0) for k in ks],(1,-.45,.35),(1500,420))).save(f'gd/img/shaft{n}.png')
    o=[];last=None
    for k in ks[1:]:
        l=info(k)[0].replace(' wheel','')
        if o and o[-1][0]==l:o[-1][1]+=1
        else:o.append([l,1])
    ex={'4':' &rarr; leave 36T gear off','5':' &rarr; leave 36T gear off'}.get(n,'')
    rows.append(f'<div class=sh><b>{n}</b><img src="{IMG}shaft{n}.png"><p>'+' &rarr; '.join(E((f"{c}x " if c>1 else '')+l) for l,c in o)+ex+'</p></div>')
pg=[]
PN={'A':'Part 1: Shooter','B':'Part 2: Transfer','C':'Part 3: Put them together'}
def chip(s,q=''):return f'<header><i>{q}</i><h2>{E(s)}</h2></header>'
N=len(S);pg.append(f'<section class=cover><h1>Shooter v6 + Transfer</h1><p>Picture build guide. {N-1} steps, plus F1 to F8 for the robot frame. Grey parts are already on, coloured parts are new.</p><img src="{IMG}s{N}.jpg"></section>')
pg.append('''<section class=read><header><h2>Before you start</h2></header><div class=cols><div><h3>Check these first</h3><ol>
<li><b>Channel flange holes.</b> The connector bolts through the bottom flange of both U-channels, at holes 4, 6, 14, 18 and 21 counted from the flywheel end. The CAD does not show those holes. Hold the printed connector against your channels.</li>
<li><b>Flywheel bolts.</b> There is only 1.5 mm between the wheels and the hood on each side. Bolt heads must sit lower than that.</li>
<li><b>Nuts first.</b> All printed parts use captive nuts: 10 plain M3 and 34 M4 (7 mm across, 5 mm thick). Put them in before you join the parts.</li>
<li><b>Guide screws.</b> M4 x 16 for the front guides is worked out from the thickness. Test one before you do all four. With a 0.8 mm washer it ends about 1 mm short of the far side of the nut: if the locknut does not grip, use M4 x 18.</li>
<li><b>Cut lengths.</b> Dry-fit each shaft before cutting the last groove. Transfer spacers and screws marked "about" come from the drawing, not from a real build.</li></ol></div>
<div><h3>How to read the pages</h3><ul><li>Left and right are the robot's own: stand behind it and face the same way as the intake.</li><li>"Left" is the motor and gear side of the shooter.</li><li>Every bearing flange faces outward unless the picture shows otherwise.</li><li>Use threadlocker on motor and servo screws.</li></ul>
<h3>Putting it in the robot?</h3><ul><li>Do steps F1 to F3 ("Into the robot frame", after step {CON}) before you start step {LF}. Part 2 uses those side frames.</li></ul>
<h3>If you printed the shooter side plates</h3><ul><li>Leave out the 8 dowels, the pin ring and the 14 x 20 x 1 shim. The printed plates have pegs and a boss instead.</li></ul>
<h3>Tools</h3><ul><li>Hex keys: 2, 2.5, 3, 4 mm, including one short 3 mm key</li><li>Glue for the dowels, the guide pin and its ring</li><li>E-clip pliers, small vice for the pins</li></ul></div></div></section>'''.replace('{CON}',str(no('Connector on'))).replace('{LF}',str(no('Left frame'))))
lastp=None
for i,s in enumerate(S):
    if s.get('final'):continue
    if s['part']!=lastp:
        if s['part']=='C':pg+=framepages.pages(IMG)
        lastp=s['part']
        a0=[j for j,q in enumerate(S) if q['part']==lastp];hero=f's{N}.jpg' if lastp=='C' else f'hero{lastp}.jpg'
        pg.append(f'<section class=cover><h1>{PN[lastp]}</h1><p>Steps {a0[0]+1} to {a0[-1]+(0 if lastp=="C" else 1)}</p><img src="{IMG}{hero}"></section>')
    h=chip(s['title'],i+1)
    if s.get('shafts'):pg.append(f'<section>{h}<div class=shs>{"".join(rows)}</div><footer>Left side of the robot is on the left. Order is left to right. Spacers are cut from tube; trim them to fit.</footer></section>');continue
    c=Counter();th={}
    for k in s['fresh']:
        l=info(k)[0]
        if l:c[l]+=1;th[l]=thumb(k)
    for g,_ in s['new']:
        gg=names(g)
        if len(gg)>30:
            l={'Left side onto the hood':'Left side from step 18','Right side on':'Right side from step 25','Right half on':f"Right half from step {no('Right motor')}",'Shafts into the left half':None,'Shooter onto the connector':'Shooter from step 27','Gate onto the right frame':None}.get(s['title'],0)
            if l:c[l]+=1;continue
        if s['title']=='Right side on' and len(gg)>5:c['Right side from step 25']+=1;continue
        if s['title']=='Left side onto the hood' and len(gg)>5:c['Left side from step 18']+=1;continue
        if s['title']=='Right half on' and len(gg)>5:c[f"Right half from step {no('Right motor')}"]+=1;continue
        if s['title'].startswith('Screw the wall') and len(gg)>5:c['Hood wall from step 3']+=1;continue
        if s['title'].startswith('Shafts into'):
            c[f"Shafts 1 to 5 from step {no('Build the 5')}"]+=1;gg=[k for k in gg if k.startswith('belt')]
        if s['title'].startswith('Servo block onto') and len(gg)>5:c['Servo unit from step 22']+=1;continue
        if s['title'].startswith('Flywheel into') and len(gg)>2:c['Flywheel from step 10']+=1;gg=gg[-1:]
        if s['title'].startswith('Gate onto') and len(gg)>2:c[f"Gate from step {no('Servo gate')}"]+=1;continue
        if s['title'].startswith('33T') and len(gg)>4:c['33T gears from step 8']+=2;continue
        for k in gg:
            l=info(k)[0]
            if l is None:continue
            if k in s['old']:
                if 'insert' in k or k[:2] in('ti','ri','bn','gn','dowel'):continue
                l+=f" from step {s['old'][k]+1}"
            c[l]+=1;th[l]=thumb(k)
    for l in c:
        if l.startswith('Intake spacer'):pass
    bx=''.join(f'<div>{f"<img src={chr(34)}{IMG}{os.path.basename(th[l])}{chr(34)}>" if l in th else "<s></s>"}<b>{n}x</b><span>{E(l)}</span></div>' for l,n in c.items())
    dn=' dense' if len(c)>8 else ''
    note=s['note']
    if s['title'].startswith('Shooter onto'):note='Check the flange holes first. Use an L-key from the open side of the channel. On the left, one screw sits under the shaft: use a hex-head M4 and a spanner.'
    pg.append(f'<section>{h}<div class="box{dn}">{bx}</div><img class=main src="{IMG}s{i+1}.jpg"><figure><img src="{IMG}f{i+1}.jpg"><figcaption>{"Other side" if s.get("twin") else "Done"}</figcaption></figure><footer>{E(note)}</footer></section>')
pg.insert(0,'') if 0 else None
css='''@page{size:279mm 216mm;margin:0}*{box-sizing:border-box;margin:0}body{font-family:"Segoe UI",Arial,sans-serif;color:#15181d}
section{width:279mm;height:215.8mm;position:relative;overflow:hidden;page-break-after:always;background:#fff}
header{display:flex;align-items:center;gap:6mm;padding:8mm 10mm 0}header i{font:700 46pt/1 "Segoe UI";font-style:normal;color:#e2141a;min-width:18mm}h2{font-size:23pt;font-weight:600}
.main{position:absolute;right:6mm;top:30mm;width:212mm;height:129mm;object-fit:contain}
.box{position:absolute;left:10mm;top:34mm;width:50mm;background:#eaf2fb;border:.5mm solid #2a6fd6;border-radius:3mm;padding:3mm;z-index:2}
.box div{display:grid;grid-template-columns:16mm 1fr;column-gap:2mm;align-items:center;padding:1.4mm 0}.box img{grid-row:1/3;width:16mm;height:12mm;object-fit:contain;mix-blend-mode:multiply}.box s{grid-row:1/3}.box b{font-size:13pt;line-height:1}.box span{font-size:8.5pt;line-height:1.2}
.dense div{padding:.4mm 0}.dense img{height:7.6mm}.dense b{font-size:10pt}.dense span{font-size:7.6pt}
figure{position:absolute;right:8mm;bottom:6mm;width:56mm;border:.4mm solid #b9c0ca;border-radius:3mm;background:#fff;padding:1.5mm;z-index:2}figure img{width:100%;display:block}figcaption{font-size:8.5pt;color:#59626e;text-align:center}
footer{position:absolute;left:10mm;bottom:9mm;width:186mm;font-size:14pt;line-height:1.35}
.cover{text-align:center;padding-top:15mm}.cover h1{font-size:40pt;color:#e2141a}.cover p{font-size:15pt;margin:3mm 0}.cover img{width:235mm;height:150mm;object-fit:contain}
.cols{display:grid;grid-template-columns:1fr 1fr;gap:12mm;padding:8mm 12mm;font-size:12.5pt;line-height:1.42}h3{font-size:14pt;margin:0 0 2mm;color:#1c57ad}ol,ul{padding-left:6mm;margin-bottom:5mm}li{margin-bottom:2mm}.read header{padding-left:12mm}
.shs{position:absolute;top:28mm;left:10mm;right:10mm}.sh{display:grid;grid-template-columns:12mm 130mm 1fr;align-items:center;gap:4mm;height:31mm;border-bottom:.3mm solid #cfd5dd}.sh b{font-size:26pt;color:#1c57ad}.sh img{width:130mm;height:29mm;object-fit:contain}.sh p{font-size:10.5pt;line-height:1.35}'''
for h,i in(('A',26),('B',no('Connector on')-1)):
    it=[(k,(0,0,0),True,0) for k in S[i]['base']+[k for g,_ in S[i]['new'] for k in g]];shot(it,(-1,-.8,.5),(1800,1180)).save(f'gd/img/hero{h}.jpg',quality=90)
open('gd/guide.html','w',encoding='utf-8').write(f'<meta charset=utf-8><title>Shooter v6 + Transfer build guide</title><style>{css}{framepages.CSS}</style>'+''.join(pg))
TMP=os.path.abspath('gd/new.pdf')
if os.path.exists(TMP):os.remove(TMP)
subprocess.run(['C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe','--headless=new','--disable-gpu','--no-pdf-header-footer','--allow-file-access-from-files','--user-data-dir='+os.path.abspath('gd/edge'),'--print-to-pdf='+TMP,'file:///'+os.path.abspath('gd/guide.html').replace('\\','/')],timeout=180)
import fitz,time,shutil
for _ in range(60):          # Edge can return before the PDF is written
    if os.path.exists(TMP) and os.path.getsize(TMP):break
    time.sleep(1)
time.sleep(2);assert len(fitz.open(TMP))==len(pg),'page count wrong';shutil.copyfile(TMP,OUT+'build-guide.pdf')
d=fitz.open(OUT+'build-guide.pdf');print(len(d),'pages',len(pg),os.path.getsize(OUT+'build-guide.pdf')/1e6)
for s0 in range(0,len(d),6):
    o=Image.new('RGB',(1680,1956),'grey')
    for q in range(s0,min(s0+6,len(d))):
        p=d[q].get_pixmap(dpi=76);im=Image.frombytes('RGB',(p.width,p.height),p.samples).resize((838,648));o.paste(im,((q-s0)%2*842,(q-s0)//2*653))
    o.save(f'gd/cs{s0//6}.png')
