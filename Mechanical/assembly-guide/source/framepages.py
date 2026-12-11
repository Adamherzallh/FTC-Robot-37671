"""HTML for 'Into the robot frame'. page.py puts these pages between Part 2 and Part 3."""
import os,html,frame
E=html.escape
def tbl(rows,w):return '<table class=ft>'+''.join('<tr>'+''.join(f'<{"th" if i==0 else "td"}{f" style=width:{w[j]}" if i==0 else ""}>{c}</{"th" if i==0 else "td"}>' for j,c in enumerate(r))+'</tr>' for i,r in enumerate(rows))+'</table>'
CSS='''.ft{border-collapse:collapse;width:100%;font-size:11pt;line-height:1.3}.ft th{text-align:left;color:#1c57ad;border-bottom:.5mm solid #2a6fd6;padding:1.2mm 2mm}.ft td{border-bottom:.3mm solid #cfd5dd;padding:1.3mm 2mm;vertical-align:top}.fw{padding:5mm 12mm;font-size:12.5pt;line-height:1.4}.fw p{margin-bottom:4mm}.tight{font-size:11.5pt;padding-top:5mm;gap:10mm}.tight li{margin-bottom:1.3mm}.tight ul,.tight ol{margin-bottom:3.5mm}.box .ft{font-size:9pt}.box .ft th,.box .ft td{padding:1mm .6mm}.warn{color:#e2141a;font-weight:600}.read header i{min-width:0}'''
def pages(IMG):
    o=[f'<section class=cover><h1>Into the robot frame</h1><p>Steps F1 to F8. Do F1 to F3 before step 32, F4 to F8 after step 44, then go on to Part 3.</p><img src="{IMG}hero_frame.jpg"></section>']
    o.append('''<section class=read><header><h2>Before you start on the robot frame</h2></header><div class="cols tight"><div><h3>The robot</h3><ul><li>goBILDA Starter Bot, 2026-27 mecanum version. Switch it off and unplug the battery.</li><li>These pages assume the battery is not on top of the left rail. The left hub needs that space.</li></ul>
<h3>Have ready</h3><ul><li>Transfer from Part 2, built with the changes on the next page</li><li>Both 6 mm side frames, cut from the files <b>with the hub holes</b></li><li>12 M4 round standoffs, 6 mm OD. Cut them after F2, not before.</li><li>M4 x 8: 12. M4 x 12: 12. M4 x 14 + nut: 8.</li><li>For two hubs: 8 M3 standoffs 15 mm, 8 M3 x 10 countersunk, 8 M3 x 14 with washers</li><li>Control Hub and Expansion Hub</li></ul></div>
<div><h3>Tools</h3><ul><li>Hex keys: 2, 2.5 and 3 mm. The 3 mm key must be long enough to go through the rail (48 mm wide).</li><li>Tape measure or long calipers for the rail gap</li><li>Countersink bit for the hub screws</li><li>A second person for F5</li></ul>
<h3>Check before you lower it in</h3><ol><li>All captive nuts are in. You cannot add them once the parts are joined.</li><li>All 12 rail standoffs are the same length.</li><li>Every shaft turns by hand and both outside belts are on.</li><li>The 8 connector screws (step 44) are tight.</li><li>Hub standoffs are on both frames.</li></ol>
<h3>Careful</h3><ul><li>The two front holes in each side frame have only 1.75 mm of wood to the edge. Use washers and do not overtighten.</li></ul></div></div></section>''')
    o.append('<section class=read><header><h2>What is different from Parts 1 and 2</h2></header><div class=fw><p>Parts 1 and 2 were drawn before the robot mount was finished. For the robot, use these instead:</p>'+tbl([
     ('Step','The picture shows','Use this for the robot'),
     ('1, 2','M3 heat-set inserts in the hood','Plain M3 nuts in the slots, 10 in all'),
     ('28 to 30','M4 heat-set inserts in the boxes and connector','M4 nuts in the slots'),
     ('31, 35','Cut inner plates','6 mm side frames. Do F3 on them first.'),
     ('32, 36','Narrow front pieces; plain standoffs at the right arm','Wide front guides that reach the rails. If you fit the servo gate, its 3 mm plate goes under the two upper right arm standoffs, which become 53 mm.'),
     ('33, 37','M4 x 10 and M4 x 14 side screws','Box to frame: M4 x 16 + nut, 4 a side. Guide to frame: M4 x 16 + nut, 2 a side (worked out from the thickness: test one first).'),
     ('34, 38','Motor screwed to the plate','goBILDA 1201-0043-0002 mount. Motor to mount first (4 x M4 x 8), then mount to frame (4 x M4 x 12).'),
     ('39','Transfer shafts 216 mm','222 mm'),
     ('43','Intake shaft 328 mm in the robot&rsquo;s bearings','240 mm, in two 8x14x5 flanged bearings put into the front guides from the rail side'),
     ('44','Connector: M4 x 12','M4 x 14 + nut, 8 of them'),
     ('45','Shooter: M4 x 10','M4 x 12 + nut, 10 of them. Flange holes 4, 6, 14, 18 and 21, counted from the flywheel end, on both channels.')],('22mm','82mm','auto'))+'</div></section>')
    for i,s in enumerate(frame.S):
        h=f'<header><i>F{i+1}</i><h2>{E(s["title"])}</h2></header>';bx=''
        for n,l,k in s['parts']:
            t='t_MOD.png' if k=='MOD' else os.path.basename(frame.tn(k));bx+=f'<div><img src="{IMG}{t}"><b>{n}x</b><span>{E(l)}</span></div>'
        if i==3:bx=tbl([('From rail front','Height above floor'),('<strong style="color:#d9690f">Front guide</strong><br>16, 32 mm','36 and 68 mm'),('<strong style="color:#0b8a94">Side frame</strong><br>200, 352 mm','36 and 68 mm'),('248 mm','36 mm only'),('264 mm','68 mm only')],('55%','45%'))
        box=f'<div class=box>{bx}</div>' if bx else ''
        fig='' if i==3 else f'<figure><img src="{IMG}rfd{i+1}.jpg"><figcaption>{s.get("other","Done")}</figcaption></figure>'
        st=' style="width:250mm"' if i==3 else ''
        o.append(f'<section>{h}{box}<img class=main src="{IMG}rf{i+1}.jpg">{fig}<footer{st}>{E(s["note"])}</footer></section>')
    o.append('''<section class=read><header><h2>Check it in the frame</h2></header><div class=cols><div><h3>Before the shooter goes on</h3><ol><li>All 20 rail screws are in: 6 in each side frame, 4 in each front guide.</li><li>The side frames are straight. If they bow, the standoffs are the wrong length: take them out and measure the gap again.</li><li>Turn every roller by hand. If one got stiff after F6 or F7, loosen the rail screws and find out why.</li><li>Both outside belts run free. Nothing touches the standoffs, the hubs or the drive motors.</li><li>All four wheels turn freely and no rail screw touches a drive motor, gear or wire.</li><li>Hub cables stay clear of belts, rollers and wheels.</li></ol></div>
<div><h3>Next</h3><ul><li>Go to Part 3, step 45. The shooter goes on with the Transfer already in the robot.</li><li>After step 47, check the rail screws again and move the hood through its whole travel by hand.</li><li>Run each motor slowly by itself before you run them together.</li></ul>
<h3>Not proven yet</h3><ul><li>This fit was checked in CAD only, with a 264.0 mm rail gap.</li><li>The strength of the 6 mm birch frames has not been calculated.</li><li>The hub cables are not in the CAD. The right hub has about 11 mm to the drive motor at its motor-port end.</li><li>The battery position is not in the CAD.</li></ul></div></div></section>''')
    return o
