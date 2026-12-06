# DRAFT first-order checks for shooter v5. Every input marked (A) is assumed.
import math
G=9.81; RPM=lambda w: w*30/math.pi; W=lambda n: n*math.pi/30
# --- inputs from CAD (measured facts given) ---
R_FLY=0.048; UW_D=0.024; BALL_D=0.0711; LINER_R=0.1161; UW_R=0.1281
RATIO=96/16; K=RATIO*(UW_D/2)/R_FLY
# --- assumptions ---
M_BALL=0.020 # kg (A, static-shooter README)
I_BALL_F=2/3 # hollow shell (A, same as power-sim shell mode)
MU=0.5; N_NOM=30.0 # N (A, v2 package); N_HI=60,mu 0.7 upper case
EFF=0.84   # pinch efficiency: 0.42/0.5 from README k (A)
RHO={'petg':1270,'pa12cf':1100,'steel':7850}  # kg/m3 (A)
SF_HOOD=0.40; SF_HUB=1.0; SF_GEAR=1.0   # solid fraction (A)
BRG_LIM=25000.  # rpm limiting speed for small ZZ/flanged 8 mm-bore bearing (A, 20k-40k typical; not verified)
PITCH_LIM=10.0  # m/s plastic gear pitch-line limit before noise/wear (A)
SIG_ALLOW=25e6  # Pa bending fatigue, PA12-CF / POM printed gear (A)
SIG_PETG=20e6   # Pa printed PETG hoop, layer-line direction (A)
T_STALL=0.144; N_FREE=5400  # 5203 stall Nm / free rpm (power-sim defaults; v2 pkg used 0.2 Nm, 6000)
J_FLY=2.0e-4    # kg m2 (power-sim default, A)
SERVO_STALL=0.91 # Nm (A, 6 V, README)
LEWIS={12:.245,13:.261,14:.276,15:.289,16:.295,17:.302,18:.308,19:.314,20:.320,21:.326,22:.330,24:.337,26:.346,28:.353,30:.359,34:.371,38:.384,40:.389,45:.399,50:.408,60:.421,75:.434,100:.446}
def Y(n):
    ks=sorted(LEWIS)
    if n<=ks[0]: return LEWIS[ks[0]]
    for a,b in zip(ks,ks[1:]):
        if a<=n<=b: return LEWIS[a]+(LEWIS[b]-LEWIS[a])*(n-a)/(b-a)
    return LEWIS[ks[-1]]
KV={'cut':6.1,'cast':3.05}   # Barth: (c+v)/c; 'cut' = accurately cut/milled gears, 'cast' = commercial/cast, the closer match for printed gears
def lewis(Ft,b,m,n,v,kv='cut'): # mm units in, Pa out; Barth dynamic factor (A)
    c=KV[kv]; return Ft/(b*1e-3*m*1e-3*Y(n))*(c+v)/c
B16=5.0     # 16T face width = GEAR_X span (5 mm); the 1.5 mm boss is below the root circle and carries no teeth
FG_FRAC=1.0 # gear force / wheel force, dynamic split (chk_review.py); a static torque balance gives 12/8 = 1.5
print("K =",round(K,3),"ratio",RATIO)
print("\n1) SPEEDS  (v_f = flywheel rim; upper rim = 1.5 v_f; upper rpm = 6 x)")
print("fly rpm | upper rpm | v_f m/s | upper rim m/s | idler1 rpm | idler2 rpm | 16T pitch-line m/s")
for n in (1000,1400,2455,3300,4000,4500,5400,6000):
    vf=W(n)*R_FLY
    print(f"{n:6d} | {6*n:7d} | {vf:6.2f} | {1.5*vf:6.2f} | {n*96/44:7.0f} | {n*96/40:7.0f} | {vf:6.2f}")
print("pitch-line speed on every mesh = flywheel rim speed (96T pitch dia = 96 = wheel dia 96)")
print("expected exit V 5.2-7.0 m/s (README). v2 table 2455-3316 rpm was single-wheel k=0.42 (stale).")
for V in (5.2,7.0):
    vf=V/(EFF*1.25); print(f"  pinch model V={EFF*1.25:.2f} x v_f: V {V} -> v_f {vf:.2f} m/s = {RPM(vf/R_FLY):.0f} rpm fly, {6*RPM(vf/R_FLY):.0f} rpm upper")
print("\n2) BEARING SPEED vs assumed limit",BRG_LIM,"rpm")
for n in (1400,2000,2780,3300,4000,4500,6000):
    print(f" fly {n}: upper brg {6*n} rpm margin {BRG_LIM/(6*n):.2f} | idler2 {n*2.4:.0f} rpm margin {BRG_LIM/(n*2.4):.2f}")
print(" fly rpm cap for margin 1.5 on upper bearings:",round(BRG_LIM/6/1.5),"; for margin 1.0:",round(BRG_LIM/6))
C=500.;P=60.;nb=6*4500
print(f" L10 upper brg C={C}N(A) P={P}N(A) at 27000 rpm: {(C/P)**3*1e6/(nb*60):.0f} h")
print("\n3) UPPER-WHEEL CONTACT (squeeze, lens, ball loads)")
gap=UW_R-UW_D/2-R_FLY; print(f" gap along line of centres = {gap*1e3:.1f} mm, squeeze = {(BALL_D-gap)*1e3:.2f} mm")
Rb=BALL_D/2; Rw=UW_D/2
def lens_vol(delta):  # sphere R=Rb intersect cylinder Rw (axis along x), centre distance c
    c=Rw+Rb-delta; n=4000; V=0
    for i in range(n):
        x=-Rb+(i+.5)*2*Rb/n; r=math.sqrt(max(Rb*Rb-x*x,0))
        # area of overlap of circle r (centre c) and circle Rw (centre 0)
        if c>=r+Rw: A=0
        elif c<=abs(r-Rw): A=math.pi*min(r,Rw)**2
        else:
            a1=math.acos((c*c+Rw*Rw-r*r)/(2*c*Rw)); a2=math.acos((c*c+r*r-Rw*Rw)/(2*c*r))
            A=Rw*Rw*a1+r*r*a2-0.5*math.sqrt((-c+r+Rw)*(c+r-Rw)*(c-r+Rw)*(c+r+Rw))
        V+=A*2*Rb/n
    return V
for d in (1,2,3,4): print(f" sphere x cylinder overlap, depth {d} mm: {lens_vol(d*1e-3)*1e9:.0f} mm3")
print(" Fusion measured at 69.5 deg: 124.4 mm3 (matches depth ~1.4-1.5 mm: the ball centre sits mid-gap, so each wheel takes half of the 3.0 mm)")
d=1.5e-3; Reff=1/(1/Rb+1/Rw); chord=2*math.sqrt(2*d*Reff); print(f" contact chord (1.5 mm = wheel's half of the 3 mm squeeze, ball centred between wheels, A) {chord*1e3:.1f} mm")
print(" Fusion overlap profile 63.5/66.5/69.5/72.5 deg = 4/78/124/78 mm3 at path r 82.05: 3 deg step = 4.3 mm; >40 mm3 over ~ 8-9 deg ~ 12 mm")
Ib=I_BALL_F*M_BALL*Rb**2
def pinch(V):
    vf=V/(EFF*1.25); u=1.5*vf; v0=0.42*vf
    om=(u-vf)/BALL_D + v0/Rb   # spin change: from rolling backspin on the liner (v0/Rb) to the final topspin
    Ju=(M_BALL*(V-v0)+Ib*om/Rb)/2; tc=chord/((V+v0)/2); Ft=Ju/tc
    return vf,Ft,tc
for V in (5.2,7.0):
    vf,Ft,tc=pinch(V)
    print(f" V {V}: v_f {vf:.2f}, impulse time {tc*1e3:.1f} ms, Ft(wheel) {Ft:.1f} N; mu*N {MU*N_NOM:.0f} N -> margin {MU*N_NOM/Ft:.2f}; at N60/mu0.7: {0.7*60/Ft:.2f}")
print("\n4) GEAR BENDING (Lewis x Barth 'cut'), gear force = FG_FRAC x Ft_wheel (no-slip force; above mu*N the wheel slips, see 9); worst V 7.0")
vf,Ft,tc=pinch(7.0); Fg=Ft*FG_FRAC
v=vf; print(f" Ft_wheel {Ft:.1f} N -> tangential at gears {Fg:.1f} N, pitch-line {v:.1f} m/s at V=7 (fly {RPM(vf/R_FLY):.0f} rpm)")
for name,n,b in (('16T',16,B16),('44T',44,5),('40T',40,5),('96T',96,5)):
    s=lewis(Fg,b,1,n,v); print(f"  {name}: sigma {s/1e6:.1f} MPa, margin vs {SIG_ALLOW/1e6:.0f} MPa = {SIG_ALLOW/s:.2f}")
print(" at the flywheel rpm cap 4500 (v_f 22.6 m/s) with the same 7 m/s-shot force (force is set by the ball, speed only raises Kv):")
v2=W(4500)*R_FLY
for name,n,b in (('16T',16,B16),('44T',44,5),('96T',96,5)):
    s=lewis(Fg,b,1,n,v2); print(f"  {name}: sigma {s/1e6:.1f} MPa, margin {SIG_ALLOW/s:.2f}")
print(" spin-up (stall) case: upper wheel share of motor torque")
I_hub=0.5*(29.489e-6*RHO['petg']*SF_HUB)*Rw**2; I_sh=0.5*(4.454e-6*RHO['steel'])*0.004**2
I_up=I_hub+I_sh
i1=0.5*(6.79e-6*RHO['pa12cf'])*0.023**2; i2=0.5*(5.409e-6*RHO['pa12cf'])*0.0209**2; i16=0.5*(0.803e-6*RHO['pa12cf'])*0.0091**2
Jr_up=(I_up+i16)*36; Jr_i1=i1*(96/44)**2; Jr_i2=i2*(96/40)**2
Jr=Jr_up+Jr_i1+Jr_i2
print(f" I upper wheel+shaft {I_up:.2e} (hub {I_hub:.2e}, shaft {I_sh:.2e}) kg m2; reflected x36 = {Jr_up:.2e}; idlers {Jr_i1:.2e}+{Jr_i2:.2e}; total reflected {Jr:.2e} = {Jr/J_FLY*100:.0f}% of flywheel inertia")
tau_up=T_STALL*Jr/(J_FLY+Jr); print(f" worst torque share into the train at stall {tau_up:.3f} Nm -> {tau_up/0.048:.1f} N at the gears (vs {Fg:.0f} N at a pinch)")
print("\n5) SPIN-UP ENERGY AND TIME")
for n in (1400,3000,4500,6000):
    w=W(n); Eup=0.5*(Jr_up*w*w); Etr=0.5*(Jr_i1+Jr_i2)*w*w; Ef=0.5*J_FLY*w*w
    wf=W(N_FREE); f=min(n/N_FREE,0.99); t_old=J_FLY*wf/T_STALL*math.log(1/(1-f)); t_new=(J_FLY+Jr)*wf/T_STALL*math.log(1/(1-f))
    print(f" fly {n}: E upper(+16T) {Eup:.2f} J, idlers {Etr:.2f} J, flywheel {Ef:.1f} J | spin-up (torque taper, no drag) {t_old:.2f} s -> {t_new:.2f} s (+{(t_new/t_old-1)*100:.0f}%)")
    if n==4500: E45=Eup
print(" upper wheel only, own energy at 4500 fly = ",round(E45,1),"J ; energy per shot (ball 7 m/s) =",round(0.5*M_BALL*49,2),"J")
print("\n6) HOOD GRAVITY vs SERVO (vector sum of m*r, worst orientation)")
pts=[('hood',294.205e-6*RHO['petg']*SF_HOOD,61.1,45.0),
 ('upper shaft',4.454e-6*RHO['steel'],44.9,120.0),('upper wheel hub',29.489e-6*RHO['petg']*SF_HUB,44.9,120.0),
 ('4 upper brgs',4*0.541e-6*RHO['steel'],44.9,120.0),('2 e-clips',0.047e-6*RHO['steel'],44.9,120.0),('16T',0.803e-6*RHO['pa12cf'],44.9,120.0)]
for nm,(y,z) in (('idler1',(21.8,66.6)),('idler2',(19.2,108.6))):
    g=6.790e-6 if nm=='idler1' else 5.409e-6
    m=g*RHO['pa12cf']+0.415e-6*RHO['steel']+0.779e-6*RHO['steel']+0.15e-3*0+0.058e-6*RHO['steel']+0.051e-6*RHO['steel']
    pts.append((nm,m,y,z))
M=sum(p[1] for p in pts); sy=sum(p[1]*p[2] for p in pts); sz=sum(p[1]*p[3] for p in pts)
for p in pts: print(f"  {p[0]:16s} {p[1]*1e3:6.1f} g at r {math.hypot(p[2],p[3]):.1f} mm")
tg=G*math.hypot(sy,sz)*1e-3; print(f" total moving mass {M*1e3:.0f} g (excl. hood bearings on axis); CG ({sy/M:.1f},{sz/M:.1f}) mm; max gravity torque {tg:.3f} Nm")
ratio=124/27; cap=SERVO_STALL*ratio
print(f" servo stall {SERVO_STALL} Nm x {ratio:.2f} = {cap:.2f} Nm at hood; gravity margin {cap/tg:.1f}; at 50% of stall (A, continuous hold) {0.5*cap/tg:.1f}")
liner=MU*N_NOM*LINER_R; liner_hi=0.7*60*LINER_R
vf,Ft,tc=pinch(7.0); Td=Fg*0.048; Tb=Ft*LINER_R
print(f" shot reaction on hood: liner friction {liner:.2f} Nm (N30,mu.5) / {liner_hi:.2f} (N60,mu.7); upper-wheel net |{Tb:.2f} (ball) - {Td:.2f} (driver)| = {abs(Tb-Td):.2f} Nm (sign assumed opposing; sum {Tb+Td:.2f})")
for lab,t in (('nominal, net',liner+abs(Tb-Td)),('worst, sum',liner_hi+Tb+Td)):
    tt=t+tg; print(f"  {lab}: hood torque {tt:.2f} Nm; margin vs stall cap {cap/tt:.2f}; vs 50% {0.5*cap/tt:.2f}")
Fp=SERVO_STALL/(0.027); print(f" servo pinion force at stall {Fp:.1f} N: pinion 27T m2 b4 sigma {lewis(Fp,4,2,27,0)/1e6:.1f} MPa; ring 124T b12 {lewis(Fp,12,2,124,0)/1e6:.1f} MPa; allowable {SIG_ALLOW/1e6:.0f}")
print("\n7) CENTRIFUGAL STRESS, printed hub (annular disc, nu 0.35 A)")
nu=.35; a=.004; b=.012
for n in (4500,6000):
    w=W(6*n); s=(3+nu)/4*RHO['petg']*w*w*(b*b+(1-nu)/(3+nu)*a*a)
    print(f" fly {n} -> upper {6*n} rpm: sigma_theta(bore) {s/1e6:.2f} MPa; margin vs {SIG_PETG/1e6:.0f} MPa = {SIG_PETG/s:.1f}")
    # unbalance
    m=29.489e-6*RHO['petg']; e=0.1e-3
    print(f"   unbalance force (e=0.1 mm A) {m*e*w*w:.1f} N vs bearing P {P} N; rim speed {1.5*W(n)*R_FLY:.1f} m/s")
print("\n8) PITCH-LINE VELOCITY (= flywheel rim speed) vs assumed limit",PITCH_LIM,"m/s")
for n in (1400,2000,3000,4500,6000):
    v=W(n)*R_FLY; print(f" fly {n}: {v:.1f} m/s margin {PITCH_LIM/v:.2f}")
print(" fly rpm at limit:",round(RPM(PITCH_LIM/R_FLY)),"; at margin 1.5:",round(RPM(PITCH_LIM/1.5/R_FLY)))
print("\n9) GEAR FORCE CAPPED BY FRICTION (the wheel slips above mu*N, so gear force <= FG_FRAC x mu*N)")
print("   allowable 25 MPa (A); idlers see fully reversed bending -> x0.7 on their allowable (A); b: 16T 5, others 5")
GEARS=(('16T',16,B16,1.0),('44T',44,5,0.7),('40T',40,5,0.7),('96T',96,5,1.0))
for kv in ('cut','cast'):
    for lab,mu,N in (('mu .5, N 30',.5,30),('mu .7, N 60',.7,60)):
        Fc=mu*N*FG_FRAC
        for n_rpm in (830,1326,1500,2000,2455,3295):
            vv=W(n_rpm)*R_FLY
            row=[f"{nm} {SIG_ALLOW*f/lewis(Fc,b,1,n,vv,kv):.2f}" for nm,n,b,f in GEARS]
            print(f" Kv {kv:4s} {lab}: F {Fc:4.1f} N, fly {n_rpm:4d} rpm (v {vv:4.1f}): margins "+", ".join(row))
    # rpm where the weakest gear reaches margin 1.5 and 1.0 at the nominal cap
    for target in (1.5,1.0):
        lo=None
        for n_rpm in range(100,6001,10):
            vv=W(n_rpm)*R_FLY
            mn=min(SIG_ALLOW*f/lewis(MU*N_NOM*FG_FRAC,b,1,n,vv,kv) for nm,n,b,f in GEARS)
            if mn<target: lo=n_rpm; break
        print(f" Kv {kv}: weakest-gear margin falls below {target} at about {lo} rpm (nominal cap 15 N)")
# squeeze force N that keeps the weakest gear at margin 1.5 at 1326 and 2000 rpm (cast Kv, mu 0.5)
for n_rpm in (1326,2000):
    vv=W(n_rpm)*R_FLY
    Fmax=min(SIG_ALLOW*f/1.5/lewis(1.0,b,1,n,vv,'cast') for nm,n,b,f in GEARS)
    print(f" cast Kv, margin 1.5 at {n_rpm} rpm needs gear force <= {Fmax:.1f} N, i.e. squeeze N <= {Fmax/FG_FRAC/MU:.0f} N at mu 0.5")
