# Review cross-checks. Gear margins here use the cut-gear Barth factor and no idler derating;
# calc_v5.py section 9 (static, cut and cast Barth, idlers x0.7) supersedes them.
import math
exec(open('calc_v5.py').read().split('print("K =')[0])
Rf=0.048
# dynamic gear force fraction
Iw=2.98e-6+3.66e-8; Jf=2.0e-4+9.40e-6+7.49e-6
den=8e-3+Iw*6*0.048/Jf
frac=12e-3/den
print("Fg/Ft dynamic",round(frac,3),"static 1.5; Iw/Jf share", Iw*6*0.048/Jf)
def vf(n): return n*math.pi/30*Rf
for lab,F in (("N30 mu.5 cap",15*frac),("N60 mu.7 cap",42*frac),("Ft 33.9 (no slip, above the mu*N cap)",33.9*frac)):
    for n in (1326,2455,3295,4500):
        v=vf(n)
        out=[]
        for nm,z,b in (('16T',16,B16),('44T',44,5),('96T',96,5)):
            s=lewis(F,b,1,z,v); out.append(f"{nm} {s/1e6:.1f}MPa m{25e6/s:.2f}")
        print(lab,f"F={F:.1f}N rpm {n} v {v:.1f}",out)
# hood torque with Ft capped at 15 and 42, dynamic Fg
Lr=0.1161; g=0.243
for lab,Ft,liner in (("nom",15,1.74),("hi",42,4.88)):
    Fg=Ft*frac; Tb=Ft*Lr; Td=Fg*0.048
    print(lab,"Tb",round(Tb,2),"Td",round(Td,2),"liner",liner,
      "signed(liner+,driver+,wheel-)",round(liner+Td-Tb+g,2),"signed alt(liner-)",round(-liner+Td-Tb-g,2),
      "mag sum",round(liner+Td+Tb+g,2),"cap",4.18)
# rpm bounds
for V in (5.2,7.0):
    print(V,"lower bound rpm pinch",round(V/1.05/Rf*30/math.pi), "upper bound single wheel k.42",round(V/0.42/Rf*30/math.pi))
for n in (985,1326,2455,3295):
    print(n,"upper rpm",6*n,"bearing margin",round(25000/(6*n),2),"pitch-line",round(vf(n),1),"m/s margin",round(10/vf(n),2))
# magnus
V=7;vfv=6.667;om=(1.5*vfv-vfv)/0.0711;rb=0.03555
S=om*rb/V;print("spin rad/s",om,"rpm",om*30/math.pi,"S",S)
for CL in (0.1,0.2):
    F=0.5*1.2*math.pi*rb**2*CL*V**2;a=F/0.02;print("CL",CL,"a",round(a,2),"drop over 0.75s",round(0.5*a*0.75**2,2))
# TPU sleeve growth
print("TPU sleeve stress MPa at 27000 rpm",1200*(27000*math.pi/30)**2*0.012**2/1e6)
