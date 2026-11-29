import re,os,numpy as np
from place import *
import nssim
def read(arm):
    t=open(os.path.expanduser(f'~/fr3_{arm}_log.txt')).read()
    tip=[float(x) for x in re.findall(r'tip    xyz = \[\s*([-\d.]+),\s*([-\d.]+),\s*([-\d.]+)\]',t)[-1]]
    tro=[float(x) for x in re.findall(r'trocar xyz = \[\s*([-\d.]+),\s*([-\d.]+),\s*([-\d.]+)\]',t)[-1]]
    return np.array(tro),np.array(tip)
rng=np.random.default_rng(1)
PA={'left':dict(manip=1.0,lim=5.0,act=0.9,elbow=1.0,ns_gain=5.0),'right':dict(manip=1.0,lim=5.0,act=0.9,elbow=0.3,ns_gain=5.0)}
extra=dict(roll_max=1.0,roll_act=0.35,roll_gain=5.0)
for arm in ('right','left'):
    rcm,tip=read(arm); s=(tip-rcm)/np.linalg.norm(tip-rcm)
    seeds=[LO+0.1+rng.random(7)*(HI-LO-0.2) for _ in range(40)]
    cands=[]
    for q0 in seeds:
        q,ok=solve(q0,tip,s)
        if ok and all(np.linalg.norm(q-c)>0.5 for c in cands): cands.append(q)
    cands.sort(key=lambda q:-np.minimum(q-LO,HI-q).min())
    print(f"\n=== {arm}: trocar {np.round(rcm,3)} tip {np.round(tip,3)}  ({len(cands)} distinct start postures found)")
    for q in cands[:3]:
        J,E=nssim.jac(q);sh=-E[:3,2]
        path=[('deeper+8',sh*0.08,0),('back',sh*0.0,0),('retreat-6',-sh*0.06,0),('back2',sh*0.0,0),('x+5',np.array([0.05,0,0]),0),('x-5',np.array([-0.05,0,0]),0),('y+5',np.array([0,0.05,0]),0),('y-5',np.array([0,-0.05,0]),0)]
        rec,qe,flag=nssim.run(q,'B',{**PA[arm],**extra},path)
        rolls=[r[4] for r in rec]; w=min(rec,key=lambda r:r[1])
        print(f"  start q {np.round(q,2)}  start margin {np.minimum(q-LO,HI-q).min():.2f} -> over the path: margin min {w[1]:.2f} (J{w[2]}, during {w[0]}), sigma_min {min(r[3] for r in rec):.3f}, roll {min(rolls):+.0f}~{max(rolls):+.0f} deg {flag}")
