import numpy as np, itertools, json, sys, time
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R
from nsfk import *
TOOL=make_tool('xyz')
def fk(q):
    _,Fl=chain(q); return Fl@TOOL
def res(q,p,s):
    E=fk(q); m=np.minimum(q-LO,HI-q)
    return np.r_[(E[:3,3]-p)*30, np.cross(E[:3,2],-s)*8, 0.12*np.clip(1.0-m,0,None)**2]
def solve(q0,p,s):
    r=least_squares(res,q0,args=(p,s),bounds=(LO+0.01,HI-0.01),xtol=1e-9,ftol=1e-9,max_nfev=60)
    E=fk(r.x); ok=np.linalg.norm(E[:3,3]-p)<1.5e-3 and np.linalg.norm(np.cross(E[:3,2],-s))<5e-3
    return r.x,ok
def sig5(q,h=1e-6):
    E0=fk(q);J=np.zeros((6,7))
    for i in range(7):
        d=np.zeros(7);d[i]=h;E1=fk(q+d);J[:3,i]=(E1[:3,3]-E0[:3,3])/h;J[3:,i]=R.from_matrix(E1[:3,:3]@E0[:3,:3].T).as_rotvec()/h
    s=-E0[:3,2];e1=np.cross(s,[1,0,0]) if abs(s[0])<0.9 else np.cross(s,[0,1,0]);e1/=np.linalg.norm(e1);e2=np.cross(s,e1)
    return np.linalg.svd(np.vstack([J[:3],e1@J[3:],e2@J[3:]]),compute_uv=False)[-1]
def points(rcm,s):
    e1=np.cross(s,[1,0,0]) if abs(s[0])<0.9 else np.cross(s,[0,1,0]);e1/=np.linalg.norm(e1);e2=np.cross(s,e1)
    out=[('center',rcm+0.15*s,s),('deep +8',rcm+0.23*s,s),('shallow -5',rcm+0.10*s,s)]
    for nm,ax,sg in (('pivot a+',e1,1),('pivot a-',e1,-1),('pivot b+',e2,1),('pivot b-',e2,-1)):
        s2=R.from_rotvec(ax*sg*np.radians(15)).apply(s); out.append((nm,rcm+0.15*s2,s2))
    return out
def evaluate(rcm,s,seeds,rng):
    pts=points(rcm,s); best=None
    for q0 in seeds:
        q,ok=solve(q0,pts[0][1],pts[0][2])
        if not ok: continue
        m=np.minimum(q-LO,HI-q).min()
        if best is None or m>best[0]: best=(m,q)
    if best is None: return None
    qc=best[1]; ms=[];sg=[];names=[]
    for nm,p,s2 in pts:
        q,ok=solve(qc,p,s2)
        if not ok: return None
        mm=np.minimum(q-LO,HI-q); ms.append(mm.min()); sg.append(sig5(q)); names.append((nm,int(mm.argmin())+1))
    i=int(np.argmin(ms))
    return dict(margin=float(min(ms)),sigma=float(min(sg)),worst=f"{names[i][0]} J{names[i][1]}",margin_center=float(ms[0]),q=np.round(qc,2).tolist())
def shaft(sgn,theta,psi):
    th,ps=np.radians(theta),np.radians(psi)
    return np.array([np.sin(th)*np.sin(ps), sgn*np.sin(th)*np.cos(ps), -np.cos(th)])
if __name__=='__main__':
    rng=np.random.default_rng(0); t0=time.time()
    base_seeds={'right':[[0.88,0.43,-0.80,-1.50,-1.77,2.79,0.49],[0.41,-0.03,-0.33,-1.33,-1.66,2.73,0.24],[0.82,-0.38,0,-2.13,0,1.74,-2.14]],
                'left':[[1.01,1.04,-1.35,-1.65,-1.89,2.25,0.20],[0.72,-0.05,-0.90,-1.46,1.57,2.61,1.52],[-0.82,-0.38,0,-2.13,0,1.74,2.14]]}
    def seeds(arm): return [np.array(s) for s in base_seeds[arm]]+[LO+0.1+rng.random(7)*(HI-LO-0.2) for _ in range(9)]
    now={'right':(np.array([0.7637,0.3471,0.1975]),np.array([0.7831,0.4440,0.0847])),'left':(np.array([0.7433,-0.3227,0.2088]),np.array([0.7730,-0.4156,0.0949]))}
    out={'now':{}}
    for arm,(rcm,tip) in now.items():
        s=(tip-rcm)/np.linalg.norm(tip-rcm); r=evaluate(rcm,s,seeds(arm),rng); out['now'][arm]=r
        print('NOW',arm,'shaft',np.round(s,2),'tilt',round(np.degrees(np.arccos(-s[2]))),r,flush=True)
    grid=list(itertools.product([0.35,0.45,0.55,0.65,0.75],[0.10,0.25,0.40],[25,40,55],[0,30]))
    rows=[]
    for k,(X,Z,th,ps) in enumerate(grid):
        rec={'X':X,'Z':Z,'tilt':th,'psi':ps}
        for arm,sgn in (('right',1),('left',-1)):
            s=shaft(sgn,th,ps); tipc=np.array([X,sgn*0.43,Z]); rcm=tipc-0.15*s
            rec[arm]=evaluate(rcm,s,seeds(arm),rng)
        rows.append(rec)
        if k%15==0: print(f"  ..{k}/{len(grid)} {time.time()-t0:.0f}s",flush=True)
    json.dump({'now':out['now'],'grid':rows},open('place_result.json','w'))
    def both(r): return None if r['right'] is None or r['left'] is None else min(r['right']['margin'],r['left']['margin'])
    ok=[r for r in rows if both(r) is not None]; ok.sort(key=lambda r:-both(r))
    print(f"\nreachable placements {len(ok)}/{len(rows)}; top 12 by worst-case margin of both arms:")
    for r in ok[:12]:
        print(f" X {r['X']:.2f} Z {r['Z']:.2f} tilt {r['tilt']} psi {r['psi']:2d} | both {both(r):.2f} | R margin {r['right']['margin']:.2f} sig {r['right']['sigma']:.3f} ({r['right']['worst']}) | L margin {r['left']['margin']:.2f} sig {r['left']['sigma']:.3f} ({r['left']['worst']})")
