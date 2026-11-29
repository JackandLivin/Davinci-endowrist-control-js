from nsfk import *
TOOL=make_tool('xyz')
def tip(q):
    ch,Fl=chain(q); return Fl@TOOL, ch
def jac(q,h=1e-6):
    E0,_=tip(q);J=np.zeros((6,7))
    for i in range(7):
        dq=np.zeros(7);dq[i]=h;E1,_=tip(q+dq)
        J[:3,i]=(E1[:3,3]-E0[:3,3])/h; J[3:,i]=R.from_matrix(E1[:3,:3]@E0[:3,:3].T).as_rotvec()/h
    return J,E0
def perp(s):
    e1=np.cross(s,[1,0,0]) if abs(s[0])<0.9 else np.cross(s,[0,1,0]); e1/=np.linalg.norm(e1); return e1,np.cross(s,e1)
def elbow_up(q):
    ch,_=chain(q); sh,el,wr=ch[1][:3,3],ch[3][:3,3],ch[5][:3,3]
    arm=el-sh;c=wr-sh;c/=np.linalg.norm(c);p=arm-arm.dot(c)*c; return p[2]/np.linalg.norm(arm)
def roll_of(E,ref):   # signed roll about shaft of tip x-axis vs reference vector
    s=-E[:3,2];x=E[:3,0];r=ref-ref.dot(s)*s;r/=np.linalg.norm(r);return np.arctan2(np.cross(r,x).dot(s),r.dot(x))
def cost(q,mode,P):
    J,E=jac(q)
    if mode=='B':
        s=-E[:3,2];e1,e2=perp(s);Jt=np.vstack([J[:3],e1@J[3:],e2@J[3:]])
    else: Jt=J
    c=-P['manip']*0.5*np.log(max(np.linalg.det(Jt@Jt.T),1e-24))
    m=np.minimum(q-LO,HI-q)
    for mi in m:
        if mi<P['act']: c+=P['lim']*((P['act']-mi)/P['act'])**2
    c-=P['elbow']*elbow_up(q)
    if mode=='B':
        ph=abs(roll_of(E,P['ref'])); mr=P['roll_max']-ph
        if mr<P['roll_act']: c+=P['roll_gain']*((P['roll_act']-mr)/P['roll_act'])**2
    return c
def grad(q,mode,P,h=1e-4):
    g=np.zeros(7)
    for i in range(7):
        d=np.zeros(7);d[i]=h;g[i]=(cost(q+d,mode,P)-cost(q-d,mode,P))/(2*h)
    return g
def run(q0,mode,P,path,dt=0.01,speed=0.02,log=None):
    q=np.array(q0,float);J,E=jac(q);p0=E[:3,3].copy();rcm=p0+0.15*E[:3,2];P=dict(P);P['ref']=E[:3,0].copy()
    dqn=np.zeros(7);g=np.zeros(7);k=0;rec=[];tgt=p0.copy()
    segs=[('idle',None,8.0)]+path
    for name,goal,dur in segs:
        steps=int(dur/dt) if goal is None else int(np.linalg.norm((p0+goal)-tgt)/speed/dt)+int(1.0/dt)
        for n in range(steps):
            if goal is not None:
                dgo=(p0+goal)-tgt;L=np.linalg.norm(dgo);tgt=tgt+(dgo if L<=speed*dt else dgo/L*speed*dt)
            J,E=jac(q);pt=E[:3,3];r=pt-rcm;depth=np.linalg.norm(r);u=r/depth;s=-E[:3,2]
            v=5.0*(tgt-pt); 
            if np.linalg.norm(v)>0.05: v*=0.05/np.linalg.norm(v)
            w=np.cross(u,v)/depth+4.0*np.cross(s,u)
            if mode=='B':
                e1,e2=perp(s);Jt=np.vstack([J[:3],e1@J[3:],e2@J[3:]]);tw=np.r_[v,e1@w,e2@w]
            else: Jt=J;tw=np.r_[v,w-w.dot(s)*s]
            U,S,Vt=np.linalg.svd(Jt,full_matrices=True)
            dqt=sum(S[i]/(S[i]**2+1e-4)*Vt[i]*(U[:,i]@tw) for i in range(len(S)))
            if k%10==0: g=grad(q,mode,P)
            k+=1
            N=Vt[len(S):].T; want=N@(N.T@(-P['ns_gain']*g))
            if np.linalg.norm(want)>0.3: want*=0.3/np.linalg.norm(want)
            dqn+=min(1,dt/0.2)*(want-dqn)
            q=q+dt*(dqt+dqn)
            m=np.minimum(q-LO,HI-q)
            rec.append((name,m.min(),int(m.argmin())+1,S[-1],np.degrees(roll_of(E,P['ref'])),np.linalg.norm(tgt-pt)*1000,depth,np.linalg.norm(dqt+dqn)))
            if m.min()<0.0: return rec,q,'JOINT LIMIT HIT in '+name
    return rec,q,''
def summarize(rec,flag):
    import itertools
    out=[]
    for name,grp in itertools.groupby(rec,key=lambda r:r[0]):
        gl=list(grp);m=min(gl,key=lambda r:r[1])
        out.append(f"{name:9s} margin min {m[1]:5.2f} (J{m[2]})  sigma_min {min(r[3] for r in gl):.3f}  roll {gl[-1][4]:+6.1f} deg  track err max {max(r[5] for r in gl):4.1f} mm  |dq| max {max(r[7] for r in gl):.2f}")
    return out+([' !! '+flag] if flag else [])
if __name__=='__main__':
    import sys
    Q={'left':[1.0060,1.0428,-1.3454,-1.6486,-1.8862,2.2492,0.1971],'right':[0.8769,0.4268,-0.8004,-1.4951,-1.7746,2.7904,0.4923]}
    PA={'left':dict(manip=1.0,lim=5.0,act=0.35,elbow=1.0,ns_gain=5.0),'right':dict(manip=1.0,lim=5.0,act=0.9,elbow=0.3,ns_gain=5.0)}
    extra=dict(roll_max=np.radians(100),roll_act=np.radians(30),roll_gain=5.0)
    for arm in ('left','right'):
        J,E=jac(np.array(Q[arm]));sh=-E[:3,2]
        path=[('deeper+8',sh*0.08,0),('back',sh*0.0,0),('retreat-6',-sh*0.06,0),('back2',sh*0.0,0),('x+5',np.array([0.05,0,0]),0),('x-5',np.array([-0.05,0,0]),0),('y+5',np.array([0,0.05,0]),0),('y-5',np.array([0,-0.05,0]),0),('z-4 deep',np.array([0,0,-0.04]),0)]
        for mode in ('A','B'):
            rec,q,flag=run(Q[arm],mode,{**PA[arm],**extra},path)
            print(f"\n=== {arm}  mode {mode} ({'6D task, 1D null (now)' if mode=='A' else '5D task (shaft roll free), 2D null'})  overall margin min {min(r[1] for r in rec):.2f}, sigma_min min {min(r[3] for r in rec):.3f}")
            for l in summarize(rec,flag): print('  '+l)
            print('   final q',np.round(q,2))
