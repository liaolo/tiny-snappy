from sprint import R, np, mp
import json
g=json.load(open("dash-gait.json")); f=list(g); f[0]=4.2
G=dict(original=None,first=[1.8,-12,10,13,42,10,.5015,436.2,241.1,-178.16,4,1,71,.5,0,1,.5],fast=f,sprint=g); K=11
def go(n):
    R.D.use("")
    if G[n]: R.put(0,"forward",G[n])
    r=R.W.Robot(K,speed=1,style=0); r.log=True; Q=[]; old=r.tick
    def tick(): old(); Q.append(r.d.qpos.copy())
    r.tick=tick
    r.tick(); x,y,yaw=r.pose[-1]; h=np.radians(yaw); t0=r.t; r.play("forward")
    while not r.is_("forward") and r.t<20: r.tick()
    r.told(0,0,yaw); r.hold(1,yaw); t=None
    while r.t<90:
        r.tick(); dx,dy=r.pose[-1][0]-x,r.pose[-1][1]-y
        if dx*np.cos(h)+dy*np.sin(h)>=2000: t=r.t; break
    r.stop(); r.wait()
    m=r.m; q=np.array(Q); names=[a+"_joint" for a in R.C.JOINTS] if hasattr(R,"C") else None
    J=np.stack([q[:,m.jnt_qposadr[m.joint(a).id]] for a in names],1)/R.C.SIGN
    P=np.array(r.pose[-len(Q):]); n0=len(r.amps)-len(Q)
    np.savez(f"rec-{n}.npz",root=q[:,:7],J=np.degrees(J),amps=np.array(r.amps[n0:]),dist=(P[:,0]-x)*np.cos(h)+(P[:,1]-y)*np.sin(h),t=t,t0=t0)
    return n,t,t0,len(Q),q[0,:7].round(3).tolist(),float(max(r.amps)),float(P[-1,1]-y)
if __name__=='__main__':
    R.W.build()
    with mp.Pool(4) as p:
        for o in p.imap(go,G): print(o)
