"""My joint angles in the project's own simulation: from the crouch, 2 m, 40 ms delay, newest weight."""
import sys, os; os.environ["GRAMS"]="624"
S=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..'))+'/'
sys.path[:0]=[S+'simple12/firmware/sim', S+'motor-comparison/speed-study']
import numpy as np, multiprocessing as mp
import walk as W, race, sprint
from fast import bot
assert W.LIB.exists()
def one(a):
    f,k,delay=a; W.D.use(""); p,pw,o=race.saved(f); p=np.array(p); r=W.Robot(k); r.go(1); r.wait()
    m=bot.model(12)[0]; import mujoco; b=bot.Bot(12,m=m,d=mujoco.MjData(m),stall=1.0,trim=np.zeros(16)); b.place(bot.middle(p[:16]))
    old=np.array(r.buf); goal=b.out[:12].copy(); s={'i':0,'q':[old.copy()]*delay}; yaw0=r.pose[-1][2]
    def ang():
        i=s['i']; s['i']+=1
        if i<50: c=old+(goal-old)*i/50
        else:
            sprint.step(b,p,1,(0,0,0,0),(0,0,0),float(np.clip(-(r.pose[-1][2]-yaw0)*.12,-.9,.9))); c=b.out[:12].copy()
        s['q'].append(c); c=s['q'].pop(0); return np.radians((c+r.trim)*W.C.SIGN)[r.order]
    r.angles=ang
    for _ in range(50): r.tick()
    r.log=True; h=np.radians(yaw0); x,y,_=r.pose[-1]; n0=len(r.amps); t0=r.t; T=[]
    while r.t-t0<40 and r.up>.5:
        r.tick(); dx,dy=r.pose[-1][0]-x,r.pose[-1][1]-y; T.append(dx*np.cos(h)+dy*np.sin(h))
        if T[-1]>=2000: break
    A=np.array(r.amps[n0:]); i=100; return r.t-t0,(T[-1]-T[i])/(len(T)-1-i)*50,abs(dy*np.cos(h)-dx*np.sin(h))/10,A.mean(),A.max(),(A>3).mean(),(A>3.6).mean(),r.up,len(r.touch),r.m.body_mass.sum()*1000
if __name__=='__main__':
    print('order',W.C.JOINTS, 'sign',W.C.SIGN, 'mine',bot.SIGN[:12])
    with mp.Pool(6) as P:
        for f in ('L3','L36','L36again'):
            for dl in (0,2):
                a=np.array(P.map(one,[(f,k,dl) for k in range(200,224)])); print(f,'delay',dl*20,'ms: 2 m median %.1f worst %.1f s | %.0f mm/s | side %.0f/%.0f cm | A mean %.2f peak %.1f/%.1f over3 %.0f%% over3.6 %.0f%% | min up %.2f, touched floor %d, not there %d, %.0f g'%(np.median(a[:,0]),a[:,0].max(),np.median(a[:,1]),np.median(a[:,2]),a[:,2].max(),a[:,3].mean(),np.median(a[:,4]),a[:,4].max(),a[:,5].mean()*100,a[:,6].mean()*100,a[:,7].min(),(a[:,8]>0).sum(),(a[:,0]>=39.9).sum(),a[:,9].mean()),flush=True)
