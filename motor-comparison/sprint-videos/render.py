import sys,os,subprocess; HERE=os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0,HERE+"/../current-12-vs-16")
import numpy as np, mujoco, bot, scenes
from PIL import Image,ImageDraw,ImageFont
D={n:np.load(f"{HERE}/rec-{n}.npz") for n in("original","first","fast","sprint")}
T={n:float(D[n]["t"]) for n in D}
F=lambda s,b=1:ImageFont.truetype("/System/Library/Fonts/HelveticaNeue.ttc",s,index=b)
INK,SOFT,RED,BG=(28,28,30),(95,95,100),(196,44,28),(246,246,244)
def scene(L):
    A=[bot.robot_xml(12,f"{n}_",y,True) for n,y in L]
    w=max(abs(y) for _,y in L)+.22; ln=""
    for i in range(0,5): ln+=f'<geom type="box" size="{.008 if i in(0,4) else .003} {w} .0004" pos="{i*.5} 0 .0004" rgba="{".77 .17 .11 1" if i==4 else ".35 .35 .37 1"}" contype="0" conaffinity="0"/>'
    m=mujoco.MjModel.from_xml_string(f'<mujoco><compiler angle="radian"/>{scenes.PICT}{bot.HEAD}<asset>{scenes.TILE}{"".join(a[0] for a in A)}</asset><worldbody><light pos="1 -1.5 3" dir="0 .4 -.9" directional="true" diffuse=".42 .42 .42" castshadow="true"/><geom name="floor" type="plane" size="9 9 .1" material="t" contype="0" conaffinity="0"/>{ln}{"".join(a[1] for a in A)}</worldbody></mujoco>')
    d=mujoco.MjData(m); I={n:(m.jnt_qposadr[m.joint(n+"_root").id],[m.jnt_qposadr[m.joint(f"{n}_{j}").id] for j in JN]) for n,_ in L}; return m,d,I
JN=bot.joints(12) if hasattr(bot,"joints") else [f"yaw_{l}" for l in bot.LEGS]+[f"leg_{l}.lift" for l in bot.LEGS]+["arm_l.roll","arm_r.roll","arm_l.claw","arm_r.claw"]
def put(d,I,n,i,y):
    r=D[n];i=max(0,min(i-16,len(r["J"])-1));a,j=I[n];d.qpos[a:a+7]=r["root"][i];d.qpos[a]-=r["root"][0][0];d.qpos[a+1]+=y-r["root"][0][1];d.qpos[j]=np.radians(r["J"][i]*bot.SIGN[:12]);return i
def tx(g,xy,t,f,c=INK,a="mm"): g.text(xy,t,font=f,fill=c,anchor=a)
FOOT="Physics simulation, real part shapes and weights. The real robot isn't built yet."
def ff(out,fps): return subprocess.Popen(["/opt/homebrew/bin/ffmpeg","-y","-loglevel","error","-f","rawvideo","-pix_fmt","rgb24","-s","1920x1080","-r",str(fps),"-i","-","-c:v","libx264","-profile:v","high","-crf","21","-preset","veryfast","-pix_fmt","yuv420p","-movflags","+faststart",out],stdin=subprocess.PIPE)
def duel(only=None):
    N=("original","sprint");V=[scene([(n,0)]) for n in N];R=[mujoco.Renderer(v[0],760,956) for v in V];tab={"original":"Original walk","sprint":"Fastest sprint"}
    end=int((T["sprint"]+2)*50)
    for f in (range(0,end) if only is None else only):
        im=Image.new("RGB",(1920,1080),BG);g=ImageDraw.Draw(im);t=f*.02
        for k,(n,(m,d,I),r) in enumerate(zip(N,V,R)):
            i=put(d,I,n,f,0);mujoco.mj_forward(m,d);c=mujoco.MjvCamera();c.azimuth,c.elevation,c.distance=140,-20,.78
            lo=max(0,i-25);c.lookat[:]=[D[n]["root"][lo:i+26,0].mean()-D[n]["root"][0,0],D[n]["root"][lo:i+26,1].mean()-D[n]["root"][0,1],.05]
            r.update_scene(d,c);im.paste(Image.fromarray(r.render()),(k*964,120));x=478+964*k
            tx(g,(x,60),tab[n],F(58));done=t>=T[n];s=min(t,T[n]);dist=max(0,min(2,D[n]["dist"][i]/1000))
            g.rounded_rectangle((x-250,800,x+250,866),18,fill=BG);tx(g,(x,833),(f"2 metres in {T[n]:.1f} s" if done else f"{s:.1f} s   {dist:.2f} m"),F(46),RED if done else INK)
            y=925+58*k;tx(g,(60,y),tab[n],F(32),INK,"lm");g.rounded_rectangle((330,y-13,1700,y+13),13,fill=(215,215,212));g.rounded_rectangle((330,y-13,330+max(26,1370*dist/2),y+13),13,fill=RED if k else INK);tx(g,(1730,y),"2 m",F(30,0),SOFT,"lm")
        tx(g,(960,1048),FOOT+"  Real-time speed.",F(26,0),SOFT);yield im
def race(only=None):
    L=[("original",.57),("first",.19),("fast",-.19),("sprint",-.57)];tab=dict(original="Original",first="First upgrade",fast="Fast",sprint="Sprint")
    m,d,I=scene(L);r=mujoco.Renderer(m,840,1920);ts=list(np.arange(0,T["sprint"]+1,.04))+list(np.arange(T["sprint"]+1,T["original"]+2,.2))
    for j in (range(len(ts)) if only is None else only):
        t=ts[j];f=int(round(t*50));sp=1 if t<T["sprint"]+1 else 5
        im=Image.new("RGB",(1920,1080),BG);g=ImageDraw.Draw(im);
        for n,y in L: put(d,I,n,f,y)
        mujoco.mj_forward(m,d);c=mujoco.MjvCamera();c.azimuth,c.elevation,c.distance=90,-40,2.75;c.lookat[:]=[.93,-.04,0];r.update_scene(d,c);im.paste(Image.fromarray(r.render()),(0,90))
        tx(g,(60,46),"2 metre race, same motors",F(50),INK,"lm");tx(g,(1860,46),f"{t:.1f} s"+("" if sp==1 else "   (5x speed)"),F(46),RED,"rm")
        for n,y in L:
            e=np.radians(40);dy=y+.04;dep=2.75+dy*np.cos(e);foc=420/np.tan(np.radians(15));px=960+foc*(-.2-.93)/dep;py=90+420-foc*dy*np.sin(e)/dep
            w=F(32).getlength(tab[n]);g.rounded_rectangle((px-w-24,py-26,px+12,py+22),12,fill=BG);tx(g,(px-6,py-2),tab[n],F(32),INK,"rm")
        for k,(n,_) in enumerate(L):
            x=240+480*k;i=max(0,min(f-16,len(D[n]["dist"])-1));dn=t>=T[n];tx(g,(x,960),tab[n],F(36));tx(g,(x,1004),f"{T[n]:.1f} s" if dn else f"{max(0,min(2,D[n]['dist'][i]/1000)):.2f} m",F(36),RED if dn else SOFT)
        tx(g,(960,1053),FOOT,F(25,0),SOFT);yield im
if __name__=="__main__":
    w=sys.argv[1];fn=dict(duel=duel,race=race)[w]
    if len(sys.argv)>3:
        for q,im in zip(sys.argv[3:],fn([int(v) for v in sys.argv[3:]])): im.save(f"{HERE}/fr-{w}-{q}.png")
    else:
        p=ff(sys.argv[2],50 if w=="duel" else 25);last=None
        for im in fn(): last=im.tobytes();p.stdin.write(last)
        for _ in range(75 if w=="duel" else 60): p.stdin.write(last)
        p.stdin.close();print(w,p.wait(),T)
