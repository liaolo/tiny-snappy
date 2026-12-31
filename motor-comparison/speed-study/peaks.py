import sys, numpy as np, flow
J="LMh RMh LRh RRh LMl RMl LRl RRl Larm Rarm Lcl Rcl".split()
def see(name,sim,k,style=0):
    b=flow.Brain(style,1.0); q=b.tick(0.); r=flow.SIMS[sim](k,q); 
    for _ in range(15): r.tick(q)
    A=[];L=[];Q=[]; last=r.pose()[2]; rate=0
    def go(done,most=1500):
        nonlocal last,rate
        for i in range(most):
            A.append(r.tick(b.tick(rate))); L.append(r.load.copy()); Q.append(b.out()); h=r.pose()[2]; rate=((h-last+180)%360-180)/.02; last=h
            if done(i): break
    if name=='up': b.L.go(b.a,1); go(lambda i:b.still())
    else:
        b.L.play(b.a,name.encode()); go(lambda i:b.playing()==name); s=len(A); go(lambda i:i>250); A[:s]=[0]*s
    i=int(np.argmax(A)); T=np.array(A); d=(Q[i]-Q[max(i-1,0)])/.02
    print(name,sim,k,'peak %.2f at %.2f s, over3 %.2f s'%(A[i],i*.02,(T>3).sum()*.02),'load%',{J[j]:round(L[i][j]*100) for j in np.argsort(-L[i])[:6]},'deg/s',{J[j]:round(d[j]) for j in range(12) if abs(d[j])>5}, 'trim', np.round(r.trim if sim=='project' else r.b.trim,1).tolist()[:8])
for sim in ('project','own'):
    R=[]
    for k in (200,204,208,212,216,220): see('up',sim,k)
for k in range(200,224,3): see('left','project',k)
for k in range(200,224,5): see('look_down','project',k)
