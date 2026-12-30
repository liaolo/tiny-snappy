import bpy,math,sys,random
from mathutils import Vector
P=7.0
import os
EV=os.environ.get('EV','A')
Z=dict(a='a',o='a2',k='k',w='w')
VAR={n:[[Z[c] for c in row] for row in g.split()] for n,g in dict(A='aaa aka aka ooo',B='aaa akw akk ooo',C='kak akw aka kok',D='aaa kwa kka ooo').items()}
OUT=sys.argv[sys.argv.index('--')+1]
bpy.ops.wm.read_factory_settings(use_empty=True)
sc=bpy.context.scene
PAL=dict(g='#8b93a1',g2='#7f8795',d='#575e6e',d2='#4d5463',w='#f6f4ef',w2='#e9e6df',p='#f09aa6',n='#e9808f',k='#14161d',
 a='#5fd0ff',a2='#2f9fe6',c='#f2604c',c2='#d94a38',b='#ffd34d',m='#3c4150')
def lin(h):
    h=h.lstrip('#');v=[int(h[i:i+2],16)/255 for i in(0,2,4)]
    return [x/12.92 if x<=.04045 else((x+.055)/1.055)**2.4 for x in v]+[1]
names=list(PAL);mats=[]
for n in names:
    m=bpy.data.materials.new(n);m.use_nodes=True;b=m.node_tree.nodes.get('Principled BSDF')
    b.inputs['Base Color'].default_value=lin(PAL[n]);b.inputs['Roughness'].default_value=.85
    if 'Specular IOR Level' in b.inputs:b.inputs['Specular IOR Level'].default_value=.15
    if n in('a','a2'):
        b.inputs['Emission Color'].default_value=lin(PAL[n]);b.inputs['Emission Strength'].default_value=.12
    mats.append(m)
root=[]
Q=[];occ=set();seen=set()
def box(*a):
    Q.append(a)
    for i in range(a[1],a[4]):
        for j in range(a[2],a[5]):
            for k in range(a[3],a[6]):occ.add((i,j,k))
N=dict(x=(1,0,0),X=(-1,0,0),f=(0,-1,0),b=(0,1,0),t=(0,0,1),u=(0,0,-1))
def emit(nm,x0,y0,z0,x1,y1,z1,fn):
    V=[];F=[];M=[]
    def q(pts,face,i,j,k):
        key=(face,i,j,k);d=N[face]
        if key in seen or (i+d[0],j+d[1],k+d[2]) in occ:return
        seen.add(key)
        s=len(V);V.extend([(a*P,b*P,c*P) for a,b,c in pts]);F.append((s,s+1,s+2,s+3));M.append(names.index(fn(face,i,j,k)))
    for j in range(y0,y1):
        for k in range(z0,z1):
            q([(x1,j,k),(x1,j+1,k),(x1,j+1,k+1),(x1,j,k+1)],'x',x1-1,j,k)
            q([(x0,j,k),(x0,j,k+1),(x0,j+1,k+1),(x0,j+1,k)],'X',x0,j,k)
    for i in range(x0,x1):
        for k in range(z0,z1):
            q([(i,y0,k),(i+1,y0,k),(i+1,y0,k+1),(i,y0,k+1)],'f',i,y0,k)
            q([(i,y1,k),(i,y1,k+1),(i+1,y1,k+1),(i+1,y1,k)],'b',i,y1-1,k)
        for j in range(y0,y1):
            q([(i,j,z1),(i+1,j,z1),(i+1,j+1,z1),(i,j+1,z1)],'t',i,j,z1-1)
            q([(i,j,z0),(i,j+1,z0),(i+1,j+1,z0),(i+1,j,z0)],'u',i,j,z0)
    me=bpy.data.meshes.new(nm);me.from_pydata(V,[],F)
    for m in mats:me.materials.append(m)
    me.polygons.foreach_set('material_index',M);me.update()
    o=bpy.data.objects.new(nm,me);sc.collection.objects.link(o);root.append(o)
def tone(a,i,j,k):
    # sparse two-tone fleck so big faces read as pixels
    h=(i*73856093^j*19349663^k*83492791)&0xffff
    return a
# ---------- head: x -7..7, y -10..-1, z 7..19
HX,HY0,HY1,HZ0,HZ1=7,-10,-1,7,19
def head(f,i,j,k):
    a='g'
    r=k-HZ0
    if f=='f':
        if 3<=r<=6 and -5<=i<=4:return 'k'
        if r<=2:a='p' if r==2 and i in(-6,-5,4,5) else 'w'
        if r>=7:
            # off-centre stepped blaze
            w={7:(-1,1),8:(-1,1),9:(-1,0),10:(0,0),11:(0,0)}[r]
            if w[0]<=i<=w[1]:a='w'
            elif i>=3+ (11-r)//2:a='d'
        elif r>2:a='d' if i>=5 else 'g'
    elif f=='x':   # its left side: dark cheek patch stepping down
        a='d' if r>=3+max(0,(j-HY0-2))else 'g'
        if r<=2 and j<HY0+4-r:a='w'
    elif f=='X':
        if r<=2 and j<HY0+4-r:a='w'
        if r in(4,6) and HY0+2<=j<HY0+5:a='d'
        if r>=11-max(0,j-HY0-5):a='d'
    elif f=='t':
        if i>=3 :a='d'
        elif i==0 and j<HY0+3:a='w'
    elif f=='b':
        if i>=3 and r>=8:a='d'
    elif f=='u':a='w'
    return tone(a,i,j,k)
box('head',-HX,HY0,HZ0,HX,HY1,HZ1,head)
# eyes live on the screen, flush 0.15 px proud
def eye(x0,out):
    def fn(f,i,j,k):
        r=k-HZ0-3
        c=(i-x0) if out>0 else 2-(i-x0)     # 0 = inner column
        q=i-x0;o=(q if out>0 else 2-q)  # o: 0 inner, 2 outer
        G=VAR[EV]
        return G[3-r][o]
    V=[]
    return fn
def flat(nm,x0,z0,x1,z1,y,fn):
    V=[];F=[];M=[]
    for i in range(x0,x1):
        for k in range(z0,z1):
            s=len(V);V+= [(a*P,y*P,c*P) for a,c in((i,k),(i+1,k),(i+1,k+1),(i,k+1))];F.append((s,s+1,s+2,s+3));M.append(names.index(fn('f',i,0,k)))
    me=bpy.data.meshes.new(nm);me.from_pydata(V,[],F)
    for m in mats:me.materials.append(m)
    me.polygons.foreach_set('material_index',M)
    o=bpy.data.objects.new(nm,me);sc.collection.objects.link(o);root.append(o)
flat('eyeR',-4,HZ0+3,-1,HZ0+7,HY0-.02,eye(-4,-1))
flat('eyeL',1,HZ0+3,4,HZ0+7,HY0-.02,eye(1,1))
# muzzle (below the screen) and nose
def muz(f,i,j,k):
    r=k-HZ0
    if f=='f' and r==2 and i in(-1,0):return 'n'
    if f=='f' and r==1 and i in(-2,1):return 'm'
    if f=='f' and r==0 and i in(-1,0):return 'm'
    if f=='t' and i in(-1,0):return 'n'
    return tone('w',i,j,k)
box('muzzle',-3,HY0-2,HZ0,3,HY0,HZ0+3,muz)
# stepped ears
for s in(1,-1):
    o='d' if s>0 else 'g'
    def ear(f,i,j,k,s=s,o=o):
        q=i if s>0 else -1-i
        if f=='f' and 4<=q<=5 and k<HZ1+2:return 'p'
        return tone(o,i,j,k)
    a=(3,7) if s>0 else(-7,-3);c=(4,6) if s>0 else(-6,-4)
    box('ear',a[0],-7,HZ1,a[1],-5,HZ1+2,ear)
    box('ear3',c[0],-7,HZ1+2,c[1],-5,HZ1+3,ear)
# ---------- collar
box('collar',-6,-1,6,6,0,14,lambda f,i,j,k:'c2' if (i+k)%4==0 else 'c')
# ---------- body x -6..6, y 0..14, z 6..14
def body(f,i,j,k):
    a='g'
    r=k-6
    if r<=1 and f!='t':a='w'
    if f in'xX':
        if r==2 and j%4<2:a='w'
        if r>=7-[0,1,2,3,3,2,1,0,0,1,2,2,1,0][j] and r>2:a='d'
    if f=='t':a='d' if [2,3,4,5,5,4,3,2,2,3,4,4,3,2][j]>abs(i+.5) else 'g'
    if f=='b' and r>=2 and abs(i+.5)<2 and r>=6:a='d'
    return tone(a,i,j,k)
box('body',-6,0,6,6,14,14,body)
# ---------- legs with a one-pixel hip block outside the body
def leg(sock,toe):
    def fn(f,i,j,k):
        if k<sock:
            if f=='f' and k==0 and i in(3,5,-4,-6):return 'd'
            return tone('w',i,j,k)
        return tone('g',i,j,k)
    return fn
for x0,x1,s in((2,7,1),(-7,-2,-1)):
    box('legF',x0,0,0,x1,4,9,leg(3 if s>0 else 2,1))
    box('legB',x0,9,0,x1,13,10,leg(2 if s>0 else 4,1))
    for y in(0,9):box('paw',x0,y-1,0,x1,y,2,leg(3,1))
# ---------- stepped tail
def tail(f,i,j,k):
    if k>=20:return 'w'
    return 'd' if 13<=k<15 or 17<=k<19 else 'g'
for y,z0,z1 in((14,11,13),(15,12,15),(16,13,18),(17,16,20),(18,18,22)):
    box('tail',-1,y,z0,1,y+2,z1,tail)
for a in Q:emit(*a)
# ---------- stage
def lamp(kind,loc,e,size=0,rot=None):
    l=bpy.data.lights.new(kind,kind);l.energy=e
    if kind=='SUN':l.angle=.12
    o=bpy.data.objects.new('l',l);sc.collection.objects.link(o);o.rotation_euler=(Vector((0,0,0))-Vector(loc)).to_track_quat('-Z','Y').to_euler()
lamp('SUN',(-5,-7,9),2.0);lamp('SUN',(7,-5,3),.45)
w=bpy.data.worlds.new('w');sc.world=w;w.use_nodes=True;w.node_tree.nodes['Background'].inputs[0].default_value=(1,1,1,1);w.node_tree.nodes['Background'].inputs[1].default_value=.5
pm=bpy.data.meshes.new('floor');pm.from_pydata([(-3e3,-3e3,-.1),(3e3,-3e3,-.1),(3e3,3e3,-.1),(-3e3,3e3,-.1)],[],[(0,1,2,3)])
fl=bpy.data.objects.new('floor',pm);fl.is_shadow_catcher=True;sc.collection.objects.link(fl)
sc.render.engine='CYCLES';sc.cycles.samples=96;sc.cycles.use_denoising=True;sc.render.threads_mode='FIXED';sc.render.threads=6
sc.render.film_transparent=True;sc.view_settings.view_transform='Standard'
cam=bpy.data.objects.new('c',bpy.data.cameras.new('c'));sc.collection.objects.link(cam);sc.camera=cam;cam.data.clip_end=1e4
mn=[1e9]*3;mx=[-1e9]*3
for o in root:
    for v in o.data.vertices:
        for t in range(3):mn[t]=min(mn[t],v.co[t]);mx[t]=max(mx[t],v.co[t])
print('SIZE',[round(b-a,1) for a,b in zip(mn,mx)],mn,mx)
T=Vector((0,28,78))
A=[(o,p) for o in root for p in o.data.polygons]
m=sum(p.area for o,p in A)*1.6*1.27e-3;y=sum(p.area*p.center[1] for o,p in A)*1.6*1.27e-3
parts=[(100,48),(53.6,19),(53.6,72),(13,48),(42,-62),(26,-40),(6,-40)]
M=m+sum(a for a,b in parts);print('SIZE shell g',m,'total',M,'cog y',(y+sum(a*b for a,b in parts))/M,'feet -7..91')
def shot(nm,d,w,h,ortho=None,lens=70,dist=640,t=T):
    d=Vector(d).normalized();cam.location=t+d*dist;cam.rotation_euler=(-d).to_track_quat('-Z','Y').to_euler()
    cam.data.type='ORTHO' if ortho else 'PERSP'
    if ortho:cam.data.ortho_scale=ortho
    cam.data.lens=lens;sc.render.resolution_x=w;sc.render.resolution_y=h;sc.render.filepath=f'{OUT}/{nm}.png';bpy.ops.render.render(write_still=True)
if 'EV' in os.environ:
    sc.cycles.samples=24;shot('ev'+EV,(-.3,-1,.15),560,480,lens=88,dist=560,t=Vector((0,-30,90)));sys.exit()
shot('hero',(-.62,-1,.36),1500,1400,lens=88,dist=640,t=Vector((0,14,74)))
for n,d in(('front',(0,-1,0)),('side',(-1,0,0)),('back',(0,1,0))):
    if n=='back':lamp('SUN',(-4,8,7),2.0)
    shot(n,d,700,560,ortho=260)
