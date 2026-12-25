import xml.etree.ElementTree as ET, numpy as np, math, sys, yaml, os, re
from PIL import Image, ImageDraw
R = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..') + '/'
def pose(e):
    p=e.find('pose') if e is not None else None
    if p is None or not p.text: return np.eye(4)
    v=[float(t) for t in p.text.split()]; x,y,z,r,pi,ya=v
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(pi),math.sin(pi),math.cos(ya),math.sin(ya)
    M=np.eye(4); M[:3,:3]=np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]]); M[:3,3]=[x,y,z]; return M
def hull(P):
    P=sorted(map(tuple,P)); 
    if len(P)<3: return P
    def h(P):
        o=[]
        for p in P:
            while len(o)>1 and (o[-1][0]-o[-2][0])*(p[1]-o[-2][1])-(o[-1][1]-o[-2][1])*(p[0]-o[-2][0])<=0: o.pop()
            o.append(p)
        return o[:-1]
    return h(P)+h(P[::-1])
def polys(world,z,kind='collision'):
    out=[]
    w=ET.parse(R+'xju_simu/worlds/'+world+'.sdf').getroot().find('world')
    for m in w.findall('model'):
        Mm=pose(m)
        for l in m.findall('link'):
            Ml=Mm@pose(l)
            for c in l.findall(kind):
                Mc=Ml@pose(c); g=c.find('geometry')
                b=g.find('box'); cy=g.find('cylinder')
                if b is not None: s=[float(t)/2 for t in b.find('size').text.split()]; V=np.array([[i*s[0],j*s[1],k*s[2],1] for i in(-1,1) for j in(-1,1) for k in(-1,1)])
                elif cy is not None:
                    r=float(cy.find('radius').text); L=float(cy.find('length').text)/2; V=np.array([[r*math.cos(t),r*math.sin(t),k*L,1] for t in np.linspace(0,2*math.pi,24,endpoint=False) for k in(-1,1)])
                else: continue
                P=(Mc@V.T).T[:,:3]
                if P[:,2].min()<=z<=P[:,2].max(): out.append((m.get('name'),hull(P[:,:2])))
    return out
def loadmap(name):
    y=yaml.safe_load(open(R+'xju_slam/map/'+name+'.yaml')); f=open(R+'xju_slam/map/'+y['image'],'rb').read()
    m=re.match(rb'P5\s+(?:#.*\s+)*(\d+)\s+(\d+)\s+(\d+)\s',f); w,h=int(m[1]),int(m[2]); return np.frombuffer(f[m.end():m.end()+w*h],np.uint8).reshape(h,w)[::-1],y['resolution'],y['origin']
def raster(P,g,r,o,fill=True):
    im=Image.new('L',(g.shape[1],g.shape[0]),0); d=ImageDraw.Draw(im)
    for n,p in P:
        q=[((x-o[0])/r,(y-o[1])/r) for x,y in p]
        if len(q)>2: d.polygon(q,fill=255 if fill else None,outline=255)
    return np.array(im)>0
