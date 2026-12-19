"""Kinematic replay. Obstacles here are ideal point returns in the map frame."""
from planner import *
from mission import read
from PIL import ImageDraw,ImageFont
from scipy.spatial import cKDTree
m=read('demo/mission.json')
g=Grid('demo/prior.yaml',m['hazards'])
q=np.load('policy.npy',allow_pickle=False)
phi=np.linspace(0,2*np.pi,60)
ring=np.stack([np.cos(phi),np.sin(phi)],axis=1)
pose=np.zeros(3)
trace=[pose[:2].copy()]
plans=[];replans=0;wait=0;gap=1e5
guard=CrossingGuard();step=0
for j,goal in enumerate(m['goals']):
    path=None
    for tick in range(1100):
        if np.linalg.norm(pose[:2]-goal)<.24: break
        rock=ring*.70+[10.6,.1]
        cross=ring*.32+[2.,-3.6+.065*step]
        pts=np.vstack([rock,cross])
        pts=pts[np.linalg.norm(pts-pose[:2],axis=1)<5.]
        gap=min(gap,np.linalg.norm(pose[:2]-[2.,-3.6+.065*step])-.32)
        step+=1
        if guard.hold(step*.2,pts,pose):
            wait+=1;continue
        if len(pts) and np.min(np.linalg.norm(pts-pose[:2],axis=1))<.73:
            wait+=1;continue
        if path is not None and len(pts):
            near=np.linalg.norm(path-pose[:2],axis=1).argmin()
            if cKDTree(pts).query(path[near:])[0].min()<.64:
                path=None;replans+=1
        if path is None:
            b=g.overlay(pts)
            path=g.route(pose[:2],goal,b)
            plans.append(path)
        try:(v,w),arc,state=select(q,g,b,pose,path,pts,0)
        except ValueError:
            path=None;wait+=1;continue
        pose[:2]=arc[1]
        pose[2]=wrap(pose[2]+.2*w)
        trace.append(pose[:2].copy())
    else:raise AssertionError((goal,pose,state))
    print('Reached',goal,'after',tick,'ticks on leg',j+1)
print('Replans',replans,'hold ticks',wait,'minimum centre to moving obstacle surface (m)',round(gap,3))
assert gap>.64 and replans
im=Image.new('RGB',(1440,666),'#f4f6f5')
d=ImageDraw.Draw(im)
def font(n):
    try:return ImageFont.truetype('DejaVuSans.ttf',n)
    except OSError:return ImageFont.load_default()
def xy(p):
    return (110+p[0]*60,340-p[1]*60)
def disk(p,r,color):
    x,y=xy(p);r*=60
    d.ellipse((x-r,y-r,x+r,y+r),fill=color)
d.text((56,30),'OSR   /   Waypoint route with a moving obstacle',fill='#113443',font=font(32))
d.text((56,80),'Kinematic test   •   Mars demo grid   •   0.05 m per cell   •   All three goals reached',fill='#48616c',font=font(21))
for x in range(21):
    d.line([xy([x,-3.6]),xy([x,3.6])],fill='#dce5e6')
for y in range(-3,4):d.line([xy([0,y]),xy([20,y])],fill='#dce5e6')
for x,y,r in [(4,0,.85),(16,-.4,.95)]:disk((x,y),r,'#677887')
disk((8,0),.5,'#db6d37')
disk((10.6,.1),.7,'#a75236')
for x in np.arange(-3.5,3.6,.26):disk((2,x),.045,'#c14174')
disk((2,0),.32,'#c14174')
for part in plans:d.line(list(map(xy,part)),fill='#8aaee7',width=5)
d.line(list(map(xy,trace)),fill='#008879',width=6)
for n,p in enumerate([[0,0]]+m['goals']):
    disk(p,.139,'#142f46')
    x,y=xy(p)
    d.text((x-30,y+24),['Start','6 m','13 m','20 m'][n],fill='#142f46',font=font(20))
for i,(s,c) in enumerate([('A* plans','#8aaee7'),('RL track','#008879'),('Crossing','#c14174'),('Marked hole','#db6d37'),('Unlisted rock','#a75236'),('Known rocks','#677887')]):
    x=55+230*i
    d.rectangle((x,612,x+18,630),fill=c)
    d.text((x+29,608),s,fill='#113443',font=font(19))
im.save('Rover_route.png')
