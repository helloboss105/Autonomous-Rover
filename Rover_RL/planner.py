"""Metric maps and finite-horizon skid/steer arc selection, independent of ROS."""
import heapq, math
from pathlib import Path
import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt

RADIUS = .64  # model envelope plus clearance, metres
def wrap(a):
    return (a+math.pi)%(2*math.pi)-math.pi

class Grid:
    def __init__(self,filename,hazards=()):
        p=Path(filename)
        y=yaml.safe_load(p.read_text())
        self.r=float(y['resolution'])
        self.origin=np.array(y['origin'][:2],float)
        if abs(y['origin'][2])>1e-7 or y.get('mode','trinary')!='trinary' or self.r<=0:
            raise ValueError('Need axis-aligned trinary occupancy map')
        im=np.asarray(Image.open(p.parent/y['image']).convert('RGBA'))[::-1]
        self.gray=im[:,:,:3].mean(2)
        probability=self.gray/255 if y.get('negate',0) else 1-self.gray/255
        free=(probability<float(y['free_thresh'])) & (im[:,:,3]==255)
        self.h,self.w=free.shape
        self.block=~free
        self.mark(self.block,hazards)
        self.static=self.inflate(self.block)
    def cell(self,xy):
        return np.floor((np.asarray(xy)-self.origin)/self.r).astype(int)
    def world(self,ij):
        return self.origin+(np.asarray(ij)+.5)*self.r
    def mark(self,b,hazards):
        for x,y,r in hazards:
            if not np.isfinite([x,y,r]).all() or r<=0: raise ValueError('Invalid hazard')
            u,v=self.cell([x,y])
            k=math.ceil(r/self.r)+1
            if not(0<=u<self.w and 0<=v<self.h):raise ValueError('Hazard outside map')
            a,c=max(0,u-k),max(0,v-k)
            z=b[c:v+k+1,a:u+k+1]
            j,i=np.indices(z.shape)
            z[:]|=np.hypot(i+a-u,j+c-v)<=r/self.r+1
    def inflate(self,b):
        return distance_transform_edt(np.pad(~b,1))[1:-1,1:-1]*self.r<=RADIUS+self.r*.71
    def overlay(self,points,hazards=()):
        b=self.block.copy()
        if len(points):
            u,v=self.cell(points).T
            ok=(u>=0)&(v>=0)&(u<self.w)&(v<self.h)
            b[v[ok],u[ok]]=True
        self.mark(b,hazards)
        return self.inflate(b)
    def route(self,start,end,blocked=None):
        b=self.static if blocked is None else blocked
        a,g=[tuple(map(int,self.cell(x))) for x in (start,end)]
        for x,y in (a,g):
            if not(0<=x<self.w and 0<=y<self.h) or b[y,x]:
                raise ValueError('Start or waypoint outside cleared area')
        gx,gy=g
        def h(x,y):
            dx,dy=abs(gx-x),abs(gy-y)
            return max(dx,dy)+.4142135623730951*min(dx,dy)
        queue=[(h(*a),0.,a)]
        cost={a:0.}; parent={}
        while queue:
            _,d,u=heapq.heappop(queue)
            if d>cost[u]:continue
            if u==g:
                path=[u]
                while u!=a:
                    u=parent[u];path.append(u)
                return self.world(path[::-1])
            x,y=u
            for i,j in ((1,0),(0,1),(-1,0),(0,-1),(1,1),(-1,1),(-1,-1),(1,-1)):
                v=x+i,y+j
                if not(0<=v[0]<self.w and 0<=v[1]<self.h):continue
                if b[y+j,x+i] or b[y,x+i] or b[y+j,x]:continue
                nd=d+(math.sqrt(2) if i*j else 1.)
                if nd<cost.get(v,math.inf)-1e-10:
                    cost[v]=nd;parent[v]=u
                    heapq.heappush(queue,(nd+h(*v),nd,v))
        raise ValueError('No cleared connection')
    def valid(self,b,pts):
        i,j=self.cell(pts).T
        return bool(((i>=0)&(j>=0)&(i<self.w)&(j<self.h)).all() and not b[j,i].any())

# Steering curvature <= 1/0.45, matching the OSR kinematics. Positive yaw turns left.
ACTIONS=np.array([[0,-.38],[.19,-.31],[.23,0],[.19,.31],[0,.38]])
def rollout(pose,steps=24,dt=.1):
    x,y,h=pose
    t=np.arange(1,steps+1)*dt
    v,w=ACTIONS.T
    theta=h+w[:,None]*(t-dt/2)
    return np.stack([x+np.cumsum(v[:,None]*np.cos(theta)*dt,axis=1),
                     y+np.cumsum(v[:,None]*np.sin(theta)*dt,axis=1)],axis=-1)

def observation(pose,target,points,visual):
    x,y,h=pose
    a=wrap(math.atan2(target[1]-y,target[0]-x)-h)
    bearing=int(np.clip(round(a/.32),-4,4))+4
    sectors=0
    if len(points):
        dx,dy=(np.asarray(points)-[x,y]).T
        ang=wrap(np.arctan2(dy,dx)-h)
        near=np.hypot(dx,dy)<1.25
        for j,mid in enumerate([-.72,0,.72]):
            if np.any(near & (abs(ang-mid)<.42)):sectors|=1<<j
    return bearing,sectors,int(visual)

def select(q,grid,b,pose,route,points,vision):
    dist=np.linalg.norm(route-pose[:2],axis=1)
    start=int(dist.argmin())
    if dist[start]>.45:raise ValueError('Off route')
    target=route[min(len(route)-1,start+max(1,round(.82/grid.r)))]
    state=observation(pose,target,points,vision)
    arcs=rollout(pose)
    for k in np.argsort(-q[state]):
        if 1<=k<=3 and vision&(1<<(k-1)):continue
        if not grid.valid(b,arcs[k]):continue
        if len(points) and np.min(np.linalg.norm(arcs[k,:,None]-points,axis=2))<RADIUS+.06:continue
        return ACTIONS[k],arcs[k],state
    raise ValueError('No valid RL action')

class CrossingGuard:
    """Estimate short-term motion of isolated scan clusters in the map frame."""
    def __init__(self):
        self.history=[]
        self.until=-1.
    def clusters(self,points):
        from scipy.spatial import cKDTree
        from scipy.sparse.csgraph import connected_components
        if len(points)<3:return []
        tree=cKDTree(points)
        graph=tree.sparse_distance_matrix(tree,.17,output_type='coo_matrix')
        n,labels=connected_components(graph,directed=False)
        result=[]
        for label in range(n):
            p=points[labels==label]
            if len(p)<3:continue
            center=(p.min(0)+p.max(0))/2
            r=np.linalg.norm(p-center,axis=1).max()
            if .04<r<1.1:result.append((center,r))
        return result
    def hold(self,t,points,pose):
        if self.history and t<self.history[-1][0]:self.__init__()
        now=self.clusters(points)
        self.history=[(s,c) for s,c in self.history if t-s<=.68]
        if self.history and t-self.history[0][0]>=.28:
            old,prev=self.history[0]
            for c,r in now:
                if not prev:continue
                p,r0=min(prev,key=lambda z:np.linalg.norm(z[0]-c))
                v=(c-p)/(t-old)
                speed=np.linalg.norm(v)
                if not (.09<speed<2.5 and abs(r-r0)<.17):continue
                dt=np.arange(0,3.6,.1)[:,None]
                predicted=c+dt*v
                for forward in (0.,.23):
                    track=pose[:2]+dt*forward*np.array([math.cos(pose[2]),math.sin(pose[2])])
                    sep=np.linalg.norm(predicted-track,axis=1)
                    if sep.min()<r+1.03 and sep.min()<sep[0]-.04:
                        self.until=t+.75
        if not self.history or t>self.history[-1][0]:self.history.append((t,now))
        return t<self.until
