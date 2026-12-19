"""Seeded tabular Q-learning with a discretised bearing and obstacle simulator."""
import numpy as np
from pathlib import Path
from planner import ACTIONS

def train(seed=37,episodes=52000):
    rng=np.random.default_rng(seed)
    q=np.zeros((9,8,8,5))
    visits=np.zeros_like(q)
    for episode in range(episodes):
        b,scan,image=map(int,rng.integers([9,8,8]))
        for step in range(16):
            s=(b,scan,image)
            a=int(rng.integers(5)) if rng.random()<max(.12,.95-episode/52000) else int(q[s].argmax())
            visits[s+(a,)]+=1
            v,w=ACTIONS[a]
            moving=v>0
            hit=moving and ((scan|image)&(1<<(a-1)))
            nb=max(0,min(8,b-(a-2 if moving else (1 if a==4 else -1))))
            progress=abs(b-4)-abs(nb-4)
            reward=1.3*progress-.55*abs(nb-4)-.24
            if moving:reward+=v*6-(.65 if a!=2 else 0)
            if moving and abs(b-4)>=3:reward-=4.5
            if not moving and abs(b-4)<=1 and (scan|image)==0:reward-=2.5
            if hit:reward=-10.
            # Shift visible sectors after turning, resample on forward progress.
            if moving: ns,ni=map(int,rng.integers(8,size=2)) if rng.random()<.45 else (0,0)
            elif a==0:ns,ni=(scan<<1)&7,(image<<1)&7
            else:ns,ni=scan>>1,image>>1
            future=0 if hit or step==15 else .56*q[nb,ns,ni].max()
            q[s][a]+=.13*(reward+future-q[s][a])
            if hit:break
            b,scan,image=nb,ns,ni
    print('Visited state/actions',np.count_nonzero(visits),'of',q.size)
    print('Clear-sector choices',q[:,0,0].argmax(1))
    return q

if __name__=='__main__':np.save(Path(__file__).with_name('policy.npy'),train())
