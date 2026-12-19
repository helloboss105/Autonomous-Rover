from planner import *
from mission import read,plan,register
from vision import features,warning
import io,tempfile
from PIL import Image
import time
m=read('demo/mission.json')
g=Grid('demo/prior.yaml',m['hazards'])
q=np.load('policy.npy',allow_pickle=False)
assert q.shape==(9,8,8,5) and np.isfinite(q).all()
assert q[4,0,0].argmax()==2
assert np.max(np.abs(q[4,0,2]-q[4,0,0]))>0
for bad in [[4,0],[8,0],[-99,0],[0,6]]:
    try:g.route([0,0],bad)
    except ValueError:continue
    raise AssertionError(bad)
assert np.isclose(np.linalg.norm(np.diff(g.route([0,0],[2,0]),axis=0),axis=1).sum(),2.)
with tempfile.NamedTemporaryFile(mode='w') as f:
    f.write('0,0,1,1\n10,0,2,1\n0,10,1,0\n10,10,2,0\n');f.flush()
    assert np.allclose(register(f.name)(5,5),[1.5,.5])
def jpg(a):
    s=io.BytesIO();Image.fromarray(a).save(s,format='JPEG');return features(s.getvalue())
a=np.full((360,640,3),156,dtype='uint8')
ref=jpg(a);a[215:340,235:405]=12
assert warning(ref,ref)==0 and warning(jpg(a),ref)&2
print('PASS blocked goals, known straight distance, street alignment, synthetic dark patch')
phi=np.linspace(0,2*np.pi,80)
points=[10.6,.1]+.7*np.stack([np.cos(phi),np.sin(phi)],axis=1)
b=g.overlay(points)
before=g.route([9.3,-.7],[13,0])
after=g.route([9.3,-.7],[13,0],b)
assert not g.valid(b,before) and g.valid(b,after)
assert g.valid(g.overlay([]),before)
print('PASS unlisted rock forces detour and disappears on clearing')
pose=np.array([0.,0.,0.])
for goal in m['goals']:
    path=g.route(pose[:2],goal,b)
    for t in range(1200):
        if np.linalg.norm(pose[:2]-goal)<.24:break
        (v,w),arc,state=select(q,g,b,pose,path,points,0)
        pose[:2]=arc[1]
        pose[2]=wrap(pose[2]+w*.2)
        assert g.valid(b,pose[None,:2])
    else:raise AssertionError((goal,pose,state))
    print('PASS kinematic goal',goal,'steps',t,'error m',round(np.linalg.norm(pose[:2]-goal),3))
from streets import render
extract={'elements':[{'tags':{'highway':'path'},'geometry':[{'lat':18,'lon':73},{'lat':18.001,'lon':73.001}]}]}
assert render(extract,18,73,100).size==(1200,1200)
print('PASS offline OSM renderer (synthetic geometry)')
