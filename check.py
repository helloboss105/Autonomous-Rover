"""Offline consistency checks. Run without ROS."""
import ast,os,sys,math,subprocess,yaml
from pathlib import Path
from collections import deque
import xml.etree.ElementTree as ET
import numpy as np
os.chdir(Path(__file__).resolve().parent)
D=Path('src/ROS/osr_field_lab')
G=D.parent/'osr_gazebo'
sys.path[:0]=[str(D),str(D.parent/'osr_control')]
from osr_control.kinematics import RoverDimensions,RoverKinematics
from station import train,terrain
from align import fit
for p in [*D.glob('*.py'),*Path('.').glob('*.py')]:
    compile(p.read_text(),str(p),'exec')
for p in Path('.').glob('*.sh'):subprocess.run(['bash','-n',str(p)],check=True)
for p in [*D.glob('*.xml'),*G.rglob('*.xacro')]:ET.parse(p)
s=ET.parse(G/'urdf/osr.urdf.xacro').getroot()
ns='{http://www.ros.org/wiki/xacro}'
mass=sum(float(m.get('value')) for m in s.findall('link/inertial/mass'))
for macro in s.findall(ns+'macro'):
    mass+=len(s.findall(ns+macro.get('name')))*sum(float(m.get('value')) for m in macro.findall('link/inertial/mass'))
assert abs(mass-42)<.01,mass
for mesh in s.iter('mesh'):
    for side in 'LR':assert (G/'meshes'/Path(mesh.get('filename')).name.replace('${prefix}',side)).is_file()
cfg=yaml.safe_load((G/'config/controller_velocity.yaml').read_text())
hardware={j.get('name') for j in ET.parse(G/'urdf/gazebo.urdf.xacro').findall('ros2_control/joint')}
for c,count in [('wheel_controller',6),('servo_controller',4)]:
    names=cfg[c]['ros__parameters']['joints']
    assert len(names)==count and set(names)<=hardware
print('PASS   model mass, mesh names, six wheel and four servo interfaces, XML and syntax')
kin=RoverKinematics(RoverDimensions(.177,.310,.274,.253,.075),drive_no_load_rpm=223.)
mod=ast.parse((D/'motion.py').read_text())
mod.body=[n for n in mod.body if isinstance(n,ast.FunctionDef)]
exec(compile(mod,'motion','exec'))
for speed in [-.25,0.,.25]:
    m=kin.calculate_drive_velocities(speed,kin.max_radius)
    assert np.allclose(velocity(m.left_middle_vel,-m.right_middle_vel),(speed,0))
for yaw in [-.45,.45]:
    _,m=kin.calculate_rotate_in_place_cmd(-yaw)
    assert np.allclose(velocity(m.left_middle_vel,-m.right_middle_vel),(0,yaw))
print('PASS   signed straight and pivot kinematics through middle wheel odometry')
w=ET.parse(D/'mars.world').find('world')
for a in [5,10,15,25,35,50,55,60]:
    m=w.find(f"model[@name='grade_{a}']")
    p=float(m.findtext('pose').split()[3])
    length=float(m.findtext('link/collision/geometry/box/size').split()[1])
    assert abs(math.degrees(p)-a)<1e-5 and abs(length*math.sin(p)-1.1)<1e-5
assert yaml.safe_load((D/'prior.yaml').read_text())['resolution']==.05
g=np.frombuffer((D/'prior.pgm').read_bytes().split(b'\n',3)[3],dtype=np.uint8).reshape(640,800)[::-1]
assert g[160,320]==0 and g[162,452]>0
y,x=np.mgrid[-8:24:.2,-12:28:.2]
block=g[::4,::4]==0
block|=(x-10.6)**2+(y-.1)**2<.8**2
mask=block.copy()
for i in range(-4,5):
    for j in range(-4,5):
        if i*i+j*j<=16:mask|=np.roll(block,(i,j),(0,1))
q=deque([(40,60)])
seen=set(q)
while q:
    i,j=q.popleft()
    for pt in [(i+1,j),(i-1,j),(i,j+1),(i,j-1)]:
        if pt not in seen and not mask[pt]:
            seen.add(pt);q.append(pt)
assert all((40,60+5*k) in seen for k in [6,13,20])
print('PASS   eight geometric inclines, prior omission and approximate grid connectivity with extra rock')
Q=train()
assert Q.shape==(7,8,8,5) and np.isfinite(Q).all() and terrain(np.zeros((360,640,3)))==0
A=np.array([[0,0],[1,0],[0,2]])
B=np.array([[3,4],[3,5],[1,4]])
assert np.allclose(fit(A,B,A),B)
print('PASS   Q-table dimensions, blank frame and landmark registration')
print('Offline checks only. ROS, Gazebo dynamics, camera, SLAM and Nav2 need runtime tests.')
