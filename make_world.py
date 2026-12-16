from pathlib import Path
import math, numpy as np, yaml
D=Path(__file__).resolve().parent/'src/ROS/osr_field_lab'
s="""<sdf version="1.6"><world name="ares">
<gravity>0 0 -9.81</gravity><scene><ambient>0.58 0.45 0.38 1</ambient><background>0.92 0.66 0.48 1</background></scene>
<light name="sun" type="directional"><cast_shadows>true</cast_shadows><diffuse>1 0.92 0.84 1</diffuse><direction>-0.35 0.3 -0.9</direction></light>
<gui><camera name="start"><pose>-4 -5 3 0 0.35 0.75</pose></camera></gui>"""
y,x=np.mgrid[0:640,0:800]
X,Y=x*.05-11.975,23.975-y*.05
grid=(X<-10)|(X>26)|(Y<-6)|(Y>5)
def item(name,pos,shape,color):
 global s
 s+=f'<model name="{name}"><static>true</static><pose>{pos}</pose><link name="body"><collision name="solid"><geometry>{shape}</geometry></collision><visual name="surface"><geometry>{shape}</geometry><material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual></link></model>\n'
def box(n,a,b,c,l,w,h,col,p=0):
 item(n,f'{a} {b} {c} {p} 0 0',f'<box><size>{l} {w} {h}</size></box>',col)
box('regolith',8,8,-.1,40,32,.2,'.72 .33 .17')
for i,a in enumerate([5,10,15,25,35,50,55,60]):
 p=math.radians(a);run=1.1/math.tan(p);u=2*i-7
 box('grade_'+str(a),u,6+run/2+.05*math.sin(p),.55-.05*math.cos(p),1.78,1.1/math.sin(p),.1,'.86 .52 .26' if a<50 else '.57 .18 .11',p)
 box('deck_'+str(a),u,7+run, .55,1.78,2,1.1,'.54 .29 .16')
rocks=[(4,0,.85),(10.6,.1,.7),(16,-.4,.95),(7,3.6,.72),(14,-4,.9),(-4,-3,1),(1,-4,.6),(21,3,.9),(23,-2,.75),(-6,3,.75),(18,4,.6),(9,-4,.45)]
rng=np.random.default_rng(13)
rocks += [(rng.uniform(-10,26),rng.uniform(-7.7,-6.3),rng.uniform(.2,.55)) for _ in range(27)]
rocks += [(rng.uniform(11,26),rng.uniform(7,22),rng.uniform(.25,1.25)) for _ in range(60)]
for i,(u,v,r) in enumerate(rocks):
 item('rock_'+str(i),f'{u} {v} {r*.44} 0 0 0',f'<sphere><radius>{r}</radius></sphere>', ['.39 .19 .12','.53 .28 .19','.31 .18 .15'][i%3])
 if i!=1:grid|=(X-u)**2+(Y-v)**2<=(r+.05)**2
(D/'mars.world').write_text(s+'</world></sdf>')
(D/'prior.pgm').write_bytes(b'P5\n800 640\n255\n'+np.where(grid,0,254).astype('uint8').tobytes())
(D/'prior.yaml').write_text(yaml.safe_dump(dict(image='prior.pgm',resolution=.05,origin=[-12.,-8.,0.],negate=0,occupied_thresh=.65,free_thresh=.2,mode='trinary')))
