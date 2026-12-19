"""Offline map planning, waypoint editor and labelled route output."""
import argparse,json,math
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
from planner import Grid

def read(path):
    data=json.loads(Path(path).read_text())
    for key,n in [('goals',2),('hazards',3),('start',2)]:
        rows=data[key] if key!='start' else [data[key]]
        if any(len(row)!=n or not np.isfinite(row).all() for row in rows):raise ValueError('Bad '+key)
    return data

def plan(grid,data):
    parts=[];s=data['start']
    for g in data['goals']:
        parts.append(grid.route(s,g));s=g
    return parts

def draw(grid,data,parts):
    im=Image.fromarray(grid.gray[::-1].astype('uint8')).convert('RGB')
    d=ImageDraw.Draw(im)
    def pixel(p):
        x,y=grid.cell(p)
        return int(x),int(grid.h-1-y)
    for x,y,r in data['hazards']:
        i,j=pixel((x,y));k=r/grid.r
        d.ellipse((i-k,j-k,i+k,j+k),fill='#e55234')
    for part in parts:d.line([pixel(p) for p in part],fill='#008580',width=4)
    for n,p in enumerate([data['start']]+data['goals']):
        i,j=pixel(p)
        d.ellipse((i-6,j-6,i+6,j+6),fill='#194496')
        d.text((i+8,j-9),str(n) if n else 'START',fill='#164080')
    return im

def register(pairs):
    # Street screenshot pixels to map metres, affine least squares.
    a=np.loadtxt(pairs,delimiter=',',ndmin=2)
    if a.shape[1]!=4 or len(a)<4:raise ValueError('Need four or more pixel x,y,map x,y rows')
    X=np.c_[a[:,:2],np.ones(len(a))]
    B,_,rank,_=np.linalg.lstsq(X,a[:,2:],rcond=None)
    err=np.linalg.norm(X@B-a[:,2:],axis=1)
    if rank<3 or not np.isfinite(err).all() or err.max()>.25:raise ValueError('Bad landmark registration')
    print('Largest fit residual (m)',round(err.max(),3))
    return lambda u,v: (np.array([u,v,1])@B).tolist()

def edit(args):
    import tkinter as tk
    from PIL import ImageTk
    grid=Grid(args.map)
    if args.street:
        im=Image.open(args.street).convert('RGB')
        convert=register(args.pairs)
    else:
        im=Image.fromarray(grid.gray[::-1].astype('uint8'))
        convert=lambda u,v:grid.world([int(u),grid.h-1-int(v)]).tolist()
    data=dict(start=args.start,goals=[],hazards=[])
    root=tk.Tk();root.title('Left click waypoint | Right click exclusion | Backspace undo | Enter save')
    scale=min(1100/im.width,720/im.height,2)
    photo=ImageTk.PhotoImage(im.resize((round(im.width*scale),round(im.height*scale))))
    canvas=tk.Canvas(root,width=photo.width(),height=photo.height(),highlightthickness=0)
    canvas.pack();canvas.create_image(0,0,anchor='nw',image=photo)
    status=tk.Label(root,text='Click points in travel order. Red marks exclusion centres.');status.pack()
    items=[]
    def click(e):
        x,y=convert(e.x/scale,e.y/scale)
        key='goals' if e.num==1 else 'hazards'
        data[key].append([x,y]+([] if key=='goals' else [args.radius]))
        items.append((key,canvas.create_oval(e.x-5,e.y-5,e.x+5,e.y+5,fill='blue' if key=='goals' else 'red')))
        status.config(text=f'{key}  {x:.2f}, {y:.2f} metres')
    def undo(e):
        if items:
            k,i=items.pop();data[k].pop();canvas.delete(i)
    def save(e):
        try:
            if not data['goals']:raise ValueError('Add a goal')
            plan(Grid(args.map,data['hazards']),data)
            with open(args.mission,'x') as f:json.dump(data,f,indent=2)
            root.destroy()
        except (ValueError,OSError) as exc:status.config(text=str(exc))
    canvas.bind('<Button-1>',click);canvas.bind('<Button-3>',click)
    root.bind('<BackSpace>',undo);root.bind('<Return>',save);root.mainloop()

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('map');p.add_argument('mission')
    p.add_argument('--edit',action='store_true');p.add_argument('--street');p.add_argument('--pairs')
    p.add_argument('--radius',type=float,default=.55)
    p.add_argument('--start',nargs=2,type=float,default=[0.,0.])
    a=p.parse_args()
    if a.street and not a.pairs:p.error('Supply --pairs landmarks.csv')
    if a.edit:edit(a)
    else:
        m=read(a.mission);grid=Grid(a.map,m['hazards']);parts=plan(grid,m)
        if not parts:p.error('No waypoints')
        path=np.vstack(parts)
        print('Grid length, metres',round(np.linalg.norm(np.diff(path,axis=0),axis=1).sum(),3))
        np.savetxt('route.csv',path,delimiter=',',header='map_x,map_y')
        draw(grid,m,parts).save('route.png')
