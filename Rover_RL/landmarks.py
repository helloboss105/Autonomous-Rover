"""Click alternating map pairs. Save the last pair as an independent test."""
import sys,tkinter as tk
from PIL import Image,ImageTk
import numpy as np
from planner import Grid
from mission import register
import tempfile
street,filename,out=sys.argv[1:]
g=Grid(filename)
root=tk.Tk();root.title('Street on left | SLAM on right | Backspace undo | Enter save')
photos=[]; clicks=[]
status=tk.Label(root,text='Click one street landmark at left and its matching SLAM landmark at right. Repeat at least five times.')
status.grid(row=1,column=0,columnspan=2)
for i,im in enumerate([Image.open(street),Image.fromarray(g.gray[::-1].astype('uint8'))]):
    scale=min(600/im.width,610/im.height)
    photo=ImageTk.PhotoImage(im.resize((round(im.width*scale),round(im.height*scale))))
    photos.append(photo)
    c=tk.Canvas(root,width=photo.width(),height=photo.height(),highlightthickness=0)
    c.grid(row=0,column=i)
    c.create_image(0,0,image=photo,anchor='nw')
    def handle(e,i=i,c=c,s=scale):
        if i!=len(clicks)%2:return
        x,y=e.x/s,e.y/s
        xy=[x,y] if i==0 else g.world([int(x),g.h-1-int(y)]).tolist()
        tag=c.create_text(e.x,e.y,text=str(1+len(clicks)//2),fill='red',font=('Sans',14,'bold'))
        clicks.append((c,tag,xy))
        status.config(text=f'{len(clicks)//2} pairs. Click '+('SLAM' if len(clicks)%2 else 'street'))
    c.bind('<Button-1>',handle)
def undo(e):
    if clicks:
        c,tag,_=clicks.pop();c.delete(tag)
def save(e):
    try:
        if len(clicks)<10 or len(clicks)%2:raise ValueError('Need five or more complete pairs')
        data=np.array([c[2] for c in clicks]).reshape(-1,4)
        with tempfile.NamedTemporaryFile(mode='w') as f:
            np.savetxt(f,data[:-1],delimiter=',');f.flush()
            fit=register(f.name)
            err=np.linalg.norm(np.array(fit(*data[-1,:2]))-data[-1,2:])
            if err>.25:raise ValueError(f'Independent landmark error {err:.2f} m exceeds 0.25 m')
        with open(out,'x') as f:np.savetxt(f,data[:-1],delimiter=',')
        print('Independent error (m)',err);root.destroy()
    except (OSError,ValueError) as exc:status.config(text=str(exc))
root.bind('<BackSpace>',undo);root.bind('<Return>',save);root.mainloop()
