"""Simple photometric warning. No monocular range or semantic assumptions."""
from PIL import Image
import io,numpy as np

def features(jpeg):
    with Image.open(io.BytesIO(jpeg)) as im:
        x=np.asarray(im.convert('RGB').resize((96,54)),dtype=float)
    return x[30:51,9:87].reshape(7,3,3,26,3).transpose(2,0,1,3,4).mean((2,3))

def warning(f,ref):
    # Image left is robot left, bit 2. Each band must persist in adjacent rows.
    d=np.linalg.norm(f-ref,axis=-1)
    dark=f.mean(-1)<.50*np.maximum(1,ref.mean(-1))
    out=(d>62)|dark
    return sum(1<<(2-i) for i,v in enumerate(out) if np.any(v[1:]&v[:-1]))
