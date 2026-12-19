"""Fetch one bounded OSM vector extract. Render locally and reuse from disk."""
import argparse,json,math,urllib.request,urllib.parse
from pathlib import Path
from PIL import Image,ImageDraw
import numpy as np

def render(payload,lat,lon,radius):
    if payload.get('remark'):raise ValueError(payload['remark'])
    ways=[w for w in payload['elements'] if len(w.get('geometry',[]))>1]
    if not ways:raise ValueError('No street geometry returned')
    im=Image.new('RGB',(1200,1200),'#f4f1e8')
    d=ImageDraw.Draw(im)
    k=600/radius
    def point(p):
        return (600+(p['lon']-lon)*111320*math.cos(math.radians(lat))*k,
                600-(p['lat']-lat)*110800*k)
    labels=[]
    for way in sorted(ways,key=lambda w:'highway' in w.get('tags',{})):
        t=way.get('tags',{})
        pts=list(map(point,way['geometry']))
        if 'building' in t:d.polygon(pts,fill='#c5ccd0',outline='#909da3')
        elif 'highway' in t:
            d.line(pts,fill='#497b85',width=5)
            if t.get('name'):labels.append((pts[len(pts)//2],t['name']))
        else:d.line(pts,fill='#ac7159',width=2)
    for xy,name in labels:
        d.text(xy,name.encode('ascii','replace').decode(),fill='#153548',stroke_width=2,stroke_fill='white')
    d.rectangle((0,1168,1199,1199),fill='white')
    d.text((12,1175),'© OpenStreetMap contributors | ODbL | www.openstreetmap.org/copyright | north up | schematic widths',fill='black')
    return im

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('lat',type=float);p.add_argument('lon',type=float);p.add_argument('radius',type=int)
    p.add_argument('--cache',default='site.json');p.add_argument('--image',default='site.png')
    a=p.parse_args()
    if not (-85<a.lat<85 and -180<a.lon<180 and 20<=a.radius<=500):p.error('Use a site radius of 20 to 500 m and valid coordinates')
    cache=Path(a.cache)
    site=[a.lat,a.lon,a.radius]
    if cache.exists():
        item=json.loads(cache.read_text())
        if item['site']!=site:p.error('Choose another --cache filename for a new site')
        payload=item['payload']
    else:
        dist=f'(around:{a.radius},{a.lat},{a.lon})'
        query='[out:json][timeout:25];('+''.join('way['+key+']'+dist+';' for key in ('highway','building','barrier'))+');out geom;'
        req=urllib.request.Request('https://overpass-api.de/api/interpreter',data=urllib.parse.urlencode({'data':query}).encode(),headers={'User-Agent':'OSRFieldLab/1.0 (student rover site map)'})
        with urllib.request.urlopen(req,timeout=50) as response:payload=json.load(response)
    im=render(payload,*site)
    if not cache.exists():cache.write_text(json.dumps(dict(site=site,payload=payload)))
    im.save(a.image)
    print(a.image,'© OpenStreetMap contributors. Verify each landmark on site.')
