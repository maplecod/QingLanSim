#!/usr/bin/env python3
"""从地面试验场碰撞层截取 Z=0.35 m 的无膨胀栅格。每像素 5 cm，行序为北到南。"""
from pathlib import Path
from math import floor,ceil
import argparse,struct,zlib
if __package__:
    from . import routes
else:
    import routes

R=Path(__file__).resolve().parents[1]
STEP=0.05
def chunk(kind,data):
    return struct.pack('>I',len(data))+kind+data+struct.pack('>I',zlib.crc32(kind+data))
def raster(solids,key,x0,y0,x1,y1,out):
    w,h=round((x1-x0)/STEP),round((y1-y0)/STEP)
    buf=bytearray([254])*(w*h)
    for c in solids:
        if not c.name.startswith('lab/') or c.bounds[2][0]>.35 or c.bounds[2][1]<.35:continue
        (xl,xr),(yb,yt),_=c.bounds
        a,b=max(0,floor((xl+300-x0)/STEP)),min(w,ceil((xr+300-x0)/STEP))
        l,u=max(0,floor((y1-yt)/STEP)),min(h,ceil((y1-yb)/STEP))
        if u<=l or b<=a:continue
        for j in range(l,u):
            for i in range(a,b):
                if c.distance(x0+(i+.5)*STEP-300,y1-(j+.5)*STEP,.35)<1e-8:
                    buf[j*w+i]=0
    assert 0<buf.count(0)<len(buf)
    if key=='gates':
        for k,width in enumerate([.70,.80,.90,1.20,1.60,2.40]):
            row=round((y1-45-k*11)/STEP);i=round((60-x0)/STEP);a=b=row
            while a>=0 and buf[a*w+i]:a-=1
            while b<h and buf[b*w+i]:b+=1
            assert abs((b-a-1)*STEP-width)<1e-7,(k,(b-a-1)*STEP)
    raw=b''.join(b'\0'+buf[i:i+w] for i in range(0,len(buf),w))
    image=b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>2I5B',w,h,8,0,0,0,0))+chunk(b'IDAT',zlib.compress(raw,8))+chunk(b'IEND',b'')
    (out/(key+'.png')).write_bytes(image)
    for tag,dx in [('lab',0),('full',-300)]:
        text=f'image: {key}.png\nmode: trinary\nresolution: {STEP}\norigin: [{x0+dx}.0, {y0}.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'
        (out/(key+'_'+tag+'.yaml')).write_text(text,encoding='utf8')
    print(key,w,h,buf.count(0))
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,default=R,help='完整地图及栅格的工作目录')
    root=parser.parse_args().root.resolve()
    out=root/'maps/grids'
    out.mkdir(parents=True, exist_ok=True)
    items,_=routes.geometry(root/'worlds'/'qinglan.sdf')
    raster(items,'gates',10,30,114,115,out)
    raster(items,'detour',12,144,268,258,out)
    raster(items,'maze',-275,15,-10,272,out)
