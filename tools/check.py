#!/usr/bin/env python3
"""离线结构检查。用 --native 可在已安装 Gazebo Harmonic 的机器上继续原生检查。"""
from pathlib import Path
from collections import Counter
import xml.etree.ElementTree as E
import sys, math, json, os, struct, argparse, shutil, subprocess, re
R=Path(__file__).resolve().parents[1]
def must(ok,description):
    if not ok:raise ValueError(str(description))
def nums(s):
    a=list(map(float,s.split()))
    must(all(math.isfinite(f) for f in a),'非有限数字')
    return a
def check_world(file):
    root=E.parse(file).getroot()
    world=root.find('world')
    must(root.tag=='sdf' and root.get('version')=='1.9' and world.get('name')==file.stem,file)
    must(world.find('physics') is not None and world.find('scene') is not None,file)
    for p in world.iter('pose'):must(len(nums(p.text))==6,file)
    models=world.findall('model')
    must(len(models)==len({x.get('name') for x in models}),file)
    for mod in models:
        must(mod.findtext('static')=='true',mod.get('name'))
        for link in mod.findall('link'):
            objects=[v for v in link if v.tag in ('collision','visual')]
            must(len(objects)==len({a.get('name') for a in objects}),mod.get('name'))
            for v in objects:
                g=v.find('geometry');must(len(g)==1,v.get('name'))
                kind=g[0].tag
                if kind=='mesh':
                    uri=g[0].findtext('uri')
                    must(uri.startswith('meshes/') and (file.parent/uri).is_file(),uri)
                else:
                    must(kind in ['box','cylinder','sphere'],kind)
                    dim=[f for t in g[0] for f in nums(t.text)]
                    must(len(dim)=={'box':3,'sphere':1,'cylinder':2}[kind] and min(dim)>0,dim)
    return world
def check_visual(file):
    d=E.parse(file).getroot()
    for obj in d.iter():obj.tag=obj.tag.split('}')[-1]
    must(d.findtext('asset/up_axis')=='Z_UP' and d.find('asset/unit').get('meter')=='1',file)
    ids=[node.get('id') for node in d.iter() if node.get('id')]
    must(len(set(ids))==len(ids),file)
    for obj in d.iter():
        for key in ('url','source','target'):
            val=obj.get(key,'')
            if val.startswith('#'):must(val[1:] in ids,(file,val))
    sources={}
    for src in d.findall('.//source'):
        arr=src.find('float_array');data=nums(arr.text)
        must(len(data)==int(arr.get('count'))==3*int(src.find('technique_common/accessor').get('count')),file)
        sources[src.get('id')]=list(zip(*[iter(data)]*3))
    pos,normal=sources['pos'],sources['norm']
    syms={e.get('symbol') for e in d.findall('.//instance_material')}
    count=0
    for tr in d.findall('.//triangles'):
        a=list(map(int,tr.findtext('p').split()))
        must(tr.get('material') in syms and len(a)==6*int(tr.get('count')) and min(a)>=0,file)
        must(max(a[::2])<len(pos) and max(a[1::2])<len(normal),file)
        for k in range(0,len(a),6):
            p,q,r=pos[a[k]],pos[a[k+2]],pos[a[k+4]]
            x,y,z=q[0]-p[0],q[1]-p[1],q[2]-p[2]
            i,j,l=r[0]-p[0],r[1]-p[1],r[2]-p[2]
            u,v,w=normal[a[k+1]]
            must((y*l-z*j)*u+(z*i-x*l)*v+(x*j-y*i)*w>0,(file,k))
        count+=len(a)//6
    return count
def check_surface(file):
    data=file.read_bytes()
    n=struct.unpack_from('<I',data,80)[0];must(len(data)==84+n*50,file)
    edges=Counter()
    for t in struct.iter_unpack('<12fH',data[84:]):
        x,y,z=t[3:6],t[6:9],t[9:12]
        for a,b in [(x,y),(y,z),(z,x)]:edges[(a,b)]+=1
    must(all(k==1 and edges[b,a]==1 for (a,b),k in edges.items()),'山体表面存在未闭合边')
    return n
def native(names,W):
    gz=shutil.which('gz')
    if not gz:raise SystemExit('当前环境没有 gz。请在已安装 Gazebo Harmonic 的终端运行原生检查。')
    env=os.environ.copy()
    env['GZ_SIM_RESOURCE_PATH']=os.pathsep.join([str(W),str(W.parent),env.get('GZ_SIM_RESOURCE_PATH','')]).rstrip(os.pathsep)
    env['GZ_PARTITION']='qinglan_check_'+str(os.getpid())
    for opt in names:
        path=(W/(opt+'.sdf'))
        for cmd in [[gz,'sdf','-k',str(path)],[gz,'sim','-s','-r','-v','4','--iterations','50',str(path)]]:
            print(' '.join(cmd),flush=True)
            r=subprocess.run(cmd,env=env,cwd=W,capture_output=True,text=True,errors='replace',timeout=300)
            msg=r.stdout+r.stderr
            if r.returncode or re.search(r'\[Err\]|Unable to (find|load)|Failed to load|Error Code [0-9]',msg,re.I):
                print(msg);raise SystemExit('原生检查失败 '+path.name)
        print('原生检查通过',path.name)
def main():
    p=argparse.ArgumentParser()
    p.add_argument('--native',action='store_true',help='额外执行 gz sdf -k 与运行服务端 50 步')
    p.add_argument('--all',action='store_true',help='原生检查全部静态地图，跳过带载具的演示')
    p.add_argument('--root',type=Path,default=R,help='包含 worlds 和 maps/zones.json 的根目录')
    arg=p.parse_args()
    root=arg.root.resolve()
    W=root/'worlds'
    worlds={q.stem:check_world(q) for q in sorted(W.glob('*.sdf')) if not q.stem.startswith('demo_')}
    meta=json.loads((root/'maps/zones.json').read_text(encoding='utf8'))
    base={z['id'] for z in meta if z['id'] not in ('network','highlands')}
    expected={'starter','bench','qinglan','course','cave','highlands'}|base
    must(set(worlds)==expected,('静态地图清单不匹配',sorted(set(worlds)^expected)))
    full=worlds['qinglan']
    mesh_targets=[W/t.text for t in full.iter('uri') if t.text.endswith('.dae')]
    must(len(mesh_targets)==len(set(mesh_targets))==sum(z['files'] for z in meta),'可视网格数量异常')
    triangles=sum(check_visual(f) for f in mesh_targets)
    must(triangles==sum(z['triangles'] for z in meta),'三角形数量异常')
    surfaces=[u.text for u in full.iter('uri') if u.text.endswith('.stl')]
    must(sorted(surfaces)==['meshes/alpine_surface.stl','meshes/cave_surface.stl'],'山口或洞穴碰撞网格异常')
    n=sum(check_surface(W/name) for name in surfaces)
    c=len(list(full.iter('collision')))
    must(c==3+sum(z['colliders'] for z in meta),'碰撞体数量异常')
    must(full.find("./model[@name='east_connector']") is not None,'东西区连接面缺失')

    def check_local(name,zone,point):
        q=full.find("./model[@name='"+name+"']")
        must(q is not None and nums(q.findtext('pose'))==[*point,0,0,0,0],name+' 全图位姿')
        if zone:
            a=worlds[zone].find("./model[@name='"+name+"']")
            must(a is not None and nums(a.findtext('pose'))==[0]*6 and
                 E.tostring(a.find('link'))==E.tostring(q.find('link')),(zone,name,'分区与全图不一致'))
    for z in meta:
        point=[z['x'],z['y']]
        if z['id']=='highlands':
            for zone,parts in {'highlands':('ridge_road','course','cave'),
                               'course':('ridge_road','course'),'cave':('ridge_road','cave')}.items():
                for part in parts:
                    check_local(part,zone,point)
        else:
            check_local(z['id'],z['id'] if z['id']!='network' else None,point)
    print(f'{len(worlds)} SDF | {len(mesh_targets)} COLLADA | {triangles:,} visual triangles | {c:,} collision elements | {n:,} closed terrain triangles')
    if arg.native:native(sorted(worlds) if arg.all else ['starter','bench','lab','highlands','qinglan'],W)
if __name__=='__main__':main()
