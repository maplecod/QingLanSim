"""生成 Harmonic 世界、分块 COLLADA、碰撞 STL 及用于本地预览的同源几何。"""
from collections import defaultdict
from pathlib import Path
import struct
from xml.etree import ElementTree as ET
from .geometry import norm
ROOT=Path(__file__).resolve().parents[1]
W=ROOT/'worlds'; M=W/'meshes'
def num(v):
    return f'{v:.6f}'.rstrip('0').rstrip('.') if abs(v)>=.0000005 else '0'
def vals(seq):
    return ' '.join(map(num,seq))
def rgb(c):
    return tuple(bytes.fromhex(c[1:]))
def rgba(c):
    return vals(v/255 for v in rgb(c))+' 1'
def dae(file,verts,normals,groups):
    """一个色块一个材质；法线与位置分别索引。Z_UP，米制。"""
    with file.open('w',encoding='utf8',newline='\n') as f:
        def out(t):f.write(t+'\n')
        out('<?xml version="1.0" encoding="utf-8"?>')
        out('<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">')
        out('<asset><contributor><authoring_tool>Qinglan Geometry</authoring_tool></contributor><created>2026-12-13T00:00:00Z</created><modified>2026-12-13T00:00:00Z</modified><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>')
        out('<library_effects>')
        for col in groups:
            u=col[1:];v=rgba(col)
            out(f'<effect id="fx{u}"><profile_COMMON><technique sid="common"><phong><emission><color>0 0 0 1</color></emission><ambient><color>{v}</color></ambient><diffuse><color>{v}</color></diffuse><specular><color>0.025 0.025 0.025 1</color></specular><shininess><float>12</float></shininess></phong></technique></profile_COMMON></effect>')
        out('</library_effects><library_materials>')
        for col in groups:
            u=col[1:];out(f'<material id="mat{u}" name="mat{u}"><instance_effect url="#fx{u}"/></material>')
        out('</library_materials><library_geometries><geometry id="geo" name="land"><mesh>')
        for src,nodes in [('pos',verts),('norm',normals)]:
            out(f'<source id="{src}"><float_array id="{src}-data" count="{len(nodes)*3}">')
            out(' '.join(vals(node) for node in nodes))
            out(f'</float_array><technique_common><accessor source="#{src}-data" count="{len(nodes)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>')
        out('<vertices id="vertices"><input semantic="POSITION" source="#pos"/></vertices>')
        for col,idx in groups.items():
            u=col[1:];out(f'<triangles material="sym{u}" count="{len(idx)//6}"><input semantic="VERTEX" source="#vertices" offset="0"/><input semantic="NORMAL" source="#norm" offset="1"/><p>')
            out(' '.join(map(str,idx)))
            out('</p></triangles>')
        out('</mesh></geometry></library_geometries><library_visual_scenes><visual_scene id="scene" name="scene"><node id="tile" name="tile" type="NODE"><instance_geometry url="#geo"><bind_material><technique_common>')
        for col in groups:
            u=col[1:];out(f'<instance_material symbol="sym{u}" target="#mat{u}"/>')
        out('</technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#scene"/></scene></COLLADA>')

def meshes(s,preview,directory=M):
    files=[];vertices={};normals={};groups=defaultdict(list);nt=0;total=0;peak=-999
    pack=struct.Struct('<fffBBBB').pack
    def write():
        filename=f'{s.name}_{len(files):02d}.dae'
        dae(directory/filename,vertices,normals,groups)
        files.append(filename)
        vertices.clear();normals.clear();groups.clear()
    for col,points in s.faces():
        normal=norm(*points[:3])
        n=normals.setdefault(tuple(round(k,6) for k in normal),len(normals))
        ids=[vertices.setdefault(v,len(vertices)) for v in points]
        peak=max(peak,*[v[2] for v in points])
        r,g,b=rgb(col)
        ink=[pack(x+s.ox,y+s.oy,z,r,g,b,255) for x,y,z in points]
        for i in range(2,len(points)):
            groups[col].extend((ids[0],n,ids[i-1],n,ids[i],n))
            preview.extend(ink[0]+ink[i-1]+ink[i]);nt+=1;total+=1
        if nt>=18000:write();nt=0
    if groups:write()
    s.files=files;s.nt=total;s.peak=peak
    if s.terrain:
        with (directory/(s.name+'_surface.stl')).open('wb') as f:
            header=b'Qinglan static ridge' if s.name=='alpine' else b'Qinglan collision surface'
            f.write(header.ljust(80,b' ')+struct.pack('<I',len(s.terrain)))
            for col,(a,b,c) in s.terrain:f.write(struct.pack('<12fH',*norm(a,b,c),*a,*b,*c,0))

def el(node,tag,val=None,**kw):
    e=ET.SubElement(node,tag,**kw)
    if val is not None:e.text=str(val)
    return e

def geo(node,part,visual=False):
    t,pose,size,col,n=part
    el(node,'pose',vals(pose))
    g=el(node,'geometry')
    if t=='box':el(el(g,'box'),'size',vals(size))
    elif t=='cyl':
        p=el(g,'cylinder');el(p,'radius',num(size[0]));el(p,'length',num(size[2]))
    elif t=='ball':el(el(g,'sphere'),'radius',num(size[0]))
    if visual:
        material=el(node,'material')
        for channel in ['ambient','diffuse']:el(material,channel,rgba(col))

def camera_gui(w,name):
    """新开地图时给出斜俯视视点，同时保留交互相机、暂停、步进与模型树。"""
    pose={'highlands':'-340 -460 402 0 0.616 0.93',
          'course':'-258 -386 210 0 0.53 0.78','cave':'0 -38 7.0 0 0.045 1.570796',
          'qinglan':'-190 -1690 1710 0 0.82 1.46','starter':'-12 -65 52 0 0.64 1.39',
          'airport':'-86 -690 570 0 0.70 1.45','alpine':'-220 -440 340 0 0.54 1.1',
          'skyline':'-225 -416 288 0 0.48 1.08'}.get(name,'-110 -419 362 0 0.71 1.315')
    gui=el(w,'gui',fullscreen='false')
    def add(key,label,state='floating',size=(5,5)):
        p=el(gui,'plugin',filename=key,name=label)
        base=el(p,'gz-gui');el(base,'title',label)
        el(base,'property','false',type='bool',key='showTitleBar')
        el(base,'property',state,type='string',key='state')
        if state=='floating':
            el(base,'property','false',type='bool',key='resizable')
            el(base,'property',size[0],type='double',key='width')
            el(base,'property',size[1],type='double',key='height')
        return p
    p=add('MinimalScene','3D View','docked')
    el(p,'engine','ogre2');el(p,'scene','scene')
    el(p,'ambient_light','0.60 0.63 0.66');el(p,'background_color','0.65 0.815 0.925')
    el(p,'camera_pose',pose)
    clip=el(p,'camera_clip');el(clip,'near','0.35');el(clip,'far','12000')
    add('GzSceneManager','Scene Manager')
    add('InteractiveViewControl','Interactive view control')
    for key,title,side,sz in [('WorldControl','World control','left',(128,72)),('WorldStats','World stats','right',(280,110))]:
        p=add(key,title,size=sz)
        base=p.find('gz-gui')
        anchor=el(base,'anchors',target='3D View')
        for tag in (side,'bottom'):el(anchor,'line',own=tag,target=tag)
        if key=='WorldControl':
            el(p,'play_pause','true');el(p,'step','true')
            el(p,'service','/world/'+name+'/control');el(p,'stats_topic','/world/'+name+'/stats')
        else:
            for item in ('sim_time','real_time','real_time_factor','iterations'):el(p,item,'true')
            el(p,'topic','/world/'+name+'/stats')
    el(gui,'plugin',filename='EntityTree',name='Entity tree')

def begin(name):
    root=ET.Element('sdf',version='1.9')
    w=el(root,'world',name=name)
    ph=el(w,'physics',name='step_1ms',type='ignored')
    el(ph,'max_step_size','0.001');el(ph,'real_time_factor','1')
    for f,cls in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster'),('sensors','Sensors'),('imu','Imu'),('navsat','NavSat'),('air-pressure','AirPressure'),('magnetometer','Magnetometer'),('contact','Contact'),('air-speed','AirSpeed')]:
        p=el(w,'plugin',filename='gz-sim-'+f+'-system',name='gz::sim::systems::'+cls)
        if f=='sensors':el(p,'render_engine','ogre2')
    el(w,'gravity','0 0 -9.80665')
    el(w,'magnetic_field','0.000021 0.000002 -0.000044')
    sph=el(w,'spherical_coordinates')
    for k,v in [('surface_model','EARTH_WGS84'),('latitude_deg','47.397742'),('longitude_deg','8.545594'),('elevation','488'),('heading_deg','0')]:el(sph,k,v)
    scene=el(w,'scene');el(scene,'ambient','0.6 0.63 0.66 1');el(scene,'background','0.65 0.815 0.925 1');el(scene,'shadows','true');el(scene,'grid','false')
    sun=el(w,'light',name='sun',type='directional')
    el(sun,'pose','0 0 500 0 0 0');el(sun,'cast_shadows','true')
    el(sun,'diffuse','0.87 0.83 0.77 1');el(sun,'specular','0.13 0.13 0.13 1')
    el(sun,'direction','0.45 0.35 -0.87')
    camera_gui(w,name)
    return root,w
def model(w,name,ox,oy):
    node=el(w,'model',name=name);el(node,'static','true')
    el(node,'pose',vals((ox,oy,0,0,0,0)))
    return el(node,'link',name='body')
def add_zone(w,s,local):
    link=model(w,s.name,0 if local else s.ox,0 if local else s.oy)
    for i,file in enumerate(s.files):
        v=el(link,'visual',name=f'geometry_{i:02d}')
        el(el(el(v,'geometry'),'mesh'),'uri','meshes/'+file)
    for i,part in enumerate(s.coll):
        geo(el(link,'collision',name=f'collider_{i:04d}'),part)
    if s.terrain:
        q=el(link,'collision',name=s.name+'_surface')
        el(el(el(q,'geometry'),'mesh'),'uri','meshes/'+s.name+'_surface.stl')
def floor(w,x,y,dx,dy,no):
    link=model(w,'foundation_'+str(no),x,y)
    geo(el(link,'collision',name='floor'),('box',(0,0,-.5,0,0,0),(dx,dy,1),'#abb888',0))
def output(root,name,directory=W):
    ET.indent(root,space='  ')
    ET.ElementTree(root).write(directory/(name+'.sdf'),encoding='utf-8',xml_declaration=True)
