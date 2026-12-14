#!/usr/bin/env python3
"""青岚小车离线预览。读取交付模型的实际视觉几何和传感器参数，不需要 Web 服务。"""
import argparse
import json
from math import cos, sin, degrees, atan, tan, pi, isfinite
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


def xyz(data):
    v = [float(t) for t in data.split()]
    if not all(map(isfinite, v)):
        raise ValueError("坐标必须为有限值")
    return v


def pose(element):
    node = element.find('pose')
    if node is None:
        return [0.] * 6
    if node.get('relative_to') or node.get('degrees') in ('true', '1'):
        raise ValueError('本工具仅支持相对父级的弧度制位姿')
    p = xyz(node.text)
    if len(p) != 6:
        raise ValueError("请用 x y z roll pitch yaw 描述位姿")
    return p


def matrix(p):
    x, y, z, roll, pitch, yaw = p
    a, b = cos(yaw), sin(yaw)
    c, d = cos(pitch), sin(pitch)
    e, f = cos(roll), sin(roll)
    return ((a*c, a*d*f-b*e, a*d*e+b*f, x),
            (b*c, b*d*f+a*e, b*d*e-a*f, y),
            (-d, c*f, c*e, z), (0, 0, 0, 1))


def mul(a,b):
    return [[round(sum(x*y for x,y in zip(row,col)),10)
             for col in zip(*b)] for row in a[:3]]


def angle_group(scan, key):
    item = scan.find(key)
    if item is None:
        return [0, 0, 1]
    return [float(item.findtext('min_angle', '0')),
            float(item.findtext('max_angle', '0')),
            int(item.findtext('samples', '1'))]


def device(node):
    name = node.get('name')
    typ = node.get('type')
    topic = node.findtext('topic', '')
    rate = float(node.findtext('update_rate','0'))
    p = pose(node)
    if typ in ('rgbd_camera','depth_camera'):
        kind = 'depth'
        cam = node.find('camera')
        width = int(cam.findtext('image/width'))
        height = int(cam.findtext('image/height'))
        hf = float(cam.findtext('horizontal_fov'))
        vf = atan(tan(hf/2)*height/width)
        hor = [-hf/2, hf/2, width]
        ver = [-vf, vf, height]
        near = float(cam.findtext('clip/near'))
        far = float(cam.findtext('clip/far'))
    elif typ in ('gpu_lidar','gpu_ray','lidar'):
        kind = 'mmwave' if '/mmwave/' in topic or name.startswith('radar_') else 'lidar'
        laser = node.find('lidar')
        if laser is None:
            laser = node.find('ray')
        hor = angle_group(laser.find('scan'),'horizontal')
        ver = angle_group(laser.find('scan'),'vertical')
        near = float(laser.findtext('range/min'))
        far = float(laser.findtext('range/max'))
    else:
        return None
    return dict(name=name,kind=kind,rate=rate,mat=matrix(p)[:3],
                xyz=p[:3],rpy=[degrees(a) for a in p[3:]],xmin=near,xmax=far,
                hor=hor,ver=ver)


def parse(path):
    root=ET.parse(path).getroot()
    if root.tag == 'model':
        model = root
    else:
        choices=[m for m in root.iter('model') if m.find("link[@name='base_link']") is not None]
        if len(choices)!=1:
            raise ValueError("请选择一个包含 base_link 的独立小车模型或合并世界")
        model=choices[0]
    parts,devices=[],[]
    for link in model.findall('link'):
        lm=matrix(pose(link))
        for item in link.findall('visual'):
            shape=item.find('geometry')[0]
            if shape.tag=='box':
                size=xyz(shape.findtext('size'))
            elif shape.tag=='cylinder':
                size=[float(shape.findtext('radius')),float(shape.findtext('length'))]
            elif shape.tag=='sphere':
                size=[float(shape.findtext('radius'))]
            else:
                raise ValueError('暂不支持的外观类型 '+shape.tag)
            col=xyz(item.findtext('material/diffuse','0.5 0.55 0.60 1'))[:3]
            parts.append((shape.tag,mul(lm,matrix(pose(item))),size,col))
        if link.get('name')=='base_link':
            for sensor in link.findall('sensor'):
                s=device(sensor)
                if s: devices.append(s)
    if not parts:
        raise ValueError('缺少可见几何')
    return dict(model=model.get('name'),parts=parts,sensors=devices)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sdf',nargs='?',type=Path,default=ROOT/'models/qinglan_rover/model.sdf')
    parser.add_argument('-o','--output',type=Path,default=ROOT/'docs/previews/Rover_3D.html')
    a=parser.parse_args()
    data=parse(a.sdf)
    content=json.dumps(data,ensure_ascii=False,allow_nan=False,separators=(',',':')).replace('<',r'\u003c')
    a.output.parent.mkdir(exist_ok=True,parents=True)
    a.output.write_text(TEMPLATE.replace('__GEOMETRY__',content),encoding='utf-8')
    print(f'生成 {a.output}，{len(data["parts"])} 个外观部件，{len(data["sensors"])} 个传感器。')


TEMPLATE=r'''<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>青岚 · 差速小车装配图</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#f2f6f6;color:#152f38;font:14px/1.46 -apple-system,"Segoe UI","Microsoft YaHei",sans-serif}
h1,h2,p{margin:0}
button{font:inherit;font-size:13px;font-weight:500;background:#fff;border:1px solid #d8e2e4;border-radius:8px;padding:8px 14px;cursor:pointer;color:inherit}
button:hover{background:#f2fafa}
button[aria-pressed=true],button.primary{background:#0d6564;color:white;border-color:#0d6564}
button:focus-visible{outline:3px solid #df9c26;outline-offset:1px}
header{display:flex;justify-content:space-between;align-items:center;gap:12px;padding:20px 26px;background:#fff;border-bottom:1px solid #d8e2e4}
h1{font-size:22px;letter-spacing:.5px}
header small,aside small{color:#5f7378}
div.brand{display:flex;gap:15px;align-items:center}
div.brand .mark{display:flex;align-items:center;justify-content:center;background:#183942;color:white;font-weight:700;border-radius:12px;height:46px;width:46px;font-size:18px}
nav{display:flex;gap:5px;flex-wrap:wrap}
main{display:grid;grid-template-columns:minmax(0,1fr) 350px}
#stage{height:calc(100dvh - 91px);min-height:500px;position:relative}
#render{width:100%;height:100%;display:block;cursor:grab;touch-action:none}
#render:active{cursor:grabbing}
#note{position:absolute;bottom:22px;left:0;right:0;color:#49636a;text-align:center;pointer-events:none;padding:0 8px;font-size:13px}
#toolbar{position:absolute;left:20px;top:20px;display:flex;gap:6px}
aside{background:#fff;border-left:1px solid #d8e2e4;padding:24px;max-height:calc(100dvh - 91px);overflow:auto}
h2{font-size:18px;margin-bottom:4px}
#devices{display:grid;gap:8px;margin:19px 0 21px}
#devices button{display:block;width:100%;border:1px solid #d6e1e1;padding:11px 13px;text-align:left;border-radius:11px}
#devices button[aria-pressed=true]{background:#eff9f6;color:#143537;border-color:#137b73}
.devTitle{display:flex;align-items:center;gap:8px;font-weight:600;font-size:15px}
.dot{height:10px;width:10px;border-radius:50%;display:inline-block;flex:none}
.rate{margin-left:auto;white-space:nowrap;font-size:12px;color:#49636a;font-weight:500;font-variant-numeric:tabular-nums}
.identity{color:#587278;font:12px/1.5 Consolas,monospace;overflow-wrap:anywhere}
.spec{display:flex;justify-content:space-between;align-items:center;gap:5px;color:#4b656d;font-size:12px;font-variant-numeric:tabular-nums;margin-top:5px}
.spec b{font-weight:500;color:#132f38}
.foot{border-top:1px solid #d8e2e4;padding-top:15px;display:grid;gap:8px;font-size:13px;color:#52676e}
.foot b{color:#173b41}
#failed{position:absolute;inset:45% 10% 0;text-align:center;color:#a1432b}
@media(max-width:1080px){main{grid-template-columns:minmax(0,1fr) 305px}aside{padding:18px}header{padding:13px 17px}#stage{height:calc(100dvh - 78px)}aside{max-height:calc(100dvh - 78px)}}
@media(max-width:830px){main{display:block}#stage{height:65dvh;min-height:365px;max-height:680px}header{display:block}nav{margin-top:12px}h1{font-size:19px}header button,#toolbar button{font-size:12px;padding:8px 11px}aside{max-height:none}#devices{grid-template-columns:repeat(auto-fit,minmax(min(265px,100%),1fr))}#note{font-size:11px;bottom:10px}#toolbar{left:12px;top:12px}}
</style></head>
<body>
<header>
 <div class="brand"><span class="mark">青岚</span><div><h1>差速小车传感器布局</h1><small id="meta"></small></div></div>
 <nav><button id="home">轴测</button><button id="top">俯视</button><button id="side">侧视</button><button id="back">后视</button><button class="primary" id="save">导出标注图</button></nav>
</header>
<main>
 <section id="stage"><canvas id="render" aria-label="小车三维模型与各传感器测量原点"></canvas>
   <div id="toolbar"><button id="labels" aria-pressed="true">安装标注</button><button id="fov" aria-pressed="false">视场示意</button><button id="clear">显示全部</button></div>
   <div id="note">拖动旋转　滚轮或双指缩放　双击复位</div><p id="failed" hidden></p>
 </section>
 <aside><h2>安装位姿</h2><small>相对 base_link　·　X 前，Y 左，Z 上</small><div id="devices"></div>
 <div class="foot"><p><b>XYZ</b> 为测量原点坐标，单位 m。<b>RPY</b> 依次为横滚、俯仰、偏航，单位 °。</p><p>选择设备可单独查看其视场。视场按角度绘制，示意长度已缩短，未计算车身遮挡。</p><p>毫米波为检测级近似。各设备读数请从仿真话题订阅。</p></div></aside>
</main>
<script>
'use strict';
const data=__GEOMETRY__,sensors=data.sensors,$=s=>document.getElementById(s);
const {PI,cos,sin,tan,max,min,hypot}=Math,clamp=(x,l,h)=>max(l,min(x,h)),pi=PI;
const palette={lidar:'#126b72',depth:'#335baf',mmwave:'#b05b16'};
const num=(x,d=3)=>Number(x.toFixed(d)).toString(),raw=(v,d=3)=>v.map(x=>num(x,d)).join('  /  ');
const sideOf=s=>(s.xyz[0]>.08?'前':s.xyz[0]<-.08?'后':s.xyz[1]>.06?'左':s.xyz[1]<-.06?'右':'');
function title(s){
 const key=s.kind==='lidar'?'激光雷达':s.kind==='depth'?'深度相机':'毫米波雷达';
 const side=sideOf(s);
 return (side?side+'置':s.kind==='lidar'?'顶部':'')+key;
}
const vec=(m,p,w=1)=>m.map(([a,b,c,d])=>p[0]*a+p[1]*b+p[2]*c+w*d);
const add=(a,b)=>a.map((v,i)=>v+b[i]),sub=(a,b)=>a.map((v,i)=>v-b[i]),mul=(a,k)=>a.map(x=>x*k);
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const normal=a=>mul(a,1/hypot(...a));
const scene=document.createElement('canvas'),target=$('render'),surface=target.getContext('2d');
const gl=scene.getContext('webgl2',{antialias:true,alpha:true,premultipliedAlpha:true,preserveDrawingBuffer:true});
let ready=false,program,frame=0,mode=0,selected=-1,showLabel=true,showFov=false,panels=[],orbit=[-.93,.44,1],tracking=new Map();
let boundsMin=[Infinity,Infinity,Infinity],boundsMax=boundsMin.map(x=>-x);
function geometry(){
 const vertices=[];
 for(const [kind,m,dim,color] of data.parts){
   function vertex(p,n){
    let v=vec(m,p);boundsMin=v.map((x,i)=>min(x,boundsMin[i]));boundsMax=v.map((x,i)=>max(x,boundsMax[i]));
    vertices.push(...v,...vec(m,n,0),...color);
   }
   function face(a,b,c,d){
    const n=normal(cross(sub(b,a),sub(c,a)));
    for(let p of d?[a,b,c,a,c,d]:[a,b,c])vertex(p,n);
   }
   if(kind==='box'){
    const [x,y,z]=dim.map(t=>t*.5),v=[[-x,-y,-z],[x,-y,-z],[x,y,-z],[-x,y,-z],[-x,-y,z],[x,-y,z],[x,y,z],[-x,y,z]];
    for(const f of [[0,3,2,1],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]])face(...f.map(i=>v[i]));
   }else if(kind==='cylinder'){
    const [r,h]=dim,n=r>.02?64:28;
    for(let i=0;i<n;i++){
     const a=i*2*pi/n,b=(i+1)*2*pi/n,A=[cos(a),sin(a),0],B=[cos(b),sin(b),0];
     let corners=[[r*A[0],r*A[1],-h/2],[r*B[0],r*B[1],-h/2],[r*B[0],r*B[1],h/2],[r*A[0],r*A[1],h/2]];
     for(let j of [0,1,2,0,2,3])vertex(corners[j],j===0||j===3?A:B);
     face([0,0,-h/2],corners[1],corners[0]);face([0,0,h/2],corners[3],corners[2]);
    }
   }else{
    const r=dim[0];
    for(let i=0;i<40;i++)for(let j=0;j<20;j++)for(const [k,l] of [[0,0],[1,0],[1,1],[0,0],[1,1],[0,1]]){
     let a=(i+k)*pi/20,b=(j+l)*pi/20-pi/2,N=[cos(a)*cos(b),sin(a)*cos(b),sin(b)];
     vertex(mul(N,r),N);
    }
   }
 }
 return new Float32Array(vertices);
}

const verts=geometry(),extent=sub(boundsMax,boundsMin),center=mul(add(boundsMin,boundsMax),.5);
let span=max(.33,hypot(extent[0],extent[1]));
function shader(t,s){let h=gl.createShader(t);gl.shaderSource(h,'#version 300 es\n'+s);gl.compileShader(h);if(!gl.getShaderParameter(h,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(h));return h}
function compile(a,b){let p=gl.createProgram();gl.attachShader(p,shader(gl.VERTEX_SHADER,a));gl.attachShader(p,shader(gl.FRAGMENT_SHADER,b));gl.linkProgram(p);if(!gl.getProgramParameter(p,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(p));return p}
function setup(){
 let data=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,data);gl.bufferData(gl.ARRAY_BUFFER,verts,gl.STATIC_DRAW);
 for(let a=0;a<3;a++){gl.enableVertexAttribArray(a);gl.vertexAttribPointer(a,3,gl.FLOAT,false,36,12*a)}
 const shadow='vec3 projectSun(vec3 p){return vec3((p.xy-p.z*vec2(.48,-.41))/.89,-p.z);}\n';
 let vs=shadow+'layout(location=0) in vec3 p;layout(location=1) in vec3 n;layout(location=2) in vec3 c;out vec3 C,N,P,S;uniform vec3 r,u,f,o;uniform vec2 k;void main(){vec3 d=p-o;gl_Position=vec4(k.x*dot(r,d),k.y*dot(u,d),-dot(f,d)*.6,1.);S=.5+.5*projectSun(p);C=c;N=n;P=p;}';
 let fs='precision highp float;in vec3 C,N,P,S;uniform vec3 f;uniform sampler2D depthMap;out vec4 outColor;void main(){vec3 n=normalize(N);vec3 L=normalize(vec3(.48,-.41,1.));float direct=max(dot(n,L),0.);float shine=pow(max(dot(n,normalize(L+f)),0.),26.);float lit=0.;for(int i=-1;i<=1;i++)for(int j=-1;j<=1;j++)lit+=step(S.z-.00042-.0015*(1.-direct),texture(depthMap,S.xy+vec2(float(i),float(j))*.00058).r);lit/=9.;vec3 fill=vec3(.64,.69,.74)+.095*n.z+.065*max(0.,dot(n,normalize(vec3(-.25,.74,.4))));vec3 color=C*(fill+vec3(.45,.43,.37)*lit*direct);color+=vec3(.09,.115,.12)*shine*lit+vec3(.035,.055,.065)*pow(1.-max(dot(f,n),0.),4.);outColor=vec4(color,1.);}';
 program=compile(vs,fs);
 const shade=compile(shadow+'layout(location=0) in vec3 p;void main(){gl_Position=vec4(projectSun(p),1.);}','precision highp float;void main(){}');
 const tex=gl.createTexture(),fb=gl.createFramebuffer();gl.bindTexture(gl.TEXTURE_2D,tex);gl.texImage2D(gl.TEXTURE_2D,0,gl.DEPTH_COMPONENT24,2048,2048,0,gl.DEPTH_COMPONENT,gl.UNSIGNED_INT,null);
 for(const param of [gl.TEXTURE_MIN_FILTER,gl.TEXTURE_MAG_FILTER])gl.texParameteri(gl.TEXTURE_2D,param,gl.NEAREST);
 for(const param of [gl.TEXTURE_WRAP_S,gl.TEXTURE_WRAP_T])gl.texParameteri(gl.TEXTURE_2D,param,gl.CLAMP_TO_EDGE);
 gl.bindFramebuffer(gl.FRAMEBUFFER,fb);gl.framebufferTexture2D(gl.FRAMEBUFFER,gl.DEPTH_ATTACHMENT,gl.TEXTURE_2D,tex,0);
 gl.drawBuffers([gl.NONE]);gl.readBuffer(gl.NONE);gl.viewport(0,0,2048,2048);
 gl.enable(gl.CULL_FACE);gl.enable(gl.DEPTH_TEST);gl.depthFunc(gl.LEQUAL);gl.clear(gl.DEPTH_BUFFER_BIT);gl.useProgram(shade);gl.drawArrays(gl.TRIANGLES,0,verts.length/9);gl.bindFramebuffer(gl.FRAMEBUFFER,null);
}
function line(c,pts,color,width=1,fill=false){
 c.save();c.lineCap=c.lineJoin='round';c.lineWidth=width;c.beginPath();pts.forEach(([x,y],i)=>i?c.lineTo(x,y):c.moveTo(x,y));
 if(fill){c.fillStyle=fill;c.closePath();c.fill()}if(color){c.strokeStyle=color;c.stroke()}c.restore()
}
function circle(c,x,y,r,fill,border,w=1){
 c.beginPath();c.arc(x,y,r,0,pi*2);if(fill){c.fillStyle=fill;c.fill()}if(border){c.strokeStyle=border;c.lineWidth=w;c.stroke()}
}
function text(c,t,x,y,size=15,color='#193944',weight=500,align='left',mono=false){
 c.save();c.font=weight+' '+size+'px '+(mono?'Consolas,monospace':'"Segoe UI","Microsoft YaHei",sans-serif');c.textAlign=align;c.textBaseline='middle';c.fillStyle=color;c.fillText(t,x,y);c.restore();
}
function rect(c,x,y,w,h,r,color){c.beginPath();c.roundRect(x,y,w,h,r);c.fillStyle=color;c.fill()}
function fov(c,s,pr){
 const color=palette[s.kind],O=pr(s.xyz),[a,b]=s.hor,[e,f]=s.ver;
 function point(x,y,z){return pr(vec(s.mat,[x,y,z]))}
 if(s.kind==='depth'){
  const d=.285;
  let corners=[[a,e],[b,e],[b,f],[a,f]].map(([u,v])=>point(d,d*tan(u),d*tan(v)));
  line(c,corners.concat([corners[0]]),color+'b8',1.5,color+'15');
  for(const p of corners)line(c,[O,p],color+'a8',1.2);
 }else{
  const d=s.kind==='lidar'?.54:.34;
  function at(u,v){return point(d*cos(u)*cos(v),d*sin(u)*cos(v),d*sin(v))}
  for(const v of [...new Set([e,f])]){
    let pts=Array.from({length:129},(_,i)=>at(a+i*(b-a)/128,v));
    if(b-a>pi*1.98)line(c,pts,color+'b3',1.7,color+'12');
    else line(c,[O,...pts,O],color+'b2',1.4,color+'13');
  }
  if(f!==e)for(let k=0;k<6;k++)line(c,[at(a+k*(b-a)/5,e),at(a+k*(b-a)/5,f)],color+'80',1);
 }
}
function names(c,pr,w,h,plate,eye){
 const small=w<625;
 let group=[[],[]];
 sensors.forEach((s,i)=>{
  if(selected>=0&&i!==selected&&!plate)return;
  const pt=pr(s.xyz),side=pt[0]>w*.5+.5?1:0;group[side].push({pt,s,i});
 });
 const init=plate?1.49:small?.83:1;
 for(const [j,arr] of group.entries()){
  arr.sort((a,b)=>a.pt[1]-b.pt[1]);
  const spacing=min(plate?123:78,h*.66/max(1,arr.length));
  if(arr.length>h/36){
   for(const {pt,s,i} of arr){circle(c,...pt,9,palette[s.kind],'white',1);text(c,i+1,...pt,11,'white',600,'center')}
   continue;
  }
  let prev=h*.11;
  arr.forEach(({pt,s,i},q)=>{
    const col=palette[s.kind],X=j?w*.965:w*.035;
    const boxH=small?26:51*init,boxW=small?91:172*init;
    const sgn=j?-1:1,edge=X+sgn*boxW;
    let y=clamp(pt[1]+(pt[1]-h*.5)*.78+(q-(arr.length-1)*.5)*spacing*.4,prev+boxH/2,h*.88-(arr.length-1-q)*spacing-boxH*.5);
    if(plate&&arr.length===2)y=q===0?h*.184:h*.694;
    prev=y+spacing-boxH/2;
    const bend=[pt[0]+(edge-pt[0])*.58,y];
    const behind=s.kind!=='lidar'&&dot(vec(s.mat,[1,0,0],0),eye)<-.2;
    c.save();if(behind)c.setLineDash([6*init,4*init]);
    line(c,[pt,bend,[edge,y]],'#ffffffcb',4*init);
    line(c,[pt,bend,[edge,y]],col,1.4*init);
    c.restore();circle(c,...pt,8*init,'#ffffffd0',col,1.3*init);circle(c,...pt,4.1*init,col);
    const left=j?X-boxW:X;
    rect(c,left,y-boxH/2,boxW,boxH,7*init,'#ffffffed');
    rect(c,left,y-boxH/2,4*init,boxH,2*init,col);
    text(c,title(s)+(behind&&!small?' · 背向':''),left+12*init,small?y:y-9*init,small?11:15*init,col,650);
    if(!small)text(c,s.xyz.map(x=>num(x,3)).join(', ')+' m',left+12*init,y+11*init,13*init,'#3e5860',400,'left',true);
  })
 }
}
function plot(c,w,h,scale,plate=false){
 const [a,b,z]=plate?[-.93,.44,1]:orbit;
 const r=[-sin(a),cos(a),0],u=[-cos(a)*sin(b),-sin(a)*sin(b),cos(b)],eye=[cos(a)*cos(b),sin(a)*cos(b),sin(b)];
 const base=plate?.68:showFov?.68:w<625?.79:.73;
 const K=min(w*base/span,h*(plate?.95:.69)/max(extent[2]*.95+.40*span,.44))*z;
 const project=v=>{let q=sub(v,center);return [w*.5+K*dot(q,r),h*.5-K*dot(q,u)]};
 const screenW=Math.floor(w*scale),screenH=Math.floor(h*scale);
 if(scene.width!==screenW||scene.height!==screenH){scene.width=screenW;scene.height=screenH}
 gl.viewport(0,0,scene.width,scene.height);gl.useProgram(program);gl.clearColor(0,0,0,0);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
 for(const [name,d] of Object.entries({r,u,f:eye,o:center}))gl.uniform3fv(gl.getUniformLocation(program,name),d);
 gl.uniform2f(gl.getUniformLocation(program,'k'),K*2/w,K*2/h);
 gl.drawArrays(gl.TRIANGLES,0,verts.length/9);
 c.save();c.beginPath();c.rect(0,0,w,h);c.clip();
 let bg=c.createLinearGradient(0,0,0,h);bg.addColorStop(0,'#f6f9fa');bg.addColorStop(1,'#e5edee');c.fillStyle=bg;c.fillRect(0,0,w,h);
 const pitch=K>320?.1:.2;
 if(b>.06)for(let j=-18;j<=18;j++){
   const e=j*pitch,t=18*pitch,col=j%5?'#64848c19':'#64848c30';
   line(c,[project([-t,e,0]),project([t,e,0])],col,plate?1.6:.85);
   line(c,[project([e,-t,0]),project([e,t,0])],col,plate?1.6:.85);
 }
 const foot=project([0,0,0]);
 c.save();c.translate(...foot);c.scale(.49*K,max(.05,sin(b)*.41)*K);
 const sh=c.createRadialGradient(0,0,0,0,0,1);sh.addColorStop(0,'#0b2b38af');sh.addColorStop(.53,'#1436445a');sh.addColorStop(1,'#2a445000');
 c.fillStyle=sh;c.fillRect(-1,-1,2,2);c.restore();
 c.drawImage(scene,0,0,w,h);
 if(showFov&&!plate)sensors.forEach((s,i)=>{if(selected===-1||selected===i)fov(c,s,project)});
 if(plate||showLabel)names(c,project,w,h,plate,eye);
 const d=plate?1.5:1;
 if(w>520){
  const len=K*(K>350?.1:.2),x=w*.045,y=h-50*d;
  line(c,[[x,y-5*d],[x,y],[x+len,y],[x+len,y-5*d]],'#3f5a64',1.7*d);
  text(c,K>350?'100 mm':'200 mm',x,y-16*d,12*d,'#3f5a64',600);
  const origin=[w*.915,h-64*d],axis=[[1,0,0],[0,1,0],[0,0,1]];
  axis.forEach((a,i)=>{
   const V=[dot(a,r),-dot(a,u)];if(hypot(...V)<.2)return;
   const col=['#c54e2e','#26795d','#2f61a3'][i];
   line(c,[origin,add(origin,mul(V,38*d))],col,2*d);circle(c,...add(origin,mul(V,38*d)),2.8*d,col);
   text(c,['X','Y','Z'][i],...add(origin,mul(V,52*d)),13*d,col,700,'center')
  });circle(c,...origin,3*d,'#24434a');
 }
 c.restore();
}

function exportPlate(){
 const cv=document.createElement('canvas'),n=sensors.length,columns=min(4,max(1,n)),rows=Math.ceil(n/columns);
 cv.width=1800;cv.height=1050+rows*156;
 const c=cv.getContext('2d');
 c.fillStyle='#fff';c.fillRect(0,0,cv.width,cv.height);
 rect(c,48,34,9,58,3,'#10726d');
 text(c,'青岚  /  差速小车传感器布局',79,61,40,'#173944',650);
 text(c,'SDF  模型视图     ·     '+data.model,1740,62,24,'#487177',550,'right');
 c.save();c.translate(0,128);plot(c,1800,824,1.4,true);c.restore();
 sensors.forEach((s,i)=>{
  const x=48+Math.floor(i%columns)*(1704/columns),y=1006+156*Math.floor(i/columns),col=palette[s.kind];
  circle(c,x+8,y,7,col);text(c,title(s),x+27,y,24,'#183e46',650);text(c,num(s.rate)+' Hz',x+314,y,22,col,550);
  text(c,'XYZ    '+raw(s.xyz)+' m',x,y+45,21,'#4a6871',400,'left',true);
  text(c,'RPY    '+raw(s.rpy,2)+' °',x,y+80,21,'#4a6871',400,'left',true);
 });
 text(c,'坐标原点为驱动轮轴中点的地面投影     ·     X 前，Y 左，Z 上     ·     毫米波采用检测级近似',48,cv.height-38,21,'#4f6a72');
 return cv.toDataURL('image/jpeg',.953)
}
function redraw(){frame=0;let w=target.clientWidth,h=target.clientHeight,k=clamp(devicePixelRatio||1,1.5,2);
 if(!ready||!w||!h)return;
 target.width=Math.floor(w*k);target.height=Math.floor(h*k);surface.setTransform(k,0,0,k,0,0);plot(surface,w,h,k);
}
function update(){if(!frame)frame=requestAnimationFrame(redraw)}
function state(){
 $('labels').setAttribute('aria-pressed',showLabel);
 $('fov').setAttribute('aria-pressed',showFov);
 panels.forEach((p,i)=>p.setAttribute('aria-pressed',selected===i));
 ['home','top','side','back'].forEach((p,i)=>$(p).setAttribute('aria-pressed',mode===i));
 $('note').textContent=showFov?'按实际角度示意方向，长度仅作展示':'拖动旋转　滚轮或双指缩放　双击复位';
 update();
}
function reset(i){mode=i;orbit=[[-.93,.44,1],[-pi/2,pi/2,1],[-pi/2,0,1],[pi,.07,1]][i];state()}
function create(){
 $('meta').textContent=sensors.length+' 台传感器　·　'+data.model;
 if(!sensors.length)$('devices').textContent='此模型未配置传感器。';
 sensors.forEach((s,i)=>{
  const b=document.createElement('button'),d=document.createElement('div');
  d.className='devTitle';let spot=document.createElement('span'),rate=document.createElement('span');
  spot.className='dot';spot.style.background=palette[s.kind];rate.className='rate';rate.textContent=num(s.rate)+' Hz';d.append(spot,title(s),rate);
  const id=document.createElement('span');id.className='identity';id.textContent=s.name;b.append(d,id);
  const angle=(s.hor[1]-s.hor[0])*180/pi,full=Math.abs(angle*s.hor[2]/(s.hor[2]-1)-360)<.0001;
  for(const [label,value] of [['XYZ  ·  m',raw(s.xyz)],['RPY  ·  °',raw(s.rpy,2)],['水平视场',(full?'360':num(angle,2))+'°'],['测量范围',num(s.xmin)+' – '+num(s.xmax)+' m'],[s.kind==='depth'?'图像尺寸':'角度采样',s.hor[2]+' × '+s.ver[2]]]){
   const row=document.createElement('div'),val=document.createElement('b');val.textContent=value;row.className='spec';row.append(label,val);b.append(row);
  }
  b.onclick=()=>{selected=selected===i?-1:i;showFov=selected>=0;showLabel=true;state()};
  panels.push(b);$('devices').append(b);
 });
 ['home','top','side','back'].forEach((p,i)=>$(p).onclick=()=>reset(i));
 $('labels').onclick=()=>{showLabel=!showLabel;state()};
 $('fov').onclick=()=>{showFov=!showFov;state()};
 $('clear').onclick=()=>{selected=-1;showLabel=true;showFov=false;reset(0)};
 $('save').onclick=()=>{const a=document.createElement('a');a.href=exportPlate();a.download='Rover_View.jpg';a.click()};
 target.onpointerdown=e=>{target.setPointerCapture(e.pointerId);tracking.set(e.pointerId,[e.clientX,e.clientY])};
 target.onpointermove=e=>{
  const p=tracking.get(e.pointerId);if(!p)return;
  const v=[e.clientX,e.clientY];
  if(tracking.size===1){
    mode=-1;orbit[0]-=(v[0]-p[0])*.008;orbit[1]=clamp(orbit[1]+(v[1]-p[1])*.007,0,pi/2);
  }else{
    const u=[...tracking.entries()].find(([id])=>id!==e.pointerId)[1];
    orbit[2]=clamp(orbit[2]*max(1,hypot(...sub(v,u)))/max(1,hypot(...sub(p,u))),.4,3.3)
  }
  tracking.set(e.pointerId,v);state();
 };
 target.onlostpointercapture=e=>tracking.delete(e.pointerId);
 target.onwheel=e=>{e.preventDefault();orbit[2]=clamp(orbit[2]*Math.exp(clamp(-e.deltaY,-155,155)*.0015),.4,3.3);update()};
 target.ondblclick=()=>$('clear').click();
 new ResizeObserver(update).observe(target);
}
try{
 if(!gl)throw Error('当前浏览器未启用 WebGL 2，请开启硬件加速后重新打开。');
 setup();ready=true;create();state();redraw();
}catch(error){$('failed').hidden=false;$('failed').textContent=error.message;console.error(error)}
</script></body></html>
'''


if __name__=='__main__':
    main()
