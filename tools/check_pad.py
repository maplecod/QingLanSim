#!/usr/bin/env python3
"""用真实 OpenCV 识别器离线核验平台图、WebGL 板面和多距离投影，独立于 ROS。"""
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0,str(ROOT))
from tools.read_pad import analyze, make_detector
from fleet import pad


def main():
    import cv2
    import numpy as np
    cv2.setNumThreads(3)
    detector=make_detector(cv2)
    def read(file):
        data=np.frombuffer((ROOT/'docs/images'/file).read_bytes(),dtype=np.uint8)
        return cv2.imdecode(data,0)
    reference=read('QL-PAD-01.png')
    rendered=read('Pad_Render.png')
    dictionary=cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco,pad.DICTIONARY))
    draw=getattr(cv2.aruco,'generateImageMarker',None) or cv2.aruco.drawMarker
    for marker in pad.SIZES:
        decoded=np.asarray([list(map(int,r)) for r in pad.grid(marker)])
        if not np.array_equal(decoded,draw(dictionary,marker,8)//255):
            raise ValueError(f'与 OpenCV 字典不符 {marker}')
    print('OpenCV',cv2.__version__,pad.DICTIONARY)
    errors=[]
    def require(test,description):
        if not test:
            errors.append(description)
    raw=analyze(cv2,detector,reference)
    require(raw and raw['ids']==[0,31], '基准图双码')
    for size in (1200,960,720,480,360,240,120,100,75):
        match=analyze(cv2,detector,cv2.resize(rendered,(size,size),interpolation=cv2.INTER_AREA))
        require(match and match['marker_id']==31, f'WebGL 图 {size}px')
        print('WebGL',size,'px',match['ids'] if match else '-')
    # 与四旋翼 960×720、88° 水平视场一致。目标平面正对镜头，围绕光轴旋转。
    f=480/math.tan(math.radians(44))
    k=np.array([[f,0.,479.5],[0.,f,359.5],[0.,0.,1.]])
    distances=(.082,.12,.32,.39,.4,.47,.5,.6,.8,1.,1.3,2.,3.,5.,7.,8.,10.,12.)
    angles=(0,17,45,90,150)
    rates=[]
    for z in distances:
        for angle in angles:
            a=cv2.getRotationMatrix2D((699.5,699.5),angle,f/(z*2000))
            a[:,2]-=(220,340)
            image=cv2.warpAffine(reference,a,(960,720),borderValue=166)
            image=cv2.GaussianBlur(image,(3,3),.6)
            match=analyze(cv2,detector,image,(k,None))
            if not match or not match['pose']:
                errors.append(f'未解出位姿 {z} m / {angle}°')
                continue
            xyz=match['pose']['position_m']
            relative=np.linalg.norm(np.subtract(xyz,[0,0,z]))/z
            rates.append(relative)
            require(relative<.08, f'相对位置误差 {relative:.1%} @ {z} m / {angle}°')
            if z<.36 or z>=2:
                require(match['marker_id']==(0 if z<.36 else 31),f'尺度选择异常 {z} m')
    print('已解算',len(rates),'/',len(distances)*len(angles),'相对位置最大误差 %.2f%%'%(100*max(rates or [1.])))
    # 带偏心、俯仰和横滚的相机投影，核对坐标轴、尺度和相对姿态。
    face=np.array([[0.,-1.,0.],[-1.,0.,0.],[0.,0.,-1.]])
    rot=cv2.Rodrigues(np.array([.14,-.18,.27]))[0]@face
    source_to_pad=np.array([[0.,-.0005,.34975],[-.0005,0.,.34975],[0.,0.,1.]])
    for z in (.16,.3,1.,2.,4.):
        t=np.array([.07*z,-.04*z,z])
        h=k@np.column_stack([rot[:,:2],t])@source_to_pad
        im=cv2.warpPerspective(reference,h,(960,720),borderValue=166)
        match=analyze(cv2,detector,im,(k,None))
        if not match or not match['pose']:
            errors.append(f'倾斜偏心未解出位姿 {z} m')
            continue
        p=match['pose']
        require(np.linalg.norm(np.subtract(p['position_m'],t))<z*.04,f'倾斜偏心位置 {z} m')
        x,y,v,w=p['orientation_xyzw']
        axis=np.array([1-2*(y*y+v*v),2*(x*y+w*v),2*(x*v-w*y)])
        require(np.dot(axis,rot[:,0])>.985,f'板面车头方向 {z} m')
    require(not analyze(cv2,detector,np.full((720,960),160,np.uint8)), '空白图误检')
    foreign=np.pad(draw(dictionary,12,320),80,constant_values=255)
    require(not analyze(cv2,detector,foreign),'非目标 ID 误检')
    if errors:
        raise SystemExit('\n'.join(errors))
    print('通过倾斜偏心投影、空白图、无关标记检查。合成结果不代表实测工作距离。')


if __name__=='__main__':
    try:
        main()
    except ImportError as exc:
        raise SystemExit(f'请配置 NumPy 和支持 ArUco 的 OpenCV。{exc}')
