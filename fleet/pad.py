"""车顶起降板。上表面为光滑的整块碰撞体，双尺度 ArUco 标记仅用于成像。"""
from math import pi
import re
from struct import pack
from zlib import compress, crc32

WIDTH = .800
TOP = .800
CENTER = (.360, 0., TOP)
MASS = 2.4
PAYLOAD = 'QL-PAD-01'  # 逻辑平台名，保留旧话题接口
DICTIONARY = 'DICT_6X6_50'
OUTER, INNER = 31, 0
SIZES = {OUTER: .560, INNER: .064}  # 外黑边之间的实长，不包含白色净区
WHITE_SIZE = .700
# OpenCV DICT_6X6_50 的标准 36 位字，按行高位在前，1 为白色。
# 31 号的中央四格全部为白色，可嵌入较小的独立标记，不切断外码黑边。
BITS = {OUTER: 0x065BFF7BD, INNER: 0x1E3DD82A6}


def grid(marker):
    """返回含一格黑边的 8×8 色块。车头朝上，车辆左侧在图像左侧。"""
    bits = format(BITS[marker], '036b')
    return ('00000000',) + tuple('0'+bits[i:i+6]+'0' for i in range(0,36,6)) + ('00000000',)


def bars():
    """视觉黑块定义，坐标系为板中心的前、左、上，米制。"""
    for marker,side in SIZES.items():
        pitch = side/8
        for i,row in enumerate(grid(marker)):
            for run in re.finditer('0+',row):
                mid = (run.start()+run.end()-1)/2
                yield (f'aruco_{marker}_{i}_{run.start()}', (3.5-i)*pitch, (3.5-mid)*pitch,
                       pitch, pitch*len(run.group()))


def install(base, part):
    """将平台并入同一刚体，防止车体移动时出现跟随延迟。"""
    cx, cy, top = CENTER
    teal, dark, orange, white = '087b7c', '152932', 'ff8226', 'f9fcfa'

    def box(key, x, y, z, a, b, h, color, yaw=0.):
        part(base, 'pad_'+key, 'box', (cx+x,cy+y,z), (a,b,h), color, (0.,0.,yaw))

    # 四根 14 mm 支柱支撑平台，全部高于车身两角的水平扫描面。
    for sx in (-1,1):
        for sy in (-1,1):
            label = f'{sx}_{sy}'
            x,y = sx*.206,sy*.194
            for c in (dark,None):
                part(base,'pad_support_'+label,'cylinder',(cx+x,y,.691),(.007,.162),c)
            for i,z in enumerate((.622,.760)):
                part(base,f'pad_bracket_{label}_{i}','cylinder',(cx+x,y,z),(.017,.024),teal)
    part(base, 'pad_plate', 'box', (cx,cy,top-.014), (WIDTH,WIDTH,.028), mu=1.05)
    box('rim',0,0,top-.018,WIDTH,WIDTH,.020,dark)
    box('edge',0,0,top-.006,.796,.796,.004,teal)
    box('face',0,0,top-.0025,.786,.786,.003,teal)
    box('quiet',0,0,top-.001,WHITE_SIZE,WHITE_SIZE,.0014,white)
    # 两个码仅为视觉几何。每条黑块顶部与唯一的碰撞平面齐平。
    for name,x,y,a,b in bars():
        box(name,x,y,top-.00025,a,b,.0005,'020303')
    for sx in (-1,1):
        for sy in (-1,1):
            label = f'{sx}_{sy}'
            c = orange if sx>0 else white
            box('corner_x_'+label, .321*sx, .372*sy, top-.00055,.116,.014,.001,c)
            box('corner_y_'+label, .372*sx, .321*sy, top-.00055,.014,.116,.001,c)
            box('line_'+label, .115*sx, .372*sy, top-.00055,.067,.009,.001,white)
    for sy in (-1,1):
        box('arrow_'+str(sy),.371,sy*.012,top-.00055,.035,.009,.001,orange,-sy*pi/4)
    box('tail',-.372,0,top-.00055,.012,.14,.001,white)


def reference_png(path):
    """输出 700 mm 白底及与模型完全一致的两级标记，每毫米 2 像素。"""
    def chunk(tag, body):
        return pack('>I',len(body))+tag+body+pack('>I',crc32(tag+body)&0xffffffff)
    scale = 2000
    n = round(WHITE_SIZE*scale)
    data = bytearray((b'\0'+b'\xff'*n)*n)
    for _,x,y,a,b in bars():
        left,top = round(n/2-(y+b/2)*scale),round(n/2-(x+a/2)*scale)
        w,h = round(b*scale),round(a*scale)
        for i in range(top,top+h):
            start=i*(n+1)+1+left
            data[start:start+w]=b'\0'*w
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR',pack('>IIBBBBB',n,n,8,0,0,0,0))
                     + chunk(b'IDAT',compress(data,9))+chunk(b'IEND',b''))
