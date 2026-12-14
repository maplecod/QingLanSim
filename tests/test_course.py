"""反查南区碰撞几何和路线，标准库即可执行，无需 Gazebo、Isaac Sim 或图形设备。"""
from math import cos, sin, hypot
import unittest

from terrain import course
from terrain.geometry import Scene, mat


def _bounds(part):
    """面向地面的保守三维包围盒。柱体、球体都包含于局部长方体中。"""
    kind, pose, dimensions, _, _ = part
    x,y,z,roll,pitch,yaw = pose
    if kind=='box':
        radii = [d*.5 for d in dimensions]
    elif kind=='cyl':
        radii = [dimensions[0],dimensions[1],dimensions[2]*.5]
    else:
        radii=dimensions
    extents=[sum(abs(c)*r for c,r in zip(row,radii)) for row in mat(yaw,pitch,roll)]
    return [(a-r,a+r) for a,r in zip((x,y,z),extents)]


def _top_edges(part):
    """由实体位置和纵向倾角反算上表面两个拼接端点。"""
    _,(x,_,z,_,pitch,_),(length,_,depth),_,_ = part
    return [(x+sign*.5*length*cos(pitch)+.5*depth*sin(pitch),
             z-sign*.5*length*sin(pitch)+.5*depth*cos(pitch))
            for sign in (-1,1)]


class TestCourse(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene=Scene('course',0,0)
        cls.meta=course.build(cls.scene)
        cls.solids=[(_bounds(p),p) for p in cls.scene.coll]

    def test_full_size_starts(self):
        # 全尺寸车型的后轴地面投影位于首点，车头朝向第二个点。
        for name, line in self.meta['routes'].items():
            (x, y, _), b = line[:2]
            length = hypot(b[0]-x, b[1]-y)
            c, s = (b[0]-x)/length, (b[1]-y)/length
            pts = [(x+u*c-v*s, y+u*s+v*c) for u in (-1.14, 4.03) for v in (-1.20, 1.20)]
            span = [(min(axis), max(axis)) for axis in zip(*pts)]+[(.012, 2.08)]
            for ob, _ in self.solids:
                self.assertTrue(any(hi<u or lo>v for (lo,hi),(u,v) in zip(span,ob)), (name,ob))

    def test_stair_rises(self):
        self.assertEqual([lane['height_m'] for lane in self.meta['steps']],[.02,.05,.09,.15])
        for lane in self.meta['steps']:
            deck=[p for _,p in self.solids if p[0]=='box' and p[1][1]==lane['y']
                  and p[2][1]==lane['width_m']]
            deck.sort(key=lambda p:p[1][0])
            z=[0.]+[p[1][2]+p[2][2]/2 for p in deck]+[0.]
            self.assertEqual(len(deck),2*lane['treads']-1)
            self.assertAlmostEqual(max(z),lane['height_m']*lane['treads'])
            x=lane['start']
            for p in deck:
                self.assertAlmostEqual(x,p[1][0]-p[2][0]/2)
                x+=p[2][0]
            self.assertAlmostEqual(x,lane['end'])
            for a,b in zip(z,z[1:]):
                self.assertAlmostEqual(abs(a-b),lane['height_m'])

    def test_road_grade_continuity(self):
        for lane in self.meta['grades']+self.meta['bridges']:
            pieces=[p for _,p in self.solids if p[0]=='box' and p[1][1]==lane['y']
                    and p[2][1]==lane['width_m']]
            pieces.sort(key=lambda p:p[1][0])
            profile=lane['profile']
            self.assertEqual(len(pieces),len(profile)-1)
            self.assertEqual((profile[0][1],profile[-1][1]),(0.,0.))
            slopes=[]
            for i,p in enumerate(pieces):
                a,b=_top_edges(p)
                for found,want in zip((*a,*b),(*profile[i],*profile[i+1])):
                    self.assertAlmostEqual(found,want,places=6)
                slopes.append((b[1]-a[1])/(b[0]-a[0]))
            self.assertAlmostEqual(max(slopes),lane['grade'])
            self.assertAlmostEqual(min(slopes),-lane['grade'])
            self.assertLessEqual(max(abs(s-t) for s,t in zip(slopes,slopes[1:])),.125001)

    def test_graded_rock_collisions(self):
        self.assertEqual(len(self.meta['gravel']),3)
        for lane in self.meta['gravel']:
            peaks=[]
            for _,(kind,(x,y,z,r,p,t),(radius,_,h),_,_) in self.solids:
                if kind!='cyl' or abs(y-lane['y'])>lane['width_m']*.5:continue
                if lane['start']<=x<=lane['end']:
                    # 顶面的最高点与实心体的最低点，考虑倾角。
                    span=h*.5*cos(p)+radius*abs(sin(p))
                    peaks.append(z+span)
                    self.assertLess(z-span,0.)
            self.assertEqual(len(peaks),lane['rocks'])
            self.assertGreater(len(peaks),250)
            self.assertGreaterEqual(min(peaks),lane['low_m'])
            self.assertLessEqual(max(peaks),lane['high_m'])

    def test_underpass_and_spawn(self):
        for bridge in self.meta['bridges']:
            y=bridge['y']
            overhead=[z[0] for (x,w,z),_ in self.solids if x[0]<4 and x[1]>-4
                      and w[0]<y+10 and w[1]>y-10]
            self.assertAlmostEqual(min(overhead),bridge['min_clearance_m'])
        self.assertEqual(len(self.meta['bridges']),2)
        # 南北主路留 8 m 宽及 2.7 m 净空。停放起点按 3 × 2 × 1.5 m 检查。
        sx,sy,_,_=self.meta['spawn']
        for ((a,b),(c,d),(e,f)),obj in self.solids:
            self.assertFalse(a<4 and b>-4 and c<-11 and d>-248 and e<2.7 and f>0,obj)
            self.assertFalse(a<sx+1.5 and b>sx-1.5 and c<sy+1 and d>sy-1
                             and e<1.5 and f>0,obj)

    def test_overpass_passage(self):
        for bridge in self.meta['bridges']:
            y=bridge['y']
            peak=bridge['elevation_m']
            for (x,w,z),p in self.solids:
                if w[0]>=y+1.1 or w[1]<=y-1.1:continue
                # 桥面及其下方支撑另检查，水平跨上不得有低于 3 m 的横梁。
                if z[0]>=peak-.001 and z[1]>peak+.01:
                    self.assertGreaterEqual(z[0]-peak,3,p)

    def test_route_keys(self):
        routes=self.meta['routes']
        self.assertEqual(len(routes),15)
        self.assertEqual(set(routes),set(self.meta['route_labels']))
        for view in self.meta['views']:
            self.assertIn(view['route'],routes)
        for points in routes.values():
            self.assertGreaterEqual(len(points),2)
            self.assertTrue(all(-270<x<270 and -275<y<-10 and z>=0 for x,y,z in points))
            self.assertTrue(all(hypot(a[0]-b[0],a[1]-b[1])>.1 for a,b in zip(points,points[1:])))


if __name__=='__main__':
    unittest.main()
