"""高速空間モデル、タイヤ、連続操作のホスト試験。"""
import math
import sys
import time
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from spatial_live import Arena,Native,Session,parse_command,LIMIT,SPAWNS,level_targets,LEVEL_MIN,LEVEL_MAX,FRONT_OFFSET,body_coordinates,body_scene
from spatial_balance import N,YAW,ROLL,PITCH,AL,AR,LL,LR,arena_height_gradient,rx,ry,rz

class ArenaTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.a=Arena()
    def test_native_reference(self):
        a=self.a;a.reset("center");n=Native(a.p,tire=False)
        u=a.u.copy();force=np.array([2.,3.,0.])
        for x,y,yaw in [(0.,0.,0.),(1.1,.1,.2),(-1.5,.1,.3),(0.,-1.3,-1.57),(1.8,1.8,1.)]:
            s=a.s.copy();s[:2]=[x,y];s[YAW]=yaw;s[:N]=a.p.grounded(s[:N])
            k=a.p.kin(s[:N]);v=np.linspace(-.15,.15,N)
            v-=k.contact.T@np.linalg.solve(k.contact@k.contact.T,k.contact@v);s[N:]=v
            b,m=a.p.acceleration(s,u,force,check=False);c,z=n.acceleration(s,u,force,False)
            np.testing.assert_allclose(c,b,atol=1e-7,rtol=1e-9)
            np.testing.assert_allclose(z[:2],m["normal"],atol=1e-8)
            np.testing.assert_allclose(n.height(x,y),arena_height_gradient(x,y),atol=1e-12)
            np.testing.assert_allclose(n.step(s,u,force),a.p.step(s,u,force),atol=1e-8)
    def test_map_and_control(self):
        a=self.a
        for sp in SPAWNS:
            a.reset(sp);max_roll=0.;max_load_diff=0.
            for i in range(6000):
                a.advance(dict(speed=.22 if i<5000 else 0.,yaw=0.,length=[.3,.3],pause=False,level=False))
                self.assertIsNone(a.failure,sp)
                self.assertTrue(np.all(a.metrics[4:6]<=a.metrics[14:16]+1e-7))
                max_roll=max(max_roll,abs(a.s[ROLL]));max_load_diff=max(max_load_diff,abs(a.metrics[0]-a.metrics[1]))
            self.assertGreater(np.linalg.norm(a.s[:2]),2.)
            self.assertLess(np.max(abs(a.metrics[6:8])),1e-6)
            if sp in ("rough","bank"):
                self.assertGreater(max_roll,.02);self.assertGreater(max_load_diff,3)
        a.reset("center")
        for i in range(4000):
            a.advance(dict(speed=.15 if i<2000 else -.15,yaw=.5 if i<2000 else -.5,length=[.325,.30] if i<2000 else [.30,.33],pause=False,level=False))
            self.assertIsNone(a.failure)
        self.assertLess(abs(a.snapshot()["q"][LR]-.33),.005)
        self.assertGreater(a.snapshot()["q"][YAW],.05)
    def test_level_targets_bounds(self):
        np.testing.assert_allclose(level_targets(.3,-.02),[.28,.30])
        np.testing.assert_allclose(level_targets(.3,.02),[.30,.28])
        np.testing.assert_allclose(level_targets(.3,-.08),[LEVEL_MIN,LEVEL_MIN+.08])
        for base in (.26,.3,.36):
            for d in (-.2,-.02,0.,.02,.2):
                goal=level_targets(base,d)
                self.assertGreaterEqual(min(goal),LEVEL_MIN-1e-12)
                self.assertLessEqual(max(goal),LEVEL_MAX+1e-12)
    def test_auto_level_both_sides_and_driving(self):
        from spatial_balance import Controller
        a=self.a
        cmd=dict(speed=0.,yaw=0.,length=[.3,.3],pause=False,level=True)
        for yaw in (-math.pi/2,math.pi/2):
            a.reset("center");a.s[:2]=[0.,-1.65];a.s[YAW]=yaw
            a.s[:N]=a.p.grounded(a.s[:N]);a.controller=Controller(a.p,a.s)
            initial=a.s[ROLL]
            for _ in range(4000):
                a.advance(cmd)
                self.assertIsNone(a.failure)
            self.assertLess(abs(a.s[ROLL]),math.radians(.1))
            self.assertLess((a.length[0]-a.length[1])*initial,0)
            self.assertLess((a.s[LL]-a.s[LR])*initial,0)
        for sp in ("bank","rough"):
            peaks=[]
            for enabled in (False,True):
                a.reset(sp);peak=0.
                for i in range(6000):
                    a.advance({**cmd,"speed":.22 if i<5000 else 0.,"level":enabled})
                    self.assertIsNone(a.failure)
                    peak=max(peak,abs(a.s[ROLL]))
                    self.assertTrue(np.all(a.metrics[:2]>0))
                peaks.append(peak)
            self.assertLess(peaks[1],.7*peaks[0])
            a.advance({**cmd,"level":False})
            self.assertFalse(a.level_enabled)
            self.assertEqual(a.level_integral,0.)
            np.testing.assert_allclose(a.level_goal,[.3,.3])
    def test_actual_front_and_left_right_mapping(self):
        a=self.a;a.reset("center")
        q=a.s[:N].copy()
        q[ROLL]=.12;q[PITCH]=-.08;q[YAW]=.72+FRONT_OFFSET
        q[AL:AR+1]=[.02,.09];q[LL:LR+1]=[.28,.33]
        s=np.r_[a.p.grounded(q),np.zeros(N)]
        raw=a.p.render(s);view=body_scene(a.p,s);pub=body_coordinates(s[:N])
        R=rz(pub[YAW])@ry(pub[PITCH])@rx(pub[ROLL])
        np.testing.assert_allclose(view["forward"],R[:,0],atol=1e-12)
        np.testing.assert_allclose(view["axle"],R[:,1],atol=1e-12)
        np.testing.assert_allclose(view["up"],R[:,2],atol=1e-12)
        self.assertEqual(view["legs"][0],raw["legs"][1])
        self.assertEqual(view["legs"][1],raw["legs"][0])
        np.testing.assert_allclose(pub[LL:LR+1],[.33,.28])
        for i in range(2):
            self.assertAlmostEqual(np.linalg.norm(np.array(view["wheel_markers"][i])-view["legs"][i]["W"]),a.p.r*.85)
        a.reset("center")
        self.assertAlmostEqual(a.snapshot()["q"][YAW],0.)
        np.testing.assert_allclose(a.snapshot()["scene"]["forward"],[1,0,0],atol=1e-12)
        for speed in (.2,-.2):
            a.reset("center")
            for _ in range(1000):
                a.advance(dict(speed=speed,yaw=0.,length=[.3,.3],pause=False,level=False))
                self.assertIsNone(a.failure)
            self.assertGreater(a.snapshot()["q"][0]*np.sign(speed),.2)
        a.reset("center")
        for _ in range(2000):
            a.advance(dict(speed=0.,yaw=0.,length=[.29,.325],pause=False,level=False))
            self.assertIsNone(a.failure)
        np.testing.assert_allclose(a.snapshot()["length_ref"],[.29,.325],atol=1e-9)
        np.testing.assert_allclose(a.snapshot()["q"][LL:LR+1],[.285,.325],atol=.006)
    def test_low_grip_and_friction_circle(self):
        a=Arena(mu_static=.2,mu_dynamic=.1)
        s=a.s.copy();u=a.u.copy();u[4:]=3
        f=np.zeros(3)
        for i in range(50):
            s=a.native.step(s,u,f)
            _,m=a.native.acceleration(s,u,f)
            self.assertTrue(np.all(m[4:6]<=m[14:16]+1e-7))
            self.assertTrue(np.all(m[:2]>0))
        self.assertGreater(np.max(abs(m[8:10])),.1)
        np.testing.assert_allclose(m[14:16],.1,atol=1e-8)
        self.assertTrue(np.all(m[8:10]*m[10:12]+m[2:4]*m[12:14]<=0))
    def test_live_wall_time_pause_and_lease(self):
        s=Session("center")
        c=dict(speed=.18,yaw=.1,length=[.3,.3],pause=False)
        try:
            t=time.monotonic()
            while time.monotonic()-t<1.4:
                r=s.update(c);time.sleep(.05)
            self.assertGreater(r["frame"]["t_s"],1.1)
            self.assertLess(r["frame"]["t_s"],1.5)
            self.assertGreater(r["physics_hz"],400)
            self.assertGreater(r["frame"]["q"][0],.1)
            # No packets for >600ms -> freeze, not indefinite motion.
            time.sleep(.8);r=s.update({**c,"pause":True})
            time.sleep(.1);r2=s.update({**c,"pause":True})
            self.assertEqual(r["frame"]["t_s"],r2["frame"]["t_s"])
            self.assertFalse(r2["running"])
        finally:
            with s.lock:s.closed=True
            s.thread.join(2)
    def test_command_bounds(self):
        c=dict(speed=0.,yaw=0.,length=[.3,.3],pause=False)
        self.assertEqual(parse_command(c),{**c,"level":True})
        self.assertFalse(parse_command({**c,"level":False})["level"])
        for bad in ({**c,"speed":.51},{**c,"yaw":2},{**c,"length":[.2,.3]},{**c,"speed":float("nan")},{**c,"pause":1},{**c,"level":1}):
            with self.assertRaises(ValueError):parse_command(bad)
if __name__=="__main__":
    unittest.main()
