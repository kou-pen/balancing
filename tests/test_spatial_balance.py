"""空間候補の数学検証。全値はCAD/人工候補、実機認定ではない。"""
import math
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from spatial_balance import (Plant,SpatialConfig,DomainError,N,DT,G,
    X,Y,Z,ROLL,PITCH,YAW,AL,AR,LL,LR,WL,WR,rz,terrain_height_gradient,TERRAINS)

class SpatialTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p=Plant()

    def test_geometry_jacobian_and_contact(self):
        p=self.p
        s=p.initial(.09,.07,[.285,.32])
        q=s[:N];q[YAW]=.6;q[AR]+=.04;q=p.grounded(q)
        k=p.kin(q)
        np.testing.assert_allclose(k.heights,0,atol=1e-12)
        self.assertAlmostEqual(p.mass.sum(),p.info["total_mass"],places=12)
        h=1e-6
        for i,e in enumerate(np.eye(N)):
            kp,km=p.kin(q+h*e),p.kin(q-h*e)
            np.testing.assert_allclose((kp.points-km.points)/(2*h),k.jp[:,:,i],atol=2e-9)
            np.testing.assert_allclose((kp.heights-km.heights)/(2*h),k.contact[[0,2],i],atol=2e-9)
        self.assertGreater(np.min(np.linalg.eigvalsh(p.matrices(q,np.zeros(N))[1])),0)

    def test_static_reactions_and_asymmetric_equilibrium(self):
        p=self.p
        for lengths in ([.3,.3],[.325,.3],[.29,.31]):
            s,u=p.equilibrium(lengths)
            a,m=p.acceleration(s,u)
            np.testing.assert_allclose(a,0,atol=2e-8)
            self.assertAlmostEqual(sum(m["normal"]),p.mass.sum()*G,places=8)
            self.assertTrue(np.all(m["normal"]>0))
            if lengths[0]>lengths[1]:
                self.assertGreater(s[ROLL],0)
                self.assertLess(m["normal"][0],m["normal"][1])

    def test_symmetric_fixed_length_matches_previous_planar(self):
        p=self.p;L=.3;r=p.r;h=p.p["body_height"]
        for theta,ph,w,v,phd in ((.04,-.07,.3,.1,-.2),(-.09,.12,-.2,-.3,.4)):
            xb=.2
            q=np.zeros(N)
            q[X]=xb-r*theta-L*math.sin(theta);q[Z]=r+L*math.cos(theta)
            q[PITCH]=ph;q[AL:AR+1]=theta+ph;q[LL:LR+1]=L;q[WL:WR+1]=xb/r
            vel=np.zeros(N)
            vel[X]=v-(r+L*math.cos(theta))*w;vel[Z]=-L*math.sin(theta)*w
            vel[PITCH]=phd;vel[AL:AR+1]=w+phd;vel[WL:WR+1]=v/r
            np.testing.assert_allclose(p.kin(q).contact@vel,0,atol=1e-12)
            tw,th,push=.7,-.4,3.
            u=np.array([th/4]*4+[tw/2]*2)
            a,_=p.acceleration(np.r_[q,vel],u,(push,0,0),lock_lengths=True,check=False)
            # 旧対称3DOF式を独立に構築。q_old=[theta,xb,pitch]。
            M=np.zeros((3,3));rhs=np.array([th,tw/r,th])
            c,s=math.cos(theta),math.sin(theta)
            for i,(mass,px,py,j) in enumerate(p.info["mass_terms"]):
                x,y=c*px-s*py,s*px+c*py
                body=i==9
                Jx=np.array([-r-y,1,h*math.cos(ph) if body else 0])
                Jy=np.array([x,0,-h*math.sin(ph) if body else 0])
                ax=-x*w*w-(h*math.sin(ph)*phd*phd if body else 0)
                ay=-y*w*w-(h*math.cos(ph)*phd*phd if body else 0)
                M+=mass*(np.outer(Jx,Jx)+np.outer(Jy,Jy));M[0,0]+=j
                rhs-=mass*(Jx*ax+Jy*(ay+G))
                if body:rhs+=Jx*push
            M[2,2]+=p.p["body_inertia"]
            spin=np.array([-1,1/r,0]);M+=2*p.p["wheel_inertia"]*np.outer(spin,spin)
            expected=np.linalg.solve(M,rhs)
            np.testing.assert_allclose([a[AL]-a[PITCH],r*a[WL],a[PITCH]],expected,rtol=2e-7,atol=2e-7)

    def test_energy_power_and_constraint_acceleration(self):
        p=self.p;s=p.initial(.05,.02,[.29,.31]);q=s[:N];q[YAW]=.4
        k=p.kin(q);v=np.linspace(-.25,.35,N)
        v-=k.contact.T@np.linalg.solve(k.contact@k.contact.T,k.contact@v)
        s=np.r_[q,v];u=np.array([-7.,8.,-6.,7.,.3,-.25]);force=np.array([2.,3.,0.])
        a,m=p.acceleration(s,u,force,check=False)
        eps=1e-6;ds=np.r_[v,a]
        numerical=(p.energy(s+eps*ds)-p.energy(s-eps*ds))/(2*eps)
        power=(p.generalized(q,u)@v + force@(k.jp[0]@v) + m["lateral_force"]@m["slip"])
        self.assertAlmostEqual(numerical,power,places=6)
        _,_,_,adotv=p.matrices(q,v)
        np.testing.assert_allclose(k.contact@a+adotv,0,atol=1e-9)

    def test_world_yaw_and_left_right_symmetry(self):
        p=self.p;s=p.initial(.03,.04,[.285,.32]);q=s[:N];q[YAW]=.2
        k=p.kin(q);v=np.linspace(-.2,.2,N);v-=k.contact.T@np.linalg.solve(k.contact@k.contact.T,k.contact@v)
        s=np.r_[q,v];u=np.array([-7.,8.,-6.,7.,.3,-.25]);f=np.array([2.,3.,0.])
        a,m=p.acceleration(s,u,f,check=False)
        R=rz(.9);rot=s.copy();rot[:3]=R@q[:3];rot[YAW]+=.9;rot[N:N+3]=R@v[:3]
        b,n=p.acceleration(rot,u,R@f,check=False)
        expected=a.copy();expected[:3]=R@a[:3]
        np.testing.assert_allclose(b,expected,atol=3e-8)
        np.testing.assert_allclose(m["normal"],n["normal"],atol=1e-8)
        order=[X,Y,Z,ROLL,PITCH,YAW,AR,AL,LR,LL,WR,WL]
        sign=np.ones(N);sign[[Y,ROLL,YAW]]=-1
        reflected=np.r_[q[order]*sign,v[order]*sign]
        b,n=p.acceleration(reflected,u[[2,3,0,1,5,4]],f*[1,-1,1],check=False)
        np.testing.assert_allclose(b,a[order]*sign,atol=3e-8)
        np.testing.assert_allclose(n["normal"],m["normal"][::-1],atol=1e-8)

    def test_terrain_contact_and_power(self):
        for terrain in TERRAINS:
            p=Plant(SpatialConfig(terrain=terrain))
            s=p.initial(.03,.02,[.29,.31]);q=s[:N]
            q[X]=.18;q[Y]=-.035;q[YAW]=.22;q=p.grounded(q)
            k=p.kin(q)
            np.testing.assert_allclose(k.heights,0,atol=1e-11)
            for center,point,n in zip(k.wheel_centers,k.contact_points,k.normals):
                height,hx,hy=terrain_height_gradient(terrain,*point[:2])
                self.assertAlmostEqual(point[2],height,places=10)
                self.assertAlmostEqual(np.linalg.norm(center-point),p.r,places=12)
                np.testing.assert_allclose(n,np.array([-hx,-hy,1])/math.sqrt(1+hx*hx+hy*hy),atol=1e-11)
            h=1e-6
            for i,e in enumerate(np.eye(N)):
                kp,km=p.kin(q+h*e),p.kin(q-h*e)
                np.testing.assert_allclose((kp.heights-km.heights)/(2*h),k.contact[[0,2],i],atol=3e-8)
            v=np.linspace(-.25,.35,N)
            v-=k.contact.T@np.linalg.solve(k.contact@k.contact.T,k.contact@v)
            u=np.array([-7.,8.,-6.,7.,.3,-.25]);f=np.array([2.,3.,0.])
            a,m=p.acceleration(np.r_[q,v],u,f,check=False)
            ds=np.r_[v,a];eps=1e-6
            numerical=(p.energy(np.r_[q,v]+eps*ds)-p.energy(np.r_[q,v]-eps*ds))/(2*eps)
            power=p.generalized(q,u)@v+f@(k.jp[0]@v)+m["lateral_force"]@m["slip"]
            self.assertAlmostEqual(numerical,power,places=6)
            if terrain=="rough":
                self.assertGreater(np.linalg.norm(k.normals[0]-k.normals[1]),.01)

    def test_design_and_fail_closed(self):
        p=self.p
        for L in ([.3,.3],[.325,.3]):
            d=p.design_spatial(L)
            self.assertEqual(d["gain"].shape,(6,15))
            self.assertLess(d["pole_radius"],1)
            self.assertLess(d["residual"],1e-7)
        s,u=p.equilibrium([.3,.3])
        bad_u=u.copy();bad_u[4]=100.
        with self.assertRaisesRegex(DomainError,"摩擦円超過"):p.acceleration(s,bad_u)
        bad=s.copy();bad[LL]=.401
        with self.assertRaises(DomainError):p.kin(bad[:N])
        g=Plant(SpatialConfig(gas=True))
        s,u=g.equilibrium([.3,.3])
        a,_=g.acceleration(s,u)
        np.testing.assert_allclose(a,0,atol=2e-8)
        self.assertGreater(u[0],0) # 候補ばねは片脚重力支持より強く押し戻しが必要。

if __name__=="__main__":
    unittest.main()