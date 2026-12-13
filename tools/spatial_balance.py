"""空間六節リンク候補。12一般化座標、両輪接触拘束、6モータ入力。オフライン専用。"""
from __future__ import annotations
import math
import argparse
import json
from dataclasses import dataclass
from collections import deque
import numpy as np
from scipy.optimize import brentq, least_squares
from scipy.linalg import expm, solve_discrete_are
from physical_candidate import derive, geometry
from sixbar_candidate import spring_length_and_derivative

DT=.002
G=9.80665
N=12
# q: 世界x,y,z、roll,pitch,yaw、左/右の機体相対脚角、左右脚長、左右leg6相対車輪角。
X,Y,Z,ROLL,PITCH,YAW,AL,AR,LL,LR,WL,WR=range(N)
UP=np.array([0.,0.,1.])

class DomainError(ValueError):
    """モデル適用範囲外。状態をクランプして倒立成功にしない。"""

@dataclass(frozen=True)
class SpatialConfig:
    # 未測定の横方向寸法/慣性/摩擦。実機認定値ではない。
    track: float=.36
    body_roll_inertia: float=.16
    body_yaw_inertia: float=.20
    wheel_transverse_inertia: float=.00012
    lateral_damping: float=35.
    friction: float=.8
    joint_limit_nm: float=12. # 機構軸、RS06出力ではない
    wheel_limit_nm: float=3. # 車輪軸、片側
    gas: bool=False
    terrain: str="flat"

# 滑らかな高さ場。振幅・波長・傾斜は人工候補で、実路面計測値ではない。
TERRAINS=("flat","uphill","downhill","cross_slope","rough","ramp","arena")

# 中心(x,y)、半幅(x,y)、高さ、起伏モード。C++高速版との一致はテストする。
ARENA_ZONES=((1.65,0.,1.2,.85,.11,0), (0.,1.65,.85,1.2,.11,0),
             (-1.65,0.,1.1,.85,.012,1), (0.,-1.65,1.0,1.1,.07,2),
             (2.,2.,.8,.8,.045,0))

def arena_height_gradient(x,y):
    h=hx=hy=0.
    for cx,cy,wx,wy,amp,mode in ARENA_ZONES:
        u,v=(x-cx)/wx,(y-cy)/wy
        if abs(u)>=1 or abs(v)>=1: continue
        # C2連続の局所窓。スポーン近傍は平面。
        a,b=(1-u*u)**3,(1-v*v)**3
        da,db=-6*u*(1-u*u)**2/wx,-6*v*(1-v*v)**2/wy
        if mode==1:
            k,l=2*math.pi/.55,2*math.pi/.74
            f=math.sin(k*x)*math.cos(l*y+.45);fx=k*math.cos(k*x)*math.cos(l*y+.45);fy=-l*math.sin(k*x)*math.sin(l*y+.45)
        elif mode==2: f,fx,fy=u,1/wx,0.
        else: f,fx,fy=1.,0.,0.
        h+=amp*a*b*f;hx+=amp*b*(da*f+a*fx);hy+=amp*a*(db*f+b*fy)
    return h,hx,hy
def terrain_height_gradient(kind,x,y):
    if kind=="flat": return 0.,0.,0.
    if kind=="arena": return arena_height_gradient(x,y)
    if kind in ("uphill","downhill"):
        k=math.tan(math.radians(8))*(1 if kind=="uphill" else -1)
        return k*x,k,0.
    if kind=="ramp":
        # 平地→8°坂への連続曲率遷移。急角の衝突を滑らかに代用しない。
        k=math.tan(math.radians(8));start=.08;length=.14
        if x<=start: return 0.,0.,0.
        if x>=start+length: return k*(x-start-length/2),k,0.
        t=(x-start)/length
        return k*length*(t**3-.5*t**4),k*t*t*(3-2*t),0.
    if kind=="cross_slope":
        k=math.tan(math.radians(6));return k*y,0.,k
    if kind=="rough":
        # 2方向の滑らかな起伏。左右輪の軌道は独立した高さ・法線を持つ。
        a,b=2*math.pi/.55,2*math.pi/.74
        return (.008*math.sin(a*x)*math.cos(b*y)+.005*math.sin(b*x+a*y),
                .008*a*math.cos(a*x)*math.cos(b*y)+.005*b*math.cos(b*x+a*y),
                -.008*b*math.sin(a*x)*math.sin(b*y)+.005*a*math.cos(b*x+a*y))
    raise ValueError("未知の路面")

def rx(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[1,0,0],[0,c,-s],[0,s,c]])

def ry(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[c,0,s],[0,1,0],[-s,0,c]])

def rz(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[c,-s,0],[s,c,0],[0,0,1]])

def cross(a,b):
    return np.cross(a,b)

def basis_pos(length):
    """各リンク重心を腰軸基準へ戻す。既存CAD幾何を唯一の出典とする。"""
    g=geometry(length)
    w=g["points"]["W"]
    return np.vstack([g["centers"],w/2,(g["spring_a"]+g["spring_b"])/2,w])

@dataclass
class Kinematics:
    points: np.ndarray
    jp: np.ndarray
    jw: np.ndarray
    inertia: np.ndarray
    contact: np.ndarray
    heights: np.ndarray
    lateral: np.ndarray
    forward: np.ndarray
    wheel_centers: np.ndarray
    contact_points: np.ndarray
    normals: np.ndarray

class Plant:
    def __init__(self, config=SpatialConfig(), physical=None):
        self.cfg=config
        if config.terrain not in TERRAINS: raise ValueError("未知の路面")
        if not all(math.isfinite(getattr(config,k)) and getattr(config,k)>0
                   for k in ("track","body_roll_inertia","body_yaw_inertia","wheel_transverse_inertia",
                             "lateral_damping","friction","joint_limit_nm","wheel_limit_nm")):
            raise ValueError("空間モデルの正値条件")
        self.p,self.linear,self.info=derive(physical or {"q_position":300.,"r_wheel":4.,"r_hip":4.})
        self.r=self.p["radius"]
        terms=np.asarray(self.info["mass_terms"])
        self.mass=np.r_[terms[-1,0],terms[:9,0]/2,terms[:9,0]/2]
        self.link_inertia=terms[:6,3]/2
        # CADの全点はcosδ,sinδに線形。二姿勢から係数を復元し、微分を解析的に取る。
        lengths=np.array([.25,.35])
        c=lengths/.44
        self.basis=np.linalg.solve(np.column_stack((c,np.sqrt(1-c*c))),
                                   np.stack([basis_pos(l).ravel() for l in lengths])).reshape(2,9,2)
        self.eq=self.linear["x_eq"][0]
        self.wheel_indices=np.array([9,18])
        self.nominal_design=None

    def kin(self,q):
        if not np.isfinite(q).all() or min(q[LL],q[LR])<.2 or max(q[LL],q[LR])>.4:
            raise DomainError("脚長/数値の適用域外")
        if abs(q[PITCH])>1.2 or abs(q[ROLL])>1.2:
            raise DomainError("Euler座標の適用域外")
        if np.any(np.abs(q[AL:AR+1])+np.arccos(q[LL:LR+1]/.44)>math.pi):
            raise DomainError("関節角の候補分岐外")
        Rz=rz(q[YAW]); Rp=Rz@ry(q[PITCH]); R=Rp@rx(q[ROLL])
        E=np.column_stack((Rp[:,0],Rz[:,1],UP))
        axle=R[:,1]
        # 質点位置・並進Jacobian・世界角速度Jacobian・世界慣性テンソル。
        points=np.empty((19,3)); jp=np.zeros((19,3,N)); jw=np.zeros_like(jp)
        inertia=np.zeros((19,3,3))
        jp[:,:,:3]=np.eye(3)
        jw[:,:,ROLL:YAW+1]=E
        body=R@np.array([0.,0.,self.p["body_height"]])
        points[0]=q[:3]+body
        inertia[0]=R@np.diag([self.cfg.body_roll_inertia,self.p["body_inertia"],
                              self.cfg.body_yaw_inertia])@R.T
        for side in range(2):
            ids=slice(1+9*side,10+9*side)
            ia,il,iw=AL+side,LL+side,WL+side
            c=q[il]/.44; z=math.sqrt(1-c*c)
            planar=c*self.basis[0]+z*self.basis[1]
            dplanar=(self.basis[0]-c/z*self.basis[1])/.44
            Rleg=R@ry(-q[ia])
            offset=R@np.array([0.,(.5-side)*self.cfg.track,0.])
            local=np.column_stack((planar[:,0],np.zeros(9),planar[:,1]))
            dl=np.column_stack((dplanar[:,0],np.zeros(9),dplanar[:,1]))
            arm=local@Rleg.T
            points[ids]=q[:3]+offset+arm
            jp[ids,:,ia]=-cross(axle,arm)
            jp[ids,:,il]=dl@Rleg.T
            # 回転慣性はCAD既知のリンク面内軸だけ。未知の横慣性は点質量近似。
            for j in range(6):
                k=1+9*side+j
                sign=1 if j%2==0 else -1
                jw[k,:,ia]=-axle
                jw[k,:,il]=sign*axle/(.44*z)
                inertia[k]=self.link_inertia[j]*np.outer(axle,axle)
            k=self.wheel_indices[side]
            # leg6=α−δ。正の車輪角は+axle回転。実leg6相対座標を採用。
            jw[k,:,ia]=-axle
            jw[k,:,il]=-axle/(.44*z)
            jw[k,:,iw]=axle
            inertia[k]=self.cfg.wheel_transverse_inertia*np.eye(3)+(self.p["wheel_inertia"]-
                         self.cfg.wheel_transverse_inertia)*np.outer(axle,axle)
        arms=points-q[:3]
        jp[:,:,ROLL:YAW+1]=cross(E.T[None,:,:],arms[:,None,:]).transpose(0,2,1)
        # 円盤の接触点は路面法線を車輪面に射影した方向。
        # 曲面では接触点自身の(x,y)で法線を反復評価する。
        centers=points[self.wheel_indices]
        normals=[];radials=[];forwards=[];contacts=[];heights=[];laterals=[]
        for center in centers:
            radial=-self.r*(UP-axle[2]*axle)/np.linalg.norm(UP-axle[2]*axle)
            for i in range(24):
                contact=center+radial
                h,hx,hy=terrain_height_gradient(self.cfg.terrain,*contact[:2])
                n=np.array([-hx,-hy,1.]);n/=np.linalg.norm(n)
                normal_plane=n-(n@axle)*axle
                norm=np.linalg.norm(normal_plane)
                if norm<.3: raise DomainError("車輪接触方向が退化")
                new=-self.r*normal_plane/norm
                if np.linalg.norm(new-radial)<1e-12: break
                radial=new
            else: raise DomainError("曲面接触点の反復が不収束")
            radial=new;contact=center+radial
            h,_,_=terrain_height_gradient(self.cfg.terrain,*contact[:2])
            forward=cross(axle,n)/norm
            normals.append(n);radials.append(radial);forwards.append(forward);contacts.append(contact)
            laterals.append(cross(n,forward));heights.append((contact[2]-h)*n[2])
        normals,radials,forwards,laterals=map(np.asarray,(normals,radials,forwards,laterals))
        jcontact=jp[self.wheel_indices]+cross(jw[self.wheel_indices].transpose(0,2,1),radials[:,None,:]).transpose(0,2,1)
        A=np.stack([normals[0]@jcontact[0],forwards[0]@jcontact[0],
                    normals[1]@jcontact[1],forwards[1]@jcontact[1]])
        lateral=np.einsum("nki,nk->ni",jcontact,laterals)
        return Kinematics(points,jp,jw,inertia,A,np.asarray(heights),lateral,forwards,centers,
                          np.asarray(contacts),normals)

    def grounded(self,q):
        """初期姿勢のみ両輪接地を解く。積分中の強制位置補正には使用しない。"""
        q=np.array(q,dtype=float,copy=True)
        def diff(roll):
            q[ROLL]=roll
            k=self.kin(q)
            return np.diff(k.heights/k.normals[:,2])[0]
        try: q[ROLL]=brentq(diff,-.6,.6,xtol=1e-13)
        except ValueError as e: raise DomainError("初期両輪接地不能") from e
        k=self.kin(q)
        q[Z]-=np.mean(k.heights/k.normals[:,2])
        return q

    def initial(self, theta_error=0.,pitch=0.,lengths=None):
        q=np.zeros(N)
        q[PITCH]=pitch
        q[AL:AR+1]=self.eq+theta_error+pitch
        q[LL:LR+1]=lengths if lengths is not None else self.p["length"]
        return np.r_[self.grounded(q),np.zeros(N)]

    def matrices(self,q,v):
        k=self.kin(q)
        # 解析Jacobianの方向微分。全座標有限差分ではなくJdot*vを2点で評価。
        h=1e-5/max(1.,np.linalg.norm(v))
        kp,km=self.kin(q+h*v),self.kin(q-h*v)
        jpd=(kp.jp-km.jp)/(2*h); jwd=(kp.jw-km.jw)/(2*h)
        A_dot=(kp.contact-km.contact)/(2*h)
        M=np.einsum("nki,n,nkj->ij",k.jp,self.mass,k.jp)+np.einsum("nki,nkl,nlj->ij",k.jw,k.inertia,k.jw)
        omega=k.jw@v
        angular_bias=np.einsum("nij,nj->ni",k.inertia,jwd@v)+cross(omega,np.einsum("nij,nj->ni",k.inertia,omega))
        bias=np.einsum("nki,n,nk->i",k.jp,self.mass,jpd@v+G*UP)+np.einsum("nki,nk->i",k.jw,angular_bias)
        return k,M,bias,A_dot@v

    def spring(self,L):
        ell,dl=spring_length_and_derivative(L)
        compression=(self.p["spring_max_length"]-ell)/self.p["spring_stroke"]
        if not 0<=compression<=1: raise DomainError("ガスばねストローク外")
        return self.p["spring_force"]*(1+self.p["spring_progression"]*compression)*dl

    def generalized(self,q,u):
        # u=[左A,左B,右A,右B,左輪,右輪]、すべて機構軸Nm。
        Q=np.zeros(N)
        for side in range(2):
            a,b=u[2*side:2*side+2]
            L=q[LL+side]
            d=.22*math.sqrt(1-(L/.44)**2)
            Q[AL+side]=a+b
            Q[LL+side]=(b-a)/(2*d)
            # δ'=−1/(.44 sinδ)、すなわち (b-a)/(.44 sinδ)。
            # VMCの仮想仕事は片脚のQ_L。既存2Dは左右合計。
            if self.cfg.gas: Q[LL+side]+=self.spring(L)
            Q[WL+side]=u[4+side]
        return Q

    def acceleration(self,state,u,force=(0.,0.,0.),*,lock_lengths=False,check=True):
        q,v=state[:N],state[N:]
        k,M,bias,adotv=self.matrices(q,v)
        A=k.contact
        Q=self.generalized(q,u)+k.jp[0].T@np.asarray(force)
        # 横摩擦は粘性候補。接触法線反力を偽造せず、摩擦円を超える状態を棄却する。
        slip=k.lateral@v
        lateral_force=-self.cfg.lateral_damping*slip
        Q+=k.lateral.T@lateral_force
        rhs=-adotv-25*(A@v)
        rhs[[0,2]]-=625*k.heights
        if lock_lengths:
            extra=np.eye(N)[[LL,LR]]
            A=np.vstack((A,extra));rhs=np.r_[rhs,0.,0.]
        # M a - A^T λ = Q - bias, A a = -Adot*v + drift stabilization.
        # SPD質量行列とSchur補行列で拘束反力を同時解。符号を後補正しない。
        free=np.linalg.solve(M,np.column_stack((Q-bias,A.T)))
        lam=np.linalg.solve(A@free[:,1:],rhs-A@free[:,0])
        a=free[:,0]+free[:,1:]@lam
        normals=lam[[0,2]];longitudinal=lam[[1,3]]
        traction=np.hypot(longitudinal,lateral_force)
        if not np.isfinite(a).all() or not np.isfinite(lam).all(): raise DomainError("非有限加速度")
        if check and min(normals)<=0:
            raise DomainError("片輪離地（法線反力が非正）")
        if check and np.any(traction>self.cfg.friction*normals):
            raise DomainError("摩擦円超過（縦滑りモデル外）")
        return a,dict(normal=normals,longitudinal=longitudinal,lateral_force=lateral_force,
                      slip=slip,heights=k.heights,constraint_velocity=k.contact@v,
                      traction_ratio=traction/np.maximum(normals,1e-12),contact_points=k.contact_points,
                      contact_normals=k.normals)

    def step(self,s,u,force=(0.,0.,0.),dt=DT):
        def f(x):
            a,_=self.acceleration(x,u,force)
            return np.r_[x[N:],a]
        a=f(s); b=f(s+dt*a/2); c=f(s+dt*b/2); d=f(s+dt*c)
        out=s+dt*(a+2*b+2*c+d)/6
        if not np.isfinite(out).all() or min(out[LL:LR+1])<.2 or max(out[LL:LR+1])>.4:
            raise DomainError("積分後の脚長/数値範囲外")
        return out

    def energy(self,s):
        k=self.kin(s[:N]);v=s[N:]
        omega=k.jw@v
        T=.5*np.sum(self.mass[:,None]*(k.jp@v)**2)+.5*np.einsum("ni,nij,nj",omega,k.inertia,omega)
        return float(T+G*self.mass@k.points[:,2])

    def support(self,L):
        # 対称両輪接地時の重力ポテンシャルを長さ方向へ微分。
        def potential(length):
            s=self.initial(lengths=[length,length])
            return self.energy(s)
        h=1e-5
        return (potential(L+h)-potential(L-h))/(4*h)


    def equilibrium(self,lengths):
        """指定左右長の静止平衡を解く。共通脚角、pitch=0、正の接地反力を要求。"""
        def trial(alpha):
            s=self.initial(float(alpha[0])-self.eq,0.,lengths)
            k=self.kin(s[:N])
            zero=self.generalized(s[:N],np.zeros(6))
            # 静止点の慣性項はゼロ。重力だけを独立計算。
            bias=G*np.einsum("n,nj->j",self.mass,k.jp[:,2,:])
            act=np.column_stack([self.generalized(s[:N],e)-zero for e in np.eye(6)])
            A=np.column_stack((act,k.contact.T))
            ul=np.linalg.lstsq(A,bias-zero,rcond=None)[0]
            return A@ul-(bias-zero),s,ul
        fit=least_squares(lambda x:trial(x)[0],[self.eq],xtol=1e-12,gtol=1e-12,ftol=1e-12)
        residual,s,ul=trial(fit.x)
        if not fit.success or np.linalg.norm(residual)>1e-8 or min(ul[[6,8]])<=0:
            raise DomainError("静止平衡が不成立")
        return s,ul[:6]

    def design_spatial(self,lengths=None):
        """指定静止点で拘束を消去した15状態の線形化。横位置は自由な積分器なので除く。"""
        lengths=np.full(2,self.p["length"]) if lengths is None else np.asarray(lengths)
        qv,u=self.equilibrium(lengths)
        free=np.array([X,Y,YAW,PITCH,AL,AR,LL,LR])
        dependent=np.array([Z,ROLL,WL,WR])
        A=self.kin(qv[:N]).contact
        S=np.zeros((N,8)); S[free]=np.eye(8)
        S[dependent]=-np.linalg.solve(A[:,dependent],A[:,free])
        keep=np.array([0,2,3,4,5,6,7])
        def f(x,du):
            q=qv[:N]+S[:,keep]@x[:7]
            v=S@x[7:]
            a,_=self.acceleration(np.r_[q,v],u+du,check=False)
            return np.r_[x[7:][keep],a[free]]
        def jac(size,fn):
            h=1e-5
            return np.column_stack([(fn(e*h)-fn(-e*h))/(2*h) for e in np.eye(size)])
        Ac=jac(15,lambda x:f(x,np.zeros(6)))
        Bc=jac(6,lambda du:f(np.zeros(15),du))
        # 数学候補の重み。rollは左右長差等から拘束を通じて決まる。
        Q=np.diag([300.,35.,120.,110.,110.,3500.,3500.,2.,2.,5.,3.,4.,4.,25.,25.])
        roll_pos=np.r_[S[ROLL,keep],np.zeros(8)]
        roll_rate=np.r_[np.zeros(7),S[ROLL]]
        Q+=120*np.outer(roll_pos,roll_pos)+4*np.outer(roll_rate,roll_rate)
        R=np.diag([4.,4.,4.,4.,4.,4.])
        aug=np.zeros((21,21));aug[:15,:15]=Ac;aug[:15,15:]=Bc
        d=expm(aug*DT);Ad=d[:15,:15];Bd=d[:15,15:]
        P=solve_discrete_are(Ad,Bd,Q,R)
        K=np.linalg.solve(R+Bd.T@P@Bd,Bd.T@P@Ad)
        closed=Ad-Bd@K
        rho=max(abs(np.linalg.eigvals(closed)))
        residual=np.linalg.norm(Ad.T@P@closed-P+Q)/max(1.,np.linalg.norm(P))
        if not np.isfinite(K).all() or rho>=1 or residual>1e-7:
            raise DomainError("空間LQR設計不成立")
        return dict(pole_radius=float(rho),residual=float(residual),gain=K,reference=qv[:N],input=u,
                    state_order=["forward_position","yaw","pitch","left_alpha","right_alpha","left_length","right_length",
                    "forward_velocity","lateral_velocity","yaw_rate","pitch_rate","left_alpha_rate","right_alpha_rate","left_length_rate","right_length_rate"])

    def render(self,s):
        q=s[:N]; R=rz(q[YAW])@ry(q[PITCH])@rx(q[ROLL])
        hips=[]; legs=[]
        for i in range(2):
            hip=q[:3]+R@np.array([0.,(.5-i)*self.cfg.track,0.])
            g=geometry(q[LL+i],q[AL+i])
            legs.append({name:(hip+R@np.array([p[0],0.,p[1]])).tolist() for name,p in g["points"].items()})
            hips.append(hip.tolist())
        k=self.kin(q)
        return dict(body=q[:3].tolist(),hip=hips,legs=legs,axle=R[:,1].tolist(),forward=R[:,0].tolist(),
                    up=R[:,2].tolist(),radius=self.r,contact_points=k.contact_points.tolist(),contact_normals=k.normals.tolist())

class Controller:
    """拘束消去LQR（人工重み）＋固定平衡支持。製品C++の実行ではない。"""
    def __init__(self,plant,s,target=None):
        self.p=plant
        # 地形の事前知識を制御器へ与えない。平地ゲインで未知路面を走る候補試験。
        if plant.cfg.terrain=="flat": design_plant=plant
        else:
            from dataclasses import replace
            design_plant=Plant(replace(plant.cfg,terrain="flat"),plant.p)
        if design_plant.nominal_design is None: design_plant.nominal_design=design_plant.design_spatial()
        self.designs=[design_plant.nominal_design]
        if target is not None:
            start=self.designs[0]["reference"][LL:LR+1]
            for fraction in (.25,.5,.75,1.):
                self.designs.append(design_plant.design_spatial(start+fraction*(np.asarray(target)-start)))
        self.ref=s[:2].copy()
        self.yaw_ref=s[YAW]
        # 既に支持された倒立の試験。起動/ARM/床からの起立を再現しない。
        _,self.held=design_plant.equilibrium(s[LL:LR+1])
        limits=np.array([plant.cfg.joint_limit_nm]*4+[plant.cfg.wheel_limit_nm]*2)
        if np.any(np.abs(self.held)>limits): raise DomainError("平衡支持トルクが上限超過")
        self.queues=[deque([self.held[i]]*(3 if i<4 else 2)) for i in range(6)]
        self.tick=0

    def command(self,s,speed,yaw_rate,fraction=0.,enabled=True,design_override=None):
        p=self.p;q,v=s[:N],s[N:]
        heading=np.array([math.cos(q[YAW]),math.sin(q[YAW])])
        lateral=np.array([-heading[1],heading[0]])
        self.ref+=DT*speed*heading
        error=float(np.clip(heading@(q[:2]-self.ref),-.1,.1))
        # 横位置積分は制御しない。進行方向位置の誤差だけを残し参照の横ずれを蓄積しない。
        self.ref=q[:2]-error*heading
        self.yaw_ref+=DT*yaw_rate
        yaw_error=(q[YAW]-self.yaw_ref+math.pi)%(2*math.pi)-math.pi
        pos=float(np.clip(fraction,0.,1.))*(len(self.designs)-1)
        i=min(int(pos),len(self.designs)-1);j=min(i+1,len(self.designs)-1);a=pos-i
        base,top=self.designs[i],self.designs[j]
        ref=(1-a)*base["reference"]+a*top["reference"]
        gain=(1-a)*base["gain"]+a*top["gain"]
        feed=(1-a)*base["input"]+a*top["input"]
        if design_override is not None:
            ref,gain,feed=design_override
        x=np.r_[error,yaw_error,q[PITCH]-ref[PITCH],q[AL:AR+1]-ref[AL:AR+1],q[LL:LR+1]-ref[LL:LR+1],
                 heading@v[:2]-speed,lateral@v[:2],v[YAW]-yaw_rate,v[PITCH],
                 v[AL:AR+1],v[LL:LR+1]]
        request=feed-gain@x
        if not enabled: request[:]=0
        limits=np.array([p.cfg.joint_limit_nm]*4+[p.cfg.wheel_limit_nm]*2)
        clipped=np.clip(request,-limits,limits)
        if self.tick%2==0:self.held[:4]=clipped[:4]
        self.held[4:]=clipped[4:]
        out=[]
        for queue,value in zip(self.queues,self.held):
            queue.append(value);out.append(queue.popleft())
        self.tick+=1
        return np.array(out),bool(np.any(clipped!=request))

SCENARIOS={
    "recover":"初期Pitch・脚傾斜3°から復帰",
    "turn":"前進0.18m/s・Yaw 0.35rad/sで旋回",
    "asymmetric":"初期左右脚長290/310mmから水平復帰",
    "side_push":"横外力12N×0.2秒",
    "extend":"左脚300→325mm、右脚300mm",
    "gas_turn":"ガスばね付き旋回",
    "contact_failure":"大外力による接触モデル適用域外",
    "uphill":"8°登坂",
    "downhill":"8°下り坂",
    "cross_slope":"6°横傾斜路",
    "rough":"左右で高さ・法線が異なる滑らかな不整地",
    "ramp":"平地から8°登坂へ進入",
}

DRIVING=("turn","gas_turn","uphill","downhill","cross_slope","rough","ramp")

def simulate(scenario="turn",*,duration=4.,speed_mps=.18,cfg=None,physical=None):
    if scenario not in SCENARIOS or not math.isfinite(duration) or not .1<=duration<=8:
        raise ValueError("シナリオ/時間（0.1〜8s）")
    if isinstance(speed_mps,bool) or not math.isfinite(speed_mps) or not 0<=speed_mps<=.5:
        raise ValueError("速度指令は0〜0.5m/s")
    cfg=cfg or SpatialConfig(gas=scenario=="gas_turn",terrain=scenario if scenario in TERRAINS else "flat")
    p=Plant(cfg,physical)
    length=p.p["length"]
    lengths=[length-.01,length+.01] if scenario=="asymmetric" else None
    target=[length+.025,length] if scenario=="extend" else None
    s=p.initial(math.radians(3),math.radians(3),lengths)
    c=Controller(p,s,target)
    trace=[];failure=None;saturated=0;completed=0
    min_normal=np.full(2,np.inf);max_ratio=0.;max_height=0.;max_slip=0.;max_constraint=0.
    max_torque=np.zeros(6);max_angle=np.zeros(3);max_length_error=np.zeros(2)
    ticks=round(duration/DT)
    for tick in range(ticks):
        t=tick*DT
        speed=speed_mps if scenario in DRIVING and .5<=t<max(.5,duration-1.5) else 0.
        yaw=.35 if scenario in ("turn","gas_turn") and .5<=t<max(.5,duration-1.5) else 0.
        force=np.zeros(3)
        if scenario=="side_push" and 1.<=t<1.2: force[1]=12.
        if scenario=="contact_failure" and .5<=t<.7: force[1]=1000.
        f=float(np.clip((t-.5)/2,0,1)) if scenario=="extend" else 0.
        f=f**3*(10-15*f+6*f*f)
        u,sat=c.command(s,speed,yaw,f)
        saturated+=int(sat)
        try:
            # 各段階の接触条件を検査し、失敗したステップは採用しない。
            _,m=p.acceleration(s,u,force)
            next_s=p.step(s,u,force)
            if max(abs(next_s[ROLL]),abs(next_s[PITCH]),*abs(next_s[AL:AR+1]-next_s[PITCH]-p.eq))>math.pi/6:
                raise DomainError("姿勢30°モデル範囲外")
        except (DomainError,np.linalg.LinAlgError) as exc:
            failure=dict(t_s=t,reason=str(exc),attempted_input_nm=u.tolist(),force_n=force.tolist())
            break
        goal=np.array([length,length]) if target is None else (1-f)*length+f*np.asarray(target)
        min_normal=np.minimum(min_normal,m["normal"])
        max_ratio=max(max_ratio,float(max(m["traction_ratio"])))
        max_height=max(max_height,float(max(abs(m["heights"]))))
        max_constraint=max(max_constraint,float(max(abs(m["constraint_velocity"]))))
        max_slip=max(max_slip,float(max(abs(m["slip"]))))
        max_torque=np.maximum(max_torque,abs(u))
        max_angle=np.maximum(max_angle,abs(s[[ROLL,PITCH,YAW]]))
        max_length_error=np.maximum(max_length_error,abs(s[LL:LR+1]-goal))
        if tick%10==0 or tick==ticks-1:
            trace.append(dict(t_s=t,q=s[:N].tolist(),v=s[N:].tolist(),u=u.tolist(),normal=m["normal"].tolist(),
                              slip=m["slip"].tolist(),traction_ratio=m["traction_ratio"].tolist(),
                              target_length=goal.tolist(),force=force.tolist(),scene=p.render(s)))
        s=next_s;completed+=1
    trace.append(dict(t_s=completed*DT,q=s[:N].tolist(),v=s[N:].tolist(),scene=p.render(s),
                      terminal=True))
    from dataclasses import asdict
    return dict(model="spatial_candidate",physical_verified=False,scenario=scenario,description=SCENARIOS[scenario],
                dt_s=DT,speed_command_mps=speed_mps,parameters=p.p,spatial=asdict(cfg),mass_kg=float(p.mass.sum()),
                design=[dict(pole_radius=d["pole_radius"],residual=d["residual"],
                             reference=d["reference"].tolist(),input_nm=d["input"].tolist()) for d in c.designs],
                state_order=["x","y","z","roll","pitch","yaw","left_alpha","right_alpha","left_length","right_length",
                             "left_wheel_relative","right_wheel_relative"],
                input_order=["left_A","left_B","right_A","right_B","left_wheel","right_wheel"],
                result=dict(completed_ticks=completed,requested_ticks=ticks,failure=failure,saturated_ticks=saturated,
                            min_normal_n=min_normal.tolist() if completed else None,max_traction_ratio=max_ratio,
                            max_contact_height_m=max_height,max_constraint_velocity_mps=max_constraint,
                            max_lateral_slip_mps=max_slip,max_torque_nm=max_torque.tolist(),
                            max_angles_deg=np.rad2deg(max_angle).tolist(),max_length_error_m=max_length_error.tolist(),
                            final_q=s[:N].tolist(),final_v=s[N:].tolist()),
                terrain_mesh=terrain_mesh(cfg.terrain,trace),trace=trace)

def terrain_mesh(kind,trace):
    # 表示メッシュも同じ高さ場から作る。物理計算にはメッシュ近似を使わない。
    pos=np.asarray([r["q"][:2] for r in trace])
    xs=np.linspace(min(pos[:,0])-.55,max(pos[:,0])+.55,33)
    ys=np.linspace(min(pos[:,1])-.55,max(pos[:,1])+.55,33)
    return {"x":xs.tolist(),"y":ys.tolist(),"z":[[terrain_height_gradient(kind,x,y)[0] for x in xs] for y in ys]}

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario",choices=SCENARIOS,default="turn")
    parser.add_argument("--duration",type=float,default=4.)
    parser.add_argument("--speed",type=float,default=.18)
    parser.add_argument("--output",required=True)
    args=parser.parse_args()
    data=simulate(args.scenario,duration=args.duration,speed_mps=args.speed)
    with open(args.output,"x",encoding="utf-8") as f:
        json.dump(data,f,ensure_ascii=False,allow_nan=False)
    print(json.dumps(data["result"],ensure_ascii=False,indent=2))
    # 適用域外は計算結果を残すが、成功終了にしない。
    return 1 if data["result"]["failure"] else 0

if __name__=="__main__":
    raise SystemExit(main())
