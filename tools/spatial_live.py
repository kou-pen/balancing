"""Live arena runner. C++ host physics, existing Python spatial LQR, no robot I/O."""
import ctypes as C
import math
import secrets
import threading
import time
from dataclasses import replace
from pathlib import Path
import numpy as np
from spatial_balance import Plant,SpatialConfig,Controller,DomainError,DT,N,ROLL,PITCH,YAW,AL,AR,LL,LR,arena_height_gradient,ARENA_ZONES

LIB=Path(__file__).resolve().parents[1]/"build/live-arena/libspatial_arena.so"
class Params(C.Structure):
    _fields_=[(k,C.c_double) for k in ("radius","track","body_height","body_roll","body_pitch","body_yaw","wheel_spin","wheel_trans","damping","mu")]+[
        ("mass",C.c_double*19),("inertia",C.c_double*6),("basis",C.c_double*36),("tire_mode",C.c_double),("mu_dynamic",C.c_double)]

class Native:
    def __init__(self,plant,tire=True,mu_dynamic=.6):
        if plant.cfg.terrain!="arena" or plant.cfg.gas:
            raise ValueError("高速版はarena・ガスばねOFFのみ")
        self.lib=C.CDLL(str(LIB))
        ptr=np.ctypeslib.ndpointer(dtype=np.float64,flags="C_CONTIGUOUS")
        self.lib.arena_accel.argtypes=[C.POINTER(Params),ptr,ptr,ptr,ptr,ptr,C.c_int]
        self.lib.arena_step.argtypes=[C.POINTER(Params),ptr,ptr,ptr,ptr]
        self.lib.arena_height.argtypes=[C.c_double,C.c_double,ptr]
        for f in (self.lib.arena_accel,self.lib.arena_step,self.lib.arena_height):f.restype=C.c_int
        p=plant.p;c=plant.cfg
        self.params=Params(plant.r,c.track,p["body_height"],c.body_roll_inertia,p["body_inertia"],c.body_yaw_inertia,p["wheel_inertia"],c.wheel_transverse_inertia,c.lateral_damping,c.friction,
                           (C.c_double*19)(*plant.mass),(C.c_double*6)(*plant.link_inertia),(C.c_double*36)(*plant.basis.ravel()),float(tire),mu_dynamic)
    def error(self,code):
        if code:raise DomainError({1:"脚長/姿勢/関節分岐の範囲外",2:"曲面接触点不成立",3:"片輪離地",4:"数値計算不能",5:"摩擦円超過（縦滑りモデル外）"}.get(code,"高速モデル異常"))
    def step(self,s,u,force):
        out=np.empty(24)
        self.error(self.lib.arena_step(C.byref(self.params),s,u,force,out))
        return out
    def acceleration(self,s,u,force,check=True):
        a=np.empty(12);m=np.empty(16)
        self.error(self.lib.arena_accel(C.byref(self.params),s,u,force,a,m,int(check)))
        return a,m
    def height(self,x,y):
        out=np.empty(3);self.error(self.lib.arena_height(x,y,out));return out

# 人工モデルのゲイン補間域。範囲外への外挿なし。
LENGTHS=np.array([.26,.285,.31,.335,.36])
LEVEL_MIN=float(LENGTHS[0]);LEVEL_MAX=float(LENGTHS[-1])

def level_targets(base,difference):
    """正の差は左を長くする。高い側を優先して縮め、足りなければ低い側を伸ばす。"""
    base=float(np.clip(base,LEVEL_MIN,LEVEL_MAX))
    d=float(np.clip(difference,LEVEL_MIN-LEVEL_MAX,LEVEL_MAX-LEVEL_MIN))
    if d>=0:
        right=max(LEVEL_MIN,base-d);left=right+d
    else:
        left=max(LEVEL_MIN,base+d);right=left-d
    return np.array([left,right])

SPAWNS={"center":(0.,0.,0.),"hill":(.25,0.,0.),"ridge":(0.,.25,math.pi/2),
        "rough":(-.25,0.,math.pi),"bank":(0.,-.25,-math.pi/2)}
ZONES=[dict(name=n,x=z[0],y=z[1],wx=z[2],wy=z[3]) for n,z in zip(("坂・丘","長い丘","波状路","横傾斜","小丘"),ARENA_ZONES)]
LIMIT=3.5
# 実機前方は既存CAD候補の -X。Z軸回り180°の座標変換で扱う。
# 内部物理モデルの座標・質量・LQRは変更しない。
FRONT_OFFSET=math.pi

def body_coordinates(q, velocity=False):
    """内部CAD座標から実機前方基準へ。世界位置/速度は変えない。"""
    result=q.copy()
    result[ROLL:PITCH+1]=-q[ROLL:PITCH+1]
    if not velocity: result[YAW]=q[YAW]-FRONT_OFFSET
    result[AL:AR+1]=-q[AL:AR+1][::-1]
    result[LL:LR+1]=q[LL:LR+1][::-1]
    result[10:12]=-q[10:12][::-1]
    return result

def body_scene(plant,s):
    scene=plant.render(s)
    forward=np.asarray(scene["forward"]);up=np.asarray(scene["up"])
    # スポークは元の世界座標で求める。新しい前方基準で車輪位相を反転しない。
    marker=[]
    for i in (1,0):
        angle=s[10+i]-s[AL+i]+math.acos(s[LL+i]/.44)
        center=np.asarray(scene["legs"][i]["W"])
        marker.append((center+plant.r*.85*(forward*math.cos(angle)+up*math.sin(angle))).tolist())
    for key in ("hip","legs","contact_points","contact_normals"):
        scene[key]=scene[key][::-1]
    for key in ("forward","axle"):
        scene[key]=[-x for x in scene[key]]
    scene["wheel_markers"]=marker
    return scene
def map_mesh():
    xs=np.linspace(-LIMIT,LIMIT,141);ys=xs
    return dict(x=xs.tolist(),y=ys.tolist(),z=[[arena_height_gradient(x,y)[0] for x in xs] for y in ys],zones=ZONES,limit=LIMIT)

class Arena:
    def __init__(self,spawn="center",mu_static=.8,mu_dynamic=.6):
        self.p=Plant(SpatialConfig(terrain="arena",friction=mu_static))
        self.native=Native(self.p,mu_dynamic=mu_dynamic)
        flat=Plant(replace(self.p.cfg,terrain="flat"),self.p.p)
        self.designs=[[flat.design_spatial([l,r]) for r in LENGTHS] for l in LENGTHS]
        self.reset(spawn)
    def reset(self,spawn):
        if spawn not in SPAWNS:raise ValueError("未知の開始地点")
        x,y,yaw=SPAWNS[spawn]
        self.s=self.p.initial(lengths=[.3,.3]);self.s[0:2]=[x,y];self.s[YAW]=yaw+FRONT_OFFSET
        self.s[:N]=self.p.grounded(self.s[:N])
        self.controller=Controller(self.p,self.s)
        self.length=np.array([.3,.3]);self.speed=0.;self.yaw=0.
        self.level_difference=0.;self.level_integral=0.;self.level_enabled=True;self.level_goal=self.length.copy()
        self.force=np.zeros(3);self.push_ticks=0;self.tick=0;self.saturated=0
        self.failure=None;self.u=self.controller.held.copy()
        self.metrics=self.native.acceleration(self.s,self.u,self.force,False)[1]
    def design(self):
        idx=np.clip((self.length-LENGTHS[0])/(LENGTHS[1]-LENGTHS[0]),0,len(LENGTHS)-1)
        i,j=np.minimum(idx.astype(int),len(LENGTHS)-2);a,b=idx-[i,j]
        d=[self.designs[i][j],self.designs[i+1][j],self.designs[i][j+1],self.designs[i+1][j+1]]
        weights=[(1-a)*(1-b),a*(1-b),(1-a)*b,a*b]
        return tuple(sum(w*v[k] for w,v in zip(weights,d)) for k in ("reference","gain","input"))
    def advance(self,command):
        if self.failure:return
        # 操作量は毎tick更新。速度・旋回・脚長目標は連続的に変える。
        self.speed+=float(np.clip(command["speed"]-self.speed,-.8*DT,.8*DT))
        self.yaw+=float(np.clip(command["yaw"]-self.yaw,-2*DT,2*DT))
        self.level_enabled=command.get("level",True)
        manual=np.asarray(command["length"])[::-1] # 操作側の左/右→内部CADの右/左
        if self.level_enabled:
            # 内部CADのRoll>0: 内部左腰（実機右）が高い。
            # 地形の真値は参照せず、IMU姿勢と脚長だけを用いる。
            diff=float(self.s[LL]-self.s[LR]-self.p.cfg.track*math.tan(self.s[ROLL]))
            diff=float(np.clip(diff,LEVEL_MIN-LEVEL_MAX,LEVEL_MAX-LEVEL_MIN))
            self.level_difference+=(diff-self.level_difference)*DT/.10
            candidate=float(np.clip(self.level_integral-.25*self.s[ROLL]*DT,-.06,.06))
            combined=self.level_difference+candidate
            if abs(combined)<=LEVEL_MAX-LEVEL_MIN or abs(combined)<abs(self.level_difference+self.level_integral):
                self.level_integral=candidate
            self.level_goal=level_targets(np.mean(manual),self.level_difference+self.level_integral)
        else:
            self.level_difference=0.;self.level_integral=0.;self.level_goal=manual.copy()
        rate=.06 if self.level_enabled else .03
        self.length+=np.clip(self.level_goal-self.length,-rate*DT,rate*DT)
        u,sat=self.controller.command(self.s,-self.speed,self.yaw,design_override=self.design())
        force=self.force if self.push_ticks else np.zeros(3)
        try:
            out=self.native.step(self.s,u,force)
            if max(abs(out[ROLL]),abs(out[PITCH]),*abs(out[AL:AR+1]-out[PITCH]-self.p.eq))>math.pi/6:
                raise DomainError("姿勢30°モデル範囲外")
            if max(abs(out[:2]))>LIMIT-.25:raise DomainError("走行フィールド境界")
            _,metrics=self.native.acceleration(out,u,force)
        except DomainError as exc:
            self.failure=str(exc);return
        self.s=out;self.u=u;self.metrics=metrics;self.tick+=1;self.saturated+=int(sat)
        self.push_ticks=max(0,self.push_ticks-1)
    def snapshot(self):
        s=self.s;m=self.metrics
        return dict(t_s=self.tick*DT,q=body_coordinates(s[:N]).tolist(),v=body_coordinates(s[N:],velocity=True).tolist(),
                    u=(-self.u[[2,3,0,1,5,4]]).tolist(),
                    normal=m[:2][::-1].tolist(),slip=(-m[2:4][::-1]).tolist(),traction_ratio=m[4:6][::-1].tolist(),
                    gap=m[6:8][::-1].tolist(),long_slip=(-m[8:10][::-1]).tolist(),long_force=(-m[10:12][::-1]).tolist(),lat_force=(-m[12:14][::-1]).tolist(),mu_effective=m[14:16][::-1].tolist(),scene=body_scene(self.p,s),length_ref=self.length[::-1].tolist(),level_enabled=self.level_enabled,level_goal=self.level_goal[::-1].tolist(),
                    failure=self.failure,saturated_ticks=self.saturated,speed_ref=self.speed,yaw_ref=self.yaw)

def number(value,lo,hi):
    if type(value) not in (int,float) or not math.isfinite(value) or not lo<=value<=hi:raise ValueError("操作値が範囲外")
    return float(value)

def parse_command(data):
    if not isinstance(data,dict) or not {"speed","yaw","length","pause"}<=set(data) or set(data)-{"speed","yaw","length","pause","level"} or type(data["pause"]) is not bool or type(data.get("level",True)) is not bool:
        raise ValueError("操作形式不正")
    lengths=data["length"]
    if not isinstance(lengths,list) or len(lengths)!=2:raise ValueError("左右脚長が必要")
    return dict(speed=number(data["speed"],-.5,.5),yaw=number(data["yaw"],-1.,1.),
                length=[number(x,.29,.34) for x in lengths],pause=data["pause"],level=data.get("level",True))

class Session:
    """One bounded, leased live simulation. Wall-time integration, no queued replay."""
    def __init__(self,spawn,mu_static=.8,mu_dynamic=.6):
        self.token=secrets.token_urlsafe(24)
        self.arena=Arena(spawn,mu_static,mu_dynamic);self.lock=threading.Lock()
        self.command=dict(speed=0.,yaw=0.,length=[.3,.3],pause=True,level=True)
        self.last=time.monotonic();self.closed=False;self.running=False
        self.snapshot=self.arena.snapshot();self.rate=0.;self.seq=0
        self.thread=threading.Thread(target=self.loop,daemon=True);self.thread.start()
    def loop(self):
        deadline=time.monotonic();window=deadline;ticks=0
        try:
            while True:
                now=time.monotonic()
                with self.lock:
                    if self.closed or now-self.last>15:self.closed=True;return
                    cmd=self.command.copy()
                    paused=cmd["pause"] or now-self.last>.6 or self.arena.failure is not None
                if paused:
                    deadline=now;window=now;ticks=0
                    with self.lock:self.running=False;self.rate=0.
                    time.sleep(.01);continue
                if now<deadline:
                    time.sleep(min(deadline-now,.002));continue
                # 遅延時もdtは変えず、過剰な追いつき計算をしない。
                if now-deadline>.05:deadline=now
                self.arena.advance(cmd);deadline+=DT;ticks+=1
                if ticks%10==0 or self.arena.failure:
                    snap=self.arena.snapshot()
                    with self.lock:self.snapshot=snap;self.running=not bool(self.arena.failure)
                if now-window>=.5:
                    with self.lock:self.rate=ticks/(now-window)
                    ticks=0;window=now
        except Exception as exc:
            with self.lock:
                self.snapshot={**self.snapshot,"failure":"live計算異常: "+str(exc)}
                self.running=False;self.closed=True
    def update(self,data):
        cmd=parse_command(data)
        with self.lock:
            if self.closed:raise ValueError("セッション終了。リセットしてください")
            self.command=cmd;self.last=time.monotonic();self.seq+=1
            return dict(frame=self.snapshot,running=self.running,physics_hz=self.rate,sequence=self.seq)

class LiveService:
    def __init__(self):
        self.lock=threading.Lock();self.session=None
    def start(self,data):
        if not isinstance(data,dict) or set(data)-{"spawn","token","mu_static","mu_dynamic"} or data.get("spawn") not in SPAWNS:
            raise ValueError("開始地点不正")
        ms=number(data.get("mu_static",.8),.1,1.5)
        md=number(data.get("mu_dynamic",.6),.05,ms)
        with self.lock:
            old=self.session
            if old and not old.closed and time.monotonic()-old.last<=15 and old.token!=data.get("token"):
                raise ValueError("別の操作者が使用中。接続終了後に開始してください")
            if old:
                with old.lock:old.closed=True
                old.thread.join(timeout=2)
            mesh=map_mesh()
            self.session=Session(data["spawn"],ms,md)
            return dict(token=self.session.token,frame=self.session.snapshot,mesh=mesh,track=self.session.arena.p.cfg.track,physical_verified=False,tire=dict(material="urethane",shore_a_candidate=65,mu_static=ms,mu_dynamic=md,verified=False))
    def update(self,data):
        if not isinstance(data,dict) or set(data)!={"token","command"}:raise ValueError("操作形式不正")
        with self.lock:s=self.session
        if not s or s.token!=data["token"]:raise ValueError("無効なセッション")
        return s.update(data["command"])
LIVE=LiveService()
