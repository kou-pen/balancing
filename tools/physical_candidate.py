"""六節リンクの固定脚長・対称前後モデル（実機未認定、オフライン専用）。"""
import math
import numpy as np
from linear_sim import STATES, INPUTS, parse_lqr_case, design_lqr, lqr_trajectory
from sixbar_candidate import spring_length_and_derivative

# CAD/ユーザー報告と未測定の仮定を別項目にする。SI単位。
DEFAULTS = {
    "length": .300, "radius": .050, "cad_mass": 10.33425,
    "leg_assembly": 2.01223, "wheel_mass": .460,
    "spring_cad": .02445, "spring_mass": .100,
    "electrical": 3., "hardware": .5, "fixed_fraction": .5,
    "body_height": -.05, "body_inertia": .22,
    "wheel_inertia": .00023, "spring_force": 350.,
    "spring_max_length": .263, "spring_stroke": .100, "spring_progression": .27,
    "wheel_limit": 6., "hip_limit": 12., "wheel_delay": 2, "hip_delay": 3,
    "theta_error_deg": 3., "pitch_error_deg": 3.,
    "q_theta": 100., "q_theta_rate": 2., "q_position": 10.,
    "q_velocity": 2., "q_pitch": 100., "q_pitch_rate": 2.,
    "r_wheel": 1., "r_hip": 1.,
    **{f"leg{i+1}_mass": m for i,m in enumerate([.100,.062,.028,.052,.033,.100])},
    **{f"leg{i+1}_izz": j*1e-9 for i,j in enumerate([666641.59,296488.76,40181.25,133980.17,61897.53,1143437.36])},
}
MASS = np.array([.100,.062,.028,.052,.033,.100])
IZZ = np.array([666641.59,296488.76,40181.25,133980.17,61897.53,1143437.36])*1e-9

def unit(a):
    return np.array([math.cos(a), math.sin(a)])

def rotate(a, p):
    return np.array([[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]]) @ p

def geometry(length, angle=0.):
    """共通軸Aを原点、下向きから足先前方正。平行四辺形候補の閉路。"""
    if not .2 <= length <= .4:
        raise ValueError("脚長候補は0.2〜0.4 m（実機可動域の認定ではない）")
    d = math.acos(length/.440)
    a, b = -math.pi/2+angle+d, -math.pi/2+angle-d
    u,v = unit(a),unit(b)
    A=np.zeros(2)
    B=.120*v
    D=.120*u
    C=B+D
    E=D-.100*v
    G=.220*u
    F=G-.100*v
    W=G+.220*v
    # leg2/6の長手方向は -v、leg4はAからB方向。
    centers=np.array([rotate(a,[.070685,-.004214]), C-.110328*v,
                      E+.050*u,.036827*v,B+.060*u,W-.154177*v])
    spring_a=rotate(a,[.0095506,-.0541644])
    spring_b=W-.168*v
    return {"points":dict(A=A,B=B,C=C,D=D,E=E,F=F,G=G,W=W),
            "centers":centers, "spring_a":spring_a,"spring_b":spring_b,
            "spring_length":float(np.linalg.norm(spring_b-spring_a))}

def parameters(changes):
    if not isinstance(changes,dict) or set(changes)-set(DEFAULTS):
        raise ValueError("未知のパラメータ")
    p=DEFAULTS|changes
    for k,v in p.items():
        if isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v):
            raise ValueError(k+": 有限数が必要")
    for k in p:
        if k not in ("body_height","theta_error_deg","pitch_error_deg") and p[k]<0:
            raise ValueError(k+": 負値不可")
    for k in ("radius","body_inertia","wheel_mass","spring_stroke","wheel_limit","hip_limit","r_wheel","r_hip"):
        if p[k]<=0: raise ValueError(k+": 正値が必要")
    if not 0<=p["fixed_fraction"]<=1 or abs(p["body_height"])>.5:
        raise ValueError("固定側配分/重心高さが範囲外")
    if not .02<=p["radius"]<=.2 or p["cad_mass"]>100 or p["electrical"]+p["hardware"]>30:
        raise ValueError("質量/半径が設計ツールの範囲外")
    for k in ("wheel_delay","hip_delay"):
        if p[k]!=int(p[k]) or p[k]>50: raise ValueError(k+": 0〜50 tickの整数")
    if max(abs(p["theta_error_deg"]),abs(p["pitch_error_deg"]))>15:
        raise ValueError("線形モデルの初期角度は±15°以内")
    return p

def derive(changes):
    """固定Lの運動エネルギー・位置エネルギーを平衡点で線形化する。
    q=[θ, x_b, φ]。x_bは脚相対（固定脚長リンク基準）の車輪エンコーダ距離、地面位置=x_b-rθ。
    正Pitchは前傾、脚の車体相対角=θ+φ。入力は左右合計。
    """
    p=parameters(changes)
    g=geometry(p["length"])
    W=g["points"]["W"]
    masses=np.array([p[f"leg{i+1}_mass"] for i in range(6)])
    inertias=np.array([p[f"leg{i+1}_izz"] for i in range(6)])
    if min(masses)<=0 or min(inertias)<=0: raise ValueError("リンク質量と慣性は正値")
    # 片脚アセンブリの質量はリンク・車輪・CAD上のばねを含む。
    # 部品質量の更新は未分類質量との再配分であり、全体に二重加算しない。
    remaining=p["leg_assembly"]-float(np.sum(masses))-p["wheel_mass"]-p["spring_cad"]
    body=p["cad_mass"]-2*p["leg_assembly"]+p["electrical"]+p["fixed_fraction"]*(2*remaining+p["hardware"])
    lump=(1-p["fixed_fraction"])*(remaining+p["hardware"]/2)
    if remaining<0 or body<=0: raise ValueError("CAD質量の内訳が不整合")
    # A基準から車輪基準へ移す。未分類可動質量は中間点、ばねは両端中点。
    positions=[(2*m, r-W,2*j) for m,r,j in zip(masses,g["centers"],inertias)]
    positions += [(2*lump,-W/2,0.),(2*p["spring_mass"],(g["spring_a"]+g["spring_b"])/2-W,0.),
                  (2*p["wheel_mass"],np.zeros(2),0.),(body,-W,0.)]
    C=sum(m*r[1] for m,r,_ in positions)
    S=sum(m*r[0] for m,r,_ in positions)
    theta=math.atan2(S,C)
    if abs(theta)>.2: raise ValueError("平衡脚角が近似範囲外")
    # 平衡点では身体重心の前後オフセット0を仮定。h<0は腰より下。
    M=np.zeros((3,3)); r=p["radius"]
    for index,(m,pos,j) in enumerate(positions):
        x,y=rotate(theta,pos)
        J=np.array([[-r-y,1.,p["body_height"] if index==len(positions)-1 else 0.],
                    [x,0.,0.]])
        M+=m*J.T@J
        M[0,0]+=j
    M[2,2]+=p["body_inertia"]
    # 車輪絶対回転と脚相対回転は区別。未取得の反映ロータ慣性を含めない。
    spin=np.array([-1.,1./r,0.])
    M+=2*p["wheel_inertia"]*np.outer(spin,spin)
    if min(np.linalg.eigvalsh(M))<=0: raise ValueError("質量行列が正定値でない")
    H=np.diag([-9.80665*math.hypot(C,S),0.,-9.80665*body*p["body_height"]])
    # 仮想仕事 Tw δ(x_b/r)+Tp δ(θ+φ)。
    G=np.array([[0.,1.],[1./r,0.],[0.,1.]])
    A=np.zeros((6,6)); B=np.zeros((6,2))
    pos=[0,2,4]; vel=[1,3,5]
    A[np.ix_(pos,vel)]=np.eye(3)
    A[np.ix_(vel,pos)]=-np.linalg.solve(M,H)
    B[vel,:]=np.linalg.solve(M,G)
    eq=[theta,0.,0.,0.,0.,0.]
    initial=eq.copy(); initial[0]+=math.radians(p["theta_error_deg"]); initial[4]+=math.radians(p["pitch_error_deg"])
    model=dict(mode="lqr",model_kind="physical_candidate",physical_verified=False,
        name="固定脚長・対称六節リンク近似",provenance="2026-12-10 STEP・CAD質量台帳・ユーザー報告＋未測定仮定",
        state_order=list(STATES),input_order=list(INPUTS),dt_s=.002,ticks=3000,
        A=A.tolist(),B=B.tolist(),Q=np.diag([p["q_theta"],p["q_theta_rate"],p["q_position"],p["q_velocity"],p["q_pitch"],p["q_pitch_rate"]]).tolist(),
        R=np.diag([p["r_wheel"],p["r_hip"]]).tolist(),x_eq=eq,x_ref=eq,u_eq=[0.,0.],initial_state=initial,
        torque_limits=[p["wheel_limit"],p["hip_limit"]],delay_ticks=[int(p["wheel_delay"]),int(p["hip_delay"])])
    # ばねは一定脚長で共通回転に仕事をしない。伸縮方向の力を別計算。
    # 穴中心の幾何式を解析微分する。端点でも片側差分を必要としない。
    l,dl=spring_length_and_derivative(p["length"])
    compression=(p["spring_max_length"]-l)/p["spring_stroke"]
    force=p["spring_force"]*(1+p["spring_progression"]*compression) if 0<=compression<=1 else None
    return p,model,{"body_mass":body,"total_mass":sum(m for m,_,_ in positions),
                    "unclassified_leg_mass_each":remaining,"mass_matrix":M.tolist(),
                    "spring_length":l,"spring_force":force,"spring_support":None if force is None or dl is None else force*dl,
                    "equilibrium_theta_deg":math.degrees(theta),
                    "points":{k:v.tolist() for k,v in g["points"].items()},
                    "spring_points":[g["spring_a"].tolist(),g["spring_b"].tolist()],
                    # リアルタイム非線形モデルでも同じ質量配分を使用する。
                    "mass_terms":[[float(m),float(pos[0]),float(pos[1]),float(j)] for m,pos,j in positions]}

def calculate(changes):
    p,model,info=derive(changes)
    case=parse_lqr_case(model,allow_physical_candidate=True)
    design=design_lqr(case)
    traces={}
    for scenario in ("open-loop","ideal","delayed"):
        samples=[]; saturated=0; out_of_range=False
        last_applied=(0.,0.)
        for tick,state,requested,held,applied,flags in lqr_trajectory(case,design,scenario):
            if abs(state[0]-case.equilibrium_state[0])>math.radians(30) or abs(state[4])>math.radians(30):
                out_of_range=True
                break
            if applied is not None: last_applied=applied
            if tick%10==0 or tick==case.ticks:
                # 終端は次区間が存在しないので直前適用入力を表示する。
                samples.append([tick*case.dt_s,math.degrees(state[0]-case.equilibrium_state[0]),math.degrees(state[4]),state[2],*last_applied])
            saturated+=int(bool(flags and any(flags)))
        traces[scenario]={"samples":samples,"outside_linear_range":out_of_range,"saturated_ticks":saturated}
    return {"parameters":p,"model":model,"info":info,"K_unverified_candidate":design.gain,
            "pole_radius":max(map(abs,design.poles)),"residual":design.residual,"traces":traces,"physical_verified":False}
