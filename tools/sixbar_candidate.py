"""CAD六節リンク候補の解析式と単精度LUTの比較。実機制御には未接続。"""
import math
import numpy as np

# 0.1度刻み、0〜90度の端点込み。実機候補ではFlash上の定数とする。
QUARTER_STEPS = 900
SIN_TABLE = np.sin(np.linspace(0, math.pi/2, QUARTER_STEPS+1)).astype(np.float32)
INV_STEP = np.float32(1800/math.pi)
PI = np.float32(math.pi)
TAU = np.float32(2*math.pi)

def sin_lut(angle):
    """正規化済みの有限角[-2π,2π]に限定。範囲外を黙って丸めない。
    float32の演算で象限対称性と線形補間を評価する。
    """
    a = np.float32(angle)
    if not np.isfinite(a) or abs(a) > TAU:
        raise ValueError("LUT入力角は有限かつ±2π以内")
    # 負角にも同じインデックスを使い、符号だけを反転する。
    p = np.float32(abs(a)*INV_STEP)
    if p >= 3600:
        p = np.float32(p-3600)
    sign = -1 if a < 0 else 1
    if p >= 1800:
        p = np.float32(p-1800)
        sign = -sign
    if p > 900:
        p = np.float32(1800-p)
    i = min(int(p), QUARTER_STEPS-1)
    f = np.float32(p-np.float32(i))
    return np.float32(sign)*(SIN_TABLE[i]+f*(SIN_TABLE[i+1]-SIN_TABLE[i]))

def sin_cos(angle, use_lut=False):
    a = np.float32(angle)
    if not np.isfinite(a) or abs(a) > PI:
        raise ValueError("角は正規化済みの±π以内")
    if use_lut:
        return sin_lut(a), sin_lut(np.float32(a+np.float32(math.pi/2)))
    return np.float32(np.sin(a)), np.float32(np.cos(a))

def analytic(q1, q2, use_lut=False):
    """入力角は下向き0、leg1側q1、leg4側q2の同一連続分岐。
    CAD候補のδ>0、L=200〜400mmの範囲。実機の安全限界ではない。
    戻り値はL[m]、θ[rad]、車輪位置[m]、J=[dL/dq; dθ/dq]。
    """
    q1,q2=np.float32(q1),np.float32(q2)
    if not np.isfinite(q1) or not np.isfinite(q2) or max(abs(q1),abs(q2))>PI:
        raise ValueError("入力角は同一分岐の±π以内")
    delta=np.float32((q1-q2)*np.float32(.5))
    theta=np.float32((q1+q2)*np.float32(.5))
    # 分岐判定は近似後のLではなく入力角の範囲で行う。
    if not np.float32(math.acos(.4/.44))<=delta<=np.float32(math.acos(.2/.44)):
        raise ValueError("CAD候補の脚長・組立分岐外")
    sd,cd=sin_cos(delta,use_lut)
    st,ct=sin_cos(theta,use_lut)
    L=np.float32(.44)*cd
    d=np.float32(.22)*sd
    return L,theta,np.array([L*st,-L*ct],dtype=np.float32),np.array([[-d,d],[.5,.5]],dtype=np.float32)

def spring_length_and_derivative(length):
    """CAD穴中心同士の距離と dℓ/dL。δに対する解析微分で端点も評価。
    金具オフセット、摩擦、実機のストローク限界は含まない。
    """
    if not .2<=length<=.4:
        raise ValueError("候補脚長範囲外")
    d=math.acos(length/.44)
    x,y=.220-.0095506,.0541644
    # leg1ローカルでばねベクトルは (x,y)+.052*(cos2δ,-sin2δ)。
    c,s=math.cos(2*d),math.sin(2*d)
    ell=math.hypot(x+.052*c,y-.052*s)
    dl_dd=-.104*(x*s+y*c)/ell
    return ell,dl_dd/(-.44*math.sin(d))

def comparison():
    """単精度標準演算とLUT、倍精度CAD座標式を独立に比較する。"""
    from physical_candidate import geometry
    worst={"std_length_m":0.,"lut_length_m":0.,"std_foot_m":0.,"lut_foot_m":0.,
           "std_jacobian":0.,"lut_jacobian":0.,"spring_length_m":0.,"spring_derivative":0.}
    count=0
    # 端点の丸めで範囲外へ出ないよう運動学の入力生成は内側から行う。
    for L in np.linspace(.200001,.399999,201):
        d=math.acos(L/.44)
        for theta in np.linspace(-1.5,1.5,121):
            ref=geometry(float(L),float(theta))["points"]["W"]
            # 独立なベクトル式 W=.22(u+v) の偏微分からJを求める。
            a,b=theta+d-math.pi/2,theta-d-math.pi/2
            dw=.22*np.array([[-math.sin(a),-math.sin(b)],[math.cos(a),math.cos(b)]])
            refj=np.array([ref@dw/L, (ref[0]*dw[1]-ref[1]*dw[0])/(L*L)])
            for label,flag in (("std",False),("lut",True)):
                l,t,w,j=analytic(theta+d,theta-d,flag)
                worst[label+"_length_m"]=max(worst[label+"_length_m"],abs(float(l)-L))
                worst[label+"_foot_m"]=max(worst[label+"_foot_m"],float(np.linalg.norm(w-ref)))
                worst[label+"_jacobian"]=max(worst[label+"_jacobian"],float(np.max(abs(j-refj))))
            count+=1
        ell,der=spring_length_and_derivative(float(L))
        ref=geometry(float(L))["spring_length"]
        dh=1e-7
        fd=(geometry(float(L+dh))["spring_length"]-geometry(float(L-dh))["spring_length"])/(2*dh)
        worst["spring_length_m"]=max(worst["spring_length_m"],abs(ell-ref))
        worst["spring_derivative"]=max(worst["spring_derivative"],abs(der-fd))
    # 角度の全域をfloat32に丸めた入力で評価し、符号・象限境界も含める。
    angles=np.linspace(-2*math.pi,2*math.pi,36001,dtype=np.float32)
    worst["sin_lut_abs"]=max(abs(float(sin_lut(a))-math.sin(float(a))) for a in angles)
    return {"physical_verified":False,"poses":count,"sin_samples":len(angles),
            "table_bytes":SIN_TABLE.nbytes,"max_errors":worst}

if __name__=="__main__":
    import json
    print(json.dumps(comparison(),indent=2))
