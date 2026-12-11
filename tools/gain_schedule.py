"""脚長別LQRのfloat32近似比較。実機設定やゲインの認定は行わない。"""
import math
import numpy as np
from physical_candidate import derive, parameters
from linear_sim import parse_lqr_case, design_lqr, STATES, INPUTS

DEFAULT_SCHEDULE = {"min_mm": 200, "max_mm": 400, "step_mm": 5,
                    "gain_error_pct": .1, "equilibrium_error_deg": .01}

def schedule_options(changes):
    if not isinstance(changes, dict) or set(changes)-set(DEFAULT_SCHEDULE):
        raise ValueError("未知のスケジュール設定")
    p=DEFAULT_SCHEDULE|changes
    for k,v in p.items():
        if isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v):
            raise ValueError(k+": 有限数が必要")
    lo,hi,step=(p[k] for k in ("min_mm","max_mm","step_mm"))
    if any(v!=int(v) for v in (lo,hi,step)) or not 200<=lo<hi<=400 or not 1<=step<=50 or (hi-lo)%step:
        raise ValueError("脚長200〜400 mm、整数刻み1〜50 mm、範囲を刻みで割り切る")
    count=int((hi-lo)//step)+1
    if not 5<=count<=81:
        raise ValueError("計算点は5〜81点")
    if not 0<p["gain_error_pct"]<=5 or not 0<p["equilibrium_error_deg"]<=1:
        raise ValueError("許容誤差は正値（ゲイン5%、平衡角1°以下）")
    return p

def lifted_radius(ad,bd,k,delays):
    """制限なし、固定長、2 tick周期の車輪毎tick・脚隔tick・入力遅延。
    拡大状態はx、脚の前回発行値、各軸の遅延キュー。列ごとに基底を
    流すことで実際の保持/遅延順序と同じ線形写像を構成する。
    """
    dw,dh=delays
    n=7+dw+dh
    def tick(z,even):
        x=z[:6]
        req=-k@x
        hip=req[1] if even else z[6]
        out=np.empty_like(z)
        out[6]=hip
        inputs=[]
        offset=7
        for value,d in ((req[0],dw),(hip,dh)):
            if d:
                inputs.append(z[offset])
                out[offset:offset+d-1]=z[offset+1:offset+d]
                out[offset+d-1]=value
            else:
                inputs.append(value)
            offset+=d
        out[:6]=ad@x+bd@inputs
        return out
    lifted=np.column_stack([tick(tick(e,True),False) for e in np.eye(n)])
    return float(max(abs(np.linalg.eigvals(lifted)))**.5)

def evaluate(candidate,length_mm):
    """係数/入力/演算をfloat32で丸める。FMAによる追加精度は仮定しない。
    入力はmm。端点にクランプし、範囲外の外挿をしない。
    """
    lo,hi=candidate["range_mm"]
    L=np.float32(np.clip(np.float32(length_mm),lo,hi))
    if candidate["kind"]=="polynomial":
        t=np.float32((L-np.float32(candidate["center_mm"]))*np.float32(candidate["inv_half_range_mm"]))
        coeff=np.asarray(candidate["coefficients"],dtype=np.float32)
        value=coeff[-1].copy()
        for row in coeff[-2::-1]:
            value=value*t+row
        return value
    table=np.asarray(candidate["table"],dtype=np.float32)
    t=np.float32((L-np.float32(lo))*np.float32(candidate["inv_step_mm"]))
    if candidate["kind"]=="linear_delta":
        idx=min(int(t),len(table)-1)
        f=np.float32(t-np.float32(idx))
        return table[idx]+f*np.asarray(candidate["delta"][idx],dtype=np.float32)
    idx=min(int(t),len(table)-2)
    f=np.float32(t-np.float32(idx))
    return table[idx]+f*(table[idx+1]-table[idx])

def preserves_margin(candidate,reference):
    """各脚長の安定余裕を90%以上保持する。別の脚長の極で劣化を隠さない。"""
    return all(r<1 and v<=r+.1*(1-r) for v,r in zip(candidate,reference,strict=True))

def calculate_schedule(changes,options=None):
    """直接DAREの参照値と独立した中間点を比較する。固定長の点検であり、
    脚長変化中・飽和・実機の安定性を証明するものではない。
    """
    p=parameters(changes)
    o=schedule_options({} if options is None else options)
    lo,hi,step=(o[k] for k in ("min_mm","max_mm","step_mm"))
    # 高次元の遅延拡大系をWebから無制限に計算させない。
    delays=(int(p["wheel_delay"]),int(p["hip_delay"]))
    if max(delays)>20:
        raise ValueError("スケジュールの遅延評価は各20 tick以下")
    count=int((hi-lo)//step)+1
    # 拡大状態の次元と密サンプル数の積も制限し、長遅延の同期計算を抑える。
    if (4*(count-1)+1)*(7+sum(delays))**2>161*32**2:
        raise ValueError("計算量上限: 計算点または遅延を減らしてください")
    lengths=np.linspace(lo,hi,count)
    dense=np.linspace(lo,hi,4*(count-1)+1)
    samples=[]
    for L in dense:
        _,model,info=derive(p|{"length":float(L/1000)})
        case=parse_lqr_case(model,allow_physical_candidate=True)
        d=design_lqr(case)
        k=np.asarray(d.gain)
        ad,bd=np.asarray(d.a),np.asarray(d.b)
        samples.append((np.r_[k.ravel(),case.equilibrium_state[0]],ad,bd,
                        max(map(abs,d.poles)),lifted_radius(ad,bd,k,delays),
                        info["spring_force"] is not None))
    exact=np.array([s[0] for s in samples])
    train=exact[::4]
    scale=np.maximum(np.max(abs(exact[:,:12]),axis=0),1e-12)
    base_ideal=max(s[3] for s in samples)
    base_delayed=max(s[4] for s in samples)
    common={"range_mm":[lo,hi]}
    center=(lo+hi)/2
    inv=2/(hi-lo)
    t=(lengths-center)*inv
    candidates=[]
    for degree in range(1,5):
        coeff=np.polynomial.polynomial.polyfit(t,train,degree).astype(np.float32)
        candidates.append(common|{"name":f"poly{degree}","kind":"polynomial","degree":degree,
            "center_mm":center,"inv_half_range_mm":float(np.float32(inv)),
            "coefficients":coeff.tolist(),"bytes":int(coeff.nbytes+16),
            "float_ops":2+26*degree,"index_ops":0})
    table=train.astype(np.float32)
    candidates.append(common|{"name":"linear_table","kind":"linear_table",
        "inv_step_mm":float(np.float32(1/step)),"step_mm":step,
        "table":table.tolist(),"bytes":int(table.nbytes+12),"float_ops":42,"index_ops":3})
    # 区間差分もROMに置けば実行時の13回の減算を省ける。容量との交換。
    delta=np.diff(table,axis=0)
    candidates.append(common|{"name":"linear_delta","kind":"linear_delta",
        "inv_step_mm":float(np.float32(1/step)),"step_mm":step,
        "table":table[:-1].tolist(),"delta":delta.tolist(),
        "bytes":int(table[:-1].nbytes+delta.nbytes+12),"float_ops":29,"index_ops":3})
    for cand in candidates:
        approx=np.array([evaluate(cand,L) for L in dense],dtype=float)
        err=abs(approx[:,:12]-exact[:,:12])
        maxerr=np.max(err/scale,axis=0)*100
        eqerr=np.degrees(abs(approx[:,12]-exact[:,12]))
        ideal=[]; delayed=[]
        for v,s in zip(approx,samples):
            k=v[:12].reshape(2,6)
            ideal.append(float(max(abs(np.linalg.eigvals(s[1]-s[2]@k)))))
            delayed.append(lifted_radius(s[1],s[2],k,delays))
        # 近似誤差に加え、基準の安定余裕を10%以上失わないことを候補条件とする。
        # 余裕はサンプル上のスペクトル半径に限り、実機ロバスト余裕ではない。
        ip,dp=max(ideal),max(delayed)
        accepted=bool(base_ideal<1 and base_delayed<1 and
            max(maxerr)<=o["gain_error_pct"] and max(eqerr)<=o["equilibrium_error_deg"] and
            preserves_margin(ideal,[s[3] for s in samples]) and
            preserves_margin(delayed,[s[4] for s in samples]))
        cand.update({"max_gain_error_pct":float(max(maxerr)),
            "per_gain_error_pct":maxerr.tolist(),"max_abs_gain_error":np.max(err,axis=0).tolist(),
            "max_equilibrium_error_deg":float(max(eqerr)),
            "max_ideal_radius":ip,"max_delayed_radius":dp,"accepted":accepted,
            "values":approx.tolist()})
    # 演算回数推定→定数容量順。実機サイクル計測結果ではない。
    passing=[c for c in candidates if c["accepted"]]
    best=min(passing,key=lambda c:(c["float_ops"]+c["index_ops"],c["bytes"])) if passing else None
    return {"physical_verified":False,"model_kind":"physical_candidate","parameters":p,
        "schedule":o,"state_order":list(STATES),"input_order":list(INPUTS),
        "column_order":[f"K{i+1}{j+1}" for i in range(2) for j in range(6)]+["theta_eq_rad"],
        "train_lengths_mm":lengths.tolist(),"validation_lengths_mm":dense.tolist(),
        "reference_values":exact.tolist(),"reference_ideal_radius":base_ideal,
        "reference_delayed_radius":base_delayed,
        "spring_out_of_range_mm":[float(L) for L,s in zip(dense,samples) if not s[5]],
        "candidates":candidates,"recommended":None if best is None else best["name"],
        "warning":"固定脚長サンプルでの近似比較。実機用ではない。脚長変動中、飽和、干渉、実機安定性は未検証。"}
