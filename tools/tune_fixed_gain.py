"""PC上で固定K_300のQ/Rを比較する。製品への適用は行わない。"""
from itertools import product
import json
import math
import numpy as np
from scipy.linalg import expm
from physical_candidate import derive
from linear_sim import design_lqr, parse_lqr_case
from gain_schedule import lifted_radius

def plant(changes):
    _,model,info=derive(changes)
    c=parse_lqr_case(model,allow_physical_candidate=True)
    aug=np.zeros((8,8));aug[:6,:6]=c.a;aug[:6,6:]=c.b
    d=expm(aug*c.dt_s)
    return c,d[:6,:6],d[:6,6:],info

def motion_speed(t,hold):
    extra=hold-2
    return (.25*max(0,min(t-1,1,5+extra-t))
            -.25*max(0,min(t-8-extra,1,12+2*extra-t)))

def motion_metrics(gains,plants,hold,delays=None):
    """複数ゲイン×固定長プラントを同時評価。既存位置基準、保持、遅延、
    合計入力制限を再現。理想観測の比較であり軸別飽和はC++ SILで確認する。
    """
    n=len(gains);m=len(plants)
    k=np.repeat(np.asarray(gains),m,axis=0)
    a=np.tile(np.array([p[1] for p in plants]),(n,1,1))
    b=np.tile(np.array([p[2] for p in plants]),(n,1,1))
    eq=np.tile(np.array([p[0].equilibrium_state for p in plants]),(n,1))
    x=np.tile(np.array([p[0].x0 for p in plants]),(n,1))
    theta=float(np.float32(plant({})[0].equilibrium_state[0]))
    # 摂動時も名目300mmの平衡基準を固定し、条件ごとの遅延を再現する。
    delays=np.tile(np.array([(2,3)]*m if delays is None else delays,dtype=int),(n,1))
    previous=x[:,2].copy()
    held=np.zeros((n*m,2));queue=np.zeros((n*m,2,int(delays.max())))
    groups=[(axis,d,np.flatnonzero(delays[:,axis]==d)) for axis in range(2) for d in np.unique(delays[:,axis])]
    peak=np.zeros(n*m);maxu=np.zeros((n*m,2));sat=np.zeros(n*m,dtype=int)
    failed=np.zeros(n*m,dtype=bool)
    fwd=np.zeros(n*m);rev=np.zeros(n*m);stop=np.zeros(n*m);drift=np.zeros(n*m)
    referr=np.zeros(n*m)
    extra=(hold-2)*500;ticks=8000+2*extra
    for tick in range(ticks+1):
        angle=np.degrees(np.maximum(abs(x[:,0]-eq[:,0]),abs(x[:,4])))
        peak=np.maximum(peak,angle);failed|=(angle>30)|~np.isfinite(x).all(axis=1)
        if tick==ticks:break
        speed=motion_speed(tick*.002,hold)
        previous=x[:,2]+np.clip(previous-x[:,2]+speed*.002,-.2,.2)
        err=x.copy();err[:,0]-=theta;err[:,2]-=previous;err[:,3]-=speed
        referr=np.maximum(referr,abs(err[:,2]))
        req=-np.einsum("nij,nj->ni",k,err)
        maxu=np.maximum(maxu,abs(req))
        sat+=np.any(abs(req)>[6,12],axis=1)
        limited=np.clip(req,[-6,-12],[6,12])
        held[:,0]=limited[:,0]
        if tick%2==0:held[:,1]=limited[:,1]
        u=held.copy()
        for axis,d,idx in groups:
            if d:
                u[idx,axis]=queue[idx,axis,0]
                queue[idx,axis,:d-1]=queue[idx,axis,1:d]
                queue[idx,axis,d-1]=held[idx,axis]
        if 1750+extra<=tick<2000+extra:fwd+=x[:,3]/250
        if 5250+2*extra<=tick<5500+2*extra:rev+=x[:,3]/250
        if tick==2500+extra:stop=x[:,2].copy()
        if tick==4000+extra:drift=x[:,2]-stop
        # 範囲外の候補は凍結し、発散で他候補の評価を壊さない。
        nxt=eq+np.einsum("nij,nj->ni",a,x-eq)+np.einsum("nij,nj->ni",b,u)
        x=np.where(failed[:,None],x,nxt)
    rows=[]
    for i in range(n*m):
        rows.append(dict(forward=float(fwd[i]),reverse=float(rev[i]),
            tracking_error_pct=float(400*max(abs(fwd[i]-.25),abs(rev[i]+.25))),
            release_drift_m=float(drift[i]),peak_angle_deg=float(peak[i]),
            peak_requested_nm=maxu[i].tolist(),saturation_ticks=int(sat[i]),
            final_velocity_m_s=float(x[i,3]),max_reference_error_m=float(referr[i]),outside=bool(failed[i])))
    return [rows[i*m:(i+1)*m] for i in range(n)]

def tune():
    nominal=plant({})
    mass=nominal[3]["total_mass"]
    plants=[plant({"length":L}) for L in (.25,.3,.35)]
    # Qの位置・速度、Rの入力共通倍率を探索。姿勢の重みは固定する。
    weights=[dict(q_position=10.,q_velocity=2.,r_wheel=1.,r_hip=1.)]
    for qp,qv,r in product((10.,30.,100.,300.),(2.,10.,30.,100.),(1.,2.,4.)):
        w=dict(q_position=qp,q_velocity=qv,r_wheel=r,r_hip=r)
        if w not in weights:weights.append(w)
    gains=[]
    for w in weights:
        case=plant(w)[0]
        gains.append(np.asarray(design_lqr(case).gain,dtype=np.float32).astype(float))
    results=motion_metrics(gains,plants,2)
    baseline=results[0]
    def metrics(rows):
        return dict(tracking=max(r["tracking_error_pct"] for r in rows),
                    drift=max(abs(r["release_drift_m"]) for r in rows),
                    peak=max(r["peak_angle_deg"] for r in rows),
                    torque=np.max([r["peak_requested_nm"] for r in rows],axis=0).tolist(),
                    final_speed=max(abs(r["final_velocity_m_s"]) for r in rows),
                    saturated=sum(r["saturation_ticks"] for r in rows),
                    outside=any(r["outside"] for r in rows))
    base=metrics(baseline)
    robustness=[]
    for L,m,h,s in product(range(200,401,50),(13.,mass,15.),(-.1,-.05,0.),(.7,1.,1.3)):
        p=plant({"length":L/1000,"electrical":3+m-mass,"body_height":h,"body_inertia":.22*s})
        for delay in ((0,0),(2,3),(5,5)):
            robustness.append((L,p,delay,dict(length_mm=L,mass_kg=m,body_height_m=h,body_inertia_scale=s)))
    def stability(k):
        values=[(L,lifted_radius(p[1],p[2],k,d)) for L,p,d,_ in robustness]
        return dict(stable=sum(v<1 for _,v in values),worst=max(v for _,v in values),
                    worst_near=max(v for L,v in values if L>=250))
    bs=stability(gains[0])
    rows=[]
    for i,(w,rr,k) in enumerate(zip(weights,results,gains)):
        met=metrics(rr)
        # 安定性を比較する前に走行改善・姿勢・制限の候補を絞る。
        eligible=(not met["outside"] and not met["saturated"] and met["tracking"]<base["tracking"]
                  and met["drift"]<base["drift"] and met["peak"]<=base["peak"]+.1
                  and met["final_speed"]<.01
                  and all(t<=max(b*1.1,b+.05) for t,b in zip(met["torque"],base["torque"])))
        st=stability(k) if eligible else (bs if i==0 else None)
        accepted=bool(eligible and st["stable"]>=bs["stable"] and st["worst"]<=bs["worst"]
                      and st["worst_near"]<=bs["worst_near"])
        rows.append(dict(weights=w,metrics=met,motion=rr,stability=st,accepted=accepted))
    passing=[i for i,r in enumerate(rows) if r["accepted"]]
    # 速度誤差・戻りの基準比の和を最小化。同点は全域の極半径。
    selected=min(passing,key=lambda i:(rows[i]["metrics"]["tracking"]/base["tracking"]+rows[i]["metrics"]["drift"]/base["drift"],rows[i]["stability"]["worst"])) if passing else None
    # 選定に使っていない中間脚長・物理値・非対称遅延で比較する。
    holdout=[]
    for L,m,h,s in product((225,275,325,375),(13.5,14.5),(-.075,-.025),(.85,1.15)):
        p=plant({"length":L/1000,"electrical":3+m-mass,"body_height":h,"body_inertia":.22*s})
        for delay in ((1,4),(4,2),(5,3)):
            holdout.append((L,p,delay,dict(length_mm=L,mass_kg=m,body_height_m=h,body_inertia_scale=s)))
    def holdout_stats(k):
        radii=[lifted_radius(p[1],p[2],k,d) for _,p,d,_ in holdout]
        return dict(cases=len(radii),stable=sum(v<1 for v in radii),worst=max(radii))
    validation={"baseline":holdout_stats(gains[0]),
                "selected":None if selected is None else holdout_stats(gains[selected])}
    # 5秒定速の退行も別途比較する。選定指標には使用しない。
    long_motion=None if selected is None else motion_metrics([gains[0],gains[selected]],plants,5)
    # 極半径の上位5条件ずつを、同じ遅延・飽和付き走行で追加評価する。
    # 選定後の独立評価であり、不合格を隠すための再選定はしない。
    worst_motion={}
    if selected is not None:
        k=gains[selected]
        for label,cases in (("robustness",robustness),("holdout",holdout)):
            ranked=sorted(cases,key=lambda c:lifted_radius(c[1][1],c[1][2],k,c[2]),reverse=True)[:5]
            motion=motion_metrics([k],[c[1] for c in ranked],2,[c[2] for c in ranked])[0]
            worst_motion[label]=[dict(parameters=c[3],delays=list(c[2]),radius=lifted_radius(c[1][1],c[1][2],k,c[2]),motion=row) for c,row in zip(ranked,motion)]
    return dict(physical_verified=False,candidates=rows,selected=selected,validation=validation,long_motion=long_motion,worst_motion=worst_motion,
                selected_gain=None if selected is None else gains[selected].tolist(),
                warning="固定脚長・人工モデルの比較。製品ゲインではない。")

if __name__=="__main__":
    import argparse
    from pathlib import Path
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--output",type=Path)
    a=p.parse_args();r=tune()
    if a.output:
        a.output.parent.mkdir(parents=True,exist_ok=True)
        a.output.write_text(json.dumps(r,ensure_ascii=False,indent=2,allow_nan=False))
    print("candidates",len(r["candidates"]),"accepted",sum(x["accepted"] for x in r["candidates"]),"selected",r["selected"])
    print("baseline",json.dumps(r["candidates"][0]))
    print("holdout",json.dumps(r["validation"]))
    print("long_motion",json.dumps(r["long_motion"]))
    if r["selected"] is not None:print("selected",json.dumps(r["candidates"][r["selected"]]))
    for x in r["candidates"]:
        if x["stability"] is not None:print(x["weights"],x["metrics"],x["stability"],x["accepted"])
