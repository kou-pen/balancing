"""停止時の一度だけの位置基準捕捉を比較。停止後の追従・減衰は禁止。"""
import json
import numpy as np
from itertools import product
from tune_fixed_gain import tune, plant

def profile(t, speed, ramp, hold):
    # 1秒待機、正方向の台形速度、3秒停止、負方向、4秒停止。
    start=1.; end=start+2*ramp+hold; reverse=end+3.; final=reverse+2*ramp+hold
    def pulse(s):
        return speed*max(0.,min((t-s)/ramp,1.,(s+2*ramp+hold-t)/ramp))
    return pulse(start)-pulse(reverse),end,final

MIN_CAPTURE_TRAVEL_M=.01  # 人工比較用。実機の不感帯・閾値ではない。
STOP_STEP_LIMIT_NM=(.2,.1)  # 車輪/脚の暫定比較上限。実機認定ではない。

def next_travel(travel,speed,last_speed,dt=.002):
    """停止または方向反転で連続走行の積算をリセットする。"""
    return travel+abs(speed*dt) if speed!=0 and speed*last_speed>=0 else abs(speed*dt)

def reference_step(previous, measured, speed, last_speed, capture, cap, travel, limit=.2, dt=.002):
    """ゼロへの遷移時だけ位置基準を補間。その後は固定保持（誤差制限を除く）。"""
    error=previous-measured
    # 停止前の連続指令移動量が小さい場合、再捕捉しない。
    if speed==0 and last_speed!=0 and travel>=MIN_CAPTURE_TRAVEL_M:
        error-=np.clip(error*capture,-cap,cap)
    return measured+np.clip(error+speed*dt,-limit,limit)

def simulate(k, plants, policies, speed, ramp, hold, push=False):
    n=len(policies);m=len(plants)
    a=np.tile(np.array([p[1] for p in plants]),(n,1,1))
    b=np.tile(np.array([p[2] for p in plants]),(n,1,1))
    eq=np.tile(np.array([p[0].equilibrium_state for p in plants]),(n,1))
    x=np.tile(np.array([p[0].x0 for p in plants]),(n,1))
    # 設計脚長300mmの平衡角を全試験で共用。
    theta=float(np.float32(plant({})[0].equilibrium_state[0]))
    previous=x[:,2].copy();last_speed=0.;travel=0.
    fraction=np.repeat([p[0] for p in policies],m)
    cap=np.repeat([p[1] for p in policies],m)
    held=np.zeros((n*m,2));queue=np.zeros((n*m,2,3))
    peak=np.zeros(n*m);sat=np.zeros(n*m,dtype=int);maxu=np.zeros((n*m,2))
    forward=np.zeros(n*m);reverse=np.zeros(n*m)
    stop=np.zeros(n*m);endstop=np.zeros(n*m);excursion=np.zeros(n*m);net=np.zeros(n*m)
    maxjump=np.zeros(n*m);failed=np.zeros(n*m,dtype=bool)
    frozen=np.zeros(n*m);push_error=np.zeros(n*m);prepush=np.zeros(n*m)
    last_req=np.zeros((n*m,2));stop_jump=np.zeros((n*m,2))
    _,end,final=profile(0,speed,ramp,hold)
    tick_end=round(end/.002);tick_final=round(final/.002)
    reverse_start=tick_end+1500
    fwd_end=tick_end-round(ramp/.002);rev_end=tick_final-round(ramp/.002)
    ticks=tick_final+2000+(2000 if push else 0)
    for tick in range(ticks+1):
        angle=np.degrees(np.maximum(abs(x[:,0]-eq[:,0]),abs(x[:,4])))
        peak=np.maximum(peak,angle);failed|=(angle>30)|~np.isfinite(x).all(axis=1)
        if tick==tick_end:stop=x[:,2].copy()
        if tick==tick_final:endstop=x[:,2].copy()
        if tick_end<=tick<=reverse_start:
            excursion=np.maximum(excursion,abs(x[:,2]-stop))
            if tick==reverse_start:net=np.maximum(net,abs(x[:,2]-stop))
        if tick_final<=tick<=tick_final+2000:
            excursion=np.maximum(excursion,abs(x[:,2]-endstop))
            if tick==tick_final+2000:net=np.maximum(net,abs(x[:,2]-endstop))
        if tick==ticks:break
        if push and tick==tick_final+2000:
            # 停止性能の計測終了後に位置外乱を注入する。外乱前の実平衡位置も保存。
            frozen=previous.copy();prepush=x[:,2].copy();x[:,2]+=.03
        v,_,_=profile(tick*.002,speed,ramp,hold)
        # 浮動小数の境界残差で遷移を見落とさない。
        if abs(v)<1e-12:v=0.
        transition=v==0 and last_speed!=0
        nextref=reference_step(previous,x[:,2],v,last_speed,fraction,cap,travel)
        travel=next_travel(travel,v,last_speed)
        if transition:maxjump=np.maximum(maxjump,abs(nextref-previous))
        previous=nextref;last_speed=v
        if push and tick>=tick_final+2000:push_error=np.maximum(push_error,abs(previous-frozen))
        err=x.copy();err[:,0]-=theta;err[:,2]-=previous;err[:,3]-=v
        req=-err@k.T;maxu=np.maximum(maxu,abs(req));sat+=np.any(abs(req)>[6,12],axis=1)
        if transition:stop_jump=np.maximum(stop_jump,abs(req-last_req))
        last_req=req
        limited=np.clip(req,[-6,-12],[6,12])
        held[:,0]=limited[:,0]
        if tick%2==0:held[:,1]=limited[:,1]
        u=queue[:,:,0].copy()
        queue[:,0,0]=queue[:,0,1];queue[:,0,1]=held[:,0]
        queue[:,1,:2]=queue[:,1,1:];queue[:,1,2]=held[:,1]
        if fwd_end-250<=tick<fwd_end:forward+=x[:,3]/250
        if rev_end-250<=tick<rev_end:reverse+=x[:,3]/250
        nxt=eq+np.einsum("nij,nj->ni",a,x-eq)+np.einsum("nij,nj->ni",b,u)
        x=np.where(failed[:,None],x,nxt)
    result=[]
    for i in range(n*m):
        result.append(dict(tracking_pct=float(100*max(abs(forward[i]-speed),abs(reverse[i]+speed))/speed),
            stop_excursion_m=float(excursion[i]),stop_net_m=float(net[i]),reference_jump_m=float(maxjump[i]),
            peak_angle_deg=float(peak[i]),peak_requested_nm=maxu[i].tolist(),stop_request_step_nm=stop_jump[i].tolist(),saturation_ticks=int(sat[i]),
            final_speed=float(x[i,3]),outside=bool(failed[i]),
            hold_reference_change_m=float(push_error[i]),hold_final_error_m=float(abs(x[i,2]-prepush[i])) if push else None))
    return [result[i*m:(i+1)*m] for i in range(n)]

def stop_step_allowed(steps):
    return all(0<=v<=limit for v,limit in zip(steps,STOP_STEP_LIMIT_NM,strict=True))

def compare():
    report=tune()
    if report["selected"] is None:raise RuntimeError("ゲイン候補なし")
    k=np.asarray(report["selected_gain"])
    policies=[(0.,0.),(.25,.2),(.5,.2),(.75,.2),(1.,.2),(1.,.01),(1.,.02),(1.,.04)]
    plants=[plant({"length":l}) for l in (.25,.3,.35)]
    scenarios=[]
    # 短時間/長時間、速度と加減速を変えた8条件、各3脚長。
    for speed,ramp,hold in product((.15,.25),(.5,1.),(2,5)):
        scenarios.append(dict(speed=speed,ramp=ramp,hold=hold,rows=simulate(k,plants,policies,speed,ramp,hold)))
    def metrics(i):
        r=[x for s in scenarios for x in s["rows"][i]]
        return dict(tracking=max(x["tracking_pct"] for x in r),excursion=max(x["stop_excursion_m"] for x in r),
            net=max(x["stop_net_m"] for x in r),jump=max(x["reference_jump_m"] for x in r),
            angle=max(x["peak_angle_deg"] for x in r),torque=np.max([x["peak_requested_nm"] for x in r],axis=0).tolist(),
            stop_request_step=np.max([x["stop_request_step_nm"] for x in r],axis=0).tolist(),
            saturated=sum(x["saturation_ticks"] for x in r),outside=any(x["outside"] for x in r),
            final_speed=max(abs(x["final_speed"]) for x in r))
    base=metrics(0)
    candidates=[]
    for i,(c,cap) in enumerate(policies):
        m=metrics(i)
        accepted=bool(i and not m["outside"] and not m["saturated"] and m["tracking"]<=max(10,base["tracking"])
            and m["excursion"]<base["excursion"] and m["net"]<base["net"]
            and m["angle"]<=base["angle"]+.25 and m["final_speed"]<.01
            and all(v<=max(b*1.1,b+.05) for v,b in zip(m["torque"],base["torque"])))
        # 不連続な位置基準の変更は暫定20mm以下に限定。採用判断ではなく比較条件。
        accepted=accepted and m["jump"]<=.020001 and stop_step_allowed(m["stop_request_step"])
        candidates.append(dict(capture=c,cap_m=cap,metrics=m,accepted=accepted))
    good=[i for i,c in enumerate(candidates) if c["accepted"]]
    selected=min(good,key=lambda i:(candidates[i]["metrics"]["excursion"],candidates[i]["metrics"]["net"])) if good else None
    push=simulate(k,plants,[policies[0],policies[selected]] if selected is not None else [policies[0]],.25,1.,2,True)
    return dict(physical_verified=False,candidates=candidates,selected=selected,scenarios=scenarios,push=push,
        warning="固定脚長の数学候補。停止中の基準固定は維持し、実機設定は変更しない。")

if __name__=="__main__":
    import argparse
    from pathlib import Path
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--output",type=Path)
    args=p.parse_args();r=compare()
    if args.output:
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(r,ensure_ascii=False,indent=2,allow_nan=False))
    print(json.dumps({k:v for k,v in r.items() if k!="scenarios"},ensure_ascii=False,indent=2,allow_nan=False))
