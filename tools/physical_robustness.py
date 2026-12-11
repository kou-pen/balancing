"""既定候補の固定ゲイン/スケジュールを未知パラメータに対して評価する。
実機の安定性認定ではない。変更した機体ごとにLQRを再設計しない。
"""
from dataclasses import replace
from itertools import product
import json
import math
import numpy as np
from scipy.linalg import expm
from physical_candidate import derive
from gain_schedule import calculate_schedule, evaluate, lifted_radius
from linear_sim import LqrDesign, parse_lqr_case, lqr_trajectory

def robustness():
    r=calculate_schedule({})
    cand=next(c for c in r["candidates"] if c["name"]==r["recommended"])
    _,_,nominal=derive({})
    records=[]
    # 総質量の変化は電装に割当てる。分布が未知なため感度試験の仮定。
    for L,m,h,scale in product((200,250,300,350,400),(13.,nominal["total_mass"],15.),(-.1,-.05,0.),(.7,1.,1.3)):
        v=evaluate(cand,L).astype(float)
        k=v[:12].reshape(2,6)
        _,model,info=derive({"length":L/1000,"electrical":3.+m-nominal["total_mass"],
                             "body_height":h,"body_inertia":.22*scale})
        case=parse_lqr_case(model,allow_physical_candidate=True)
        aug=np.zeros((8,8)); aug[:6,:6]=case.a;aug[:6,6:]=case.b
        d=expm(aug*case.dt_s);ad,bd=d[:6,:6],d[:6,6:]
        for dw,dh in ((0,0),(2,3),(5,5)):
            radius=lifted_radius(ad,bd,k,(dw,dh))
            rec=dict(length_mm=L,mass_kg=m,height_m=h,inertia_scale=scale,delay_ticks=[dw,dh],
                     radius=radius,stable=radius<1,eq_error_deg=math.degrees(case.equilibrium_state[0]-v[12]))
            records.append((rec,case,k,ad,bd,float(v[12])))
    # 極半径の悪い上位8条件＋標準姿勢を、飽和・保持・遅延込みで時間応答確認。
    order=sorted(records,key=lambda a:a[0]["radius"],reverse=True)
    baseline=next(a for a in records if a[0]["length_mm"]==300 and a[0]["mass_kg"]==nominal["total_mass"] and a[0]["height_m"]==-.05 and a[0]["inertia_scale"]==1. and a[0]["delay_ticks"]==[2,3])
    traces=[]
    for rec,case,k,ad,bd,theta in order[:8]+[baseline]:
        # 線形化点は変化後の機体、制御基準は元の設計平衡角。
        ref=list(case.reference);ref[0]=theta
        case=replace(case,reference=tuple(ref),delay_ticks=tuple(rec["delay_ticks"]))
        design=LqrDesign(tuple(map(tuple,ad)),tuple(map(tuple,bd)),tuple(map(tuple,k)),(),0.)
        maxangle=0.;sat=0;outside=False;last=None
        for tick,x,req,held,applied,flags in lqr_trajectory(case,design,"delayed"):
            last=x
            angle=max(abs(x[0]-case.equilibrium_state[0]),abs(x[4]-case.equilibrium_state[4]))
            maxangle=max(maxangle,math.degrees(angle))
            if angle>math.radians(30):
                outside=True
                break
            sat+=int(bool(flags and any(flags)))
        traces.append(rec|{"outside_linear_range":outside,"peak_angle_deg":maxangle,
                           "last_theta_error_deg":math.degrees(last[0]-theta),"last_pitch_deg":math.degrees(last[4]),
                           "saturation_ticks":sat})
    springs=[]
    for L,s in product((200,300,400),(.8,1.,1.2)):
        _,_,i=derive({"length":L/1000,"spring_force":350*s})
        springs.append({"length_mm":L,"force_scale":s,"support_n":i["spring_support"]})
    return {"physical_verified":False,"method":cand["name"],"cases":len(records),
            "stable_cases":sum(a[0]["stable"] for a in records),
            "worst":order[0][0],"time_response_cases":traces,"spring_support_cases":springs,
            "records":[a[0] for a in records],
            "warning":"固定脚長・対称線形候補の感度のみ。可変脚長運動、個別軸飽和、実機認定ではない。"}

if __name__=="__main__":
    import argparse
    from pathlib import Path
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--output",type=Path)
    a=p.parse_args();r=robustness()
    if a.output:
        a.output.parent.mkdir(parents=True,exist_ok=True)
        a.output.write_text(json.dumps(r,ensure_ascii=False,indent=2,allow_nan=False))
    print(json.dumps({k:v for k,v in r.items() if k!="records"},ensure_ascii=False,indent=2,allow_nan=False))
