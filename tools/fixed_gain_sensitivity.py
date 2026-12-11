"""300mmで設計した固定ゲインの感度評価。脚長別の再設計を行わない。"""
from dataclasses import replace
from itertools import product
import json
import math
import numpy as np
from scipy.linalg import expm
from physical_candidate import derive
from gain_schedule import lifted_radius
from linear_sim import LqrDesign, parse_lqr_case, design_lqr, lqr_trajectory

def fixed_gain_report():
    _,model,info=derive({})
    nominal=parse_lqr_case(model,allow_physical_candidate=True)
    design=design_lqr(nominal)
    # 実装相当のfloat32係数・平衡角を全条件に固定する。
    k=np.asarray(design.gain,dtype=np.float32).astype(float)
    theta=float(np.float32(nominal.equilibrium_state[0]))
    mass=info["total_mass"]
    def plant(L,m,h,s):
        _,model,_=derive({"length":L/1000,"electrical":3.+m-mass,
                          "body_height":h,"body_inertia":.22*s})
        case=parse_lqr_case(model,allow_physical_candidate=True)
        aug=np.zeros((8,8));aug[:6,:6]=case.a;aug[:6,6:]=case.b
        disc=expm(aug*case.dt_s)
        return case,disc[:6,:6],disc[:6,6:]
    def record(L,m,h,s,delay,case,ad,bd):
        radius=lifted_radius(ad,bd,k,delay)
        return dict(length_mm=L,mass_kg=m,height_m=h,inertia_scale=s,
                    delay_ticks=list(delay),radius=radius,stable=radius<1,
                    equilibrium_difference_deg=math.degrees(case.equilibrium_state[0]-theta))
    records=[]
    for L,m,h,s in product(range(200,401,50),(13.,mass,15.),(-.1,-.05,0.),(.7,1.,1.3)):
        case,ad,bd=plant(L,m,h,s)
        for delay in ((0,0),(2,3),(5,5)):
            records.append((record(L,m,h,s,delay,case,ad,bd),case,ad,bd))
    dense=[]
    for L in range(200,401,5):
        case,ad,bd=plant(L,mass,-.05,1.)
        for delay in ((0,0),(2,3),(5,5)):
            dense.append(record(L,mass,-.05,1.,delay,case,ad,bd))
    order=sorted(records,key=lambda row:row[0]["radius"],reverse=True)
    baseline=next(row for row in records if row[0]["length_mm"]==300 and row[0]["mass_kg"]==mass and row[0]["height_m"]==-.05 and row[0]["inertia_scale"]==1. and row[0]["delay_ticks"]==[2,3])
    traces=[]
    for rec,case,ad,bd in order[:8]+[baseline]:
        ref=list(case.reference);ref[0]=theta
        test=replace(case,reference=tuple(ref),delay_ticks=tuple(rec["delay_ticks"]))
        d=LqrDesign(tuple(map(tuple,ad)),tuple(map(tuple,bd)),tuple(map(tuple,k)),(),0.)
        peak=0.;sat=0;outside=False;last=None
        for tick,x,req,held,applied,flags in lqr_trajectory(test,d,"delayed"):
            last=x
            peak=max(peak,math.degrees(abs(x[0]-case.equilibrium_state[0])),math.degrees(abs(x[4])))
            if peak>30:
                outside=True;break
            sat+=int(bool(flags and any(flags)))
        traces.append(rec|{"outside_linear_range":outside,"peak_angle_deg":peak,
            "last_theta_error_deg":math.degrees(last[0]-theta),"last_pitch_deg":math.degrees(last[4]),
            "last_tick":tick,"saturation_ticks":sat})
    return {"physical_verified":False,"design_length_mm":300,"gain_float32":k.tolist(),
            "theta_reference_rad":theta,"cases":len(records),
            "stable_cases":sum(row[0]["stable"] for row in records),
            "worst":order[0][0],"dense_cases":dense,
            "time_response_cases":traces,"records":[row[0] for row in records],
            "warning":"固定長・左右対称・線形候補。脚長変動中の安定性と実機の軸上限は未評価。"}

if __name__=="__main__":
    import argparse
    from pathlib import Path
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path)
    args=parser.parse_args();report=fixed_gain_report()
    if args.output:
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False))
    print(json.dumps({k:v for k,v in report.items() if k not in ("records","dense_cases")},indent=2,ensure_ascii=False,allow_nan=False))
    for length in range(200,401,50):
        rows=[r for r in report["records"] if r["length_mm"]==length]
        print(length,"mm",sum(r["stable"] for r in rows),"/",len(rows),"max radius",max(r["radius"] for r in rows))
