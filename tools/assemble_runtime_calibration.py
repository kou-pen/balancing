#!/usr/bin/env python3
"""実機校正の統合候補。既存FW構造に対応するJSONのみ。採用・駆動許可は生成しない。"""
import argparse
from decimal import Decimal
import hashlib
import json
import math
from pathlib import Path
from calibrate_motor_conversion import candidate, derive as derive_conversion, f32, number, sign, WHEELS

LEG_FIELDS=("motorZeroRad","jointOffsetRad","direction","drivingTeeth","drivenTeeth","calibrated")
AXES=("left_a","left_b","right_a","right_b",*WHEELS)


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def read(path):
    raw=path.read_bytes()
    return json.loads(raw),sha(raw)


def scalar(value,name,positive=False):
    v=f32(number(value,name))
    if positive and v<=0:
        raise ValueError(name+": 正値が必要")
    return v


def pair(value,name):
    if not isinstance(value,list) or len(value)!=2:
        raise ValueError(name+": 左右/2軸の値が必要")
    return value


def evidence(value):
    if not isinstance(value,str) or not value.strip():
        raise ValueError("測定・設定根拠が必要")
    return value.strip()


def adc_config(report):
    """#199の候補構造を取り込む。保護閾値は未入力のまま。"""
    cfg=candidate(candidate(report)["PowerMonitorConfig_candidate"])
    if report.get("schema")!=1 or set(cfg)!={"verified","battery","driveBus","current"}:
        raise ValueError("F303 ADC候補の形式不一致")
    output={"verified":False}
    for name in ("battery","driveBus","current"):
        a=cfg[name]
        if set(a)!={"minCount","maxCount","scale","offset"}:
            raise ValueError("ADC校正項目不正")
        lo,hi=a["minCount"],a["maxCount"]
        if type(lo) is not int or type(hi) is not int or not 0<=lo<hi<=4095:
            raise ValueError("ADC count範囲不正")
        scale=scalar(a["scale"],name+".scale")
        offset=scalar(a["offset"],name+".offset")
        if not scale or (name!="current" and scale<0):
            raise ValueError("ADC係数不正")
        for n in (lo,hi):
            f32(f32(n*scale)+offset)
        # 元レポートのチャネル候補と一致することも検査。
        channel=candidate(report["channels"][name])
        if channel["AdcCalibration"]!=a:
            raise ValueError("ADC候補の二重記録不一致")
        output[name]=dict(minCount=lo,maxCount=hi,scale=scale,offset=offset)
    return output


def lqr_candidate(spec,wheels):
    # 物理入力のない校正段階ではNumPy/SciPyを要求しない。
    import numpy as np
    from physical_candidate import DEFAULTS,derive
    from linear_sim import parse_lqr_case,design_lqr
    if set(spec)!={"parameters","measured_mass_kg","mass_tolerance_kg","radius_tolerance_m",
                  "max_position_error_m","evidence"}:
        raise ValueError("物理入力項目が不一致")
    p=spec["parameters"]
    if not isinstance(p,dict) or set(p)!=set(DEFAULTS):
        raise ValueError("既存物理モデルの全パラメータを明示（既定値による補完なし）")
    ev=evidence(spec["evidence"])
    mass=number(spec["measured_mass_kg"],"measured_mass_kg")
    mt=number(spec["mass_tolerance_kg"],"mass_tolerance_kg")
    rt=number(spec["radius_tolerance_m"],"radius_tolerance_m")
    if mass<=0 or mt<=0 or rt<=0:
        raise ValueError("実測質量・許容差は正値")
    params,model,info=derive(p)
    if abs(info["total_mass"]-mass)>mt:
        raise ValueError("総質量とモデル質量の不一致")
    if any(abs(params["radius"]-w["wheelRadiusM"])>rt for w in wheels):
        raise ValueError("対称物理モデル半径と左右実測候補の不一致")
    design=design_lqr(parse_lqr_case(model,allow_physical_candidate=True))
    gain=[[f32(x) for x in row] for row in design.gain]
    rho=float(max(abs(np.linalg.eigvals(np.array(design.a)-np.array(design.b)@np.array(gain)))))
    if not math.isfinite(rho) or rho>=1:
        raise ValueError("float32ゲインで線形閉ループが不安定")
    return dict(gain=gain,equilibrium=[f32(x) for x in model["u_eq"]],
                equilibrium_theta_rad=f32(model["x_eq"][0]),
                equilibrium_pitch_rad=f32(model["x_eq"][4]),
                max_position_error_m=scalar(spec["max_position_error_m"],"max_position_error_m",True),
                verified=False),dict(parameters=params,measured_mass_kg=mass,
                    modeled_mass_kg=info["total_mass"],mass_tolerance_kg=mt,radius_tolerance_m=rt,
                    evidence=ev,pole_radius_float32_gain=rho,dare_residual=design.residual,
                    state_order=model["state_order"],input_order=model["input_order"],
                    note="固定脚長・左右対称・前後重心オフセット0の候補。遅延・飽和・実機安定性の証明ではない。")


def assemble(six,torque,six_hash,*,adc=None,physical=None):
    six=candidate(six);torque=candidate(torque)
    if six.get("schema")!=1 or torque.get("schema")!=1 or torque.get("axis_order")!=list(AXES):
        raise ValueError("校正schema/軸順不一致")
    if torque["input_sha256"]["calibration_report"]!=six_hash:
        raise ValueError("トルク候補と元6軸レポートのSHA256不一致")
    # #200の元測定を再計算し、表示用の係数だけ書き換えた候補を拒否する。
    measurements={}
    for name in WHEELS:
        w=torque["wheels"][name]
        measurements[name]={k:w[k] for k in ("conditions","max_error_nm")}
        for group in ("fit","validation"):
            measurements[name][group]=[{k:r[k] for k in ("command_raw","wheel_torque_nm","evidence")} for r in w[group]]
    reproduced=derive_conversion(six,measurements)
    for key in ("MotorCommandConfig_candidate","wheels"):
        if reproduced[key]!=torque[key]:
            raise ValueError("トルク換算候補の再計算不一致: "+key)
    legs=candidate(six["leg_calibration"])["legs"]
    wheels=candidate(six["wheel_calibration"])["wheels"]
    leg_cfg=[];wheel_cfg=[];continuity=[]
    for side in ("left","right"):
        m=legs[side]
        out={k:m[k] for k in LEG_FIELDS}
        for k in ("motorZeroRad","jointOffsetRad"):
            out[k]=[scalar(x,k) for x in pair(out[k],k)]
        out["direction"]=[sign(x) for x in pair(out["direction"],"direction")]
        for k in ("drivingTeeth","drivenTeeth"):
            out[k]=scalar(out[k],k,True)
        out["calibrated"]=False
        leg_cfg.append(dict(motor=out,model="CadSixbarCandidate"))
    for name in WHEELS:
        w=wheels[name]
        o=candidate(w["odometry"])
        wheel_cfg.append(dict(wheelRadiusM=scalar(o["wheelRadiusM"],"wheelRadiusM",True),
            motorRevsPerWheelRev=scalar(o["motorRevsPerWheelRev"],"motorRevsPerWheelRev",True),
            direction=sign(o["direction"]),verified=False))
        gap=candidate(w["continuity"])["maxCaptureGapUs"]
        rpm=number(w["max_rotor_rpm"],"max_rotor_rpm")
        # 元の車輪校正器と同じ十進演算。半周ちょうどは拒否する。
        # 単位は RPM * us、0.5 rev の境界は30,000,000。
        if (type(gap) is not int or not 1<=gap<=20000 or not 0<rpm<=32767
                or Decimal(str(rpm))*Decimal(gap)>=Decimal(30_000_000)):
            raise ValueError("車輪連続性の半周条件不成立")
        continuity.append(dict(maxCaptureGapUs=gap,verified=False))
    converter=reproduced["MotorCommandConfig_candidate"]
    controller={}
    model=None
    if physical is not None:
        controller["lqr"],model=lqr_candidate(physical,wheel_cfg)
    pending=["drive.estimator.legs: 実機幾何・原点・再起動認定",
             "drive.estimator.jointRanges: 機構範囲・干渉・停止余裕",
             "drive.converter: 6軸の安全上限・実機換算認定",
             "drive.controller: 脚PD・Yaw PI・車輪上限・ばね・実機ゲイン認定",
             "drive.arm / motors / application / imu / usbHost / usbBoard / watchdog: 起動・通信・安全設定",
             "実機非ゼロ駆動経路と独立機構安全判定",
             "F303: 保護閾値・電源状態機械・実機校正認定"]
    if model is None:pending.append("drive.controller.lqr: 実測物理入力とゲイン算出")
    if adc is None:pending.append("F303.monitor: ADC校正入力")
    return dict(schema=1,verified=False,production_ready=False,axis_order=list(AXES),
                F446RuntimeConfig_candidate=dict(drive=dict(estimator=dict(legs=leg_cfg,wheels=wheel_cfg),
                    converter=converter,controller=controller),motors=dict(wheelContinuity=continuity)),
                PowerMonitorConfig_candidate=None if adc is None else adc_config(adc),
                model=model,pending=pending,
                note="部分候補。未設定項目は既定の実機値で補完しない。製品FW・認定・駆動許可に自動反映しない。")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("six_axis_report",type=Path)
    parser.add_argument("motor_conversion_report",type=Path)
    parser.add_argument("--adc-report",type=Path)
    parser.add_argument("--physical-input",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    try:
        six,six_hash=read(args.six_axis_report)
        torque,torque_hash=read(args.motor_conversion_report)
        adc,adc_hash=read(args.adc_report) if args.adc_report else (None,None)
        physical,physical_hash=read(args.physical_input) if args.physical_input else (None,None)
        result=assemble(six,torque,six_hash,adc=adc,physical=physical)
        result["input_sha256"]=dict(six_axis_report=six_hash,motor_conversion_report=torque_hash,
                                    adc_report=adc_hash,physical_input=physical_hash)
        payload=json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+"\n"
        with args.output.open("x",encoding="utf-8") as dest:dest.write(payload)
    except (ValueError,KeyError,TypeError,AttributeError,ArithmeticError,OSError,ImportError) as exc:
        parser.exit(1,f"統合候補生成失敗: {exc}\n")
    print("PASS 設定候補を統合。実機採用・駆動許可ではない。")


if __name__=="__main__":
    main()
