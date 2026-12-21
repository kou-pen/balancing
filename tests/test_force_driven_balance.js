/* 未認定CAD候補の4自由度モデル。実機の許容トルクを決定する試験ではない。 */
function runForceDrivenTests(api,models,schedule){
  const check=(c,m)=>{if(!c)throw Error(m);},near=(a,b,e,m)=>check(Math.abs(a-b)<e,m+": "+a+" != "+b);
  const d=models[1], cfg={legRatio:1.5,motorLimit:12,spring:true}, results=[];
  // 3自由度の既知軌道から逆算した一般化力を再入力すると、指定加速度へ戻る。
  // 異なる脚長、速度、Pitch、入力で結合項を含むことを確かめる。
  for(const L of [.21,.3,.39])for(const Ld of [-.08,0,.08])for(const Ldd of [-.4,0,.4]){
    const s=[.04,.15,.03,.1,-.02,.2,L,Ld],u=[1.2,-.7],inv={};
    const expected=api.dynamics(d,s,u,7,{length:L,velocity:Ld,acceleration:Ldd},inv);
    const actual=api.axialForward(d,s,u,inv.axialForceTotal,7);
    expected.forEach((v,i)=>near(actual[i],v,1e-8,"前進/逆動力学一致"));
    near(actual[7],Ldd,1e-8,"伸縮加速度");
    const demand=api.motorDemand(d,s,u,{length:L,velocity:Ld,acceleration:Ldd},7,cfg);
    check(demand.springOK,"候補ばね範囲");
    const fromJoint=api.jointForward(d,s,[u[0],demand.axes[0].motorTorque,demand.axes[1].motorTorque],cfg,7);
    actual.forEach((v,i)=>near(fromJoint[i],v,1e-8,"軸トルクから一般化力への復元"));
  }
  for(const spring of [false,true])for(const cap of [12,3]){
    const sim=new api.ForceDrivenSimulation(d,schedule,{...cfg,spring,motorLimit:cap});
    sim.reset(3,3);let peak=0,maxerr=0,sats=0;
    for(let i=0;i<6500&&!sim.fallen;i++){
      if(i===1000)sim.setLength(.22);if(i===3000)sim.setLength(.38);if(i===4500)sim.setLength(.3);if(i===4200)sim.push(15);
      sim.step(i<5000?.3:0);
      peak=Math.max(peak,...sim.appliedMotor.slice(1).map(Math.abs));
      maxerr=Math.max(maxerr,Math.abs(sim.length-sim.referenceAt().length));sats+=+sim.motorSaturated;
      check(peak<=cap+1e-12,"適用トルク上限");
      if(i<d.model.delay_ticks[1])check(sim.appliedMotor.slice(1).every(x=>x===0),"軸指令初期遅延");
    }
    if(cap===12){
      check(!sim.fallen&&sim.tick===6500&&maxerr<.005&&Math.abs(sim.length-.3)<.001,"十分な候補出力で伸縮追従");
    }else{
      check(sim.fallen&&sats>0&&maxerr>.05,"低出力では理想脚長を維持できない");
      const stopped=JSON.stringify(sim.s);sim.step();check(JSON.stringify(sim.s)===stopped,"範囲外後の停止");
    }
    results.push({spring,cap,ticks:sim.tick,fallen:sim.fallen,peak,maxerr,sats,finalLength:sim.length,reason:sim.failure});
  }
  const disabled=new api.ForceDrivenSimulation(d,schedule,{...cfg,spring:false});
  disabled.reset(0,0);disabled.step(0,false);
  check(disabled.requestedMotor.every(x=>x===0)&&disabled.appliedMotor.every(x=>x===0),"制御OFFで能動出力なし");
  return results;
}
if(typeof module!=="undefined"&&module.exports){
  module.exports=runForceDrivenTests;
  if(require.main===module){const [m,s]=JSON.parse(require("node:fs").readFileSync(0,"utf8"));console.log(JSON.stringify(runForceDrivenTests(require("../tools/realtime_balance.js"),m,s)));}
}
