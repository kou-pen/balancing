/* Node.js用: Pythonから渡した未認定CAD候補を、ブラウザと同じJSで検証。
   入力JSONは tools/physical_candidate.calculate の結果の配列。実機検証ではない。 */
function runRealtimeTests(api,models,schedule=null){
  const check=(ok,why)=>{if(!ok)throw Error(why);};
  const maxabs=a=>Math.max(...a.map(Math.abs));
  const report=[];
  for(const d of models){
    const eq=d.model.x_eq, zero=[0,0], eps=1e-6;
    check(maxabs(api.dynamics(d,eq,zero))<1e-8,"平衡点に加速度が残る");
    // 線形化の一致は座標符号・質量配分・重力項を取り違えないための回帰条件。
    let error=0;
    for(let i=0;i<8;i++){
      const lo=[...eq],hi=[...eq],ul=[0,0],uh=[0,0];
      if(i<6){lo[i]-=eps;hi[i]+=eps;}else{ul[i-6]-=eps;uh[i-6]+=eps;}
      const a=api.dynamics(d,lo,ul),b=api.dynamics(d,hi,uh);
      for(let j=0;j<6;j++){const expected=i<6?d.model.A[j][i]:d.model.B[j][i-6];error=Math.max(error,Math.abs((b[j]-a[j])/(2*eps)-expected));}
    }
    check(error<1e-5,"A/Bの有限差分が不一致: "+error);
    const sim=new api.Simulation(d);
    for(let i=0;i<3000;i++)sim.step();
    check(!sim.fallen&&maxabs(sim.s.map((v,i)=>v-eq[i]))<.01,"初期偏差から復帰しない");
    sim.reset();
    for(let i=0;i<5000;i++){if(i===2000)sim.push(15);sim.step(i>=1000&&i<3500?.3:0);}
    check(!sim.fallen&&Math.abs(sim.s[2]-1.5)<.1&&Math.abs(sim.s[3])<.02,"前進・外力・停止の回帰");
    const pos=sim.s[2];
    sim.reset();
    for(let i=0;i<3000;i++)sim.step(0,false);
    check(sim.fallen&&sim.tick<3000,"無制御での範囲外停止");
    const fallenState=JSON.stringify(sim.s);sim.step();check(JSON.stringify(sim.s)===fallenState,"範囲外で計算が継続");
    sim.reset();check(!sim.fallen&&sim.tick===0&&sim.pushTicks===0,"リセット");
    // 先頭遅延tickに旧非ゼロ値を適用しない。
    sim.step();for(let i=0;i<2;i++)if(d.model.delay_ticks[i]>0)check(sim.applied[i]===0,"初期遅延");
    report.push({length:d.parameters.length,linearization_error:error,final_position:pos});
  }
  // 静止時の必要軸力は位置エネルギーの長さ微分と一致する。
  // 同じ式をコピーせず、CAD座標の中心差分で独立に検査する。
  const d=models[1], L=d.parameters.length, eq=d.model.x_eq;
  const motion={length:L,velocity:0,acceleration:0};
  const potential=l=>d.info.mass_terms.reduce((sum,[m],i)=>{
    const [x,y]=api.geometry(l).offsets[i];
    return sum+m*9.80665*(Math.sin(eq[0])*x+Math.cos(eq[0])*y);
  },0);
  const eps=1e-6;
  const expected=(potential(L+eps)-potential(L-eps))/(2*eps)/2;
  const noSpring=api.motorDemand(d,eq,[0,0],motion,0,{spring:false});
  check(Math.abs(noSpring.requiredForce-expected)<1e-5,"軸力の位置エネルギー微分");
  const m=api.motorDemand(d,eq,[2,4],motion,0,{spring:false,legRatio:1.5,wheelRatio:19.2,wheelTorquePerAmp:.5});
  check(m.axes.length===6&&m.axes.every(a=>Number.isFinite(a.motorTorque)),"6軸トルク");
  check(Math.abs(m.axes[0].jointTorque+m.axes[1].jointTorque-2)<1e-10,"仮想脚トルク配分");
  check(Math.abs(m.axes[0].motorTorque*1.5-m.axes[0].jointTorque)<1e-10,"減速比");
  check(Math.abs(m.axes[4].rotorTorque*19.2-1)<1e-10&&m.axes[4].current===2,"車輪ロータ/電流換算");
  const withSpring=api.motorDemand(d,eq,[0,0],motion,0,{spring:true});
  check(withSpring.springOK&&Math.abs(withSpring.motorForce+withSpring.springSupport-withSpring.requiredForce)<1e-10,"ばね二重計上なし");
  const moving=api.motorDemand(d,eq,[0,0],{length:L,velocity:.04,acceleration:.1},0,{spring:false});
  const power=moving.axes[0].motorTorque*moving.axes[0].motorSpeed+moving.axes[1].motorTorque*moving.axes[1].motorSpeed;
  check(Math.abs(power-moving.motorForce*.04)<1e-9,"理想伝達の仕事率保存");
  report.push({length:L,static_force_each:noSpring.requiredForce,spring_support_each:withSpring.springSupport,rs06_static_with_spring:withSpring.axes.slice(0,2).map(a=>a.motorTorque)});
  if(schedule){
    // 可変長式はLdot=Lddot=0で元の固定長式に戻り、リンク寸法も一致する。
    for(const d of models){
      const L=d.parameters.length, g=api.geometry(L), motion={length:L,velocity:0,acceleration:0};
      for(const [k,v] of Object.entries(d.info.points))check(maxabs(v.map((x,i)=>x-g.points[k][i]))<1e-10,"六節閉路座標");
      d.info.mass_terms.forEach((v,i)=>check(maxabs([v[1]-g.offsets[i][0],v[2]-g.offsets[i][1]])<1e-10,"質点座標"));
      const s=[...d.model.x_eq];s[0]+=.06;s[1]=.2;s[4]=-.04;s[5]=.1;
      const a=api.dynamics(d,s,[.3,-.2],5),b=api.dynamics(d,s,[.3,-.2],5,motion);
      check(maxabs(a.map((x,i)=>x-b[i]))<1e-8,"固定長極限");
    }
    for(const speed of [0,.3,-.3]){
      const sim=new api.Simulation(models[1],schedule);
      let maxPitch=0,maxTheta=0,maxVelocity=0,maxAcceleration=0,minL=1,maxL=0;
      check(!sim.setLength(.19)&&!sim.setLength(.41)&&!sim.setLength(NaN),"範囲外目標");
      for(let i=0;i<8500;i++){
        // 同一試行内で縮む・伸びる・戻す。途中で外乱も与え、リセットで隠さない。
        if(i===1000)sim.setLength(.2);if(i===3000)sim.setLength(.4);if(i===6000)sim.setLength(.3);if(i===4200)sim.push(15);
        sim.step(i<6500?speed:0);
        const m=sim.lengthAt();
        minL=Math.min(minL,sim.length);maxL=Math.max(maxL,sim.length);
        maxVelocity=Math.max(maxVelocity,Math.abs(m.velocity));maxAcceleration=Math.max(maxAcceleration,Math.abs(m.acceleration));
        maxPitch=Math.max(maxPitch,Math.abs(sim.s[4])*180/Math.PI);maxTheta=Math.max(maxTheta,Math.abs(sim.s[0]-sim.equilibrium)*180/Math.PI);
        check(!sim.fallen&&sim.length>=.2-1e-12&&sim.length<=.4+1e-12,"伸縮中範囲外");
      }
      check(minL<=.20001&&maxL>=.39999&&Math.abs(sim.length-.3)<1e-9,"伸縮完了");
      check(maxVelocity<=.080001&&maxAcceleration<=.400001,"伸縮速度/加速度");
      check(Math.abs(sim.s[3])<.02&&Math.abs(sim.s[4])<.01,"伸縮後停止");
      report.push({speed,minL,maxL,maxPitch,maxTheta,maxVelocity,maxAcceleration});
    }
    // 移動中の新目標は現在区間完了後に処理する。変位を飛ばさない。
    const sim=new api.Simulation(models[1],schedule);sim.setLength(.4);
    for(let i=0;i<100;i++)sim.step();
    const before=sim.length;sim.setLength(.2);sim.step();
    check(sim.length>=before&&sim.length-before<=.08*api.DT+1e-10,"途中目標の不連続");
    for(let i=0;i<4500;i++)sim.step();
    check(!sim.fallen&&Math.abs(sim.length-.2)<1e-9,"途中目標が反映されない");
  }
  return report;
}
if(typeof module!=="undefined"&&module.exports){
  module.exports=runRealtimeTests;
  if(require.main===module){
    const fs=require("node:fs");
    const models=JSON.parse(fs.readFileSync(0,"utf8"));
    const [cases,schedule]=Array.isArray(models[0])?models:[models,null];
    console.log(JSON.stringify(runRealtimeTests(require("../tools/realtime_balance.js"),cases,schedule)));
  }
}