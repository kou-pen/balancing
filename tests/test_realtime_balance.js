/* Node.js用: Pythonから渡した未認定CAD候補を、ブラウザと同じJSで検証。
   入力JSONは tools/physical_candidate.calculate の結果の配列。実機検証ではない。 */
function runRealtimeTests(api,models){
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
  return report;
}
if(typeof module!=="undefined"&&module.exports){
  module.exports=runRealtimeTests;
  if(require.main===module){
    const fs=require("node:fs");
    const models=JSON.parse(fs.readFileSync(0,"utf8"));
    console.log(JSON.stringify(runRealtimeTests(require("../tools/realtime_balance.js"),models)));
  }
}
