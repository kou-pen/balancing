/* 人工質量fixtureによる逆動力学・伝達比の回帰。実機認定ではない。 */
function testDemand(api){
  const check=(c,m)=>{if(!c)throw Error(m);}, near=(a,b,m)=>check(Math.abs(a-b)<1e-8,m+": "+a+" != "+b);
  // 人工fixture: 腰軸のみに10kg。鉛直姿勢では伸縮に m(g+Ldd) が必要。
  // CAD質量や実機値をこのテストから決めない。
  const data={parameters:{radius:.05,body_height:0,body_inertia:.22,wheel_inertia:.00023,
    spring_force:0,spring_max_length:.263,spring_stroke:.1,spring_progression:.27},
    info:{mass_terms:Array.from({length:10},(_,i)=>[i===9?10:0,0,0,0])}};
  const s=[0,0,0,0,0,0];
  let count=0;
  for(const length of [.2,.3,.4])for(const velocity of [-.08,0,.08])for(const acceleration of [-.4,0,.4]){
    const motion={length,velocity,acceleration};
    const a=api.actuatorDemand(data,s,[0,0],0,motion);
    near(a.grossLengthForceN,10*(9.80665+acceleration),"鉛直拘束反力");
    near(a.springLengthForceN,0,"ばねなし");
    near(a.legAxes[0].idealMotorTorqueNm,-a.legAxes[1].idealMotorTorqueNm,"差動トルク");
    near(a.legAxes[0].idealMotorSpeedRadS,-a.legAxes[1].idealMotorSpeedRadS,"差動速度");
    // 左右対称2脚のチェーン前後で機械仕事率が一致する。
    near(2*a.legAxes.reduce((sum,x)=>sum+x.idealMotorTorqueNm*x.idealMotorSpeedRadS,0),
      a.netLengthForceN*velocity,"仮想仕事/チェーン");
    count++;
  }
  const m={length:.3,velocity:.04,acceleration:0};
  const moving=[.03,.2,0,.1,-.02,.3], u=[2,4], a=api.actuatorDemand(data,moving,u,0,m);
  near(2*a.legAxes.reduce((sum,x)=>sum+x.idealMotorTorqueNm*x.idealMotorSpeedRadS,0),
    a.netLengthForceN*m.velocity+u[1]*(moving[1]+moving[5]),"伸縮と共通回転の仕事");
  near(a.virtualWheelEachNm,1,"車輪合計の仮想配分");
  data.parameters.spring_force=350;
  const b=api.actuatorDemand(data,s,[0,0],0,m);
  const dh=1e-6,ell=L=>{const [A,B]=api.geometry(L).spring_points;return Math.hypot(B[0]-A[0],B[1]-A[1]);};
  near(b.springLengthM,ell(.3),"ばね穴間距離");
  const d=(ell(.3+dh)-ell(.3-dh))/(2*dh);
  check(Math.abs(b.springLengthForceN-2*350*(1+.27*(.263-ell(.3))/.1)*d)<1e-5,"ばね解析微分");
  data.parameters.spring_max_length=.01;
  const invalid=api.actuatorDemand(data,s,[0,0],0,m);
  check(invalid.netLengthForceN===null&&invalid.legAxes.every(x=>x.idealMotorTorqueNm===null),"ばねストローク外の誤表示");
  let rejected=false;try{api.actuatorDemand(data,s,[0,0],0,{...m,length:.5});}catch(e){rejected=true;}
  check(rejected,"幾何範囲外の拒否");
  return {fixtureCases:count,additionalChecks:"combined work, spring derivative/stroke, invalid geometry"};
}
if(typeof module!=="undefined"&&module.exports){module.exports=testDemand;if(require.main===module)console.log(JSON.stringify(testDemand(require("../tools/realtime_balance.js"))));}
