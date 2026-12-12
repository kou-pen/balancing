/* 可変脚長の対称六節リンク候補。実機との接続・実機認定は行わない。 */
(function(root){
"use strict";
const DT=.002, G=9.80665, clip=(x,l)=>Math.max(-l,Math.min(l,x));
function solve3(M,b){
  // 部分ピボット。非正則・非有限は計算を止め、姿勢を捏造しない。
  const a=M.map((row,i)=>[...row,b[i]]);
  for(let i=0;i<3;i++){
    let p=i; for(let j=i+1;j<3;j++)if(Math.abs(a[j][i])>Math.abs(a[p][i]))p=j;
    [a[i],a[p]]=[a[p],a[i]];
    if(!Number.isFinite(a[i][i])||Math.abs(a[i][i])<1e-12)throw Error("質量行列が特異");
    const d=a[i][i];for(let k=i;k<4;k++)a[i][k]/=d;
    for(let j=0;j<3;j++)if(j!==i){const f=a[j][i];for(let k=i;k<4;k++)a[j][k]-=f*a[i][k];}
  }
  return a.map(row=>row[3]);
}
// 全点は cosδ=L/.440 と sinδ の線形結合。微分にも同じ式を適用する。
function geometryBasis(c,z){
  const u=[z,-c],v=[-z,-c],scale=(a,k)=>a.map(x=>x*k),add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>add(a,scale(b,-1));
  const A=[0,0],B=scale(v,.120),D=scale(u,.120),C=add(B,D),E=sub(D,scale(v,.100)),G=scale(u,.220),F=sub(G,scale(v,.100)),W=add(G,scale(v,.220));
  const rot=(x,y)=>[z*x+c*y,-c*x+z*y];
  const centers=[rot(.070685,-.004214),sub(C,scale(v,.110328)),add(E,scale(u,.050)),scale(v,.036827),add(B,scale(u,.060)),sub(W,scale(v,.154177))];
  const sa=rot(.0095506,-.0541644),sb=sub(W,scale(v,.168));
  return {points:{A,B,C,D,E,F,G,W},spring_points:[sa,sb],
    offsets:[...centers.map(a=>sub(a,W)),scale(W,-.5),sub(scale(add(sa,sb),.5),W),[0,0],scale(W,-1)]};
}
function geometry(length){
  const c=length/.440;return geometryBasis(c,Math.sqrt(1-c*c));
}
function shape(motion){
  const L=motion.length, c=L/.440,z=Math.sqrt(1-c*c),cd=motion.velocity/.440,cdd=motion.acceleration/.440;
  const zd=-c*cd/z,zdd=-cd*cd/(z*z*z)-c*cdd/z;
  return {pos:geometryBasis(c,z).offsets,vel:geometryBasis(cd,zd).offsets,acc:geometryBasis(cdd,zdd).offsets,
    deltaDD:-cdd/z-c*cd*cd/(z*z*z)};
}
function dynamics(data,s,u,force=0,motion=null){
  const p=data.parameters,r=p.radius, h=p.body_height, t=s[0], w=s[1], ph=s[4], v=s[5];
  const M=Array.from({length:3},()=>[0,0,0]), rhs=[u[1],u[0]/r,u[1]];
  const terms=data.info.mass_terms, sh=motion?shape(motion):null;
  // q=[θ,x_b,φ]、車輪地面位置=x_b-rθ。各質点のJとJdot*qdotを
  // 現在角度で再計算し、重力と遠心項を含む非線形運動方程式を解く。
  terms.forEach(([m,px,py,j],i)=>{
    if(sh)[px,py]=sh.pos[i];
    const body=i===terms.length-1, ct=Math.cos(t),st=Math.sin(t),x=ct*px-st*py,y=st*px+ct*py;
    const [vx,vy]=sh?sh.vel[i]:[0,0], [ax,ay]=sh?sh.acc[i]:[0,0];
    // R(θ)(p̈+2θ̇ S ṗ) が伸縮による加速度。固定長では従来式に戻る。
    const lx=ct*(ax-2*w*vy)-st*(ay+2*w*vx),ly=st*(ax-2*w*vy)+ct*(ay+2*w*vx);
    const hx=body?h*Math.cos(ph):0, hy=body?-h*Math.sin(ph):0;
    const Jx=[-r-y,1,hx], Jy=[x,0,hy];
    const cx=lx-x*w*w-(body?h*Math.sin(ph)*v*v:0);
    const cy=ly-y*w*w-(body?h*Math.cos(ph)*v*v:0);
    for(let k=0;k<3;k++){
      rhs[k]-=m*(Jx[k]*cx+Jy[k]*(cy+G));
      if(body)rhs[k]+=Jx[k]*force; // 外力は車体重心に前後方向
      for(let l=0;l<3;l++)M[k][l]+=m*(Jx[k]*Jx[l]+Jy[k]*Jy[l]);
    }
    M[0][0]+=j;
    // leg1/3/5 は θ+δ、leg2/4/6 は θ−δ。個別リンクの角加速度の反作用。
    if(sh&&i<6)rhs[0]-=j*[1,-1,1,-1,1,-1][i]*sh.deltaDD;
  });
  M[2][2]+=p.body_inertia;
  const spin=[-1,1/r,0];for(let k=0;k<3;k++)for(let l=0;l<3;l++)M[k][l]+=2*p.wheel_inertia*spin[k]*spin[l];
  const a=solve3(M,rhs);return [s[1],a[0],s[3],a[1],s[5],a[2]];
}
function actuatorDemand(data,s,u,force,motion){
  // 既存の3自由度モデルに課した脚長軌道の拘束反力を、仮想仕事で逆算する。
  // Q_Lは左右合計。実モータの位置制御や飽和を動力学へ戻す計算ではない。
  const {length:L,velocity:Ld,acceleration:Ldd}=motion;
  if(![L,Ld,Ldd,force,...s,...u].every(Number.isFinite)||L<.2||L>.4)
    throw Error("逆動力学の入力が範囲外");
  const p=data.parameters, t=s[0],w=s[1],ph=s[4],v=s[5],r=p.radius,h=p.body_height;
  const deriv=dynamics(data,s,u,force,motion), sh=shape(motion);
  // 速度1 m/sの幾何微分は、実際の伸縮速度が0でも dP/dL を取得できる。
  const jac=shape({length:L,velocity:1,acceleration:0}).vel;
  const ct=Math.cos(t),st=Math.sin(t), rot=(x,y)=>[ct*x-st*y,st*x+ct*y];
  const delta=Math.acos(L/.440), deltaL=-1/(.440*Math.sin(delta));
  let gross=0;
  data.info.mass_terms.forEach(([m,, ,j],i)=>{
    const body=i===data.info.mass_terms.length-1, [x,y]=rot(...sh.pos[i]);
    const [vx,vy]=sh.vel[i], [ax,ay]=sh.acc[i];
    const [lx,ly]=rot(ax-2*w*vy,ay+2*w*vx);
    const [jx,jy]=rot(...jac[i]);
    // 既存の非線形運動方程式と同じ絶対加速度に、脚長の位置ヤコビアンを掛ける。
    const aX=(-r-y)*deriv[1]+deriv[3]+(body?h*Math.cos(ph)*deriv[5]-h*Math.sin(ph)*v*v:0)+lx-x*w*w;
    const aY=x*deriv[1]+(body?-h*Math.sin(ph)*deriv[5]-h*Math.cos(ph)*v*v:0)+ly-y*w*w;
    gross+=m*(jx*aX+jy*(aY+G))-(body?jx*force:0);
    if(i<6){
      const sign=i%2===0?1:-1;
      gross+=j*sign*deltaL*(deriv[1]+sign*sh.deltaDD);
    }
  });
  // CAD穴中心の距離と dℓ/dL。ばねは左右同一、摩擦・ヒステリシスなし。
  // 作用範囲外を0 Nで置き換えると実装不能な姿勢を隠すため、補償後はnullにする。
  const x=.220-.0095506,y=.0541644,c=Math.cos(2*delta),z=Math.sin(2*delta);
  const ell=Math.hypot(x+.052*c,y-.052*z);
  const compression=(p.spring_max_length-ell)/p.spring_stroke;
  const dell=(-.104*(x*z+y*c)/ell)*deltaL;
  const spring=p.spring_force===0?0:
    compression>=0&&compression<=1?2*p.spring_force*(1+p.spring_progression*compression)*dell:null;
  // L=.440 cosδ、α=θ+Pitch=(qA+qB)/2。片脚のJ^T[F,T]で関節出力を求める。
  // 16:24は設計上の歯数。RS06出力軸基準の理想チェーン比のみ適用し、
  // 内部減速比を再適用しない。実際のエンコーダ符号・原点・効率は未認定。
  const ratio=16/24,d=.220*Math.sin(delta), hip=u[1]/2, alpha=s[0]+s[4];
  const jointRates=[w+v+deltaL*Ld,w+v-deltaL*Ld];
  const jointAngles=[alpha+delta,alpha-delta];
  const map=F=>[-d*F/2+hip/2,d*F/2+hip/2];
  const bare=map(gross), net=spring===null?null:map(gross-spring);
  return {
    grossLengthForceN:gross,springLengthForceN:spring,
    netLengthForceN:spring===null?null:gross-spring,
    springLengthM:ell,
    idealChainRatio:ratio,
    legAxes:jointRates.map((rate,i)=>({
      jointAngleRad:jointAngles[i],jointSpeedRadS:rate,
      jointTorqueNm:net===null?null:net[i],
      idealMotorSpeedRadS:rate/ratio,
      idealMotorTorqueNm:net===null?null:net[i]*ratio,
      idealWithoutSpringNm:bare[i]*ratio
    })),
    // 仮想車輪座標は伸縮中のleg6相対エンコーダ座標ではない。
    // 実車輪軸トルク・回転数やC620電流と見なさず、左右均等の仮想入力のみ返す。
    virtualWheelEachNm:u[0]/2,physicalVerified:false
  };
}
function rk4(data,s,u,force,lengthAt=null){
  const add=(x,k,f)=>x.map((v,i)=>v+f*k[i]);
  const at=t=>lengthAt?lengthAt(t):null;
  const a=dynamics(data,s,u,force,at(0)),b=dynamics(data,add(s,a,DT/2),u,force,at(DT/2)),
        c=dynamics(data,add(s,b,DT/2),u,force,at(DT/2)),d=dynamics(data,add(s,c,DT),u,force,at(DT));
  return s.map((v,i)=>v+DT*(a[i]+2*b[i]+2*c[i]+d[i])/6);
}
// 5次軌道で端点速度・加速度を0にする。移動中の新目標は現在区間の
// 完了後に反映し、脚長・速度を不連続に変更しない。
function profile(from,to,t,duration){
  if(duration===0||t>=duration)return {length:to,velocity:0,acceleration:0};
  const x=Math.max(0,t/duration),d=to-from;
  // 丸めによる端点からの微小なはみ出しも抑える。
  return {length:Math.max(Math.min(from,to),Math.min(Math.max(from,to),from+d*x*x*x*(10+x*(-15+6*x)))),

    velocity:d*30*x*x*(1-x)*(1-x)/duration,
    acceleration:d*60*x*(1-x)*(1-2*x)/(duration*duration)};
}
function gainAt(schedule,length){
  const xs=schedule.validation_lengths_mm,vs=schedule.reference_values,L=length*1000;
  const z=Math.max(0,Math.min(xs.length-1,(L-xs[0])/(xs[1]-xs[0]))),i=Math.min(xs.length-2,Math.floor(z)),f=z-i;
  const v=vs[i].map((x,k)=>x+(vs[i+1][k]-x)*f);
  return {gain:[v.slice(0,6),v.slice(6,12)],eq:v[12]};
}
class Simulation{
  constructor(data,schedule=null){this.data=data;this.schedule=schedule;this.reset();}
  setLength(target){
    if(!this.schedule||!Number.isFinite(target)||target<.2||target>.4)return false;
    this.targetLength=target;return true;
  }
  lengthAt(offset=0){
    return profile(this.segment.from,this.segment.to,this.segment.elapsed+offset,this.segment.duration);
  }
  get geometry(){return geometry(this.length);}
  get actuatorDemand(){return actuatorDemand(this.data,this.s,this.applied,this.pushTicks>0?this.force:0,this.lengthAt());}
  get equilibrium(){return this.schedule?gainAt(this.schedule,this.length).eq:this.data.model.x_eq[0];}
  beginLength(){
    if(this.segment.elapsed>=this.segment.duration&&Math.abs(this.targetLength-this.length)>1e-9){
      const d=Math.abs(this.targetLength-this.length);
      // 仮想伸縮アクチュエータの速度上限80mm/s、加速度上限0.4m/s²。
      const duration=Math.ceil(Math.max(.25,1.875*d/.08,Math.sqrt(5.78*d/.4))/DT)*DT;
      this.segment={from:this.length,to:this.targetLength,elapsed:0,duration};
    }
  }
  reset(theta=3,pitch=3){
    this.length=this.data.parameters.length;this.targetLength=this.length;this.segment={from:this.length,to:this.length,elapsed:0,duration:0};
    this.s=[...this.data.model.x_eq];this.s[0]+=theta*Math.PI/180;this.s[4]+=pitch*Math.PI/180;
    this.tick=0;this.ref=this.s[2];this.held=[0,0];this.applied=[0,0];this.fallen=false;this.saturated=false;this.force=0;this.pushTicks=0;
    this.queues=this.data.model.delay_ticks.map(n=>Array(n).fill(0));
  }
  push(n){this.force=n;this.pushTicks=100;}
  step(speed=0,control=true){
    if(this.fallen)return;
    this.beginLength();
    const d=this.data, s=this.s, ref=[...d.model.x_eq];
    const design=this.schedule?gainAt(this.schedule,this.length):{gain:d.K_unverified_candidate,eq:ref[0]};
    ref[0]=design.eq;
    // 速度の積分を観測位置の±0.10mに制限し、飽和後の基準暴走を防ぐ。
    this.ref=Math.max(s[2]-.1,Math.min(s[2]+.1,this.ref+speed*DT));
    ref[2]=this.ref;ref[3]=speed;
    const req=design.gain.map(row=>control?-row.reduce((sum,k,i)=>sum+k*(s[i]-ref[i]),0):0);
    this.saturated=req.some((x,i)=>Math.abs(x)>d.model.torque_limits[i]);
    // 車輪500Hz、仮想股関節250Hz、整数tick遅延は既存設計モデルと同じ。
    for(let i=0;i<2;i++){
      if(i===0||this.tick%2===0)this.held[i]=clip(req[i],d.model.torque_limits[i]);
      this.queues[i].push(this.held[i]);this.applied[i]=this.queues[i].shift();
    }
    this.s=rk4(d,s,this.applied,this.pushTicks>0?this.force:0,this.schedule?t=>this.lengthAt(t):null);
    this.segment.elapsed=Math.min(this.segment.duration,this.segment.elapsed+DT);
    this.length=this.lengthAt().length;
    if(this.pushTicks>0)this.pushTicks--;
    this.tick++;
    // 接地衝突モデルはない。大角度になった時点で停止して明示表示。
    this.fallen=!this.s.every(Number.isFinite)||Math.abs(this.s[0]-this.equilibrium)>Math.PI/6||Math.abs(this.s[4])>Math.PI/6;
  }
}
const api={DT,dynamics,rk4,Simulation,geometry,profile,gainAt,actuatorDemand};
if(typeof module!=="undefined"&&module.exports)module.exports=api;else root.BalanceRealtime=api;
})(typeof globalThis!=="undefined"?globalThis:this);