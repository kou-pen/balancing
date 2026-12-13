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
function dynamics(data,s,u,force=0,motion=null,demand=null){
  const p=data.parameters,r=p.radius, h=p.body_height, t=s[0], w=s[1], ph=s[4], v=s[5];
  const M=Array.from({length:3},()=>[0,0,0]), rhs=[u[1],u[0]/r,u[1]];
  const terms=data.info.mass_terms, sh=motion?shape(motion):null;
  // Lは従来どおり既知軌道。第4行の逆動力学からその軌道に必要な力を求める。
  // Lの運動方程式を積分するわけではなく、モータ飽和で軌道は変化しない。
  const dL=demand?shape({length:motion?motion.length:p.length,velocity:1,acceleration:0}).vel:null;
  const row=[0,0,0];let lengthBias=0;
  const deltaL=demand?-1/Math.sqrt(.440**2-(motion?motion.length:p.length)**2):0;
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
    if(demand){
      const [lx0,ly0]=dL[i], JLx=ct*lx0-st*ly0,JLy=st*lx0+ct*ly0;
      for(let k=0;k<3;k++)row[k]+=m*(JLx*Jx[k]+JLy*Jy[k]);
      lengthBias+=m*(JLx*cx+JLy*(cy+G))-(body?JLx*force:0);
      if(i<6){
        const k=[1,-1,1,-1,1,-1][i]*deltaL;
        row[0]+=j*k;
        lengthBias+=j*k*[1,-1,1,-1,1,-1][i]*(sh?sh.deltaDD:0);
      }
    }
    M[0][0]+=j;
    // leg1/3/5 は θ+δ、leg2/4/6 は θ−δ。個別リンクの角加速度の反作用。
    if(sh&&i<6)rhs[0]-=j*[1,-1,1,-1,1,-1][i]*sh.deltaDD;
  });
  M[2][2]+=p.body_inertia;
  const spin=[-1,1/r,0];for(let k=0;k<3;k++)for(let l=0;l<3;l++)M[k][l]+=2*p.wheel_inertia*spin[k]*spin[l];
  const a=solve3(M,rhs);
  if(demand)demand.axialForceTotal=lengthBias+row.reduce((sum,v,k)=>sum+v*a[k],0);
  return [s[1],a[0],s[3],a[1],s[5],a[2]];
}
// 既存C++ LegKinematics::virtualToJointTorque / MotorCommandと同じ
// 理想伝達比・仮想仕事の符号。左右対称、実機の符号/原点/効率は未設定。
function motorDemand(data,s,u,motion,force=0,config={}){
  const L=motion.length, d=Math.acos(L/.440), dl=.220*Math.sin(d);
  const {legRatio=24/16,wheelRatio=null,wheelTorquePerAmp=null,spring=true}=config;
  if(!Number.isFinite(legRatio)||legRatio<=0||
    (wheelRatio!==null&&(!Number.isFinite(wheelRatio)||wheelRatio<=0))||
    (wheelTorquePerAmp!==null&&(!Number.isFinite(wheelTorquePerAmp)||wheelTorquePerAmp<=0)))throw Error("伝達比・換算係数が不正");
  const inverse={};dynamics(data,s,u,force,motion,inverse);
  const p=data.parameters, x=.220-.0095506,y=.0541644,c=Math.cos(2*d),z=Math.sin(2*d);
  const ell=Math.hypot(x+.052*c,y-.052*z), comp=(p.spring_max_length-ell)/p.spring_stroke;
  const springOK=!spring||(comp>=0&&comp<=1);
  const springSupport=spring?springOK?p.spring_force*(1+p.spring_progression*comp)*(.104*(x*z+y*c)/ell)/(.440*Math.sin(d)):null:0;
  const requiredForce=inverse.axialForceTotal/2;
  const motorForce=springOK?requiredForce-springSupport:null;
  const joint=motorForce===null?null:[u[1]/4-dl*motorForce,u[1]/4+dl*motorForce];
  const deltaRate=-motion.velocity/(.440*Math.sin(d));
  const rates=[s[1]+s[5]+deltaRate,s[1]+s[5]-deltaRate];
  const wheelOutput=u[0]/2;
  return {requiredForce,springSupport,motorForce,springOK,springLength:ell,
    axes:[...rates.map((v,i)=>({name:"左脚"+["A","B"][i],jointTorque:joint?.[i]??null,motorTorque:joint?joint[i]/legRatio:null,motorSpeed:v*legRatio})),
          ...rates.map((v,i)=>({name:"右脚"+["A","B"][i],jointTorque:joint?.[i]??null,motorTorque:joint?joint[i]/legRatio:null,motorSpeed:v*legRatio})),
          ...["左車輪","右車輪"].map(name=>({name,jointTorque:wheelOutput,motorTorque:wheelOutput,
            rotorTorque:wheelRatio===null?null:wheelOutput/wheelRatio,
            motorSpeed:s[3]/p.radius, rotorSpeed:wheelRatio===null?null:s[3]/p.radius*wheelRatio,
            current:wheelTorquePerAmp===null?null:wheelOutput/wheelTorquePerAmp}))]};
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
    this.queues=this.data.model.delay_ticks.map(n=>Array(n).fill(0));this.appliedForce=0;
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
    this.appliedForce=this.pushTicks>0?this.force:0;
    this.s=rk4(d,s,this.applied,this.appliedForce,this.schedule?t=>this.lengthAt(t):null);
    this.segment.elapsed=Math.min(this.segment.duration,this.segment.elapsed+DT);
    this.length=this.lengthAt().length;
    if(this.pushTicks>0)this.pushTicks--;
    this.tick++;
    // 接地衝突モデルはない。大角度になった時点で停止して明示表示。
    this.fallen=!this.s.every(Number.isFinite)||Math.abs(this.s[0]-this.equilibrium)>Math.PI/6||Math.abs(this.s[4])>Math.PI/6;
  }
}

function springSupportEach(data,L,enabled){
  if(!enabled)return 0;
  const p=data.parameters,d=Math.acos(L/.440),x=.220-.0095506,y=.0541644,c=Math.cos(2*d),z=Math.sin(2*d);
  const ell=Math.hypot(x+.052*c,y-.052*z), comp=(p.spring_max_length-ell)/p.spring_stroke;
  if(comp<0||comp>1)throw Error("ばね候補ストローク外");
  return p.spring_force*(1+p.spring_progression*comp)*(.104*(x*z+y*c)/ell)/(.440*Math.sin(d));
}
// 逆動力学のLdd依存は線形。2つの単位加速度でSchur補行列を取り出す。
// 既存の3自由度質量行列を再利用し、Lを強制せず4自由度の前進動力学を得る。
function axialForward(data,state,u,axial,force=0){
  const L=state[6],Ld=state[7];
  if(!state.every(Number.isFinite)||L<.2||L>.4||![...u,axial,force].every(Number.isFinite))throw Error("4自由度モデル範囲外");
  const a={},b={};
  const d0=dynamics(data,state,u,force,{length:L,velocity:Ld,acceleration:0},a);
  const d1=dynamics(data,state,u,force,{length:L,velocity:Ld,acceleration:1},b);
  const mass=b.axialForceTotal-a.axialForceTotal;
  if(!Number.isFinite(mass)||mass<=1e-9)throw Error("伸縮方向の有効質量が不正");
  const Ldd=(axial-a.axialForceTotal)/mass;
  return [...d0.map((x,i)=>x+(d1[i]-x)*Ldd),Ld,Ldd];
}
// 左右対称の2軸出力を保持し、RK4各段階で現在のヤコビアンを用いて
// 一般化力へ戻す。車輪は既存仮想座標であり実エンコーダではない。
function jointForward(data,s,command,config,force=0){
  const L=s[6];
  if(!Number.isFinite(L)||L<.2||L>.4)throw Error("脚長が候補範囲外");
  const d=.220*Math.sqrt(1-(L/.440)**2), A=command[1]*config.legRatio,B=command[2]*config.legRatio;
  return axialForward(data,s,[command[0],2*(A+B)],(B-A)/d+2*springSupportEach(data,L,config.spring),force);
}
class ForceDrivenSimulation extends Simulation{
  constructor(data,schedule,config){
    super(data,schedule);
    if(!schedule||!config||!Number.isFinite(config.legRatio)||config.legRatio<=0||
      !Number.isFinite(config.motorLimit)||config.motorLimit<=0||
      typeof config.spring!=="boolean")throw Error("トルク制限候補の設定が不正");
    this.config={...config};
    this.reset();
  }
  reset(theta=3,pitch=3){
    super.reset(theta,pitch);
    this.s.push(this.length,0);
    this.actualAcceleration=0;this.requestedMotor=[0,0,0];this.appliedMotor=[0,0,0];
    this.motorHeld=[0,0,0];this.motorQueues=[this.data.model.delay_ticks[0],...Array(2).fill(this.data.model.delay_ticks[1])].map(n=>Array(n).fill(0));
    this.failure="";this.motorSaturated=false;
  }
  lengthAt(){return {length:this.s[6],velocity:this.s[7],acceleration:this.actualAcceleration};}
  referenceAt(){return profile(this.segment.from,this.segment.to,this.segment.elapsed,this.segment.duration);}
  beginLength(){
    // 新目標は現在の参照区間完了後。実脚長の誤差で参照を再起動しない。
    if(this.segment.elapsed>=this.segment.duration&&Math.abs(this.targetLength-this.segment.to)>1e-9){
      const from=this.segment.to,d=Math.abs(this.targetLength-from);
      const duration=Math.ceil(Math.max(.25,1.875*d/.08,Math.sqrt(5.78*d/.4))/DT)*DT;
      this.segment={from,to:this.targetLength,elapsed:0,duration};
    }
  }
  step(speed=0,control=true){
    if(this.fallen)return;
    try{
      this.beginLength();
      const d=this.data,s=this.s,m=this.lengthAt(),reference=this.referenceAt(),ref=[...d.model.x_eq],design=gainAt(this.schedule,m.length);
      ref[0]=design.eq;
      this.ref=Math.max(s[2]-.1,Math.min(s[2]+.1,this.ref+speed*DT));ref[2]=this.ref;ref[3]=speed;
      const req=design.gain.map((row,j)=>control?clip(-row.reduce((sum,k,i)=>sum+k*(s[i]-ref[i]),0),d.model.torque_limits[j]):0);
      const force=this.pushTicks>0?this.force:0;
      // 参照加速度に位置/速度誤差を加えた逆動力学候補。ゲインはオフライン仮定であり製品PDではない。
      const desiredDD=reference.acceleration+100*(reference.length-m.length)+20*(reference.velocity-m.velocity);
      const demand=control?motorDemand(d,s,req,{...m,acceleration:desiredDD},force,this.config):null;
      if(demand&&!demand.springOK)throw Error("ばね候補ストローク外");
      this.requestedMotor=[req[0],demand?demand.axes[0].motorTorque:0,demand?demand.axes[1].motorTorque:0];
      this.motorSaturated=this.requestedMotor.slice(1).some(x=>Math.abs(x)>this.config.motorLimit);
      this.saturated=this.motorSaturated;
      for(let i=0;i<3;i++){
        if(i===0||this.tick%2===0)this.motorHeld[i]=i===0?this.requestedMotor[i]:clip(this.requestedMotor[i],this.config.motorLimit);
        this.motorQueues[i].push(this.motorHeld[i]);this.appliedMotor[i]=this.motorQueues[i].shift();
      }
      this.appliedForce=force;
      const F=x=>jointForward(d,x,this.appliedMotor,this.config,force),add=(x,k,f)=>x.map((v,i)=>v+f*k[i]);
      const a=F(s),b=F(add(s,a,DT/2)),c=F(add(s,b,DT/2)),e=F(add(s,c,DT));
      const next=s.map((v,i)=>v+DT*(a[i]+2*b[i]+2*c[i]+e[i])/6);
      // 領域外をclampして架空の支持反力を発生させない。最後の有効状態で停止。
      this.actualAcceleration=F(next)[7];this.s=next;this.length=next[6];
      this.applied=[this.appliedMotor[0],2*(this.appliedMotor[1]+this.appliedMotor[2])*this.config.legRatio];
      this.segment.elapsed=Math.min(this.segment.duration,this.segment.elapsed+DT);
      if(this.pushTicks>0)this.pushTicks--;this.tick++;
      this.fallen=Math.abs(next[0]-this.equilibrium)>Math.PI/6||Math.abs(next[4])>Math.PI/6;
      if(this.fallen)this.failure="姿勢モデル範囲外";
    }catch(e){this.failure=e.message;this.fallen=true;}
  }
}

const api={DT,dynamics,rk4,Simulation,geometry,profile,gainAt,motorDemand,axialForward,jointForward,ForceDrivenSimulation};
if(typeof module!=="undefined"&&module.exports)module.exports=api;else root.BalanceRealtime=api;
})(typeof globalThis!=="undefined"?globalThis:this);