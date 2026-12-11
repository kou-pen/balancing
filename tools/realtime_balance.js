/* 固定脚長の対称六節リンク候補。実機との接続・実機認定は行わない。 */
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
function dynamics(data,s,u,force=0){
  const p=data.parameters,r=p.radius, h=p.body_height, t=s[0], w=s[1], ph=s[4], v=s[5];
  const M=Array.from({length:3},()=>[0,0,0]), rhs=[u[1],u[0]/r,u[1]];
  const terms=data.info.mass_terms;
  // q=[θ,x_b,φ]、車輪地面位置=x_b-rθ。各質点のJとJdot*qdotを
  // 現在角度で再計算し、重力と遠心項を含む非線形運動方程式を解く。
  terms.forEach(([m,px,py,j],i)=>{
    const body=i===terms.length-1, x=Math.cos(t)*px-Math.sin(t)*py, y=Math.sin(t)*px+Math.cos(t)*py;
    const hx=body?h*Math.cos(ph):0, hy=body?-h*Math.sin(ph):0;
    const Jx=[-r-y,1,hx], Jy=[x,0,hy];
    const cx=-x*w*w-(body?h*Math.sin(ph)*v*v:0);
    const cy=-y*w*w-(body?h*Math.cos(ph)*v*v:0);
    for(let k=0;k<3;k++){
      rhs[k]-=m*(Jx[k]*cx+Jy[k]*(cy+G));
      if(body)rhs[k]+=Jx[k]*force; // 外力は車体重心に前後方向
      for(let l=0;l<3;l++)M[k][l]+=m*(Jx[k]*Jx[l]+Jy[k]*Jy[l]);
    }
    M[0][0]+=j;
  });
  M[2][2]+=p.body_inertia;
  const spin=[-1,1/r,0];for(let k=0;k<3;k++)for(let l=0;l<3;l++)M[k][l]+=2*p.wheel_inertia*spin[k]*spin[l];
  const a=solve3(M,rhs);return [s[1],a[0],s[3],a[1],s[5],a[2]];
}
function rk4(data,s,u,force){
  const add=(x,k,f)=>x.map((v,i)=>v+f*k[i]);
  const a=dynamics(data,s,u,force),b=dynamics(data,add(s,a,DT/2),u,force),
        c=dynamics(data,add(s,b,DT/2),u,force),d=dynamics(data,add(s,c,DT),u,force);
  return s.map((v,i)=>v+DT*(a[i]+2*b[i]+2*c[i]+d[i])/6);
}
class Simulation{
  constructor(data){this.data=data;this.reset();}
  reset(theta=3,pitch=3){
    this.s=[...this.data.model.x_eq];this.s[0]+=theta*Math.PI/180;this.s[4]+=pitch*Math.PI/180;
    this.tick=0;this.ref=this.s[2];this.held=[0,0];this.applied=[0,0];this.fallen=false;this.saturated=false;this.force=0;this.pushTicks=0;
    this.queues=this.data.model.delay_ticks.map(n=>Array(n).fill(0));
  }
  push(n){this.force=n;this.pushTicks=100;}
  step(speed=0,control=true){
    if(this.fallen)return;
    const d=this.data, p=d.parameters, s=this.s, ref=[...d.model.x_eq];
    // 速度の積分を観測位置の±0.10mに制限し、飽和後の基準暴走を防ぐ。
    this.ref=Math.max(s[2]-.1,Math.min(s[2]+.1,this.ref+speed*DT));
    ref[2]=this.ref;ref[3]=speed;
    const req=d.K_unverified_candidate.map(row=>control?-row.reduce((sum,k,i)=>sum+k*(s[i]-ref[i]),0):0);
    this.saturated=req.some((x,i)=>Math.abs(x)>d.model.torque_limits[i]);
    // 車輪500Hz、仮想股関節250Hz、整数tick遅延は既存設計モデルと同じ。
    for(let i=0;i<2;i++){
      if(i===0||this.tick%2===0)this.held[i]=clip(req[i],d.model.torque_limits[i]);
      this.queues[i].push(this.held[i]);this.applied[i]=this.queues[i].shift();
    }
    this.s=rk4(d,s,this.applied,this.pushTicks>0?this.force:0);
    if(this.pushTicks>0)this.pushTicks--;
    this.tick++;
    // 接地衝突モデルはない。大角度になった時点で停止して明示表示。
    this.fallen=!this.s.every(Number.isFinite)||Math.abs(this.s[0]-d.model.x_eq[0])>Math.PI/6||Math.abs(this.s[4])>Math.PI/6;
  }
}
const api={DT,dynamics,rk4,Simulation};
if(typeof module!=="undefined"&&module.exports)module.exports=api;else root.BalanceRealtime=api;
})(typeof globalThis!=="undefined"?globalThis:this);
