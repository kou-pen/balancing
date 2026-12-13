"use strict";
const $=id=>document.getElementById(id);
let data=null,index=0,playing=false,wall=null,sim0=0,az=-.95,el=.48,zoom=1,drag=null;
const C={left:"#54c9bc",right:"#ad91f5",body:"#8197b0",wheel:"#3b4b60",yellow:"#f5cc68",text:"#dce8f5"};
const add=(a,b)=>a.map((x,i)=>x+b[i]),scale=(a,s)=>a.map(x=>x*s),dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
function setup(canvas){
 const rect=canvas.getBoundingClientRect(),dpr=Math.min(2,devicePixelRatio||1);
 const w=Math.max(1,Math.round(rect.width*dpr)),h=Math.max(1,Math.round(rect.height*dpr));
 if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h;}
 const c=canvas.getContext("2d");c.setTransform(dpr,0,0,dpr,0,0);
 return {c,w:w/dpr,h:h/dpr};
}
function draw(){
 const {c,w,h}=setup($("view"));c.clearRect(0,0,w,h);
 if(!data){c.fillStyle=C.text;c.font="14px sans-serif";c.fillText("計算結果を読み込むと表示します",20,35);return;}
 const f=data.trace[index],s=f.scene;
 const target=[s.body[0],s.body[1],s.body[2]-.12],right=[-Math.sin(az),Math.cos(az),0],up=[-Math.sin(el)*Math.cos(az),-Math.sin(el)*Math.sin(az),Math.cos(el)];
 const size=Math.min(w,h)*1.08*zoom;
 const project=p=>{const v=p.map((x,i)=>x-target[i]);return [w/2+size*dot(v,right),h/2-size*dot(v,up)];};
 function line(a,b,color,width=1){const p=project(a),q=project(b);c.strokeStyle=color;c.lineWidth=width;c.beginPath();c.moveTo(...p);c.lineTo(...q);c.stroke();}
 function poly(pts,fill,stroke,width=1){c.beginPath();pts.forEach((p,i)=>i?c.lineTo(...project(p)):c.moveTo(...project(p)));c.closePath();if(fill){c.fillStyle=fill;c.fill();}c.strokeStyle=stroke;c.lineWidth=width;c.stroke();}
 const mesh=data.terrain_mesh;
 if(mesh){
  const p=(i,j)=>[mesh.x[i],mesh.y[j],mesh.z[j][i]];
  for(let j=0;j<mesh.y.length;j+=2)for(let i=1;i<mesh.x.length;i++)line(p(i-1,j),p(i,j),"#33465c",.8);
  for(let i=0;i<mesh.x.length;i+=2)for(let j=1;j<mesh.y.length;j++)line(p(i,j-1),p(i,j),"#33465c",.8);
 }else{for(let i=-5;i<=5;i++){line([target[0]+i*.1,target[1]-.5,0],[target[0]+i*.1,target[1]+.5,0],"#33465c");line([target[0]-.5,target[1]+i*.1,0],[target[0]+.5,target[1]+i*.1,0],"#33465c");}}
 for(let i=1;i<=index;i++)line(data.trace[i-1].scene.contact_points?.[0]||data.trace[i-1].q.slice(0,2).concat(0),data.trace[i].scene.contact_points?.[0]||data.trace[i].q.slice(0,2).concat(0),"#6484ad",1);
 const corner=(x,y,z)=>add(s.body,add(scale(s.forward,x),add(scale(s.axle,y),scale(s.up,z))));
 const half=(data.spatial.track||.36)/2;
 const top=[corner(-.12,-half,.08),corner(.12,-half,.08),corner(.12,half,.08),corner(-.12,half,.08)];
 const bottom=top.map(p=>add(p,scale(s.up,-.095)));
 for(let i=0;i<4;i++)poly([top[i],top[(i+1)%4],bottom[(i+1)%4],bottom[i]],"#34485d","#7790ad");
 poly(top,"#536b85","#98acc2");
 const edges=[["A","B"],["A","D"],["B","C"],["D","C"],["C","E"],["D","G"],["E","F"],["F","G"],["G","W"]];
 const order=dot(s.axle,[Math.cos(az),Math.sin(az),0])>0?[1,0]:[0,1];
 for(const i of order){
  const l=s.legs[i],col=i?C.right:C.left;
  for(const [a,b] of edges)if(l[a]&&l[b])line(l[a],l[b],col,4);
  for(const pt of Object.values(l)){let p=project(pt);c.fillStyle=col;c.beginPath();c.arc(...p,3,0,Math.PI*2);c.fill();}
  const center=l.W,ring=[];
  for(let k=0;k<48;k++){const a=k*Math.PI/24;ring.push(add(center,add(scale(s.forward,s.radius*Math.cos(a)),scale(s.up,s.radius*Math.sin(a)))));}
  poly(ring,C.wheel,col,2);
  const angle=f.q[10+i]-f.q[6+i]+Math.acos(f.q[8+i]/.44);
  line(center,add(center,add(scale(s.forward,s.radius*.9*Math.cos(angle)),scale(s.up,s.radius*.9*Math.sin(angle)))),col,2);
  if(s.contact_points&&f.normal){const pt=s.contact_points[i],n=s.contact_normals[i];line(pt,add(pt,scale(n,f.normal[i]*.0015)),C.yellow,3);}
 }
 c.fillStyle=C.text;c.font="12px system-ui";c.fillText("地面座標 X / Y / Z　単位 m",12,22);
 const rad=180/Math.PI;
 const vals=[["Roll",f.q[3]*rad,"°"],["Pitch",f.q[4]*rad,"°"],["Yaw",f.q[5]*rad,"°"],["前進位置 X",f.q[0]*1000,"mm"],["横位置 Y",f.q[1]*1000,"mm"],["横滑り速度",f.slip?Math.max(...f.slip.map(Math.abs))*1000:undefined,"mm/s"],["左脚長",f.q[8]*1000,"mm"],["右脚長",f.q[9]*1000,"mm"],["左輪法線反力",f.normal?.[0],"N"],["右輪法線反力",f.normal?.[1],"N"],["左輪トルク",f.u?.[4],"Nm"],["右輪トルク",f.u?.[5],"Nm"]];
 const panel=$("metrics");panel.replaceChildren(...vals.map(([name,v,unit])=>{const a=document.createElement("div");a.className="metric";const b=document.createElement("small");b.textContent=name;const d=document.createElement("strong");d.textContent=Number.isFinite(v)?v.toFixed(2):"—";const e=document.createElement("span");e.textContent=" "+unit;a.append(b,d,e);return a;}));
 $("time").textContent=f.t_s.toFixed(2)+" s";$("seek").value=index;
 drawGraphs();
}
function drawGraphs(){
 const {c,w,h}=setup($("graphs"));c.clearRect(0,0,w,h);if(!data)return;
 const rad=180/Math.PI,T=data.trace.at(-1).t_s||1;
 const groups=[["姿勢 [deg]",[[C.left,f=>f.q[3]*rad],[C.yellow,f=>f.q[4]*rad],[C.right,f=>f.q[5]*rad]]],["脚長 [mm]",[[C.left,f=>1000*f.q[8]],[C.right,f=>1000*f.q[9]]]],["法線反力 [N]",[[C.left,f=>f.normal?.[0]],[C.right,f=>f.normal?.[1]]]]];
 groups.forEach(([label,series],g)=>{let top=g*h/3+16,bottom=(g+1)*h/3-12,left=42,right=w-8;let vs=series.flatMap(([_,fn])=>data.trace.map(fn).filter(Number.isFinite));let lo=Math.min(...vs),hi=Math.max(...vs);if(!Number.isFinite(lo))return;if(hi-lo<1){hi+=.5;lo-=.5;}const y=v=>bottom-(v-lo)/(hi-lo)*(bottom-top),x=t=>left+t/T*(right-left);
 c.fillStyle=C.text;c.font="10px system-ui";c.fillText(label,left,top-4);c.fillText(hi.toFixed(1),2,top+3);c.fillText(lo.toFixed(1),2,bottom);c.strokeStyle="#33465c";c.beginPath();c.moveTo(left,top);c.lineTo(left,bottom);c.lineTo(right,bottom);c.stroke();
 for(const [col,fn] of series){c.strokeStyle=col;c.lineWidth=1.5;c.beginPath();let begun=false;for(const f of data.trace){const v=fn(f);if(!Number.isFinite(v))continue;if(begun)c.lineTo(x(f.t_s),y(v));else{c.moveTo(x(f.t_s),y(v));begun=true;}}c.stroke();}
 c.strokeStyle="#dce8f5";c.lineWidth=.7;c.beginPath();c.moveTo(x(data.trace[index].t_s),top);c.lineTo(x(data.trace[index].t_s),bottom);c.stroke();
 });
}
function load(v){
 if(v.model!=="spatial_candidate"||!Array.isArray(v.trace)||!v.trace.length||!v.result||!v.spatial)throw Error("3D計算結果の形式不正");
 if(!v.trace.every(f=>Array.isArray(f.q)&&f.q.length===12&&f.q.every(Number.isFinite)&&f.scene&&Number.isFinite(f.t_s)))throw Error("記録形式不正");
 data=v;index=0;playing=false;$("seek").max=data.trace.length-1;$("seek").disabled=false;$("play").disabled=false;
 const failure=data.result.failure;$("status").className=failure?"fail":"";$("status").textContent=failure?"停止："+failure.reason+" @ "+failure.t_s.toFixed(3)+" s":"計算完了："+data.result.completed_ticks+" ticks／物理未認定";
 draw();toggle(true);
}
function toggle(force){if(!data)return;playing=force===undefined?!playing:force;if(playing&&index===data.trace.length-1)index=0;wall=null;sim0=data.trace[index].t_s;$("play").textContent=playing?"一時停止":"再生";}
function frame(now){if(playing&&data){if(wall===null)wall=now;const t=sim0+(now-wall)/1000;let old=index;while(index+1<data.trace.length&&data.trace[index+1].t_s<=t)index++;if(index!==old)draw();if(index===data.trace.length-1)toggle(false);}requestAnimationFrame(frame);}
$("play").onclick=()=>toggle();$("seek").oninput=()=>{toggle(false);index=Number($("seek").value);draw();};$("camera").onclick=()=>{az=-.95;el=.48;zoom=1;draw();};
$("run").onclick=async()=>{const b=$("run");b.disabled=true;$("status").className="";$("status").textContent="数値積分中";try{let r=await fetch("/api/spatial",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({scenario:$("scenario").value,duration:Number($("duration").value),speed_mps:Number($("speed").value)})});let v=await r.json();if(!r.ok)throw Error(v.error||"計算失敗");load(v);}catch(e){$("status").className="fail";$("status").textContent=e.message;}finally{b.disabled=false;}};
$("file").onchange=async()=>{try{if($("file").files[0])load(JSON.parse(await $("file").files[0].text()));}catch(e){$("status").className="fail";$("status").textContent=e.message;}};
const canvas=$("view");canvas.onpointerdown=e=>{drag=[e.clientX,e.clientY];canvas.setPointerCapture(e.pointerId);};canvas.onpointermove=e=>{if(!drag)return;az+=(e.clientX-drag[0])*.009;el=Math.max(.08,Math.min(1.45,el+(e.clientY-drag[1])*.006));drag=[e.clientX,e.clientY];draw();};canvas.onpointerup=canvas.onpointercancel=()=>drag=null;canvas.addEventListener("wheel",e=>{e.preventDefault();zoom=Math.max(.45,Math.min(3,zoom*Math.exp(-e.deltaY*.001)));draw();},{passive:false});
window.addEventListener("resize",draw);requestAnimationFrame(frame);draw();