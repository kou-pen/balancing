"use strict";
// DOMに受信値をHTMLとして挿入しない。通信失敗時は全値を消去する。
const definitions = [
  ["power","F303 電源基板", [["state","電源状態","power"],["flags","フラグ","hex"],["fault_bits","FAULT","hex"],["sequence","連番","int"],["request_pending","応答待ち","bool"]]],
  ["robot","F446 制御基板", [["state","運転状態","robot"],["source","操作元","source"],["flags","フラグ","hex"],["fault_bits","FAULT","hex"],["validity","有効性","hex"],["request_pending","応答待ち","bool"]]],
  ["attitude","姿勢角",[["pitch_rad","Pitch","rad"],["roll_rad","Roll","rad"]]],
  ["attitude_rate","姿勢角速度",[["pitch_rad_s","Pitch","rad/s"],["roll_rad_s","Roll","rad/s"]]],
  ["yaw_rate","Yaw角速度",[["yaw_rad_s","Yaw","rad/s"]]],
  ["chassis","機体前後",[["position_m","位置","m"],["velocity_mps","速度","m/s"]]],
  ["wheel_state","車輪角速度",[["left_rad_s","左","rad/s"],["right_rad_s","右","rad/s"]]],
  ["leg_left","左脚",[["length_m","脚長","m"],["angle_rad","脚角度","rad"]]],
  ["leg_right","右脚",[["length_m","脚長","m"],["angle_rad","脚角度","rad"]]],
  ["control_target","制御目標",[["velocity_mps","前後速度","m/s"],["yaw_rate_rad_s","Yaw角速度","rad/s"]]]
];
const panels = new Map();
function element(tag, text, parent, cls) {
  const e = document.createElement(tag);
  e.textContent = text;
  if (cls) e.className = cls;
  parent.append(e);
  return e;
}
for (const [key, title, fields] of definitions) {
  const panel = element("article", "", document.getElementById(
    key === "power" || key === "robot" ? "boards" : "measurements"), "panel");
  element("h3", title, panel);
  const quality = element("div","未取得",panel,"quality");
  const primary = element("div","—",panel,"primary");
  const dl = element("dl","",panel);
  const rows = fields.map(([name,label,format]) => {
    const row = element("div","",dl);
    element("dt",label,row);
    return [name,format,element("dd","—",row)];
  });
  panels.set(key,{panel,quality,primary,rows});
}
function display(v,format) {
  if (v === undefined || v === null) return "—";
  if (format === "power") return ["OFF","PRECHARGE","ON","FAULT"][v] ?? "不明";
  if (format === "robot") return ["DISARMED","ARMING","BALANCING","FAULT"][v] ?? "不明";
  if (format === "source") return ["USB_DUALSENSE","CAN_REMOTE"][v] ?? "不明";
  if (format === "bool") return v ? "あり" : "なし";
  if (!Number.isFinite(v)) return "—";
  if (format === "hex") return "0x"+v.toString(16).toUpperCase().padStart(4,"0");
  if (format === "int") return String(v);
  return v.toFixed(3)+" "+format;
}
function render(data) {
  for (const [key,p] of panels) {
    const s = data?.[key];
    const quality = ["fresh","stale","unknown"].includes(s?.quality) ? s.quality : "unknown";
    const valid = quality === "fresh";
    p.panel.className = "panel "+quality;
    p.quality.textContent = ({fresh:"受信有効",stale:"期限切れ",unknown:"未取得"})[quality]
      +(Number.isFinite(s?.age_ms) ? " / "+s.age_ms.toFixed(1)+" ms" : "");
    for (const [name,format,cell] of p.rows) cell.textContent = display(valid ? s.values[name] : undefined,format);
    p.primary.textContent = p.rows[0][2].textContent;
  }
}
const connection = document.getElementById("connection");
let lastSuccess = -Infinity;
let latest = null;
let requestedAt = 0;
let epoch = 0;
async function poll() {
  const token = ++epoch;
  const controller = new AbortController();
  const deadline = setTimeout(()=>controller.abort(),500);
  const sent = performance.now();
  try {
    const response = await fetch("/api/state",{cache:"no-store",signal:controller.signal});
    if (!response.ok) throw Error("HTTP");
    const data = await response.json();
    // 長時間滞留した応答を新規の状態表示に使わない。
    if (token !== epoch || performance.now()-sent >= 250 || document.hidden) throw Error("stale response");
    lastSuccess = performance.now();
    latest = data;
    requestedAt = sent;
    renderCurrent();
    connection.textContent = "HTTP 接続中";
  } catch (_) {
    latest = null;
    lastSuccess = -Infinity;
    render(null);
    connection.textContent = "HTTP 通信途絶";
  } finally {
    clearTimeout(deadline);
    setTimeout(poll,100);
  }
}
function renderCurrent() {
  if (!latest) return render(null);
  const elapsed = performance.now()-requestedAt;
  const view = {};
  for (const [key,s] of Object.entries(latest)) {
    view[key] = {...s, age_ms: Number.isFinite(s.age_ms) ? s.age_ms+elapsed : null};
    if (s.quality === "fresh" && (!Number.isFinite(s.remaining_ms) || elapsed >= s.remaining_ms)) {
      view[key].quality = "stale";
      view[key].values = {};
    }
  }
  render(view);
}
setInterval(()=>{
  if (performance.now()-lastSuccess >= 250 || document.hidden) {
    latest = null;
    render(null);
    connection.textContent = "HTTP 状態未確認";
  } else {
    renderCurrent();
  }
},50);
document.addEventListener("visibilitychange",()=>{
  ++epoch;
  latest = null;
  lastSuccess = -Infinity;
  render(null);
  connection.textContent = "HTTP 状態未確認";
});
poll();
