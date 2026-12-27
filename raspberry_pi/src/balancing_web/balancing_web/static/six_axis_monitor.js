"use strict";
// 各軸の期限を独立に管理。通信断や非表示タブで古い値を保持しない。
const status = document.getElementById("six-status");
const names = {left_a:"左脚 A",left_b:"左脚 B",right_a:"右脚 A",right_b:"右脚 B",
  left_wheel:"左車輪",right_wheel:"右車輪"};
const panels = {};
let generation = 0;
for (const [key, name] of Object.entries(names)) {
  const panel = document.createElement("article");
  panel.className = "panel";
  const h = document.createElement("h3"), info = document.createElement("p"), dl = document.createElement("dl");
  h.textContent = name; info.textContent = "未取得";
  panel.append(h, info, dl);
  document.getElementById(key.endsWith("wheel") ? "six-wheels" : "six-legs").append(panel);
  panels[key] = {info, dl, deadline:0};
}
function clearAxis(panel, label) {
  panel.deadline = 0; panel.info.textContent = label; panel.dl.replaceChildren();
}
function clearAll(label) {
  for (const panel of Object.values(panels)) clearAxis(panel, label);
  status.textContent = label;
}
function updateCount() {
  const count = Object.values(panels).filter(p => p.deadline > performance.now()).length;
  status.textContent = "受信鮮度 " + count + " / 6";
}
function field(dl, label, value) {
  const dt = document.createElement("dt"), dd = document.createElement("dd"), row = document.createElement("div");
  dt.textContent = label;
  dd.textContent = typeof value === "number" && Number.isFinite(value) ? value.toFixed(3) : (value ?? "—");
  row.append(dt, dd); dl.append(row);
}
async function refresh() {
  if (document.hidden) { setTimeout(refresh, 250); return; }
  const begin = performance.now(), epoch = generation;
  const abort = new AbortController(), timer = setTimeout(() => abort.abort(), 1000);
  try {
    const res = await fetch("/api/six-axis-monitor", {cache:"no-store",signal:abort.signal});
    if (!res.ok) throw Error("HTTP");
    const state = await res.json(), now = performance.now();
    if (epoch !== generation || document.hidden) return;
    for (const [key, panel] of Object.entries(panels)) {
      const s = state.axes[key];
      if (!s || s.quality !== "fresh" || now-begin >= s.remaining_ms) {
        clearAxis(panel, s?.quality === "unknown" ? "未取得" : "期限切れ"); continue;
      }
      panel.deadline = begin + s.remaining_ms;
      panel.info.textContent = "CAN" + s.bus + " / ID " + s.selection.motor_id + " / 受信あり";
      panel.dl.replaceChildren();
      for (const [key,label] of [["angle_rad","角度 [rad]"],["velocity_rad_s","角速度 [rad/s]"],
        ["velocity_raw","速度生値"],["effort_nm","トルク [Nm]"],["effort_raw","トルク / 電流生値"],
        ["temperature_c","温度 [℃]"],["mode","モード"],["fault_bits","故障ビット"],
        ["report_type","報告種別"],["data_hex","DATA"]]) field(panel.dl,label,s.values[key]);
      field(panel.dl,"受信間隔 [ms]",s.interval_ms);
      field(panel.dl,"受信数（ROS到達分）",s.count);
      field(panel.dl,"サンプル年齢 [ms]",s.age_ms);
    }
    updateCount();
  } catch (_) {
    if (epoch === generation) clearAll("HTTP通信途絶");
  } finally {
    clearTimeout(timer); setTimeout(refresh, Math.max(0,100-(performance.now()-begin)));
  }
}
setInterval(() => {
  if (document.hidden) return;
  for (const panel of Object.values(panels))
    if (panel.deadline && performance.now() >= panel.deadline) clearAxis(panel,"期限切れ");
  updateCount();
},40);
document.addEventListener("visibilitychange",()=>{generation++;clearAll("更新待ち");});
refresh();
