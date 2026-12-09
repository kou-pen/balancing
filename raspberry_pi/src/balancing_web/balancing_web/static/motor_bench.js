"use strict";
// 一つのHTTP取得だけを実行。古い応答や非表示タブの復帰値を現在値にしない。
const selection = document.getElementById("selection");
const connection = document.getElementById("connection");
const values = document.getElementById("motor-values");
const charts = document.getElementById("motor-charts");
const details = document.getElementById("motor-details");
const fields = [
  ["angle_rad", "角度", "rad"],
  ["velocity_rad_s", "角速度", "rad/s"],
  ["effort_nm", "トルク", "N·m"],
  ["effort_raw", "トルク / 電流 生値", "raw"],
  ["temperature_c", "温度", "℃"]
];
const history = [];
let previousCount = null;
let lastGood = 0;
let generation = 0;
function display(v) {
  return typeof v === "number" && Number.isFinite(v) ? v.toFixed(3) : (v ?? "—");
}
function line(parent, label, value) {
  const row = document.createElement("div");
  const dt = document.createElement("dt");
  const dd = document.createElement("dd");
  dt.textContent = label;
  dd.textContent = display(value);
  row.append(dt, dd);
  parent.append(row);
}
const panels = fields.map(([key, label, unit]) => {
  const panel = document.createElement("article");
  panel.className = "panel";
  const title = document.createElement("h3");
  title.textContent = label + " [" + unit + "]";
  const output = document.createElement("p");
  output.className = "primary";
  output.textContent = "—";
  panel.append(title, output);
  values.append(panel);
  const graph = document.createElement("article");
  graph.className = "panel";
  const caption = document.createElement("h3");
  caption.textContent = title.textContent;
  const canvas = document.createElement("canvas");
  canvas.width = 360; canvas.height = 130;
  canvas.style.maxWidth = "100%";
  canvas.setAttribute("aria-label", label + " の履歴");
  graph.append(caption, canvas);
  charts.append(graph);
  return {key, output, canvas};
});
function draw(now) {
  for (const {key, canvas} of panels) {
    const ctx = canvas.getContext("2d");
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    const pts = history.filter(p => Number.isFinite(p.values[key]));
    if (!pts.length) continue;
    const numbers = pts.map(p => p.values[key]);
    const min = Math.min(...numbers), max = Math.max(...numbers);
    const lo = min === max ? min - 1 : min;
    const hi = min === max ? max + 1 : max;
    ctx.font = "11px sans-serif";
    ctx.fillStyle = "#a0adbf";
    ctx.fillText(hi.toPrecision(4), 2, 12);
    ctx.fillText(lo.toPrecision(4), 2, 110);
    ctx.fillText("-10 s", 64, 128);
    ctx.fillText("現在", 327, 128);
    ctx.strokeStyle = "#354256";
    ctx.strokeRect(65, 15, 290, 95);
    ctx.strokeStyle = "#84aac9";
    ctx.fillStyle = "#84aac9";
    ctx.lineWidth = 2;
    ctx.beginPath();
    pts.forEach((p, i) => {
      const x = 65 + Math.max(0, Math.min(1, (p.time - now + 10000) / 10000)) * 290;
      const y = 110 - (p.values[key] - lo) / (hi - lo) * 95;
      if (i === 0 || p.time - pts[i-1].time > 500) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
      ctx.fillRect(x - 1, y - 1, 2, 2);
    });
    ctx.stroke();
  }
}
function expire(message) {
  connection.textContent = message;
  lastGood = 0;
  history.length = 0;
  previousCount = null;
  for (const {output} of panels) output.textContent = "—";
  details.replaceChildren();
  draw(performance.now());
}
async function refresh() {
  if (document.hidden) { setTimeout(refresh, 250); return; }
  const started = performance.now(), current = generation;
  const abort = new AbortController();
  const timer = setTimeout(() => abort.abort(), 1000);
  try {
    const response = await fetch("/api/motor-bench", {cache:"no-store", signal:abort.signal});
    if (!response.ok) throw Error("HTTP");
    const s = await response.json();
    const now = performance.now();
    if (document.hidden || current !== generation) return;
    const c = s.selection;
    selection.textContent = c.motor.toUpperCase() + " / ID " + c.motor_id +
      (c.host_id === null ? "" : " / host " + c.host_id) +
      (c.motor === "rs06" ? " / Type " + (c.report_type ?? "2+24") +
       " / 速度範囲 " + (c.speed_range ?? "未確認") : " / ロータ値");
    if (s.quality !== "fresh" || now-started >= s.remaining_ms) {
      expire(s.quality === "unknown" ? "未取得" : "期限切れ");
      return;
    }
    if (previousCount !== null && s.count < previousCount) history.length = 0;
    if (s.count !== previousCount) {
      history.push({time:now, values:s.values});
      previousCount = s.count;
    }
    while (history.length && history[0].time < now-10000) history.shift();
    lastGood = now + Math.max(0, s.remaining_ms - (now-started));
    connection.textContent = "受信あり";
    for (const {key, output} of panels) output.textContent = display(s.values[key]);
    details.replaceChildren();
    line(details, "受信フレーム数（ROS到達分）", s.count);
    line(details, "直近受信間隔 ms", s.interval_ms);
    line(details, "サンプル年齢 ms", s.age_ms);
    for (const [key, label] of [["can_id","CAN ID"],["data_hex","DATA"],["velocity_raw","速度生値"],["mode","動作モード"],["fault_bits","故障ビット"],["report_type","報告種別"]])
      line(details, label, s.values[key]);
    draw(now);
  } catch (_) {
    if (current === generation) expire("HTTP通信途絶");
  } finally {
    clearTimeout(timer);
    setTimeout(refresh, Math.max(0, 100 - (performance.now()-started)));
  }
}
setInterval(() => { if (lastGood && performance.now() >= lastGood) expire("期限切れ"); }, 40);
document.addEventListener("visibilitychange", () => { generation++; expire("更新待ち"); });
refresh();
