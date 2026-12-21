"use strict";
// DOMに受信値をHTMLとして挿入しない。通信途絶では最後の値をSTALE表示。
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
    const known = quality !== "unknown";
    p.panel.className = "panel "+quality;
    p.quality.textContent = ({fresh:"受信有効",stale:"STALE（最終受信値）",unknown:"未取得"})[quality]
      +(Number.isFinite(s?.age_ms) ? " / "+s.age_ms.toFixed(1)+" ms" : "");
    for (const [name,format,cell] of p.rows) cell.textContent = display(known ? s.values?.[name] : undefined,format);
    p.primary.textContent = p.rows[0][2].textContent;
  }
}
const connection = document.getElementById("connection");
let lastSuccess = -Infinity;
let latest = null;
let requestedAt = 0;
let epoch = 0;
let pollTimer = null;
let renderTimer = null;
async function poll() {
  pollTimer = null;
  if (document.hidden) return;
  const token = ++epoch;
  const controller = new AbortController();
  const deadline = setTimeout(()=>controller.abort(),1500);
  const sent = performance.now();
  try {
    const response = await fetch("/api/state",{cache:"no-store",signal:controller.signal});
    if (!response.ok) throw Error("HTTP");
    const data = await response.json();
    // 長時間滞留した応答を新規の状態表示に使わない。
    if (token !== epoch || performance.now()-sent >= 1000 || document.hidden) throw Error("stale response");
    lastSuccess = performance.now();
    latest = data;
    requestedAt = sent;
    renderCurrent();
    connection.textContent = "HTTP 接続中";
  } catch (_) {
    if (!document.hidden) {
      lastSuccess = -Infinity;
      renderCurrent();
      connection.textContent = "HTTP 通信途絶（最終受信値）";
    }
  } finally {
    clearTimeout(deadline);
    if (!document.hidden) {
      clearTimeout(pollTimer);
      pollTimer = setTimeout(poll,100);
    }
  }
}
function renderCurrent() {
  if (!latest) return render(null);
  const elapsed = performance.now()-requestedAt;
  const view = {};
  for (const [key,s] of Object.entries(latest)) {
    view[key] = {...s, age_ms: Number.isFinite(s.age_ms) ? s.age_ms+elapsed : null};
    if (s.quality === "fresh" && (!Number.isFinite(s.remaining_ms) || elapsed >= s.remaining_ms ||
          performance.now()-lastSuccess >= 1000 || document.hidden)) {
      view[key].quality = "stale";
    }
  }
  render(view);
}
function startRenderTimer() {
  if (renderTimer !== null) return;
  renderTimer = setInterval(()=>{
    if (document.hidden) return;
    if (performance.now()-lastSuccess >= 1000) {
      connection.textContent = "HTTP 状態未確認（最終受信値）";
    }
    renderCurrent();
  },50);
}
function stopRenderTimer() {
  if (renderTimer !== null) {
    clearInterval(renderTimer);
    renderTimer = null;
  }
}
document.addEventListener("visibilitychange",()=>{
  ++epoch;
  lastSuccess = -Infinity;
  clearTimeout(pollTimer);
  pollTimer = null;
  clearTimeout(bagPollTimer);
  bagPollTimer = null;
  renderCurrent();
  connection.textContent = "HTTP 状態未確認（最終受信値）";
  if (document.hidden) {
    stopRenderTimer();
  } else {
    startRenderTimer();
    poll();
    bagPoll();
  }
});
if (!document.hidden) {
  startRenderTimer();
  poll();
}

// 記録管理のHTTP処理は状態表示のpollから独立。自動再送せず結果は再取得する。
const bagStatus = document.getElementById("bag-status");
const bagTopics = document.getElementById("bag-topics");
const bagStart = document.getElementById("bag-start");
const bagStop = document.getElementById("bag-stop");
const bagError = document.getElementById("bag-error");
let bagToken = null, bagBusy = false, bagKnown = false, bagActive = false, bagGraph = false;
let bagEpoch = 0;
let bagPollTimer = null;
function bagButtons() {
  bagStart.disabled = bagBusy || !bagKnown || bagActive || !bagGraph;
  bagStop.disabled = bagBusy || !bagKnown || !bagActive;
}
async function bagFetch(path, options = {}) {
  const c = new AbortController();
  const timer = setTimeout(()=>c.abort(), 2000);
  try {
    const response = await fetch(path, {...options, cache:"no-store",signal:c.signal});
    if (!response.ok) throw Error("HTTP " + response.status);
    return await response.json();
  } finally { clearTimeout(timer); }
}
function bagRender(data) {
  bagToken = data.token;
  bagKnown = true;
  bagActive = ["starting","running","stopping"].includes(data.phase);
  bagGraph = data.graph_fresh;
  bagStatus.textContent = ({idle:"停止中",starting:"開始受付",running:"記録プロセス稼働中",stopping:"終了処理中",finished:"終了・metadataあり",error:"記録異常"})[data.phase] ?? "不明";
  document.getElementById("bag-path").textContent = data.path ?? "";
  document.getElementById("bag-detail").textContent = data.detail ?? "";
  const chosen = new Set([...bagTopics.querySelectorAll("input:checked")].map(e=>e.value));
  const entries = Object.entries(data.available).sort(([a],[b])=>a.localeCompare(b));
  const key = JSON.stringify(entries);
  if (bagTopics.dataset.key !== key) {
    bagTopics.replaceChildren();
    for (const [name,types] of entries) {
      const label = document.createElement("label");
      const input = document.createElement("input");
      input.type = "checkbox"; input.value = name; input.checked = chosen.has(name);
      label.append(input, document.createTextNode(" "+name+" ("+types.join(", ")+")"));
      bagTopics.append(label);
    }
    bagTopics.dataset.key = key;
  }
  bagButtons();
}
async function bagPoll() {
  bagPollTimer = null;
  if (document.hidden) return;
  if (!bagBusy) {
    const epoch = bagEpoch;
    try {
      const data = await bagFetch("/api/recording");
      if (!bagBusy && epoch === bagEpoch && !document.hidden) bagRender(data);
    } catch (_) {
      if (!bagBusy && epoch === bagEpoch && !document.hidden) { bagKnown=false; bagToken=null; bagStatus.textContent="記録状態未確認"; bagButtons(); }
    }
  }
  if (!document.hidden) {
    clearTimeout(bagPollTimer);
    bagPollTimer = setTimeout(bagPoll,500);
  }
}
async function bagAction(action) {
  if (bagBusy || !bagKnown || !bagToken) return;
  const mode = document.querySelector("input[name=bag-mode]:checked").value;
  const topics = mode === "selected" ? [...bagTopics.querySelectorAll("input:checked")].map(e=>e.value) : [];
  if (action === "start" && mode === "selected" && !topics.length) {
    bagError.textContent="トピックを選択してください"; return;
  }
  ++bagEpoch; bagBusy=true; bagButtons(); bagError.textContent="";
  try {
    await bagFetch("/api/recording/"+action,{method:"POST",
      headers:{"Content-Type":"application/json","X-Recording-Token":bagToken},
      body:JSON.stringify(action === "start" ? {mode,topics} : {})});
  } catch (_) { bagError.textContent="操作結果未確認または拒否。自動再送しません。"; }
  finally {
    bagKnown=false; bagBusy=false; bagButtons();
  }
}
bagStart.addEventListener("click",()=>bagAction("start"));
bagStop.addEventListener("click",()=>bagAction("stop"));
if (!document.hidden) bagPoll();

// 明示試験モードだけで操作を表示。状態の最終判定は既存C++サービスに任せる。
const opPanel = document.getElementById("operation-test");
const opButtons = [...document.querySelectorAll("#op-buttons button")];
const opStatus = document.getElementById("op-status");
const opResults = document.getElementById("op-results");
const opError = document.getElementById("op-error");
const stopOps = [2,4,7];
let opToken = null, opEnabled = false, opReady = false, opPending = false, opBusy = 0, opEpoch = 0;
let opScope = null, opAllowed = [];
function opUpdateButtons() {
  for (const button of opButtons) {
    const stop = stopOps.includes(Number(button.dataset.op));
    // 停止は他のHTTP要求や状態更新待ちで妨げない。サーバ側が受付を判定する。
    button.hidden = !opAllowed.includes(Number(button.dataset.op));
    button.disabled = button.hidden || !opEnabled || !opToken || (!stop && (!opReady || opBusy > 0 || opPending));
  }
}
async function opPoll() {
  if (!opBusy) {
    const epoch = opEpoch;
    try {
      const data = await bagFetch("/api/operation");
      if (epoch === opEpoch && !opBusy) {
        opPanel.hidden = !data.enabled;
        if (!data.enabled) { opEnabled=false; opToken=null; opUpdateButtons(); return; }
        opEnabled = data.enabled;
        opScope = data.scope;
        opAllowed = Array.isArray(data.allowed_operations) ? data.allowed_operations : [];
        const titles = {test:"操作試験（実機未接続）", robot:"実機操作", power:"F303単体電源操作", stop:"実機停止専用", bench_estop:"試運転CAN非常停止専用"};
        document.getElementById("op-heading").textContent = titles[opScope] || "操作モード不明";
        document.getElementById("monitor-mode").textContent = opScope === "test" ? "状態監視・人工操作試験" : "状態監視・明示実機操作（loopback限定）";
        document.getElementById("op-scope").textContent = opScope === "power" ? "駆動機器を物理的に切り離したF303単体試験専用。" : opScope === "test" ? "人工試験専用。" : "物理非常停止を併用してください。速度操作は別途明示設定した場合のみ有効です。";
        opToken = data.token;
        opReady = data.enabled && data.ready;
        opPending = data.operations.some(r=>["queued","calling","submitted"].includes(r.phase));
        opStatus.textContent = opReady ? "操作サービス接続中" : "操作サービス未確認";
        opResults.replaceChildren();
        for (const r of [...data.operations].reverse()) {
          const names = ["","POWER ON","POWER OFF","ARM","DISARM","CLEAR FAULT","SELECT SOURCE","ESTOP"];
          const phases = {queued:"HTTP受付",calling:"ROS応答待ち",submitted:"候補引渡し済み",completed:"終端通知",rejected:"拒否",untracked:"照合なし",unknown:"結果不明",cancelled_local:"未送信取消し"};
          const results = {1:"MATCHED",2:"TIMEOUT",3:"CANCELLED",4:"TRANSPORT_ERROR"};
          element("p", "#" + r.id + " " + names[r.operation] + " / " + phases[r.phase]
            + (r.request_id === null ? "" : " / CAN番号 " + r.request_id)
            + (r.completion === null ? "" : " / " + results[r.completion])
            + (r.wire_result === null ? "" : " / wire_result=" + r.wire_result)
            + " / " + r.detail, opResults);
        }
      }
    } catch (_) {
      if (epoch === opEpoch) { opReady=false; opStatus.textContent="操作サービス未確認"; }
    }
    opUpdateButtons();
  }
  setTimeout(opPoll,250);
}
for (const button of opButtons) button.addEventListener("click", async ()=>{
  if (button.disabled || !opToken) return;
  const operation = Number(button.dataset.op), source = Number(button.dataset.source ?? 0);
  if (!stopOps.includes(operation) && !window.confirm(button.textContent + (opScope === "test" ? " の試験要求を送信しますか？" : " の実機操作要求を送信しますか？"))) return;
  // 別操作を選んだ時点で、待機中のARMは無効にする。古い確認で後からARMしない。
  cancelArmWait("");
  if (inputPhysical && operation === 3) { beginArmWait(); return; }
  if (inputPhysical && (stopOps.includes(operation) || operation === 6)) releaseInput();
  await submitOperation(operation,source);
});
async function submitOperation(operation,source) {
  ++opEpoch; ++opBusy; opUpdateButtons(); opError.textContent="";
  try {
    await bagFetch("/api/operation/submit",{method:"POST",
      headers:{"Content-Type":"application/json","X-Recording-Token":opToken},
      body:JSON.stringify({operation,source})});
  } catch (_) { opError.textContent="受付結果未確認または拒否。自動再送しません。"; }
  finally { opReady=false; --opBusy; opUpdateButtons(); }
}
opPoll();

// 手動入力。人工試験・明示実機モードとも、押下中のみ新規入力、解放・離脱で破棄。
const inputPanel = document.getElementById("manual-input-test");
const inputHold = document.getElementById("input-hold");
const inputForward = document.getElementById("input-forward");
const inputTurn = document.getElementById("input-turn");
const inputStatus = document.getElementById("input-status");
const inputValue = document.getElementById("input-value");
let inputToken = null, inputSession = null, inputHeld = false, inputGeneration = 0;
let inputSequence = 0, inputReady = false, inputOpening = false, inputDisabled = false;
let inputPhysical = false;
// 実機のARMはF446が新規の中立入力の継続を要求する。確認画面とARMボタンの操作中は
// 入力を送れないので、確認を先に済ませ、入力ボタンを押している間に一度だけ送信する。
// 時間は画面操作用。中立の成立とARM可否の最終判定はF446が行う。
const armStatus = document.getElementById("arm-status");
const armWaitMs = 10000, armNeutralMs = 1000;
let armDeadline = null, armNeutralSince = null, armTimer = null;
function cancelArmWait(message) {
  if (armDeadline === null) return;
  clearTimeout(armTimer);
  armDeadline = null; armNeutralSince = null;
  armStatus.textContent = message;
}
function beginArmWait() {
  armDeadline = performance.now()+armWaitMs;
  armNeutralSince = null;
  armTimer = setTimeout(()=>cancelArmWait("ARM待機の時間切れ。ARMは送信していません。"),armWaitMs);
  armStatus.textContent = "ARM待機中：10秒以内に下の入力ボタンを押し続けてください。中立を送信してからARMします。離すと取り消します。";
}
function advanceArmWait() {
  // 受理された中立入力の直後だけ呼ぶ。押下の継続は呼出側が確認済み。
  const now = performance.now();
  if (armNeutralSince === null) armNeutralSince = now;
  if (now-armNeutralSince < armNeutralMs || now >= armDeadline) return;
  if (!opEnabled || !opToken || !opReady || opBusy > 0 || opPending) return;
  cancelArmWait("ARMを送信しました。結果は操作履歴で確認してください。");
  submitOperation(3,0);
}
for (const axis of [inputForward,inputTurn]) {
  axis.addEventListener("input",()=> {
    document.getElementById(axis.id+"-value").textContent = Number(axis.value).toFixed(2);
  });
}
async function inputPost(action,body,token) {
  const isRelease = action === "release";
  const controller = isRelease ? null : new AbortController();
  const timer = isRelease ? null : setTimeout(()=>controller.abort(),150);
  try {
    const init = {method:"POST",cache:"no-store",
      headers:{"Content-Type":"application/json","X-Recording-Token":token},
      body:JSON.stringify(body),keepalive:isRelease};
    if (controller) init.signal = controller.signal;
    const response = await fetch("/api/input-test/"+action,init);
    if (!response.ok) throw Error("input test rejected");
    return await response.json();
  } finally { if (timer !== null) clearTimeout(timer); }
}
function resetInputAxes() {
  for (const axis of [inputForward,inputTurn]) {
    axis.value = "0";
    document.getElementById(axis.id+"-value").textContent = "0.00";
  }
}
function releaseInput() {
  ++inputGeneration;
  // 確認画面を閉じた後の遅いblurでは取り消さず、有効だった入力が途切れた場合だけ取り消す。
  if (inputHeld) cancelArmWait("入力が途切れたためARMを取り消しました（解放または通信遅延）。ARMからやり直してください。");
  inputHeld = false;
  const session = inputSession, token = inputToken;
  inputSession = null;
  resetInputAxes();
  if (session && token) inputPost("release",{session},token).catch(()=>{});
}
async function sendInput(generation,session,token) {
  if (!inputHeld || generation !== inputGeneration || document.hidden) return;
  const started = performance.now();
  // ARM待機中は軸を操作しても中立だけを送る。
  if (armDeadline !== null) resetInputAxes();
  try {
    await inputPost("update",{session,sequence:++inputSequence,
      forward:inputPhysical && inputSequence === 1 ? 0 : Number(inputForward.value),
      turn:inputPhysical && inputSequence === 1 ? 0 : Number(inputTurn.value)},token);
  } catch (_) {
    if (generation === inputGeneration) releaseInput();
    return;
  }
  if (inputHeld && generation === inputGeneration) {
    if (armDeadline !== null) advanceArmWait();
    // RTTを毎回60msに加算しない。要求の重複送信も行わない。
    setTimeout(()=>sendInput(generation,session,token),Math.max(0,60-(performance.now()-started)));
  }
}
async function beginInput() {
  if (!inputReady || inputOpening || inputHeld || document.hidden || !inputToken) return;
  if (inputPhysical) resetInputAxes();
  inputHeld = true;
  inputOpening = true;
  const generation = ++inputGeneration, token = inputToken;
  try {
    const data = await inputPost("open",{},token);
    // 解放後に到着したopen応答は旧セッションとして破棄する。
    if (generation !== inputGeneration || !inputHeld || document.hidden) {
      inputPost("release",{session:data.session},token).catch(()=>{});
      return;
    }
    inputSession = data.session;
    inputSequence = 0;
    sendInput(generation,inputSession,token);
  } catch (_) {
    if (generation === inputGeneration) releaseInput();
  } finally { inputOpening = false; }
}
inputHold.addEventListener("pointerdown",event=>{
  if (!event.isPrimary || event.button !== 0 || inputHold.disabled) return;
  inputHold.setPointerCapture(event.pointerId);
  beginInput();
});
for (const event of ["pointerup","pointercancel","lostpointercapture"]) {
  inputHold.addEventListener(event,releaseInput);
}
inputHold.addEventListener("keydown",event=>{
  // マウス押下中・Space長押し中でも矢印キーで正規化入力を調整できる。
  if (inputPhysical && inputHeld && ["ArrowUp","ArrowDown","ArrowLeft","ArrowRight"].includes(event.code)) {
    event.preventDefault();
    const axis = ["ArrowUp","ArrowDown"].includes(event.code) ? inputForward : inputTurn;
    const delta = ["ArrowUp","ArrowRight"].includes(event.code) ? .05 : -.05;
    axis.value = Math.max(-1,Math.min(1,Number(axis.value)+delta)).toFixed(2);
    document.getElementById(axis.id+"-value").textContent = Number(axis.value).toFixed(2);
    return;
  }
  if (event.code !== "Space" && event.code !== "Enter") return;
  event.preventDefault();
  if (!event.repeat) beginInput();
});
inputHold.addEventListener("keyup",event=>{
  if (event.code === "Space" || event.code === "Enter") releaseInput();
});
inputHold.addEventListener("blur",releaseInput);
window.addEventListener("blur",releaseInput);
window.addEventListener("pagehide",()=>{ releaseInput(); cancelArmWait("画面を離れたためARMを取り消しました。"); });
document.addEventListener("visibilitychange",()=>{
  if (document.hidden) { releaseInput(); cancelArmWait("画面を離れたためARMを取り消しました。"); }
});
async function inputPoll() {
  const generation = inputGeneration;
  const sent = performance.now();
  try {
    const data = await bagFetch("/api/input-test");
    if (generation !== inputGeneration) return;
    if (performance.now()-sent >= 250) throw Error("stale input status");
    inputPanel.hidden = !data.enabled;
    if (!data.enabled) { inputDisabled=true; inputReady=false; inputToken=null; inputHold.disabled=true; return; }
    inputToken = data.token;
    inputPhysical = data.scope === "physical";
    if (inputPhysical) {
      document.getElementById("input-heading").textContent = "実機手動速度入力";
      document.getElementById("input-description").textContent = "中立から開始し、押下中のみ入力。矢印キーで調整。解放・離脱・停止操作で入力を破棄します。物理停止の代替ではありません。";
      document.getElementById("input-limits").textContent = "認定上限：前後 ±"+data.speed_mps+" m/s、旋回 ±"+data.yaw_rad_s+" rad/s、入力期限 "+data.age_ms+" ms";
      inputHold.textContent = "押している間だけ手動入力";
    }
    inputReady = data.enabled && !document.hidden;
    inputHold.disabled = !inputReady;
    if (inputSession && !data.active) releaseInput();
    inputStatus.textContent = data.active ? (inputPhysical ? "手動入力セッション有効" : "試験セッション有効") : "入力なし";
    inputValue.textContent = data.value ? "前後 "+data.value.forward.toFixed(2)
      +" / 旋回 "+data.value.turn.toFixed(2)+" / #"+data.value.sequence : "—";
  } catch (_) {
    if (generation !== inputGeneration) return;
    releaseInput();
    inputToken = null; inputReady = false; inputHold.disabled = true;
    inputStatus.textContent = "通信未確認";
    inputValue.textContent = "—";
  } finally {
    if (!inputDisabled) setTimeout(inputPoll,100);
  }
}
inputPoll();
