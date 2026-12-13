"use strict";
// 明示クリックのみ。再送なし。状態表示は物理停止を意味しない。
(() => {
  const button = document.getElementById("bench-estop");
  const ready = document.getElementById("bench-estop-ready");
  const result = document.getElementById("bench-estop-result");
  let token = null, busy = false, key = null;
  let expires = 0;
  function enable() {
    button.disabled = busy || !token || performance.now() >= expires;
  }
  async function poll() {
    try {
      const started = performance.now();
      const res = await fetch("/api/operation", {cache:"no-store", signal:AbortSignal.timeout(1000)});
      if (!res.ok) throw Error("HTTP");
      const data = await res.json();
      if (data.scope !== "bench_estop" || data.allowed_operations?.length !== 1 ||
          data.allowed_operations[0] !== 7 || !data.enabled ||
          performance.now()-started >= 1000) throw Error("scope");
      token = data.ready ? data.token : null;
      expires = started+1000;
      ready.textContent = token ? "停止サービス受付可能" : "停止サービス未確認";
      const row = data.operations?.find(r=>r.id===key);
      if (row) {
        result.textContent = row.phase === "untracked" ? "CANカーネル受付。送達・物理停止未確認。" :
          row.phase === "rejected" ? "要求拒否。物理非常停止を使用。" :
          row.phase === "unknown" ? "結果不明。物理非常停止を使用。" :
          "要求処理中。物理停止未確認。";
      }
    } catch (_) {
      token = null;
      ready.textContent = "停止サービス未確認。物理非常停止を使用。";
    } finally {
      enable();
      setTimeout(poll, 200);
    }
  }
  button.addEventListener("click", async () => {
    if (busy || !token || performance.now() >= expires) return;
    busy = true; key = null; enable();
    result.textContent = "HTTP要求中。物理停止未確認。";
    try {
      const res = await fetch("/api/operation/submit", {method:"POST",
        headers:{"Content-Type":"application/json","X-Recording-Token":token},
        body:JSON.stringify({operation:7,source:0}), signal:AbortSignal.timeout(1500)});
      if (!res.ok) throw Error("HTTP");
      key = (await res.json()).id;
      result.textContent = "HTTP受付。物理停止未確認。";
    } catch (_) {
      result.textContent = "要求失敗または結果不明。物理非常停止を使用。自動再送なし。";
    } finally { busy = false; enable(); }
  });
  setInterval(enable, 100);
  poll();
})();
