import { BallPlate3DViewer } from "/static/viewer3d.js";

const STATE_NAMES = {
  0: "IDLE (0)",
  10: "HOMING (10)",
  20: "SETPOINT (20)",
  30: "CIRCLE (30)",
  40: "SQUARE (40)",
  90: "FAULT_BALL_OFF (90)",
  91: "FAULT_TILT_LIMIT (91)",
  99: "FAULT_ESTOP (99)",
};

const viewer = new BallPlate3DViewer(
  document.getElementById("viewport3d"),
  document.getElementById("badgeRenderer")
);

const trailXY = [];
const MAX_TRAIL = 500;
const historyFT = [];
const MAX_FT = 300; // ~12 s at 25 Hz

let lastState = null;

function toast(msg, isErr = false) {
  const el = document.getElementById("toast");
  el.textContent = msg;
  el.style.color = isErr ? "#f43f5e" : "#22d3ee";
}

async function apiPost(url, body) {
  try {
    const resp = await fetch(url, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    const data = await resp.json();
    if (!resp.ok) {
      toast(`拒绝 (${resp.status}): ${JSON.stringify(data.detail || data)}`, true);
      return null;
    }
    return data;
  } catch (err) {
    toast(`通信异常: ${err}`, true);
    return null;
  }
}

function drawXY() {
  const c = document.getElementById("canvasXY");
  const ctx = c.getContext("2d");
  const w = c.width, h = c.height;
  ctx.clearRect(0, 0, w, h);

  const pad = 26;
  const side = Math.min(w, h) - pad * 2;
  const ox = (w - side) / 2;
  const oy = (h - side) / 2;
  const toPx = (x, y) => [ox + ((x + 200) / 400) * side, oy + ((200 - y) / 400) * side];

  // Grid & border
  ctx.strokeStyle = "#1e293b";
  ctx.lineWidth = 1;
  for (let g = -150; g <= 150; g += 50) {
    const [gx] = toPx(g, 0);
    const [, gy] = toPx(0, g);
    ctx.beginPath(); ctx.moveTo(gx, oy); ctx.lineTo(gx, oy + side); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(ox, gy); ctx.lineTo(ox + side, gy); ctx.stroke();
  }
  ctx.strokeStyle = "#475569";
  ctx.lineWidth = 1.6;
  ctx.strokeRect(ox, oy, side, side);

  // +/-175 mm software safety trip zone
  const [sx0, sy0] = toPx(-175, 175);
  const [sx1, sy1] = toPx(175, -175);
  ctx.save();
  ctx.setLineDash([5, 5]);
  ctx.strokeStyle = "rgba(244, 63, 94, 0.55)";
  ctx.strokeRect(sx0, sy0, sx1 - sx0, sy1 - sy0);
  ctx.restore();

  if (trailXY.length > 1) {
    // Target trail (cyan dashed)
    ctx.save();
    ctx.setLineDash([4, 4]);
    ctx.strokeStyle = "rgba(34, 211, 238, 0.7)";
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    trailXY.forEach((pt, i) => {
      const [px, py] = toPx(pt.spx, pt.spy);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    ctx.stroke();
    ctx.restore();

    // Actual ball trail (coral)
    ctx.strokeStyle = "#f43f5e";
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    trailXY.forEach((pt, i) => {
      const [px, py] = toPx(pt.bx, pt.by);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    ctx.stroke();
  }

  if (trailXY.length > 0) {
    const cur = trailXY[trailXY.length - 1];
    const [tx, ty] = toPx(cur.spx, cur.spy);
    const [bx, by] = toPx(cur.bx, cur.by);
    ctx.beginPath(); ctx.arc(tx, ty, 6, 0, Math.PI * 2);
    ctx.strokeStyle = "#22d3ee"; ctx.lineWidth = 2; ctx.stroke();
    ctx.beginPath(); ctx.arc(bx, by, 7, 0, Math.PI * 2);
    ctx.fillStyle = "#f43f5e"; ctx.fill();
  }
}

function drawFT() {
  const c = document.getElementById("canvasFT");
  const ctx = c.getContext("2d");
  const w = c.width, h = c.height;
  ctx.clearRect(0, 0, w, h);

  const padL = 42, padR = 12, padT = 18, padB = 24;
  const pw = w - padL - padR;
  const ph = h - padT - padB;
  const yToPx = (mm) => padT + ((160 - Math.max(-160, Math.min(160, mm))) / 320) * ph;

  // Grid & Y labels
  ctx.font = "10px Consolas, monospace";
  ctx.fillStyle = "#64748b";
  ctx.strokeStyle = "#1e293b";
  ctx.lineWidth = 1;
  for (const v of [-150, -100, -50, 0, 50, 100, 150]) {
    const y = yToPx(v);
    ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); ctx.stroke();
    ctx.fillText(`${v}`, 4, y + 3);
  }

  const plotSeries = (getter, color, dashed = false, lw = 1.8) => {
    if (historyFT.length < 2) return;
    ctx.save();
    if (dashed) ctx.setLineDash([4, 4]);
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.beginPath();
    historyFT.forEach((pt, i) => {
      const x = padL + (i / (MAX_FT - 1)) * pw;
      const y = yToPx(getter(pt));
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
    ctx.restore();
  };

  plotSeries((p) => p.spx, "#22d3ee", true, 1.4);
  plotSeries((p) => p.bx, "#f43f5e", false, 2.1);
  plotSeries((p) => p.spy, "#94a3b8", true, 1.3);
  plotSeries((p) => p.by, "#f59e0b", false, 1.8);
  plotSeries((p) => p.tx * 8.0, "rgba(16, 185, 129, 0.45)", false, 1.1);

  // Legend
  const legend = [
    ["SP X", "#22d3ee"], ["Ball X", "#f43f5e"],
    ["SP Y", "#94a3b8"], ["Ball Y", "#f59e0b"],
    ["TiltX×8", "#10b981"],
  ];
  let lx = padL + 6;
  legend.forEach(([txt, col]) => {
    ctx.fillStyle = col;
    ctx.fillRect(lx, 5, 10, 4);
    ctx.fillStyle = "#cbd5e1";
    ctx.fillText(txt, lx + 14, 11);
    lx += 78;
  });
}

function updateUI(st) {
  lastState = st;
  const tel = st.telemetry;
  const phy = st.physics;
  const cmd = st.cmd;
  const met = st.metrics;
  const sw = st.sw_driver || {};

  document.getElementById("connDot").className = "dot ok";
  document.getElementById("kpiState").textContent = STATE_NAMES[tel.system_state] || String(tel.system_state);
  document.getElementById("kpiErr").textContent = `${tel.err_norm_mm.toFixed(2)} mm`;
  document.getElementById("kpiCycle").textContent = String(tel.cycle_counter);
  document.getElementById("kpiRtt").textContent = `${met.rtt_mean_ms.toFixed(2)} ms`;
  document.getElementById("kpiSw").textContent = sw.enabled ? `${(sw.fps || 0).toFixed(1)} FPS` : "OFF";
  document.getElementById("kpiPid").textContent = `S${tel.pid_state_x}/S${tel.pid_state_y} (E:${tel.pid_error_bits_x}|${tel.pid_error_bits_y})`;
  document.getElementById("badgeAngles").textContent =
    `θ=(${phy.theta_x_deg.toFixed(1)}°, ${phy.theta_y_deg.toFixed(1)}°) β=(${phy.beta_x_deg.toFixed(1)}°, ${phy.beta_y_deg.toFixed(1)}°)`;

  const alarmEl = document.getElementById("badgeAlarm");
  alarmEl.textContent = `ALARM: 0x${(tel.alarm_word >>> 0).toString(16).padStart(4, "0").toUpperCase()}`;
  alarmEl.className = tel.alarm_word ? "badge alarm-active" : "badge";

  document.querySelectorAll(".mode-btn").forEach((b) => {
    b.classList.toggle("active", Number(b.dataset.mode) === cmd.mode);
  });
  document.getElementById("chkEnable").checked = !!cmd.enable;
  document.getElementById("chkFF").checked = !!cmd.feedforward_enable;
  document.getElementById("chkNoise").checked = !!st.non_idealities.noise_enabled;
  document.getElementById("chkBias").checked = !!st.non_idealities.bias_enabled;
  document.getElementById("btnEstop").classList.toggle("latched", !!cmd.estop || tel.system_state === 99);

  viewer.setPose({
    theta_x_deg: phy.theta_x_deg,
    theta_y_deg: phy.theta_y_deg,
    beta_x_deg: phy.beta_x_deg,
    beta_y_deg: phy.beta_y_deg,
    ball_x_mm: phy.x_mm,
    ball_y_mm: phy.y_mm,
    sp_x_mm: tel.active_sp_x_mm,
    sp_y_mm: tel.active_sp_y_mm,
  });

  trailXY.push({ spx: tel.active_sp_x_mm, spy: tel.active_sp_y_mm, bx: phy.x_mm, by: phy.y_mm });
  if (trailXY.length > MAX_TRAIL) trailXY.shift();
  historyFT.push({
    spx: tel.active_sp_x_mm, spy: tel.active_sp_y_mm,
    bx: phy.x_mm, by: phy.y_mm, tx: phy.theta_x_deg,
  });
  if (historyFT.length > MAX_FT) historyFT.shift();

  drawXY();
  drawFT();
}

// Event wiring
document.querySelectorAll(".mode-btn").forEach((btn) => {
  btn.addEventListener("click", async () => {
    const mode = Number(btn.dataset.mode);
    await apiPost("/api/cmd", { mode });
    toast(`模式切换 -> ${mode}`);
  });
});
document.getElementById("chkEnable").addEventListener("change", (e) => {
  apiPost("/api/cmd", { enable: e.target.checked });
});
document.getElementById("chkFF").addEventListener("change", (e) => {
  apiPost("/api/cmd", { feedforward_enable: e.target.checked });
});
function readFiniteInput(id, label) {
  const raw = String(document.getElementById(id).value || "").trim();
  if (raw === "") {
    toast(`无效输入：${label} 不能为空`, true);
    return null;
  }
  const v = Number(raw);
  if (!Number.isFinite(v)) {
    toast(`无效输入：${label} 必须为有限数字`, true);
    return null;
  }
  return v;
}

document.getElementById("btnApplySp").addEventListener("click", async () => {
  const x = readFiniteInput("inSpX", "SP X");
  const y = readFiniteInput("inSpY", "SP Y");
  if (x === null || y === null) return;
  const r = await apiPost("/api/cmd", { enable: true, mode: 1, manual_sp_x_mm: x, manual_sp_y_mm: y });
  if (r) toast(`阶跃目标已下发: (${x}, ${y}) mm`);
});
document.querySelectorAll(".sp-preset").forEach((btn) => {
  btn.addEventListener("click", async () => {
    const x = Number(btn.dataset.x), y = Number(btn.dataset.y);
    document.getElementById("inSpX").value = x;
    document.getElementById("inSpY").value = y;
    const r = await apiPost("/api/cmd", { enable: true, mode: 1, manual_sp_x_mm: x, manual_sp_y_mm: y });
    if (r) toast(`快捷阶跃: (${x}, ${y}) mm`);
  });
});
document.querySelectorAll(".pid-preset").forEach((btn) => {
  btn.addEventListener("click", async () => {
    const kp = Number(btn.dataset.kp), ti = Number(btn.dataset.ti), td = Number(btn.dataset.td);
    document.getElementById("inKp").value = kp;
    document.getElementById("inTi").value = ti;
    document.getElementById("inTd").value = td;
    const r = await apiPost("/api/tuning", { kp_x: kp, ti_x: ti, td_x: td, kp_y: kp, ti_y: ti, td_y: td });
    if (r) toast(`PID 预设生效: Kp=${kp}, Ti=${ti}, Td=${td}`);
  });
});
document.getElementById("btnApplyPid").addEventListener("click", async () => {
  const kp = readFiniteInput("inKp", "Kp");
  const ti = readFiniteInput("inTi", "Ti");
  const td = readFiniteInput("inTd", "Td");
  const tl = readFiniteInput("inTiltLim", "TiltLim");
  if (kp === null || ti === null || td === null || tl === null) return;
  const r = await apiPost("/api/tuning", { kp_x: kp, ti_x: ti, td_x: td, kp_y: kp, ti_y: ti, td_y: td, tilt_limit_deg: tl });
  if (r) toast(`在线 PID 下发成功: Kp=${kp}, Ti=${ti}, Td=${td}, Lim=${tl}°`);
});
document.getElementById("chkNoise").addEventListener("change", (e) => {
  apiPost("/api/disturbance", { noise_enabled: e.target.checked });
});
document.getElementById("chkBias").addEventListener("change", (e) => {
  apiPost("/api/disturbance", { bias_enabled: e.target.checked });
});
document.getElementById("btnImpulseX").addEventListener("click", async () => {
  const r = await apiPost("/api/disturbance", { dvx_mm_s: 150.0, dvy_mm_s: 0.0 });
  if (r) toast("已注入 X 轴外扰脉冲 +150 mm/s");
});
document.getElementById("btnImpulseY").addEventListener("click", async () => {
  const r = await apiPost("/api/disturbance", { dvx_mm_s: 0.0, dvy_mm_s: 150.0 });
  if (r) toast("已注入 Y 轴外扰脉冲 +150 mm/s");
});
document.getElementById("btnEstop").addEventListener("click", async () => {
  const r = await apiPost("/api/safety", { estop: true });
  if (r) toast("急停已锁存 (E-STOP) — 需点击「故障复位」解除");
});
document.getElementById("btnFaultReset").addEventListener("click", async () => {
  const r = await apiPost("/api/safety", { estop: false, fault_reset: true });
  if (r) toast("故障复位脉冲已下发（服务端自动清除脉冲位）");
});
document.getElementById("btnSimReset").addEventListener("click", async () => {
  const r = await apiPost("/api/safety", { sim_reset: true });
  if (r) {
    trailXY.length = 0;
    historyFT.length = 0;
    toast("钢球已重置回板中心 (0, 0)");
  }
});
document.getElementById("btnClearTrail").addEventListener("click", () => {
  trailXY.length = 0;
  historyFT.length = 0;
  drawXY();
  drawFT();
});
document.getElementById("btnExportCsv").addEventListener("click", async () => {
  const r = await apiPost("/api/export-csv", {});
  if (r) toast(`已导出 ${r.samples} 帧至 ${r.path}`);
});

// Connect SSE telemetry stream
function startSSE() {
  const es = new EventSource("/api/events");
  es.onmessage = (ev) => {
    try { updateUI(JSON.parse(ev.data)); } catch (_e) {}
  };
  es.onerror = () => {
    document.getElementById("connDot").className = "dot err";
  };
}
startSSE();
