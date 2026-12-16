"""Original AE352 Three.js cockpit adapted to the local live transport."""

PAGE = r'''
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
@@PILOT_STYLE@@
<script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
</head>
<body>
<div id="canvas-container" tabindex="0">
  <div id="loading-overlay">
    <div class="spinner"></div>
    <div id="loading-text" style="font-size:14px; font-weight:bold; color:#4af;">Connecting to local Python simulator...</div>
    <div style="font-size:11px; color:#889; margin-top:6px;">Deploying CONDUIT LQ + Envelope-Derived Outer Gains (100 Hz | FRD/NED)</div>
  </div>
  <div id="left-panel">
    <div class="panel-box">
      <div class="title">LIVE PYTHON TELEMETRY (@@num_rotors@@-ROTOR | CONDUIT LQ)</div>
      Mode: <span id="hud-mode" class="val">KEYBOARD (LIVE PYTHON)</span><br>
      Armed: <span id="hud-arm" class="val" style="color:#4caf50;">TRUE</span><br>
      Sim Time: <span id="hud-t" class="val">0.00 s</span><br>
      Armed Time: <span id="hud-t-armed" class="val">0.00 s</span><br>
      Display / Physics: <span id="hud-fps" class="val">Measuring…</span><br>
      Pos NED (m): <span id="hud-xyz" class="val">0.00, 0.00, 0.00</span><br>
      V_inplane (m/s): <span id="hud-vin" class="val">0.00 m/s</span><br>
      Vz NED (m/s): <span id="hud-vvert" class="val">0.00 m/s</span>
      <div style="margin-top:6px; border-top:1px solid #334; padding-top:5px;">
        <div style="font-size:11px; margin-bottom:2px;">
          Battery Pack (<span id="hud-ibatt" style="color:#4af; font-weight:bold;">0.0 A</span>)
          <span id="hud-pad-status" style="float:right; font-size:10px; color:#aaa;">Gamepad: None</span>
        </div>
        <div class="batt-grid">
          <div class="batt-col">
            <div class="batt-col-title"><span>Voltage</span><span>[@@v_min@@-@@v_max@@V]</span></div>
            <div class="batt-wrap"><div id="v-bar" class="bar-fill"></div><div id="v-label" class="bar-label">@@v_nominal@@ V</div></div>
          </div>
          <div class="batt-col">
            <div class="batt-col-title"><span>SoC</span><span>[0-100%]</span></div>
            <div class="batt-wrap"><div id="soc-bar" class="bar-fill"></div><div id="soc-label" class="bar-label">@@soc@@%</div></div>
          </div>
        </div>
      </div>
    </div>
    <div class="panel-box">
      <div class="title">
        EULER ANGLES TRACKER (DEG)
        <span class="legend-inline">
          <span style="color:#ff5252;">■ φ</span>
          <span style="color:#69f0ae; margin-left:5px;">■ θ</span>
          <span style="color:#40c4ff; margin-left:5px;">■ ψ</span>
        </span>
      </div>
      <canvas id="euler-canvas" class="plot-canvas" width="300" height="82"></canvas>
      <div class="title" style="margin-top:8px;">THROTTLE [0-1, Cutoff @@cutoff@@%] & RPM [0-@@rpm_max@@]</div>
      <canvas id="bars-canvas" class="plot-canvas" width="300" height="105"></canvas>
    </div>
  </div>
  <div id="right-stack">
    <div id="controls-help">
@@PILOT_HELP@@    <hr style="border:0; border-top:1px solid #445; margin:5px 0;">
      <div class="title">STAGE 1 LQ GAINS [K1, K2, K_lag]</div>
      Roll (α=@@roll_alpha@@): <span class="val">@@roll_k1@@, @@roll_k2@@, @@roll_lag@@</span><br>
      Pitch (α=@@pitch_alpha@@): <span class="val">@@pitch_k1@@, @@pitch_k2@@, @@pitch_lag@@</span><br>
      Yaw (α=@@yaw_alpha@@): <span class="val">@@yaw_k1@@, @@yaw_k2@@, @@yaw_lag@@</span><br>
      Alt (α=@@alt_alpha@@): <span class="val">@@alt_k1@@, @@alt_k2@@, @@alt_lag@@</span><br>
      <hr style="border:0; border-top:1px solid #445; margin:5px 0;">
      <div class="title">DERIVED ENVELOPE</div>
      KP_POS / KD_POS: <span class="val">@@kp@@ / @@kd@@</span><br>
      Max Climb / Yaw: <span class="val">@@climb@@ m/s | @@yaw_rate@@°/s</span><br>
      ESC Cutoff / Guard: <span class="val">@@cutoff@@% / @@guard@@%</span><br>
      <hr style="border:0; border-top:1px solid #445; margin:5px 0;">
      <div class="title">CONTROL MODES &amp; NUMERICS</div>
      Pos / Att err: <span class="val">@@position_error@@% / @@attitude_error@@%</span><br>
      <span class="key">K</span> Keyboard &nbsp; <span class="key">J</span> Xbox &nbsp; <span class="key">M</span> Mission
    </div>
@@PILOT_STICKS_HTML@@
  </div>
  <div id="flight-actions">
    <select id="mission" aria-label="Stage 1 mission">@@missions@@</select>
    <button id="run-mission">Run mission</button>
    <button id="record">Start recording and reset</button>
    <button id="stop-recording" disabled>Stop recording</button>
    <button id="save-flight" disabled>Save flight</button>
    <output id="flight-status" aria-live="polite"></output>
  </div>
  <div id="focus-banner">Click inside 3D view for Keyboard, or press A/Move Stick on Xbox Controller</div>
</div>
<script>
const params = @@params@@;
const N = params.num_rotors;
const HUD_INTERVAL_MS = 50.0;
let telemetry = null, mode = "KEYBOARD";
let thr_out = new Array(N).fill(params.throttle_hover);
let rpm_out = new Array(N).fill(Math.round(params.rpm_hover));
const maxHist = 120;
let eulerHist = [];
let prevFrameTime = performance.now();
let lastHudUpdateTime = performance.now(), lastFpsTime = performance.now();
let framesSinceLastFps = 0, currentFps = 0, prevBtnA = false, prevBtnX = false;
@@controls@@
@@PILOT_GAMEPAD@@@@PILOT_STICKS_JS@@const eulerCanvas = document.getElementById('euler-canvas');
const eulerCtx = eulerCanvas.getContext('2d');
const barsCanvas = document.getElementById('bars-canvas');
const barsCtx = barsCanvas.getContext('2d');
function drawTrackerPlots() {
  const ew = eulerCanvas.width, eh = eulerCanvas.height;
  eulerCtx.clearRect(0, 0, ew, eh);
  eulerCtx.strokeStyle = '#2a3546'; eulerCtx.lineWidth = 1;
  eulerCtx.beginPath(); eulerCtx.moveTo(0, eh / 2); eulerCtx.lineTo(ew, eh / 2); eulerCtx.stroke();
  eulerCtx.fillStyle = '#778'; eulerCtx.font = '9px monospace';
  eulerCtx.fillText('+45°', 3, 10); eulerCtx.fillText('0°', 3, eh / 2 - 2); eulerCtx.fillText('-45°', 3, eh - 3);
  if (eulerHist.length > 1) {
    const colors = ['#ff5252', '#69f0ae', '#40c4ff'], scales = [45.0, 45.0, 180.0];
    for (let c = 0; c < 3; c++) {
      eulerCtx.strokeStyle = colors[c]; eulerCtx.lineWidth = 1.6; eulerCtx.beginPath();
      for (let i = 0; i < eulerHist.length; i++) {
        const x = (i / (maxHist - 1)) * ew;
        const val = Math.max(-scales[c], Math.min(scales[c], eulerHist[i][c]));
        const y = (eh / 2) - (val / scales[c]) * (eh / 2 - 6);
        if (i === 0) eulerCtx.moveTo(x, y); else eulerCtx.lineTo(x, y);
      }
      eulerCtx.stroke();
    }
  }
  const bw = barsCanvas.width, bh = barsCanvas.height;
  barsCtx.clearRect(0, 0, bw, bh);
  const halfW = bw / 2 - 6, topPad = 16, botPad = 16, chartH = bh - topPad - botPad;
  barsCtx.fillStyle = '#ccc'; barsCtx.font = 'bold 10px monospace';
  barsCtx.fillText('Throttle (0-1.0)', 8, 11); barsCtx.fillText('Rotor Speed (RPM)', halfW + 16, 11);
  barsCtx.strokeStyle = '#334'; barsCtx.beginPath(); barsCtx.moveTo(bw / 2, 2); barsCtx.lineTo(bw / 2, bh - 2); barsCtx.stroke();
  const slotW = halfW / N, barW = Math.max(6, Math.min(22, slotW - 4));
  for (let k = 0; k < N; k++) {
    const thVal = Math.max(0.0, Math.min(1.0, thr_out[k])), thH = thVal * chartH;
    const xThr = 4 + k * slotW + (slotW - barW) / 2, yThr = topPad + (chartH - thH);
    barsCtx.fillStyle = '#1e2631'; barsCtx.fillRect(xThr, topPad, barW, chartH);
    barsCtx.fillStyle = thVal < params.esc_cutoff ? '#ff5252' : '#ffca28';
    barsCtx.fillRect(xThr, yThr, barW, thH);
    barsCtx.fillStyle = '#eee'; barsCtx.font = '8px monospace'; barsCtx.textAlign = 'center';
    barsCtx.fillText(thVal.toFixed(2), xThr + barW / 2, Math.max(topPad + 8, yThr - 2));
    barsCtx.fillStyle = '#889'; barsCtx.fillText('M' + (k + 1), xThr + barW / 2, bh - 4);
    const rpmVal = Math.max(0.0, rpm_out[k]), rpmH = Math.min(1.0, rpmVal / Math.max(1.0, params.rpm_max)) * chartH;
    const xRpm = (bw / 2 + 6) + k * slotW + (slotW - barW) / 2, yRpm = topPad + (chartH - rpmH);
    barsCtx.fillStyle = '#1e2631'; barsCtx.fillRect(xRpm, topPad, barW, chartH);
    barsCtx.fillStyle = params.rotor_rot[k] > 0 ? '#00e676' : '#ff5252'; barsCtx.fillRect(xRpm, yRpm, barW, rpmH);
    barsCtx.fillStyle = '#eee'; barsCtx.fillText((rpmVal / 1000).toFixed(1) + 'k', xRpm + barW / 2, Math.max(topPad + 8, yRpm - 2));
    barsCtx.fillStyle = '#889'; barsCtx.fillText('M' + (k + 1), xRpm + barW / 2, bh - 4);
  }
  // Draw T-Motor lower cutoff line across throttle bars
  const yCut = topPad + (chartH - params.esc_cutoff * chartH);
  barsCtx.save();
  barsCtx.strokeStyle = '#ff5252'; barsCtx.lineWidth = 1; barsCtx.setLineDash([3, 2]);
  barsCtx.beginPath(); barsCtx.moveTo(4, yCut); barsCtx.lineTo(halfW + 2, yCut); barsCtx.stroke();
  barsCtx.restore();
  barsCtx.textAlign = 'left';
}
@@PILOT_SCENE@@const MAX_TRAIL = 350, trailBuffer = new Float32Array(MAX_TRAIL * 3);
const trailGeometry = new THREE.BufferGeometry();
trailGeometry.setAttribute('position', new THREE.BufferAttribute(trailBuffer, 3));
trailGeometry.setDrawRange(0, 0);
scene.add(new THREE.Line(trailGeometry, new THREE.LineBasicMaterial({ color: 0x00e5ff })));
let trailCount = 0;
@@PILOT_TARGET@@@@PILOT_MOTION@@const domMode = document.getElementById('hud-mode'), domArm = document.getElementById('hud-arm');
const domT = document.getElementById('hud-t'), domTArmed = document.getElementById('hud-t-armed');
const domFps = document.getElementById('hud-fps'), domXyz = document.getElementById('hud-xyz');
const domVin = document.getElementById('hud-vin'), domVvert = document.getElementById('hud-vvert');
const domIbatt = document.getElementById('hud-ibatt'), domVBar = document.getElementById('v-bar');
const domVLbl = document.getElementById('v-label'), domSBar = document.getElementById('soc-bar'), domSLbl = document.getElementById('soc-label');
function animate(now) {
  requestAnimationFrame(animate);
  if (!now) now = performance.now();
  const wallDt = Math.max(0.0, Math.min((now - prevFrameTime) / 1000.0, 0.1));
  prevFrameTime = now;
  framesSinceLastFps++;
  if (now - lastFpsTime >= 250.0) { currentFps = Math.round((framesSinceLastFps * 1000.0) / (now - lastFpsTime)); framesSinceLastFps = 0; lastFpsTime = now; }
  const padCmd = pollXboxGamepad();
  if (!telemetry) { renderer.render(scene, camera); return; }
  let v_fwd = 0.0, v_right = 0.0, vz_man = 0.0, r_man = 0.0;
  if (mode === "JOYSTICK" && padCmd.active) {
    v_fwd = padCmd.v_fwd; v_right = padCmd.v_right; vz_man = padCmd.vz_man; r_man = padCmd.r_man;
  } else if (mode === "KEYBOARD") {
    [v_fwd, v_right, vz_man, r_man] = keyboardAxes();
  }
  sendAxes([v_fwd, v_right, vz_man, r_man]);
  const b = telemetry.buffer;
  const simT = b[0], isArmed = b[1] > 0.5, isEmpty = b[2] > 0.5;
  const x = b[3], y = b[4], z = b[5], vx = b[6], vy = b[7], vz = b[8];
  const roll = b[9], pitch = b[10], yaw = b[11], soc = b[12], vbatt = b[13], ibatt = b[14];
  const cx = b[15], cy = b[16], cz = b[17], armedT = b[18];
  for (let k = 0; k < N; k++) { rpm_out[k] = Math.round(b[19 + k]); thr_out[k] = b[19 + N + k]; }
  updatePilotScene(x, y, z, roll, pitch, yaw, rpm_out, cx, cy, cz, wallDt);
  if (now - lastHudUpdateTime >= HUD_INTERVAL_MS) {
    lastHudUpdateTime = now;
    if (trailCount < MAX_TRAIL) {
      const i3 = trailCount * 3;
      trailBuffer[i3] = droneGroup.position.x; trailBuffer[i3 + 1] = droneGroup.position.y; trailBuffer[i3 + 2] = droneGroup.position.z;
      trailCount++;
    } else {
      trailBuffer.copyWithin(0, 3);
      const i3 = (MAX_TRAIL - 1) * 3;
      trailBuffer[i3] = droneGroup.position.x; trailBuffer[i3 + 1] = droneGroup.position.y; trailBuffer[i3 + 2] = droneGroup.position.z;
    }
    trailGeometry.attributes.position.needsUpdate = true; trailGeometry.setDrawRange(0, trailCount);
    let yawDeg = (yaw * 180.0 / Math.PI) % 360.0;
    if (yawDeg > 180.0) yawDeg -= 360.0; if (yawDeg < -180.0) yawDeg += 360.0;
    eulerHist.push([roll * 180.0 / Math.PI, pitch * 180.0 / Math.PI, yawDeg]);
    if (eulerHist.length > maxHist) eulerHist.shift();
    drawTrackerPlots();
    updateStickPanel(telemetry.cmd_axes || [v_fwd, v_right, vz_man, r_man], telemetry.plant_throttle || thr_out, {source: mode});
    domMode.innerText = mode === "MISSION" ? "MISSION (LIVE PYTHON)" : mode === "JOYSTICK" ? "JOYSTICK (LIVE PYTHON)" : "KEYBOARD (LIVE PYTHON)";
    domArm.innerText = isEmpty ? "BATTERY CUTOFF (PRESS R/X)" : (isArmed ? "TRUE" : "DISARMED");
    domArm.style.color = isEmpty ? "#ff5252" : (isArmed ? "#4caf50" : "#ff9800");
    domT.innerText = simT.toFixed(2) + " s";
    domTArmed.innerText = `${armedT.toFixed(2)} s (${(armedT / 60.0).toFixed(1)} min)`;
    domFps.innerText = `${currentFps} FPS / ${telemetry.hz.toFixed(1)} Hz / ${telemetry.rtf.toFixed(2)}×`;
    domXyz.innerText = `${x.toFixed(2)}, ${y.toFixed(2)}, ${z.toFixed(2)}`;
    domVin.innerText = Math.sqrt(vx * vx + vy * vy).toFixed(2) + " m/s";
    domVvert.innerText = vz.toFixed(2) + " m/s";
    const socPct = Math.max(0.0, Math.min(100.0, soc));
    const vPct = Math.max(0.0, Math.min(100.0, ((vbatt - params.v_batt_min) / (params.v_batt_max - params.v_batt_min)) * 100.0));
    domIbatt.innerText = ibatt.toFixed(1) + " A";
    domVBar.style.width = vPct.toFixed(1) + "%"; domVBar.style.background = vPct > 25 ? "linear-gradient(90deg, #2ecc71, #4caf50)" : "#ff5252";
    domVLbl.innerText = `${vbatt.toFixed(2)} V`;
    domSBar.style.width = socPct.toFixed(1) + "%"; domSBar.style.background = socPct > 20 ? "linear-gradient(90deg, #2ecc71, #4caf50)" : "#ff5252";
    domSLbl.innerText = `${socPct.toFixed(1)}%`;
  }
  renderer.render(scene, camera);
}
requestAnimationFrame(animate);
</script>
</body>
</html>
'''


CONTROLS = r'''
const container = document.getElementById('canvas-container');
const banner = document.getElementById('focus-banner');
const selector = document.getElementById('mission');
const status = document.getElementById('flight-status');
const record = document.getElementById('record');
const stopRecording = document.getElementById('stop-recording');
const saveFlight = document.getElementById('save-flight');
@@PILOT_INPUT@@document.getElementById('run-mission').onclick = () => { selectMode("MISSION"); container.focus(); };
record.onclick = () => { clearKeys(); send({action: "record"}); container.focus(); };
stopRecording.onclick = () => send({action: "stop"});
saveFlight.onclick = () => send({action: "save"});

socket.onmessage = (event) => {
  const data = JSON.parse(event.data);
  if (data.message) status.textContent = data.message;
  if (!data.buffer) return;
  if (!telemetry) {
    mode = data.mode;
    selector.value = data.mission;
    document.getElementById('loading-overlay').style.display = 'none';
  }
  if (!telemetry || telemetry.generation !== data.generation) {
    eulerHist = [];
    trailCount = 0;
    trailGeometry.setDrawRange(0, 0);
  }
  telemetry = data;
  record.disabled = data.recording;
  stopRecording.disabled = !data.recording;
  saveFlight.disabled = !data.has_flight;
  if (data.finished && !status.textContent) status.textContent = "Mission complete";
};
socket.onclose = () => {
  telemetry = null;
  document.getElementById('loading-overlay').style.display = 'flex';
  document.getElementById('loading-text').textContent = "Disconnected from Python. Reload to start a new session.";
};
'''


PILOT_STYLE = r'''<style>
  body { margin: 0; overflow: hidden; font-family: 'Segoe UI', monospace; background: #111; color: #eee; font-size: clamp(10px, min(0.95vw, 1.35vh), 12px); }
  #canvas-container { width: 100%; height: 100svh; position: relative; outline: none; }
  #loading-overlay {
    position: absolute; top: 0; left: 0; width: 100%; height: 100%;
    background: rgba(15, 20, 28, 0.94); z-index: 50;
    display: flex; flex-direction: column; align-items: center; justify-content: center;
  }
  .spinner {
    width: 42px; height: 42px; border: 4px solid #334; border-top-color: #4af;
    border-radius: 50%; animation: spin 0.8s linear infinite; margin-bottom: 14px;
  }
  @keyframes spin { to { transform: rotate(360deg); } }
  #left-panel {
    position: absolute; top: clamp(6px, 1vh, 10px); left: clamp(6px, 1vw, 10px);
    width: clamp(235px, 24vw, 330px); max-height: calc(100svh - 86px);
    overflow-y: auto; scrollbar-width: thin; overscroll-behavior: contain;
    pointer-events: none; display: flex; flex-direction: column; gap: clamp(5px, 0.8vh, 8px);
  }
  .panel-box {
    background: rgba(15, 20, 28, 0.90);
    padding: clamp(6px, 0.9vh, 10px) clamp(8px, 1vw, 14px); border-radius: 8px;
    border: 1px solid #334; font-size: clamp(9.5px, min(0.86vw, 1.32vh), 11.5px);
    line-height: 1.4; pointer-events: auto;
  }
  #right-stack {
    position: absolute; top: clamp(6px, 1vh, 10px); right: clamp(6px, 1vw, 10px);
    width: clamp(220px, 21vw, 285px); max-height: calc(100svh - 86px);
    overflow-y: auto; scrollbar-width: thin; overscroll-behavior: contain;
    pointer-events: none; display: flex; flex-direction: column; gap: clamp(5px, 0.8vh, 8px);
  }
  #controls-help {
    background: rgba(15, 20, 28, 0.90);
    padding: clamp(6px, 0.9vh, 10px) clamp(8px, 1vw, 14px); border-radius: 8px;
    border: 1px solid #334; pointer-events: auto;
    font-size: clamp(9.3px, min(0.84vw, 1.28vh), 11.2px); line-height: 1.38;
  }
  #stick-panel { pointer-events: auto; padding: clamp(6px, 0.8vh, 8px) clamp(8px, 1vw, 12px); }
  .stick-grid { display: grid; grid-template-columns: 1fr 1fr; gap: clamp(4px, 0.7vw, 8px); margin-top: 4px; }
  .stick-col { display: flex; flex-direction: column; align-items: center; min-width: 0; }
  .stick-head { font-size: clamp(8.8px, min(0.76vw, 1.15vh), 10px); color: #bbb; font-weight: bold; margin-bottom: 3px; }
  canvas.stick-canvas {
    width: 100%; max-width: clamp(68px, min(7.2vw, 10.5vh), 104px); aspect-ratio: 1; background: #121721;
    border: 1px solid #3c4d66; border-radius: 4px; display: block;
  }
  .stick-readout {
    font-size: clamp(8.5px, min(0.74vw, 1.12vh), 9.8px); color: #cfd8dc; margin-top: 3px; text-align: center;
    font-variant-numeric: tabular-nums; line-height: 1.25;
  }
  .stick-motor {
    margin-top: 5px; padding-top: 4px; border-top: 1px solid #2a3546;
    font-size: clamp(8.8px, min(0.76vw, 1.16vh), 10px); color: #ffeb3b; font-variant-numeric: tabular-nums;
  }
  .val { color: #4af; font-weight: bold; float: right; }
  .title { color: #fff; font-weight: bold; font-size: clamp(10px, min(0.9vw, 1.35vh), 11.8px); border-bottom: 1px solid #445; padding-bottom: 3px; margin-bottom: 5px; }
  .key { background: #334; padding: 1px 5px; border-radius: 3px; color: #ffeb3b; font-weight: bold; }
  .batt-grid { display: flex; gap: 8px; margin-top: 5px; }
  .batt-col { flex: 1; }
  .batt-col-title { font-size: clamp(9px, min(0.78vw, 1.18vh), 10.5px); color: #bbb; margin-bottom: 2px; display: flex; justify-content: space-between; }
  .batt-wrap {
    background: #222a35; border: 1px solid #445; border-radius: 4px;
    height: 15px; width: 100%; overflow: hidden; position: relative;
  }
  .bar-fill { height: 100%; width: 100%; background: linear-gradient(90deg, #2ecc71, #4caf50); }
  .bar-label {
    position: absolute; top: 0; left: 0; width: 100%; text-align: center;
    font-size: clamp(8.8px, min(0.76vw, 1.15vh), 10px); line-height: 15px; font-weight: bold; color: #fff; text-shadow: 0 0 3px #000;
  }
  canvas.plot-canvas {
    width: 100%; height: auto; background: #121721; border: 1px solid #2a3546; border-radius: 4px; display: block; margin-top: 4px;
  }
  #euler-canvas { max-height: clamp(48px, 9.5vh, 82px); }
  #bars-canvas { max-height: clamp(60px, 12vh, 105px); }
  .legend-inline { float: right; font-size: 10px; font-weight: normal; }
  #focus-banner {
    position: absolute; bottom: clamp(6px, 1.1vh, 12px); left: 50%; transform: translateX(-50%);
    background: rgba(255, 152, 0, 0.95); color: #000; font-weight: bold;
    padding: clamp(3px, 0.6vh, 5px) clamp(10px, 1.4vw, 16px); border-radius: 20px;
    font-size: clamp(10px, min(0.92vw, 1.38vh), 12px); pointer-events: none;
    white-space: nowrap; max-width: 94vw; overflow: hidden; text-overflow: ellipsis;
  }
  #flight-actions { position: absolute; bottom: clamp(32px, 5.2vh, 48px); left: 12px; right: 12px; z-index: 2;
    display: flex; flex-wrap: wrap; align-items: center; gap: clamp(4px, 0.6vw, 6px);
    font-size: clamp(10.2px, min(0.9vw, 1.35vh), 12px); }
  #flight-actions button, #flight-actions select { background: #1b2430; color: #eee;
    border: 1px solid #567; border-radius: 4px; padding: clamp(3px, 0.55vh, 5px) clamp(4px, 0.7vw, 6px);
    font-size: inherit; }
  #flight-actions button:disabled { opacity: 0.5; }
  #flight-status { background: #111b; padding: 4px; }
  @media (max-height: 780px) {
    #left-panel, #right-stack { max-height: calc(100svh - 76px); gap: 5px; }
    .panel-box, #controls-help { padding: 6px 9px; line-height: 1.32; }
    #flight-actions { bottom: 32px; }
  }
  @media (max-width: 920px) {
    #left-panel { width: min(46vw, 290px); max-height: calc(100svh - 92px); }
    #right-stack { width: min(46vw, 270px); max-height: calc(100svh - 92px); }
    #flight-actions { bottom: 34px; font-size: 10.5px; }
  }
</style>'''

PILOT_HELP = r'''    <div class="title">PILOT COMMANDS (FRD / NED)</div>
    <span class="key">W</span><span class="key">S</span> / <span class="key">L-Stick Y</span> : Pitch Fwd / Back (Vx)<br>
    <span class="key">A</span><span class="key">D</span> / <span class="key">L-Stick X</span> : Roll Left / Right (Vy)<br>
    <span class="key">↑</span><span class="key">↓</span> / <span class="key">R-Stick Y</span> : Climb / Descend (-Vz/+Vz)<br>
    <span class="key">←</span><span class="key">→</span> / <span class="key">R-Stick X</span> : Yaw Left / Right (ψ)<br>
    <span class="key">SPACE</span> / <span class="key">Btn A</span> : Arm/Disarm  |  <span class="key">R</span>/<span class="key">X</span> : Reset<br>
'''

PILOT_STICKS_HTML = r'''<div class="panel-box" id="stick-panel">
  <div class="title">CONTROLLER STICKS &amp; PLANT MOTOR MODEL <span id="stick-source" class="legend-inline"></span></div>
  <div class="stick-grid">
    <div class="stick-col">
      <div class="stick-head">L: THROTTLE / YAW</div>
      <canvas id="stick-left" class="stick-canvas" width="112" height="112"></canvas>
      <div class="stick-readout" id="stick-left-read">Climb +0.00 m/s · Yaw +0.0°/s</div>
    </div>
    <div class="stick-col">
      <div class="stick-head">R: PITCH / ROLL</div>
      <canvas id="stick-right" class="stick-canvas" width="112" height="112"></canvas>
      <div class="stick-readout" id="stick-right-read">Fwd +0.00 m/s · Rgt +0.00 m/s</div>
    </div>
  </div>
  <div class="stick-motor" id="stick-motor-delta">Plant thr: 0.000 [0.000..0.000] · Δ hover: +0.000</div>
</div>'''

PILOT_STICKS_JS = r'''const stickLeftCanvas = document.getElementById('stick-left');
const stickRightCanvas = document.getElementById('stick-right');
const stickLeftCtx = stickLeftCanvas ? stickLeftCanvas.getContext('2d') : null;
const stickRightCtx = stickRightCanvas ? stickRightCanvas.getContext('2d') : null;
function drawStickBox(ctx, canvas, xNorm, yNorm, labelTop, labelBottom, labelLeft, labelRight) {
  if (!ctx || !canvas) return;
  const w = canvas.width, h = canvas.height, pad = 10;
  const xClamped = Math.max(-1, Math.min(1, xNorm)), yClamped = Math.max(-1, Math.min(1, yNorm));
  const half = (w - 2 * pad) / 2, cx = w / 2, cy = h / 2;
  ctx.clearRect(0, 0, w, h);
  ctx.strokeStyle = '#263244'; ctx.lineWidth = 1;
  ctx.strokeRect(pad, pad, half * 2, half * 2);
  ctx.save(); ctx.setLineDash([2, 2]);
  ctx.strokeRect(cx - half * 0.5, cy - half * 0.5, half, half);
  ctx.restore();
  ctx.beginPath();
  ctx.moveTo(cx, pad); ctx.lineTo(cx, h - pad);
  ctx.moveTo(pad, cy); ctx.lineTo(w - pad, cy);
  ctx.stroke();
  const px = cx + xClamped * half, py = cy - yClamped * half;
  const mag = Math.max(Math.abs(xNorm), Math.abs(yNorm));
  const dotColor = mag >= 0.95 ? '#69f0ae' : (mag > 0.02 ? '#40c4ff' : '#78909c');
  ctx.strokeStyle = dotColor; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(px, py); ctx.stroke();
  ctx.fillStyle = dotColor;
  ctx.beginPath(); ctx.arc(px, py, 4.5, 0, Math.PI * 2); ctx.fill();
  ctx.fillStyle = '#8899aa'; ctx.font = '9px monospace';
  ctx.textAlign = 'center'; ctx.fillText(labelTop, cx, 8); ctx.fillText(labelBottom, cx, h - 2);
  ctx.textAlign = 'left'; ctx.fillText(labelLeft, 2, cy + 3);
  ctx.textAlign = 'right'; ctx.fillText(labelRight, w - 2, cy + 3);
  ctx.textAlign = 'left';
}
function updateStickPanel(axes, plantThr, opts = {}) {
  if (!stickLeftCtx || !stickRightCtx || !axes) return;
  const fwd = axes[0] || 0, rgt = axes[1] || 0, down = axes[2] || 0, yawRate = axes[3] || 0;
  const climbSpeed = Math.max(1e-6, params.pilot_climb_speed || 1);
  const yawMax = Math.max(1e-6, params.yaw_rate_max || 1);
  const xySpeed = Math.max(1e-6, params.pilot_xy_speed || 3.0);
  const climbVal = -down;
  const climbNorm = climbVal / climbSpeed, yawNorm = yawRate / yawMax;
  const fmt = (v, n) => `${v >= 0 ? '+' : ''}${v.toFixed(n)}`;
  drawStickBox(stickLeftCtx, stickLeftCanvas, yawNorm, climbNorm, `+${climbSpeed.toFixed(2)}↑`, `-${climbSpeed.toFixed(2)}↓`, 'CCW', 'CW');
  drawStickBox(stickRightCtx, stickRightCanvas, rgt, fwd, `+${xySpeed.toFixed(1)}`, `-${xySpeed.toFixed(1)}`, 'L', 'R');
  const srcEl = document.getElementById('stick-source');
  if (srcEl && opts.source) srcEl.textContent = opts.source;
  const leftEl = document.getElementById('stick-left-read');
  if (leftEl) leftEl.innerHTML = `Climb ${fmt(climbVal, 2)} m/s (${Math.round(climbNorm * 100)}%)<br>Yaw ${fmt(yawRate * 180 / Math.PI, 1)}°/s (${fmt(yawRate, 2)} r/s)`;
  const rightEl = document.getElementById('stick-right-read');
  if (rightEl) rightEl.innerHTML = `Fwd ${fmt(fwd * xySpeed, 2)} m/s (${Math.round(fwd * 100)}%)<br>Rgt ${fmt(rgt * xySpeed, 2)} m/s (${Math.round(rgt * 100)}%)`;
  const motorEl = document.getElementById('stick-motor-delta');
  if (motorEl && Array.isArray(plantThr) && plantThr.length) {
    let sum = 0, lo = plantThr[0], hi = plantThr[0];
    for (const v of plantThr) { sum += v; if (v < lo) lo = v; if (v > hi) hi = v; }
    const avg = sum / plantThr.length;
    if (typeof opts.error === 'number') {
      motorEl.textContent = `Plant thr avg ${avg.toFixed(3)} [${lo.toFixed(2)}..${hi.toFixed(2)}] · Max Δ: ${opts.error.toExponential(2)}`;
    } else {
      const dHover = avg - (params.throttle_hover || 0);
      motorEl.textContent = `Plant thr avg ${avg.toFixed(3)} [${lo.toFixed(2)}..${hi.toFixed(2)}] · Δ hover: ${fmt(dHover, 3)}`;
    }
  }
}
'''

PILOT_GAMEPAD = r'''function applyDeadband(val, db=0.08) {
  if (Math.abs(val) < db) return 0.0;
  return (val - Math.sign(val) * db) / (1.0 - db);
}
function pollXboxGamepad() {
  const gamepads = navigator.getGamepads ? navigator.getGamepads() : [];
  let gp = null;
  for (let i = 0; i < gamepads.length; i++) { if (gamepads[i] && gamepads[i].connected) { gp = gamepads[i]; break; } }
  const padStatusEl = document.getElementById('hud-pad-status');
  if (!gp) {
    prevBtnA = prevBtnX = false;
    padStatusEl.innerText = "Gamepad: None"; padStatusEl.style.color = "#888";
    return { v_fwd: 0, v_right: 0, vz_man: 0, r_man: 0, active: false };
  }
  padStatusEl.innerText = "Xbox Pad: Ready"; padStatusEl.style.color = "#69f0ae";
  const lx = applyDeadband(gp.axes[0] || 0.0), ly = applyDeadband(gp.axes[1] || 0.0);
  const rx = applyDeadband(gp.axes[2] || 0.0), ry = applyDeadband(gp.axes[3] || 0.0);
  const btnA = gp.buttons[0] && gp.buttons[0].pressed;
  const btnX = gp.buttons[2] && gp.buttons[2].pressed;
  if (btnA && !prevBtnA) send({action: "arm"});
  if (btnX && !prevBtnX) send({action: "reset"});
  prevBtnA = btnA; prevBtnX = btnX;
  if (Math.abs(lx) > 0.12 || Math.abs(ly) > 0.12 || Math.abs(rx) > 0.12 || Math.abs(ry) > 0.12) {
    if (mode === "KEYBOARD") selectMode("JOYSTICK");
    banner.style.display = 'none';
  }
  return { v_fwd: -ly, v_right: lx, vz_man: ry * params.pilot_climb_speed, r_man: rx * params.yaw_rate_max, active: true };
}
'''

PILOT_SCENE = r'''const scene = new THREE.Scene(); scene.background = new THREE.Color(0x161b24);
const camera = new THREE.PerspectiveCamera(55, container.clientWidth / container.clientHeight, 0.05, 200);
const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
renderer.setSize(container.clientWidth, container.clientHeight);
window.addEventListener("resize", () => {
  camera.aspect = container.clientWidth / container.clientHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(container.clientWidth, container.clientHeight);
});
container.appendChild(renderer.domElement);
scene.add(new THREE.AmbientLight(0xffffff, 0.65));
const dirLight = new THREE.DirectionalLight(0xffffff, 0.85); dirLight.position.set(10, 20, 10); scene.add(dirLight);
scene.add(new THREE.GridHelper(60, 60, 0x4488ff, 0x2a3546)); scene.add(new THREE.AxesHelper(1.0));
const droneGroup = new THREE.Group();
const bodyMat = new THREE.MeshStandardMaterial({ color: 0xeeeeee, roughness: 0.3 });
const armMat = new THREE.MeshStandardMaterial({ color: 0x3a4252 });
const propMatCW = new THREE.MeshBasicMaterial({ color: 0xff4444, side: THREE.DoubleSide, transparent: true, opacity: 0.80 });
const propMatCCW = new THREE.MeshBasicMaterial({ color: 0x00e676, side: THREE.DoubleSide, transparent: true, opacity: 0.80 });
const visScale = 1.6, D_vis = params.rotor_d * visScale;
const visExtent = Math.max(0.5, params.max_arm * visScale + D_vis * 0.5);
const camBack = Math.max(3.6, visExtent * 3.1), camUp = Math.max(1.4, visExtent * 1.15), camLook = Math.max(0.6, visExtent * 0.35);
droneGroup.add(new THREE.Mesh(new THREE.CylinderGeometry(0.045*visScale, 0.045*visScale, 0.03*visScale, 16), bodyMat));
const nose = new THREE.Mesh(new THREE.ConeGeometry(0.025*visScale, 0.09*visScale, 12), new THREE.MeshBasicMaterial({ color: 0xffeb3b }));
nose.rotation.z = -Math.PI / 2; nose.position.set(0.065*visScale, 0, 0); droneGroup.add(nose);
const props = [];
for (let k = 0; k < N; k++) {
  const px = params.rotor_pos_x[k] * visScale, pz = params.rotor_pos_y[k] * visScale;
  const armLen = Math.hypot(px, pz), angle_three = Math.atan2(pz, px);
  if (armLen > 1e-4) {
    const arm = new THREE.Mesh(new THREE.CylinderGeometry(0.006*visScale, 0.006*visScale, armLen), armMat);
    arm.position.set(px / 2, 0, pz / 2); arm.rotation.z = Math.PI / 2; arm.rotation.y = -angle_three;
    droneGroup.add(arm);
  }
  const motor = new THREE.Mesh(new THREE.CylinderGeometry(0.014*visScale, 0.014*visScale, 0.024*visScale, 12), armMat);
  motor.position.set(px, 0.01*visScale, pz); droneGroup.add(motor);
  const mat = params.rotor_rot[k] > 0 ? propMatCCW : propMatCW;
  const propGroup = new THREE.Group();
  const chord_vis = (params.c * visScale) * 1.4;
  for (let b = 0; b < params.Nb; b++) {
    const blade = new THREE.Mesh(new THREE.BoxGeometry(D_vis / 2, 0.0025, chord_vis), mat);
    const b_ang = (b * 2.0 * Math.PI) / params.Nb;
    blade.position.set(Math.cos(b_ang) * (D_vis / 4), 0, Math.sin(b_ang) * (D_vis / 4));
    blade.rotation.y = -b_ang; propGroup.add(blade);
  }
  propGroup.position.set(px, 0.024*visScale, pz); droneGroup.add(propGroup); props.push(propGroup);
}
scene.add(droneGroup);
'''

PILOT_TARGET = r'''const desiredCamPos = new THREE.Vector3(), lookAheadPos = new THREE.Vector3();
const targetMarker = new THREE.Mesh(new THREE.SphereGeometry(0.05, 12, 12), new THREE.MeshBasicMaterial({ color: 0xffeb3b, wireframe: true }));
scene.add(targetMarker);
'''

PILOT_MOTION = r'''function posePilotAircraft(group, props, x, y, z, roll, pitch, yaw, rpm, wallDt) {
  group.position.set(x, -z + 0.02, y);
  group.rotation.order = 'YZX'; group.rotation.y = -yaw; group.rotation.z = pitch; group.rotation.x = roll;
  const propStepScale = wallDt * 60.0;
  for (let idx = 0; idx < N; idx++) {
    props[idx].rotation.y += (params.rotor_rot[idx] > 0 ? 1 : -1) * (rpm[idx] / Math.max(1.0, params.rpm_hover)) * 0.45 * propStepScale;
  }
}
function updatePilotScene(x, y, z, roll, pitch, yaw, rpm, cx, cy, cz, wallDt) {
  posePilotAircraft(droneGroup, props, x, y, z, roll, pitch, yaw, rpm, wallDt);
  targetMarker.position.set(cx, -cz, cy);
  const camAlpha = 1.0 - Math.exp(-12.0 * wallDt), c_yaw = Math.cos(yaw), s_yaw = Math.sin(yaw);
  desiredCamPos.set(droneGroup.position.x - camBack * c_yaw, droneGroup.position.y + camUp, droneGroup.position.z - camBack * s_yaw);
  camera.position.lerp(desiredCamPos, camAlpha);
  lookAheadPos.set(droneGroup.position.x + camLook * c_yaw, droneGroup.position.y + 0.12, droneGroup.position.z + camLook * s_yaw);
  camera.lookAt(lookAheadPos);
}
'''

PILOT_INPUT = r'''const keys = new Set();
const flightKeys = new Set(['KeyW', 'KeyS', 'KeyA', 'KeyD', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight']);
const socket = new WebSocket(`ws://${location.host}/flight`);
let lastAxes = null;
let lastAxesTime = 0;

function send(message) {
  if (socket.readyState === WebSocket.OPEN) socket.send(JSON.stringify(message));
}

function keyboardAxes() {
  return [
    Number(keys.has('KeyW')) - Number(keys.has('KeyS')),
    Number(keys.has('KeyD')) - Number(keys.has('KeyA')),
    (Number(keys.has('ArrowDown')) - Number(keys.has('ArrowUp'))) * params.pilot_climb_speed,
    (Number(keys.has('ArrowRight')) - Number(keys.has('ArrowLeft'))) * params.yaw_rate_max,
  ];
}

function sendAxes(axes) {
  const now = performance.now();
  if (!lastAxes || axes.some((value, index) => value !== lastAxes[index]) || now - lastAxesTime > 200) {
    send({axes});
    lastAxes = axes;
    lastAxesTime = now;
  }
}

function clearKeys() {
  keys.clear();
  sendAxes([0, 0, 0, 0]);
}

function selectMode(next) {
  clearKeys();
  mode = next;
  send({action: "mode", mode, mission: selector.value});
  status.textContent = "";
}

function resetSim() {
  clearKeys();
  send({action: "reset"});
  status.textContent = "";
}

container.addEventListener('focus', () => { banner.style.display = 'none'; });
container.addEventListener('blur', () => { banner.style.display = 'block'; clearKeys(); });
window.addEventListener('blur', clearKeys);
document.addEventListener('visibilitychange', () => { if (document.hidden) clearKeys(); });
container.addEventListener('keydown', (e) => {
  if (e.target !== container) return;
  if (flightKeys.has(e.code) || e.code === 'Space') e.preventDefault();
  if (flightKeys.has(e.code) && mode === "KEYBOARD" && (!e.repeat || keys.has(e.code))) {
    keys.add(e.code);
    sendAxes(keyboardAxes());
  }
  if (e.repeat) return;
  if (e.code === 'Space') send({action: "arm"});
  if (e.code === 'KeyR') resetSim();
  if (e.code === 'KeyK') selectMode("KEYBOARD");
  if (e.code === 'KeyJ') selectMode("JOYSTICK");
  if (e.code === 'KeyM') selectMode("MISSION");
});
window.addEventListener('keyup', (e) => {
  if (keys.delete(e.code)) sendAxes(keyboardAxes());
});
'''

# Keep the original cockpit and comparison on the same viewport, aircraft and controls.
PILOT_SHARED = {
    name: globals()[name] for name in (
        "PILOT_STYLE", "PILOT_HELP", "PILOT_GAMEPAD", "PILOT_STICKS_HTML", "PILOT_STICKS_JS",
        "PILOT_SCENE", "PILOT_TARGET", "PILOT_MOTION", "PILOT_INPUT",
    )
}


def with_pilot_components(template):
    for name, component in PILOT_SHARED.items():
        template = template.replace(f"@@{name}@@", component)
    return template


PAGE = with_pilot_components(PAGE)
CONTROLS = with_pilot_components(CONTROLS)
