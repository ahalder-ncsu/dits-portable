'use strict';

const $ = id => document.getElementById(id);
const params = JSON.parse($('params').textContent);
const N = params.num_rotors;
const container = $('canvas-container');
const banner = $('focus-banner');
const selector = $('mission');
const sourceSelector = $('source');
const status = $('flight-status');
const controls = ['arm', 'pause', 'step', 'reset', 'source'].map($);
let telemetry = null;
let mode = document.documentElement.dataset.mode;
let prevBtnA = false, prevBtnX = false;
let focused = true;
let notice = '';

@@PILOT_INPUT@@
@@PILOT_GAMEPAD@@
@@PILOT_STICKS_JS@@
@@PILOT_SCENE@@
@@PILOT_TARGET@@
@@PILOT_MOTION@@

const ghostGroup = droneGroup.clone();
const ghostProps = props.map(prop => ghostGroup.children[droneGroup.children.indexOf(prop)]);
const ghostMaterials = new Map();
ghostGroup.traverse(mesh => {
  if (!mesh.isMesh) return;
  const material = mesh.material;
  if (!ghostMaterials.has(material)) {
    const ghost = material.clone();
    ghost.color.lerp(new THREE.Color(0xadb7c6), 0.78);
    ghost.transparent = true;
    ghost.opacity = 0.18;
    ghost.depthWrite = false;
    ghostMaterials.set(material, ghost);
  }
  mesh.material = ghostMaterials.get(material);
});
scene.add(ghostGroup);

const dashboard = {};
for (const [key, title] of [['ghost', 'PYTHON GHOST TELEMETRY'], ['primary', `${params.backendLabel} PRIMARY TELEMETRY (${params.precision.toUpperCase()})`]]) {
  const panel = $(`${key}-panel`);
  panel.append($('dashboard').content.cloneNode(true));
  panel.querySelector('h2').textContent = title;
  const fields = Object.fromEntries(Array.from(panel.querySelectorAll('[data-field]'), node => [node.dataset.field, node]));
  const rows = Array.from({length: N}, (_, i) => {
    const row = document.createElement('li');
    row.innerHTML = `<span>${i + 1}</span><progress aria-label="Rotor ${i + 1} throttle" max="1" value="0"></progress><span>0.000</span>`;
    panel.querySelector('.rotors').append(row);
    return row;
  });
  dashboard[key] = {fields, rows};
}

function showBranch(key, branch, delta) {
  const {fields, rows} = dashboard[key];
  const [vx, vy, vz] = branch.state.slice(6, 9);
  fields.position.textContent = branch.state.slice(0, 3).map(x => x.toFixed(2)).join(', ');
  fields.attitude.textContent = branch.state.slice(3, 6).map(x => (x * 180 / Math.PI).toFixed(2)).join(', ');
  fields.vin.textContent = Math.hypot(vx, vy).toFixed(2);
  fields.vvert.textContent = vz.toFixed(2);
  fields.voltage.textContent = branch.voltage.toFixed(2);
  fields.armed.textContent = branch.cutoff ? 'BATTERY CUTOFF' : (branch.armed ? 'Armed' : 'Disarmed');
  fields.armed.dataset.armed = branch.armed;
  rows.forEach((row, i) => {
    row.children[1].value = branch.throttle[i];
    row.children[2].textContent = branch.throttle[i].toFixed(3);
    if (delta) row.title = `Rotor ${i + 1} · max Δ ${delta[i].toExponential(3)}`;
  });
}

sourceSelector.onchange = () => selectMode(sourceSelector.value);
selector.onchange = () => selectMode('MISSION');
$('arm').onclick = () => { notice = ''; send({action: 'arm'}); container.focus(); };
$('pause').onclick = () => { notice = ''; send({action: 'pause'}); };
$('step').onclick = () => { notice = ''; send({action: 'step'}); };
$('reset').onclick = () => { notice = ''; resetSim(); };
container.addEventListener('pointerdown', () => container.focus({preventScroll: true}));
window.addEventListener('blur', () => { focused = false; });
window.addEventListener('focus', () => { focused = true; });

const showTrails = ['PX4 SITL', 'Pixhawk 6X PIL'].includes(params.backendLabel);
const trailCapacity = 1200;
function makeTrail(color) {
  const geometry = new THREE.BufferGeometry();
  const vertices = new THREE.BufferAttribute(new Float32Array(trailCapacity * 3), 3);
  geometry.setAttribute('position', vertices.setUsage(THREE.DynamicDrawUsage));
  geometry.setDrawRange(0, 0);
  const line = new THREE.Line(geometry, new THREE.LineBasicMaterial({color}));
  line.frustumCulled = false;
  scene.add(line);
  return {line, vertices, count: 0};
}
const trails = showTrails ? {primary: makeTrail(0x67caff), ghost: makeTrail(0xf3b865)} : {};

function updateTrails(data) {
  if (telemetry?.generation === data.generation && telemetry?.tick === data.tick) return;
  for (const [key, trail] of Object.entries(trails)) {
    if (telemetry?.generation !== data.generation) trail.count = 0;
    if (trail.count === trailCapacity) {
      trail.vertices.array.copyWithin(0, 3);
      trail.count -= 1;
    }
    const [x, y, z] = data[key].state;
    trail.vertices.setXYZ(trail.count++, x, -z, y);
    trail.vertices.needsUpdate = true;
    trail.line.geometry.setDrawRange(0, trail.count);
  }
}

const modes = {keyboard: 'KEYBOARD', gamepad: 'JOYSTICK', mission: 'MISSION', rc: 'RC'};
const rcOption = sourceSelector.querySelector('option[value="RC"]');
socket.onmessage = event => {
  const data = JSON.parse(event.data);
  if (data.message) {
    if (data.startupFault) $('loading-text').textContent = data.message;
    notice = data.message;
    status.textContent = notice;
    return;
  }
  if (!telemetry || telemetry.generation !== data.generation) notice = '';
  if (telemetry && telemetry.arm_requested !== data.arm_requested) notice = '';
  mode = modes[data.source];
  if (rcOption) rcOption.hidden = !data.rc_supported;
  updateTrails(data);
  telemetry = data;
  $('loading-overlay').style.display = 'none';
  sourceSelector.value = mode;
  selector.value = data.mission;
  $('mission-label').hidden = mode !== 'MISSION';
  controls.forEach(node => { node.disabled = false; });
  $('arm').textContent = data.arm_requested ? 'Disarm simulation' : 'Arm simulation';
  $('arm').setAttribute('aria-pressed', data.arm_requested);
  $('pause').textContent = data.paused ? (mode === 'MISSION' && data.tick === 0 ? 'Run mission' : 'Run') : 'Pause';
  $('pause').disabled = data.finished;
  $('step').disabled = !data.paused || data.finished;
  if (data.fault) {
    controls.forEach(node => { node.disabled = node.id !== 'reset'; });
    status.textContent = `${data.fault} · Reset to reconnect`;
  } else if (notice) status.textContent = notice;
  else if (data.finished) status.textContent = 'Mission complete';
  else if (data.paused && mode === 'MISSION' && data.tick === 0) {
    status.textContent = data.arm_requested ? 'Armed · choose Run mission or Single step' : 'Paused · arm to start mission';
  } else if (data.paused) {
    status.textContent = data.arm_requested ? 'Paused · choose Run to fly' : 'Paused · arm to fly';
  } else status.textContent = 'Running';
  if (['PX4 SITL', 'Pixhawk 6X PIL'].includes(params.backendLabel) && !data.fault) status.textContent += ` · ${params.backendLabel} connected`;
  if (mode === 'RC' && !data.fault) {
    status.textContent += data.rc_status?.valid
      ? ` · FrSky RC active [${data.rc_axes.map(v => v.toFixed(2)).join(', ')}]`
      : ' · FrSky RC waiting (bind TX / calibrate Radio in QGC)';
  }
  const maxSep = data.peak_separation ?? data.separation;
  const maxVelSep = data.peak_velocity_separation ?? data.velocity_separation;
  const maxVin = data.peak_vin_error ?? data.vin_error;
  const maxVz = data.peak_vz_error ?? data.vz_error;
  const maxDelta = data.peak_delta ?? data.delta;
  $('tick').textContent = `${data.tick} · ${(data.tick * params.dt).toFixed(2)} s`;
  $('separation').textContent = `${maxSep.toExponential(2)} m`;
  $('vel-separation').textContent = `${maxVelSep.toExponential(2)} m/s`;
  $('vel-axes-error').textContent = `${maxVin.toExponential(2)} / ${maxVz.toExponential(2)} m/s`;
  if (data.tuning) {
    params.pilot_xy_speed = data.tuning.xy_max;
    params.pilot_climb_speed = data.tuning.climb_max;
    params.yaw_rate_max = data.tuning.yaw_max_deg * Math.PI / 180;
    const al = data.tuning.alphas.map(a => a.toFixed(2)).join('/');
    const autoV = (typeof data.tuning.autoland_v === 'number') ? ` · Land≤${data.tuning.autoland_v.toFixed(1)}V` : '';
    $('tuning-summary').textContent =
      `${al} · ${data.tuning.xy_max.toFixed(1)}m/s ${data.tuning.climb_max.toFixed(2)}↑ ${data.tuning.yaw_max_deg.toFixed(0)}°/s ${data.tuning.tilt_max_deg.toFixed(0)}°${autoV}`;
  }
  $('error').textContent = data.peak.toExponential(2);
  $('peak').textContent = data.peak.toExponential(2);
  $('rotor-delta').textContent = maxDelta.map((value, i) => `R${i + 1} ${value.toExponential(2)}`).join(' · ');
  showBranch('ghost', data.ghost);
  showBranch('primary', data.primary, maxDelta);
  updateStickPanel(data.cmd_axes, data.primary.plant_throttle || data.primary.throttle,
                   {source: mode, error: data.peak});
};
socket.onclose = event => {
  telemetry = null;
  controls.forEach(node => { node.disabled = true; });
  clearKeys();
  $('loading-overlay').style.display = 'flex';
  $('loading-text').textContent = event.reason || 'Disconnected. Reload to start a new comparison session.';
};

let prevFrameTime = performance.now();
function animate(now) {
  requestAnimationFrame(animate);
  const wallDt = Math.max(0.0, Math.min((now - prevFrameTime) / 1000.0, 0.1));
  prevFrameTime = now;
  if (telemetry) {
    if (mode !== 'RC') {
      let axes = [0, 0, 0, 0];
      if (focused && !document.hidden) {
        const pad = pollXboxGamepad();
        if (mode === 'JOYSTICK' && pad.active) axes = [pad.v_fwd, pad.v_right, pad.vz_man, pad.r_man];
        else if (mode === 'KEYBOARD') axes = keyboardAxes();
      }
      sendAxes(axes);
    }
    const [x, y, z, roll, pitch, yaw] = telemetry.primary.state;
    updatePilotScene(x, y, z, roll, pitch, yaw, telemetry.primary.rpm.map(Math.round),
                     ...telemetry.target, wallDt);
    ghostGroup.visible = $('ghost-visible').checked;
    if (showTrails) trails.ghost.line.visible = ghostGroup.visible;
    if (ghostGroup.visible) {
      posePilotAircraft(ghostGroup, ghostProps, ...telemetry.ghost.state.slice(0, 6),
                        telemetry.ghost.rpm.map(Math.round), wallDt);
    }
    $('overlap').hidden = !ghostGroup.visible || telemetry.separation >= 0.04;
  }
  renderer.render(scene, camera);
}
requestAnimationFrame(animate);
