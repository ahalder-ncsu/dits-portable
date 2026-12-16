"""Three.js recorded-flight presentation."""

from string import Template


def render_page(recording_json):
    return PAGE.substitute(recording=recording_json)


PAGE = Template("""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>AE352 Flight Replay</title>
<style>
  body { margin: 0; color: #eee; background: #111722; font: 1rem system-ui, sans-serif; }
  h1 { margin: 1rem; font-size: 1.25rem; }
  #viewport { height: 72vh; }
  canvas { display: block; }
  #controls { display: flex; flex-wrap: wrap; gap: 1rem; align-items: center; padding: 1rem; }
  #seek { flex: 1; min-width: 12rem; }
  #time { font-variant-numeric: tabular-nums; }
  #legend { margin: 0 1rem 1rem; color: #51d8ff; }
  #ghost-key { color: #ffab5c; }
</style>
<script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
</head>
<body>
<h1>AE352 Flight Replay</h1>
<div id="viewport"></div>
<div id="controls">
  <button id="play" type="button">Play</button>
  <button id="restart" type="button">Restart</button>
  <input id="seek" type="range" min="0" value="0" step="any" aria-label="Simulation time">
  <output id="time" for="seek"></output>
  <label>Speed
    <select id="speed">
      <option value="0.25">0.25×</option><option value="0.5">0.5×</option>
      <option value="1" selected>1×</option><option value="2">2×</option>
      <option value="4">4×</option><option value="8">8×</option>
    </select>
  </label>
  <label><input id="trails" type="checkbox" checked> Trails</label>
</div>
<p id="legend">Recorded flight <span id="ghost-key" hidden> · Ghost run</span></p>
<script id="recording" type="application/json">$recording</script>
<script>
const data = JSON.parse(document.getElementById("recording").textContent);
const params = data.aircraft;
const N = params.num_rotors;
const viewport = document.getElementById("viewport");
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x161b24);
const camera = new THREE.PerspectiveCamera(55, 1, 0.02, 10000);
const renderer = new THREE.WebGLRenderer({antialias: true});
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
viewport.appendChild(renderer.domElement);
scene.add(new THREE.AmbientLight(0xffffff, 0.65));
const sun = new THREE.DirectionalLight(0xffffff, 0.85);
sun.position.set(10, 20, 10);
scene.add(sun);
const droneGroup = new THREE.Group();
const bodyMat = new THREE.MeshStandardMaterial({ color: 0xeeeeee, roughness: 0.3 });
const armMat = new THREE.MeshStandardMaterial({ color: 0x3a4252 });
const propMatCW = new THREE.MeshBasicMaterial({ color: 0xff4444, side: THREE.DoubleSide, transparent: true, opacity: 0.80 });
const propMatCCW = new THREE.MeshBasicMaterial({ color: 0x00e676, side: THREE.DoubleSide, transparent: true, opacity: 0.80 });
const visScale = 1.6, D_vis = params.rotor_d * visScale;
droneGroup.add(new THREE.Mesh(new THREE.CylinderGeometry(0.045*visScale, 0.045*visScale, 0.03*visScale, 16), bodyMat));
const nose = new THREE.Mesh(new THREE.ConeGeometry(0.025*visScale, 0.09*visScale, 12), new THREE.MeshBasicMaterial({ color: 0xffeb3b }));
nose.rotation.z = -Math.PI / 2; nose.position.set(0.065*visScale, 0, 0); droneGroup.add(nose);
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
  propGroup.position.set(px, 0.024*visScale, pz); droneGroup.add(propGroup);
}
scene.add(droneGroup);
function position(pose) {
  return new THREE.Vector3(pose[0], -pose[2], pose[1]);
}
const bounds = new THREE.Box3();
function track(record, color) {
  if (!record) return null;
  const points = record.poses.map(position);
  for (const point of points) bounds.expandByPoint(point);
  const geometry = new THREE.BufferGeometry().setFromPoints(points);
  const line = new THREE.Line(geometry, new THREE.LineBasicMaterial({color}));
  scene.add(line);
  return {...record, points, line};
}
const flight = track(data.flight, 0x51d8ff);
const ghost = track(data.ghost, 0xffab5c);
const center = bounds.getCenter(new THREE.Vector3());
const size = Math.max(2, bounds.getSize(new THREE.Vector3()).length());
const grid = new THREE.GridHelper(size * 3, 30, 0x4488ff, 0x2a3546);
grid.position.set(center.x, 0, center.z);
scene.add(grid);

const play = document.getElementById("play");
const seek = document.getElementById("seek");
const speed = document.getElementById("speed");
const timeLabel = document.getElementById("time");
const trails = document.getElementById("trails");
document.getElementById("ghost-key").hidden = !ghost;
const end = Math.max(flight.times.at(-1), ghost ? ghost.times.at(-1) : 0);
seek.max = end;
let time = 0;
let playing = false;
let previousFrame;

function frameAt(run) {
  let low = 0, high = run.times.length;
  while (high - low > 1) {
    const mid = Math.floor((low + high) / 2);
    if (run.times[mid] <= time) low = mid;
    else high = mid;
  }
  run.line.geometry.setDrawRange(0, low + 1);
  run.line.visible = trails.checked;
  return low;
}
function update() {
  const i = frameAt(flight);
  const pose = flight.poses[i];
  droneGroup.position.copy(flight.points[i]);
  droneGroup.rotation.set(pose[3], -pose[5], pose[4], "YZX");
  if (ghost) frameAt(ghost);
  seek.value = time;
  timeLabel.textContent = time.toFixed(2) + " / " + end.toFixed(2) + " s";
  renderer.render(scene, camera);
}
function setPlaying(value) {
  playing = value;
  previousFrame = undefined;
  play.textContent = playing ? "Pause" : "Play";
}
play.onclick = () => {
  if (time >= end) time = 0;
  setPlaying(!playing);
  update();
};
document.getElementById("restart").onclick = () => {
  time = 0;
  setPlaying(false);
  update();
};
seek.oninput = () => {
  time = Number(seek.value);
  update();
};
trails.onchange = update;
function resize() {
  camera.aspect = viewport.clientWidth / viewport.clientHeight;
  const distance = size * Math.max(1, 1 / camera.aspect);
  camera.position.copy(center).add(new THREE.Vector3(0.8, 0.65, 1).multiplyScalar(distance));
  camera.far = distance * 10 + 10;
  camera.lookAt(center);
  camera.updateProjectionMatrix();
  renderer.setSize(viewport.clientWidth, viewport.clientHeight);
  update();
}
window.addEventListener("resize", resize);
resize();

function animate(now) {
  if (playing) {
    if (previousFrame !== undefined) {
      time = Math.min(end, time + (now - previousFrame) / 1000 * Number(speed.value));
    }
    previousFrame = now;
    if (time >= end) setPlaying(false);
    update();
  }
  requestAnimationFrame(animate);
}
requestAnimationFrame(animate);
</script>
</body>
</html>
""")
