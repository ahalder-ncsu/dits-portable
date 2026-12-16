"""HTML and Three.js presentation for the interactive browser simulation."""

from string import Template

PAGE = Template("""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>AE352 Live Simulator</title>
<style>
  body { margin: 0 auto; max-width: 80rem; padding: 1rem; background: #111722;
         color: #eee; font: 1rem system-ui, sans-serif; }
  h1 { font-size: 1.35rem; }
  #viewport { height: 70vh; }
  canvas { display: block; }
  #controls { display: flex; flex-wrap: wrap; gap: 1rem; align-items: center; margin-top: 1rem; }
  button { font: inherit; padding: .4rem .8rem; }
  output { font-variant-numeric: tabular-nums; }
</style>
<script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
<script src="https://cdn.jsdelivr.net/pyodide/v0.27.7/full/pyodide.js"></script>
</head>
<body>
<h1>AE352 Live Simulator</h1>
<div id="viewport"></div>
<div id="controls">
  <button id="play" type="button" disabled>Run</button>
  <button id="step" type="button" disabled>Step 10 ms</button>
  <button id="reset" type="button" disabled>Reset</button>
  <output id="telemetry" aria-label="Simulation truth"></output>
</div>
<p id="status" role="status">Loading Python simulator…</p>
<script id="model" type="application/json">$payload</script>
<script>
const viewport = document.getElementById("viewport");
const play = document.getElementById("play");
const step = document.getElementById("step");
const reset = document.getElementById("reset");
const statusLabel = document.getElementById("status");
const telemetry = document.getElementById("telemetry");

async function initialize() {
  if (typeof THREE === "undefined" || typeof loadPyodide !== "function") {
    throw new Error("Three.js or Pyodide could not load. Check access to cdnjs and jsDelivr.");
  }
  const model = JSON.parse(document.getElementById("model").textContent);
  const aircraft = JSON.parse(model.configuration).aircraft;
  const dt = aircraft.DT;
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x161b24);
  const camera = new THREE.PerspectiveCamera(45, 1, 0.02, 100);
  const renderer = new THREE.WebGLRenderer({antialias: true});
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  viewport.appendChild(renderer.domElement);
  scene.add(new THREE.GridHelper(16, 32, 0x4488ff, 0x39465a));
  scene.add(new THREE.HemisphereLight(0xffffff, 0x64748b, 1.4));
  const drone = new THREE.Group();
  scene.add(drone);
  const body = new THREE.MeshStandardMaterial({color: 0xe2e8f0});
  const nose = new THREE.MeshStandardMaterial({color: 0xfbbf24});
  const propMaterials = [0xf97373, 0x5eead4].map(
    color => new THREE.MeshStandardMaterial({color})
  );
  function mesh(parent, geometry, material, x, y, z) {
    const shape = new THREE.Mesh(geometry, material);
    shape.position.set(x, y, z);
    parent.add(shape);
    return shape;
  }
  mesh(drone, new THREE.BoxGeometry(0.21, 0.10, 0.15), body, 0, 0, 0);
  mesh(drone, new THREE.BoxGeometry(0.04, 0.06, 0.12), nose, 0.11, 0, 0);
  const rotors = aircraft.POS_X.map((x, i) => {
    const z = aircraft.POS_Y[i];
    mesh(drone, new THREE.BoxGeometry(Math.hypot(x, z), 0.023, 0.027), body,
         x / 2, 0, z / 2).rotation.y = -Math.atan2(z, x);
    mesh(drone, new THREE.CylinderGeometry(0.026, 0.026, 0.04, 12), body, x, 0.02, z);
    const prop = new THREE.Group();
    prop.position.set(x, 0.045, z);
    drone.add(prop);
    const material = propMaterials[Number(aircraft.ROTOR_ROT[i] > 0)];
    for (let blade = 0; blade < aircraft.NB; blade++) {
      const angle = blade * 2 * Math.PI / aircraft.NB;
      const radius = aircraft.ROTOR_D / 4;
      mesh(prop, new THREE.BoxGeometry(radius * 2, 0.008, 0.026), material,
           Math.cos(angle) * radius, 0, Math.sin(angle) * radius).rotation.y = -angle;
    }
    return prop;
  });

  const python = await loadPyodide();
  await python.loadPackage("numpy");
  const modelRoot = "/home/pyodide/ae352-model";
  for (const [path, source] of Object.entries(model.files)) {
    const destination = modelRoot + "/" + path;
    python.FS.mkdirTree(destination.slice(0, destination.lastIndexOf("/")));
    python.FS.writeFile(destination, source);
  }
  python.globals.set("model_root", modelRoot);
  python.globals.set("configuration_json", model.configuration);
  python.runPython(`
import json
import sys
sys.path.insert(0, model_root)
from ae352.live_sim_runtime import LiveSimulation
sim = LiveSimulation(json.loads(configuration_json))
`);

  let playing = false;
  let previousFrame;
  let accumulator = 0;
  let lastTickTime = 0;

  function draw(sample) {
    const [north, east, down, roll, pitch, yaw] = sample.pose;
    drone.position.set(north, -down, east);
    drone.rotation.set(roll, -yaw, pitch, "YZX");
    rotors.forEach((rotor, i) => {
      rotor.rotation.y = sample.time === 0 ? 0 :
        (rotor.rotation.y + aircraft.ROTOR_ROT[i] * sample.rotor_rad_s[i] *
         (sample.time - lastTickTime)) % (2 * Math.PI);
    });
    lastTickTime = sample.time;
    camera.position.copy(drone.position).add(new THREE.Vector3(2.5, 1.8, 2.5));
    camera.lookAt(drone.position);
    renderer.render(scene, camera);
    telemetry.textContent = "Simulation truth · " + sample.time.toFixed(2) + " s · " +
      (-down).toFixed(2) + " m altitude · " + sample.voltage.toFixed(2) + " V";
  }
  function execute(code) {
    draw(JSON.parse(python.runPython(code)));
  }
  function setPlaying(value) {
    playing = value;
    play.textContent = value ? "Pause" : "Run";
    step.disabled = value;
    previousFrame = undefined;
    accumulator = 0;
  }
  function resize() {
    camera.aspect = viewport.clientWidth / viewport.clientHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(viewport.clientWidth, viewport.clientHeight);
    renderer.render(scene, camera);
  }
  function animate(now) {
    if (playing) {
      if (previousFrame !== undefined) {
        accumulator += Math.min((now - previousFrame) / 1000, 0.1);
        const ticks = Math.floor(accumulator / dt);
        if (ticks > 0) {
          accumulator -= ticks * dt;
          execute("sim.advance(" + ticks + ")");
        }
      }
      previousFrame = now;
    }
    requestAnimationFrame(now => safely(() => animate(now)));
  }
  play.onclick = () => setPlaying(!playing);
  step.onclick = () => safely(() => execute("sim.advance(1)"));
  reset.onclick = () => safely(() => {
    setPlaying(false);
    execute("sim.reset()");
  });
  window.addEventListener("resize", resize);
  resize();
  execute("sim.snapshot()");
  play.disabled = step.disabled = reset.disabled = false;
  statusLabel.textContent = "Ready · Reference waypoint mission";
  requestAnimationFrame(now => safely(() => animate(now)));
}

function reportError(error) {
  play.disabled = step.disabled = reset.disabled = true;
  statusLabel.textContent = "Simulator error. " + (error.message || String(error)).split("\\n")[0];
  console.error(error);
}
function safely(action) {
  try {
    action();
  } catch (error) {
    reportError(error);
  }
}
initialize().catch(reportError);
</script>
</body>
</html>
""")
