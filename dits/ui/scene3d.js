/* Shared Three.js Workbench Renderer: _pilot_page visuals, CG Orbit (1A), and Third-Person Follow Cam (2B/3+) */
'use strict';

window.DITSScene = (() => {
  const wrap = document.getElementById('canvas-wrap');
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x161b24);
  const camera = new THREE.PerspectiveCamera(55, 1.4, 0.05, 300);
  const renderer = new THREE.WebGLRenderer({antialias: true, powerPreference: 'high-performance'});
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  wrap.appendChild(renderer.domElement);

  scene.add(new THREE.AmbientLight(0xffffff, 0.65));
  const dirLight = new THREE.DirectionalLight(0xffffff, 0.85);
  dirLight.position.set(10, 20, 10);
  scene.add(dirLight);

  const envGroup = new THREE.Group();
  scene.add(envGroup);
  let lastSceneMode = '';

  function rebuildEnvironment(mode) {
    if (mode === lastSceneMode) return;
    lastSceneMode = mode;
    envGroup.clear();
    envGroup.add(new THREE.GridHelper(60, 60, 0x4488ff, 0x2a3546));
    envGroup.add(new THREE.AxesHelper(1.0));
    if (mode === 'offline_dem' || mode === 'online_3d_map') {
      const mat = new THREE.MeshStandardMaterial({color: 0x1b3347, flatShading: true, transparent: true, opacity: 0.72});
      const geo = new THREE.PlaneGeometry(60, 60, 24, 24);
      geo.rotateX(-Math.PI / 2);
      const pos = geo.attributes.position;
      for (let i = 0; i < pos.count; i++) {
        const x = pos.getX(i), z = pos.getZ(i);
        const r = Math.hypot(x, z);
        if (r > 6) {
          const blend = Math.min(1, (r - 6) / 14);
          const h = 1.8 * blend * (0.6 * Math.sin(0.06 * x + 0.3) * Math.cos(0.05 * z) + 0.4 * Math.max(0, Math.sin(0.035 * (x + z))));
          pos.setY(i, Math.max(0, h));
        }
      }
      geo.computeVertexNormals();
      envGroup.add(new THREE.Mesh(geo, mat));
      if (mode === 'online_3d_map') {
        const bMat = new THREE.MeshStandardMaterial({color: 0x334e6b, flatShading: true});
        [[-14, -12, 4, 5, 4], [15, -10, 5, 8, 5], [-16, 14, 6, 4, 4], [14, 15, 4, 6, 5]].forEach(([bx, bz, w, h, d]) => {
          const box = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), bMat);
          box.position.set(bx, h / 2, bz);
          envGroup.add(box);
        });
      }
    }
  }
  rebuildEnvironment('flat_grid');

  // Target sphere + flight trail matching _pilot_page.py
  const targetMarker = new THREE.Mesh(
    new THREE.SphereGeometry(0.08, 12, 12),
    new THREE.MeshBasicMaterial({color: 0xffeb3b, wireframe: true})
  );
  scene.add(targetMarker);

  const MAX_TRAIL = 360;
  const trailBuffer = new Float32Array(MAX_TRAIL * 3);
  const trailGeometry = new THREE.BufferGeometry();
  trailGeometry.setAttribute('position', new THREE.BufferAttribute(trailBuffer, 3));
  let trailCount = 0;
  const trailLine = new THREE.Line(trailGeometry, new THREE.LineBasicMaterial({color: 0x00e5ff}));
  scene.add(trailLine);

  function clearTrail() {
    trailCount = 0;
    trailGeometry.setDrawRange(0, 0);
  }

  function makeAircraft(msg, isGhost) {
    const group = new THREE.Group();
    const rx = msg.rotor_pos_x, ry = msg.rotor_pos_y, rotDir = msg.rotor_rot;
    const rotorD = msg.rotor_d || 0.4572;
    const rotorC = msg.rotor_c || 0.032;
    const nb = msg.nb || 2;
    const visScale = 1.6;
    const D_vis = rotorD * visScale;
    const chord_vis = rotorC * visScale * 1.4;

    const bodyMat = isGhost
      ? new THREE.MeshBasicMaterial({color: 0xf5b041, wireframe: true, transparent: true, opacity: 0.35})
      : new THREE.MeshStandardMaterial({color: 0xeeeeee, roughness: 0.3});
    const armMat = isGhost
      ? new THREE.MeshBasicMaterial({color: 0xf5b041, transparent: true, opacity: 0.28})
      : new THREE.MeshStandardMaterial({color: 0x3a4252});
    const propMatCW = new THREE.MeshBasicMaterial({color: 0xff4444, side: THREE.DoubleSide, transparent: true, opacity: isGhost ? 0.22 : 0.80});
    const propMatCCW = new THREE.MeshBasicMaterial({color: 0x00e676, side: THREE.DoubleSide, transparent: true, opacity: isGhost ? 0.22 : 0.80});

    group.add(new THREE.Mesh(new THREE.CylinderGeometry(0.045 * visScale, 0.045 * visScale, 0.03 * visScale, 16), bodyMat));
    const nose = new THREE.Mesh(
      new THREE.ConeGeometry(0.025 * visScale, 0.09 * visScale, 12),
      new THREE.MeshBasicMaterial({color: 0xffeb3b, transparent: isGhost, opacity: isGhost ? 0.35 : 1.0})
    );
    nose.rotation.z = -Math.PI / 2;
    nose.position.set(0.065 * visScale, 0, 0);
    group.add(nose);

    const props = [];
    const highlights = [];
    for (let k = 0; k < rx.length; k++) {
      const px = rx[k] * visScale, pz = ry[k] * visScale;
      const armLen = Math.hypot(px, pz);
      const ang = Math.atan2(pz, px);
      if (armLen > 1e-4) {
        const arm = new THREE.Mesh(new THREE.CylinderGeometry(0.006 * visScale, 0.006 * visScale, armLen), armMat);
        arm.position.set(px / 2, 0, pz / 2);
        arm.rotation.z = Math.PI / 2;
        arm.rotation.y = -ang;
        group.add(arm);
      }
      const motor = new THREE.Mesh(new THREE.CylinderGeometry(0.014 * visScale, 0.014 * visScale, 0.024 * visScale, 12), armMat);
      motor.position.set(px, 0.01 * visScale, pz);
      group.add(motor);

      const pMat = rotDir[k] > 0 ? propMatCCW : propMatCW;
      const propGroup = new THREE.Group();
      const bladeGeo = new THREE.PlaneGeometry(D_vis / 2, chord_vis);
      for (let b = 0; b < nb; b++) {
        const bladePivot = new THREE.Group();
        const blade = new THREE.Mesh(bladeGeo, pMat);
        blade.rotation.x = -Math.PI / 2;
        blade.position.set(D_vis / 4, 0, 0);
        bladePivot.add(blade);
        bladePivot.rotation.y = -(b * 2.0 * Math.PI) / nb;
        propGroup.add(bladePivot);
      }
      propGroup.position.set(px, 0.026 * visScale, pz);
      group.add(propGroup);
      props.push(propGroup);

      // Highlight ring hidden except on Step 5 rotor hover.
      const ring = new THREE.Mesh(
        new THREE.RingGeometry(D_vis * 0.45, D_vis * 0.52, 24),
        new THREE.MeshBasicMaterial({color: 0x38bdf8, side: THREE.DoubleSide, transparent: true, opacity: 0.9})
      );
      ring.visible = false;
      ring.rotation.x = -Math.PI / 2;
      ring.position.set(px, 0.03 * visScale, pz);
      group.add(ring);
      highlights.push(ring);
    }
    return {group, props, highlights, maxArm: msg.max_arm || 0.85, D_vis, visScale};
  }

  let solidMesh = null, ghostMesh = null, meshSig = '';
  let lastSnap = null, showGhost = true, ghostOpacity = 0.32, highlightIdx = -1;
  let camMode = 'orbit'; // 'orbit' on Step 1A, 'follow' on Steps 2B/3..7

  // Orbit camera state centered on drone CG
  let orbitYaw = 0.72, orbitPitch = 0.48, orbitDist = 3.6;
  let dragging = false, lastMouseX = 0, lastMouseY = 0;
  const desiredCamPos = new THREE.Vector3(), lookAheadPos = new THREE.Vector3();

  renderer.domElement.addEventListener('mousedown', e => {
    if (e.button === 0) { dragging = true; lastMouseX = e.clientX; lastMouseY = e.clientY; }
  });
  window.addEventListener('mouseup', () => { dragging = false; });
  window.addEventListener('mousemove', e => {
    if (!dragging || camMode !== 'orbit') return;
    const dx = e.clientX - lastMouseX, dy = e.clientY - lastMouseY;
    lastMouseX = e.clientX; lastMouseY = e.clientY;
    orbitYaw += dx * 0.008;
    orbitPitch = Math.max(0.08, Math.min(1.42, orbitPitch + dy * 0.007));
  });
  renderer.domElement.addEventListener('wheel', e => {
    if (camMode !== 'orbit') return;
    e.preventDefault();
    orbitDist = Math.max(1.2, Math.min(14.0, orbitDist * (1 + e.deltaY * 0.001)));
  }, {passive: false});
  renderer.domElement.addEventListener('dblclick', () => {
    if (camMode === 'orbit') { orbitYaw = 0.72; orbitPitch = 0.48; orbitDist = 3.6; }
  });

  function resize() {
    const w = Math.max(300, wrap.clientWidth);
    const h = Math.max(240, wrap.clientHeight);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h);
  }
  window.addEventListener('resize', resize);
  resize();

  function applyPose(mesh, obj, wallDt, rpmHover, liftOffset) {
    const s = obj.state;
    mesh.group.position.set(s[0], -s[2] + liftOffset, s[1]);
    mesh.group.rotation.order = 'YZX';
    mesh.group.rotation.y = -s[5];
    mesh.group.rotation.z = s[4];
    mesh.group.rotation.x = s[3];
    const stepScale = wallDt * 60.0;
    for (let i = 0; i < mesh.props.length; i++) {
      const dir = (lastSnap && lastSnap.rotor_rot && lastSnap.rotor_rot[i] > 0) ? 1 : -1;
      const spd = (obj.rpm[i] || 0) / Math.max(1.0, rpmHover || 3500.0);
      mesh.props[i].rotation.y += dir * spd * 0.45 * stepScale;
      if (mesh.highlights[i]) {
        const hl = (i === highlightIdx);
        mesh.highlights[i].visible = hl;
        mesh.highlights[i].scale.setScalar(hl ? 1.15 : 1.0);
      }
    }
  }

  let prevT = performance.now(), lastFpsT = performance.now(), frameCnt = 0, currentFps = 0, lastTickSeen = -1;

  function tickRender(now) {
    requestAnimationFrame(tickRender);
    const wallDt = Math.max(0.0, Math.min((now - prevT) / 1000.0, 0.1));
    prevT = now;
    frameCnt++;
    if (now - lastFpsT >= 250.0) {
      currentFps = Math.round((frameCnt * 1000.0) / (now - lastFpsT));
      frameCnt = 0; lastFpsT = now;
    }

    if (lastSnap) {
      if (lastSnap.tick < lastTickSeen) clearTrail();
      lastTickSeen = lastSnap.tick;

      const sig = JSON.stringify([lastSnap.rotor_pos_x, lastSnap.rotor_pos_y, lastSnap.rotor_d, lastSnap.rotor_rot, lastSnap.nb]);
      if (sig !== meshSig) {
        if (solidMesh) scene.remove(solidMesh.group);
        if (ghostMesh) scene.remove(ghostMesh.group);
        solidMesh = makeAircraft(lastSnap, false);
        ghostMesh = makeAircraft(lastSnap, true);
        scene.add(solidMesh.group, ghostMesh.group);
        meshSig = sig;
      }

      if (lastSnap.env) rebuildEnvironment(lastSnap.env.scene_mode);
      const lift = camMode === 'orbit' ? 0.35 : 0.02;
      applyPose(solidMesh, lastSnap.solid, wallDt, lastSnap.rpm_hover, lift);
      let ghostRenderObj = lastSnap.ghost;
      let visCmd = lastSnap.cmd ? [...lastSnap.cmd] : null;
      const manualVisLead = (lastSnap.step === 2 || lastSnap.step === 4) && lastSnap.input_mode !== 'MISSION' && Boolean(visCmd);
      if (manualVisLead) {
        const s = lastSnap.solid.state;
        const dx = visCmd[0] - s[0], dy = visCmd[1] - s[1];
        const dist = Math.hypot(dx, dy);
        if (dist > 2.8) {
          const sc = 2.8 / dist;
          visCmd[0] = s[0] + dx * sc;
          visCmd[1] = s[1] + dy * sc;
        }
        const gs = [...lastSnap.ghost.state];
        gs[0] = visCmd[0];
        gs[1] = visCmd[1];
        gs[2] = visCmd[2];
        gs[3] = 0.0;
        gs[4] = 0.0;
        gs[5] = visCmd[5];
        ghostRenderObj = Object.assign({}, lastSnap.ghost, {state: gs});
      }
      ghostMesh.group.scale.setScalar((!manualVisLead && (lastSnap.step === 3 || lastSnap.step === 4)) ? 1.04 : 1.0);
      ghostMesh.group.visible = camMode !== 'orbit' && Boolean(showGhost);
      if (ghostMesh.group.visible) {
        ghostMesh.group.traverse(obj => {
          if (obj.material && obj.material.transparent) {
            obj.material.opacity = ghostOpacity;
          }
        });
      }
      applyPose(ghostMesh, ghostRenderObj, wallDt, lastSnap.rpm_hover, lift);

      if (camMode === 'orbit') {
        targetMarker.visible = false;
        trailLine.visible = false;
        const cg = solidMesh.group.position;
        camera.position.set(
          cg.x - orbitDist * Math.cos(orbitPitch) * Math.cos(orbitYaw),
          cg.y + orbitDist * Math.sin(orbitPitch),
          cg.z - orbitDist * Math.cos(orbitPitch) * Math.sin(orbitYaw)
        );
        camera.lookAt(cg);
      } else {
        targetMarker.visible = Boolean(visCmd);
        if (visCmd) targetMarker.position.set(visCmd[0], -visCmd[2], visCmd[1]);
        trailLine.visible = true;
        if (trailCount === 0 || Math.hypot(
          trailBuffer[(trailCount - 1) * 3] - solidMesh.group.position.x,
          trailBuffer[(trailCount - 1) * 3 + 1] - solidMesh.group.position.y,
          trailBuffer[(trailCount - 1) * 3 + 2] - solidMesh.group.position.z) > 0.03) {
          if (trailCount < MAX_TRAIL) {
            const i3 = trailCount * 3;
            trailBuffer[i3] = solidMesh.group.position.x; trailBuffer[i3 + 1] = solidMesh.group.position.y; trailBuffer[i3 + 2] = solidMesh.group.position.z;
            trailCount++;
          } else {
            trailBuffer.copyWithin(0, 3);
            const i3 = (MAX_TRAIL - 1) * 3;
            trailBuffer[i3] = solidMesh.group.position.x; trailBuffer[i3 + 1] = solidMesh.group.position.y; trailBuffer[i3 + 2] = solidMesh.group.position.z;
          }
          trailGeometry.attributes.position.needsUpdate = true;
          trailGeometry.setDrawRange(0, trailCount);
        }

        const visExt = Math.max(0.5, solidMesh.maxArm * solidMesh.visScale + solidMesh.D_vis * 0.5);
        const camBack = Math.max(3.6, visExt * 3.1), camUp = Math.max(1.4, visExt * 1.15), camLook = Math.max(0.6, visExt * 0.35);
        const yaw = lastSnap.solid.state[5];
        const cy = Math.cos(yaw), sy = Math.sin(yaw);
        const alpha = 1.0 - Math.exp(-12.0 * Math.max(wallDt, 0.001));
        desiredCamPos.set(solidMesh.group.position.x - camBack * cy, solidMesh.group.position.y + camUp, solidMesh.group.position.z - camBack * sy);
        camera.position.lerp(desiredCamPos, alpha);
        lookAheadPos.set(solidMesh.group.position.x + camLook * cy, solidMesh.group.position.y + 0.12, solidMesh.group.position.z + camLook * sy);
        camera.lookAt(lookAheadPos);
      }
    }
    renderer.render(scene, camera);
  }
  requestAnimationFrame(tickRender);

  return {
    update: (snap, ghostVisible, gOpacity) => {
      lastSnap = snap;
      showGhost = ghostVisible;
      if (Number.isFinite(gOpacity)) ghostOpacity = gOpacity;
    },
    setCameraMode: m => { camMode = m; if (m === 'orbit') clearTrail(); },
    clearTrail,
    resize,
    getFps: () => currentFps,
    highlightRotor: idx => { highlightIdx = idx; },
  };
})();
