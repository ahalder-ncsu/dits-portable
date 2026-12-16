/* Workbench Controller across 1A Inputs, 1B Curves/Opt, 2A Tune/Plots, 2B Live Sim, 3 SITL Replay */
'use strict';

(() => {
  const $ = id => document.getElementById(id);
  let ws = null, rpcSeq = 1;
  const pendingRpc = new Map();
  let appState = null, currentStep = 1;
  const keys = new Set();
  const curveEditors = {};
  let latestGroundTests = null, fixedCurveYLim = null, stagedSpec1B = null, replayGen = 0, seekingScrubber = false;

  const fontSlider = $('font-scale');
  const savedFontScale = Number(localStorage.getItem('dits_font_scale'));
  if (savedFontScale >= 75 && savedFontScale <= 150) fontSlider.value = String(savedFontScale);
  function applyFontScale() {
    const percent = Number(fontSlider.value);
    document.documentElement.style.setProperty('--font-scale', String(percent / 100));
    $('font-scale-value').textContent = `${percent}%`;
  }
  applyFontScale();
  fontSlider.oninput = () => {
    applyFontScale();
    localStorage.setItem('dits_font_scale', fontSlider.value);
    requestAnimationFrame(() => {
      Object.values(curveEditors).forEach(editor => editor.redraw());
      window.DITSCharts.redraw1B();
      $('s1b-sensitivity-axis').onchange();
      if (currentStep === 20) window.DITSCharts.redrawOfflineGrid();
      if (currentStep === 42) {
        window.DITSCharts.redrawPx4Grid();
        if (activeUlogTopic) renderUlogTopic(activeUlogTopic);
      }
    });
  };

  function sendWs(obj) {
    if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(obj));
  }

  // In-page text prompt: window.prompt is unavailable in some embedded webviews (notably macOS WKWebView).
  function askText(title, initial) {
    return new Promise(resolve => {
      const dlg = $('modal-ask');
      $('ask-title').textContent = title;
      $('ask-input').value = initial;
      const finish = value => { dlg.close(); resolve(value); };
      $('ask-ok').onclick = () => finish($('ask-input').value.trim() || null);
      $('ask-cancel').onclick = () => finish(null);
      dlg.oncancel = () => resolve(null);
      dlg.showModal();
      $('ask-input').select();
    });
  }

  function rpc(route, body = {}) {
    return new Promise((resolve, reject) => {
      if (!ws || ws.readyState !== WebSocket.OPEN) return reject(new Error('Backend disconnected'));
      const id = rpcSeq++;
      pendingRpc.set(id, {resolve, reject});
      ws.send(JSON.stringify({rpc_id: id, route, body}));
    });
  }

  window.DITSSpecForm.build($('s1-spec-form'));

  function setStep(step) {
    currentStep = Number(step);
    document.querySelectorAll('.step-btn').forEach(b => b.classList.toggle('active', Number(b.dataset.step) === currentStep));
    document.querySelectorAll('.step-pane').forEach(p => p.classList.toggle('active', p.id === `pane-${currentStep}`));

    const show1B = currentStep === 11;
    const show2A = currentStep === 20;
    const show4B = currentStep === 42;
    const show3D = !show1B && !show2A && !show4B;
    $('canvas-wrap').classList.toggle('hidden', !show3D);
    $('stage1b-panel').classList.toggle('hidden', !show1B);
    $('stage2a-panel').classList.toggle('hidden', !show2A);
    $('stage4b-panel').classList.toggle('hidden', !show4B);

    const isInspect = currentStep === 1;
    $('orbit-hint').classList.toggle('hidden', !isInspect);
    $('cockpit-left').classList.toggle('hidden', isInspect || !show3D);
    $('cockpit-right').classList.toggle('hidden', isInspect || !show3D);

    if (window.DITSScene) {
      window.DITSScene.setCameraMode(isInspect ? 'orbit' : 'follow');
      if (show3D) window.DITSScene.resize();
    }
    if (!show4B) {
      sendWs({
        action: 'step_tab',
        step: currentStep,
        mode: currentStep === 4 ? $('s4-mode').value : $('sim-mode').value,
        mission: currentStep === 4 ? $('s4-mission').value : $('sim-mission').value,
      });
    }
    if (currentStep === 2 || currentStep === 4) {
      keys.clear();
      requestAnimationFrame(() => $('canvas-wrap').focus({preventScroll: true}));
    }
    if (currentStep === 3) {
      checkPx4Env('px4_sitl_default', 's3-env-status');
    }
    if (currentStep === 4) {
      checkPx4Env($('s4-build-target')?.value || 'px4_fmu-v6x_pil', 's4-env-status');
    }
    if (show1B) requestAnimationFrame(() => refreshGroundTests(false));
    if (show2A) { requestAnimationFrame(() => window.DITSCharts.resizeOfflineGrid()); runOfflineEval(); }
    if (show4B) { requestAnimationFrame(() => { window.DITSCharts.resizePx4Grid(); refresh4bView(); }); }
    if (!show3D) $('replay-scrubber').classList.add('hidden');
  }

  document.querySelectorAll('.step-btn').forEach(b => b.onclick = () => { b.blur(); setStep(b.dataset.step); });
  document.querySelectorAll('.goto-s1').forEach(b => b.onclick = () => setStep(1));
  $('s1-to-1b').onclick = () => setStep(11);
  $('s1b-to-2a').onclick = () => setStep(20);
  $('s2a-to-2b').onclick = () => { $('sim-mission').value = $('s2a-mission').value; syncTuningSliders('2a_to_2b'); setStep(2); };
  $('s2b-update-2a').onclick = () => { $('s2a-mission').value = $('sim-mission').value; syncTuningSliders('2b_to_2a'); setStep(20); };
  $('s2b-to-3').onclick = () => setStep(3);
  $('s3-to-4').onclick = () => setStep(4);
  $('s4-to-4b').onclick = () => setStep(42);

  function populateStep1BFields(v) {
    $('s1b-cvmax').value = v.cell_v_max;
    $('s1b-cvmin').value = v.cell_v_min;
    $('s1b-ns').value = v.batt_ns;
    $('s1b-ed').value = v.batt_e_density;
    $('s1b-ir').value = v.cell_ir;
    $('s1b-kv').value = v.motor_kv;
    $('s1b-cut').value = v.esc_throttle_cutoff;
    $('s1b-mmin').value = v.mixer_throttle_min;
    $('s1b-delay').value = v.ctrl_delay_s;
    $('s1b-dm').value = v.disk_margin_min;
    $('s1b-drp').value = v.drp_max_db;
    $('s1b-zmin').value = v.damping_min;
  }

  function populateStep1(project) {
    const v = project.vehicle, env = project.environment;
    $('s1-lat').value = env.lat0_deg;
    $('s1-lon').value = env.lon0_deg;
    $('s1-wn').value = env.wind_ned[0];
    $('s1-we').value = env.wind_ned[1];
    $('s1-scene').value = env.scene_mode;
    window.DITSSpecForm.fill(v);
    stagedSpec1B = Object.assign({}, v);
    populateStep1BFields(v);
    const ns = Math.max(1, Number(v.batt_ns) || 12);
    const alMin = (2.5 * ns).toFixed(1), alMax = (4.2 * ns).toFixed(1);
    ['t2a-autoland', 't-autoland'].forEach(id => {
      const el = $(id);
      if (!el) return;
      el.min = alMin;
      el.max = alMax;
      const rawV = (project.tuning && project.tuning.autoland_v !== undefined) ? Number(project.tuning.autoland_v) : parseFloat(el.value);
      el.value = String(Math.min(4.2 * ns, Math.max(2.5 * ns, Number.isFinite(rawV) ? rawV : 3.0 * ns)));
    });
    writeTuningLabels('t2a', 't2av');
    writeTuningLabels('t', 'tv');
  }

  function collectEnv() {
    return Object.assign({}, appState.project.environment, {
      lat0_deg: parseFloat($('s1-lat').value),
      lon0_deg: parseFloat($('s1-lon').value),
      wind_ned: [parseFloat($('s1-wn').value) || 0, parseFloat($('s1-we').value) || 0, 0],
      scene_mode: $('s1-scene').value,
    });
  }

  $('s1-load-preset').onclick = async () => {
    const key = $('s1-preset').value;
    appState.project.vehicle = Object.assign({}, appState.presets[key]);
    populateStep1(appState.project);
    const res = await rpc('/api/step1/vehicle', {vehicle: appState.project.vehicle, environment: collectEnv()});
    fixedCurveYLim = null;
    $('s1-status').textContent = res.ok ? `Loaded preset (${res.snapshot.n_rotors} rotors)` : res.error;
  };
  $('s1-apply').onclick = async () => {
    try {
      const parsed = window.DITSSpecForm.read(appState.project.vehicle);
      const res = await rpc('/api/step1/vehicle', {vehicle: parsed, environment: collectEnv()});
      if (res.ok) {
        appState.project.vehicle = res.vehicle;
        appState.project.environment = collectEnv();
        fixedCurveYLim = null;
        populateStep1(appState.project);
        $('s1-status').textContent = `Applied inputs (${res.snapshot.n_rotors} rotors)`;
      } else {
        $('s1-status').textContent = res.error;
      }
    } catch (err) {
      $('s1-status').textContent = `Spec error: ${err.message}`;
    }
  };
  $('s1-export-prof').onclick = async () => {
    const p = await askText('Save Option-B Pixhawk profile.bin path', 'runs/profile.bin');
    if (!p) return;
    const res = await rpc('/api/step1/export_profile', {output_path: p});
    $('s1-status').textContent = res.ok ? `Exported ${res.bytes}B profile to ${res.path}` : res.error;
  };

  // ---- Stage 1B: Movable Motor/Prop Curves (Staged Preview Only) + Read-Only Battery Inspection ----
  async function backcalcFromCurves(override) {
    if (!latestGroundTests) return;
    const baseSpec = stagedSpec1B || appState.project.vehicle;
    const body = Object.assign({
      preview_only: true,
      vehicle: baseSpec,
      thr_rpm_pts: latestGroundTests.thr_vs_rpm.pts,
      rpm_thrust_pts: latestGroundTests.rpm_vs_thrust.pts,
      rpm_torque_pts: latestGroundTests.rpm_vs_torque.pts,
    }, override || {});
    const res = await rpc('/api/step1/backcalculate', body);
    if (res.ok) {
      stagedSpec1B = res.vehicle;
      populateStep1BFields(stagedSpec1B);
      renderGroundTests(res.ground_tests);
      $('s1b-status').textContent = `1B Staged (uncommitted to 1A): KV=${res.vehicle.motor_kv.toFixed(1)} · Click Run Optimizer to commit.`;
    } else {
      $('s1b-status').textContent = res.error;
    }
  }

  function renderGroundTests(gt) {
    latestGroundTests = gt;
    const rep = gt.reported;
    $('rep-vnom').textContent = `${rep.v_pack_nom.toFixed(2)} V`;
    $('rep-cap').textContent = `${rep.batt_cap_ah.toFixed(2)} Ah`;
    $('rep-rpmh').textContent = `${rep.rpm_hover.toFixed(0)} RPM`;
    $('rep-thrh').textContent = `${(rep.throttle_hover * 100).toFixed(1)} %`;
    $('rep-rpmm').textContent = `${rep.rpm_max_static.toFixed(0)} RPM`;
    $('rep-twr').textContent = `${rep.hover_twr.toFixed(2)} x`;
    $('rep-phov').textContent = `${rep.p_hover_w.toFixed(0)}W / ${rep.i_hover_a.toFixed(1)}A`;
    $('rep-lim').textContent = rep.limit_reason;

    if (!fixedCurveYLim) {
      const tMax = Math.max(10, ...gt.rpm_vs_thrust.y) * 1.45;
      const qMax = Math.max(0.5, ...gt.rpm_vs_torque.y) * 1.45;
      const rpmMax = Math.max(rep.rpm_max_static * 1.15, ...gt.thr_vs_rpm.y) * 1.12;
      const vMin = Math.floor(Math.max(0, rep.v_pack_min * 0.85) / 2) * 2;
      const vMax = Math.ceil((rep.v_pack_max * 1.08) / 2) * 2;
      fixedCurveYLim = {
        rpm_t: [0, Math.ceil(tMax / 5) * 5],
        rpm_q: [0, Math.ceil(qMax * 10) / 10],
        thr_rpm: [0, Math.ceil(rpmMax / 500) * 500],
        batt: [vMin, Math.max(vMin + 4, vMax)],
      };
    }

    const specs = [
      ['rpm_t', 'gt-rpm-thrust', {title: '1 · RPM vs Thrust [N] · 3-Pt ω² LS', x: gt.rpm_vs_thrust.x, y: gt.rpm_vs_thrust.y, pts: gt.rpm_vs_thrust.pts, xLabel: 'RPM', order: 2, yMin: fixedCurveYLim.rpm_t[0], yMax: fixedCurveYLim.rpm_t[1], onChange: pts => { gt.rpm_vs_thrust.pts = pts; backcalcFromCurves({rpm_thrust_pts: pts}); }}],
      ['rpm_q', 'gt-rpm-torque', {title: '2 · RPM vs Torque [Nm] · 3-Pt ω² LS', x: gt.rpm_vs_torque.x, y: gt.rpm_vs_torque.y, pts: gt.rpm_vs_torque.pts, xLabel: 'RPM', order: 2, yMin: fixedCurveYLim.rpm_q[0], yMax: fixedCurveYLim.rpm_q[1], onChange: pts => { gt.rpm_vs_torque.pts = pts; backcalcFromCurves({rpm_torque_pts: pts}); }}],
      ['thr_rpm', 'gt-thr-rpm', {title: '3 · Hover Const-Pwr Ref: Throttle vs RPM', x: gt.thr_vs_rpm.x, y: gt.thr_vs_rpm.y, pts: gt.thr_vs_rpm.pts, xLabel: 'Throttle', order: 2, xMin: 0.2, xMax: 1.0, yMin: fixedCurveYLim.thr_rpm[0], yMax: fixedCurveYLim.thr_rpm[1], onChange: pts => { gt.thr_vs_rpm.pts = pts; backcalcFromCurves({thr_rpm_pts: pts}); }}],
      ['batt', 'gt-batt-cap', {title: '4 · Battery Discharge (Read-Only From 1B Specs)', editable: false, legend2: ['C/10 OCV', 'Hover Power V'], x: gt.battery_discharge.cap_ah, y: gt.battery_discharge.ocv_pack_v, y2: gt.battery_discharge.hover_power_v, pts: [], pts2: [], xLabel: 'Capacity (Ah)', order: 9, yMin: fixedCurveYLim.batt[0], yMax: fixedCurveYLim.batt[1]}],
    ];
    specs.forEach(([k, canvasId, cfg]) => {
      if (!curveEditors[k]) curveEditors[k] = window.DITSCharts.mountCurveEditor($(canvasId), cfg);
      else curveEditors[k].update(cfg);
    });
  }

  let latestMarginDiagnostics = null;
  function renderMarginsVerbose(margins) {
    if (!margins) return;
    latestMarginDiagnostics = margins;
    window.DITSCharts.drawMarginPlots('mb-poles', 'mb-bode-mag', 'mb-bode-phase', 'mb-sens', margins);
    const sensitivityAxis = $('s1b-sensitivity-axis').value;
    window.DITSCharts.drawSensitivityHeatmap(
      's1b-sensitivity',
      (margins.sensitivity || {})[sensitivityAxis],
    );
    const rows = (margins.convergence || []).map(c => {
      const optStr = c.first_order_opt !== undefined ? ` ||∇J_total||∞=${c.first_order_opt.toExponential(1)} J_nom=${c.J.toFixed(3)}` : '';
      const vStr = c.hard_viol !== undefined ? ` H_nom=${c.hard_viol.toExponential(1)} S_nom=${c.soft_viol.toExponential(1)}` : '';
      return `${c.axis.padEnd(5)} K=[${c.K.map(v => v.toFixed(2)).join(', ')}]\n` +
        `      ωc=${c.wc_rps.toFixed(2)} BW=${c.bw_rps.toFixed(2)} DRP=${c.drp_db.toFixed(2)}dB DGM=${c.dgm_db.toFixed(1)}dB DPM=${c.dpm_deg.toFixed(0)}° ζ=${c.zeta_min.toFixed(2)}${optStr}${vStr}`;
    });
    const out = margins.outer || {};
    $('s1b-opt-log').textContent =
      `Solver: CARE LQR + ${String(margins.method).toUpperCase()} (${margins.wall_s}s) | ζ_pos=${(out.zeta_pos || 0).toFixed(3)} KP=${(out.KP_POS || 0).toFixed(3)} KD=${(out.KD_POS || 0).toFixed(3)}\n` +
      rows.join('\n');
  }
  $('s1b-sensitivity-axis').onchange = () => {
    if (!latestMarginDiagnostics) return;
    window.DITSCharts.drawSensitivityHeatmap(
      's1b-sensitivity',
      (latestMarginDiagnostics.sensitivity || {})[$('s1b-sensitivity-axis').value],
    );
  };

  function readBandwidthTargets() {
    return {
      bw_roll_pitch: parseFloat($('s1b-bw-rp').value) || 4.5,
      bw_yaw: parseFloat($('s1b-bw-yaw').value) || 1.8,
      bw_alt: parseFloat($('s1b-bw-alt').value) || 2.8,
    };
  }

  async function refreshGroundTests(restoreFrom1A = false) {
    if (restoreFrom1A) {
      fixedCurveYLim = null;
      stagedSpec1B = Object.assign({}, appState.project.vehicle);
      populateStep1BFields(stagedSpec1B);
    }
    const specUse = stagedSpec1B || appState.project.vehicle;
    const res = await rpc('/api/step1/ground_tests', {vehicle: specUse, bw_targets: readBandwidthTargets()});
    if (res.ok) {
      renderGroundTests(res.ground_tests);
      if (res.margins) renderMarginsVerbose(res.margins);
      if (restoreFrom1A) $('s1b-status').textContent = 'Restored 1B curves & fields back to active Stage 1A specs.';
    }
  }
  $('s1b-reset-curves').onclick = () => refreshGroundTests(true);
  $('s1b-apply-scalars').onclick = async () => {
    fixedCurveYLim = null;
    stagedSpec1B = Object.assign({}, stagedSpec1B || appState.project.vehicle, {
      cell_v_max: parseFloat($('s1b-cvmax').value),
      cell_v_min: parseFloat($('s1b-cvmin').value),
      batt_ns: parseInt($('s1b-ns').value, 10),
      batt_e_density: parseFloat($('s1b-ed').value),
      cell_ir: parseFloat($('s1b-ir').value),
      motor_kv: parseFloat($('s1b-kv').value),
      esc_throttle_cutoff: parseFloat($('s1b-cut').value),
      mixer_throttle_min: parseFloat($('s1b-mmin').value),
    });
    await refreshGroundTests(false);
    $('s1b-status').textContent = 'Updated 1B preview plots from scalar edits (1A unchanged until Run Optimizer).';
  };
  $('s1-optimize').onclick = async () => {
    const method = $('s1b-solver').value;
    const btn = $('s1-optimize');
    btn.disabled = true;
    const tStart = performance.now();
    let dots = 0;
    const timer = setInterval(() => {
      dots = (dots + 1) % 6;
      const el = ((performance.now() - tStart) / 1000).toFixed(1);
      const bar = '.'.repeat(dots + 1).padEnd(6, ' ');
      $('s1b-status').textContent = `Running CARE LQR (${method.toUpperCase()}) ${bar} ${el}s`;
      $('s1b-opt-log').textContent = `[ACTIVE] Solving CARE + ${method.toUpperCase()} LQR weights across Roll/Pitch/Yaw/Alt${bar} (${el}s)\nPlease wait — active margins and nominal-anchor convergence diagnostics will update when complete.`;
    }, 220);
    try {
      const res = await rpc('/api/step1/optimize', {
        method,
        vehicle: stagedSpec1B || appState.project.vehicle,
        ctrl_delay_s: parseFloat($('s1b-delay').value),
        disk_margin_min: parseFloat($('s1b-dm').value),
        drp_max_db: parseFloat($('s1b-drp').value),
        damping_min: parseFloat($('s1b-zmin').value),
        bw_targets: readBandwidthTargets(),
      });
      if (res.ok) {
        appState.project.vehicle = res.vehicle;
        populateStep1(appState.project);
        fixedCurveYLim = null;
        await refreshGroundTests(false);
        $('s1b-status').textContent = `Optimization complete & committed to 1A (${method.toUpperCase()}, ζ_pos=${res.outer_zeta_pos.toFixed(3)})`;
        if (res.margins) renderMarginsVerbose(res.margins);
      } else {
        $('s1b-status').textContent = res.error;
      }
    } finally {
      clearInterval(timer);
      btn.disabled = false;
    }
  };

  // ---- Stage 2A & 2B: Synchronized 9-Tuning Sliders (+Autoland V) + Offline 6 Plots + Live Sim ----
  function readTuningPair(prefix) {
    return {
      alphas: [parseFloat($(`${prefix}-ar`).value), parseFloat($(`${prefix}-ap`).value), parseFloat($(`${prefix}-ay`).value), parseFloat($(`${prefix}-aa`).value)],
      xy_max: parseFloat($(`${prefix}-xy`).value),
      climb_max: parseFloat($(`${prefix}-climb`).value),
      yaw_max_deg: parseFloat($(`${prefix}-yaw`).value),
      tilt_max_deg: parseFloat($(`${prefix}-tilt`).value),
      autoland_v: parseFloat($(`${prefix}-autoland`).value),
    };
  }
  function writeTuningLabels(prefix, valPrefix) {
    $(`${valPrefix}-ar`).textContent = parseFloat($(`${prefix}-ar`).value).toFixed(2);
    $(`${valPrefix}-ap`).textContent = parseFloat($(`${prefix}-ap`).value).toFixed(2);
    $(`${valPrefix}-ay`).textContent = parseFloat($(`${prefix}-ay`).value).toFixed(2);
    $(`${valPrefix}-aa`).textContent = parseFloat($(`${prefix}-aa`).value).toFixed(2);
    $(`${valPrefix}-xy`).textContent = parseFloat($(`${prefix}-xy`).value).toFixed(1);
    $(`${valPrefix}-climb`).textContent = parseFloat($(`${prefix}-climb`).value).toFixed(2);
    $(`${valPrefix}-yaw`).textContent = parseFloat($(`${prefix}-yaw`).value).toFixed(1);
    $(`${valPrefix}-tilt`).textContent = parseFloat($(`${prefix}-tilt`).value).toFixed(0);
    $(`${valPrefix}-autoland`).textContent = parseFloat($(`${prefix}-autoland`).value).toFixed(1);
  }
  function syncTuningSliders(dir) {
    const src = dir === '2a_to_2b' ? 't2a' : 't';
    const dst = dir === '2a_to_2b' ? 't' : 't2a';
    ['ar', 'ap', 'ay', 'aa', 'xy', 'climb', 'yaw', 'tilt', 'autoland'].forEach(k => { $(`${dst}-${k}`).value = $(`${src}-${k}`).value; });
    writeTuningLabels('t2a', 't2av');
    writeTuningLabels('t', 'tv');
    sendWs(Object.assign({action: 'tuning'}, readTuningPair(dst)));
  }

  async function runOfflineEval() {
    writeTuningLabels('t2a', 't2av');
    const missionId = $('s2a-mission').value || 'M1';
    const btn = $('s2a-run');
    btn.disabled = true;
    const t0 = performance.now();
    let dots = 0;
    const timer = setInterval(() => {
      dots = (dots + 1) % 6;
      const el = ((performance.now() - t0) / 1000).toFixed(1);
      $('s2a-status').textContent = `Computing ${missionId} closed-loop trajectory & plots ${'.'.repeat(dots + 1)} (${el}s)`;
    }, 180);
    try {
      const res = await rpc('/api/step2/evaluate_offline', {
        mission: missionId,
        tuning: readTuningPair('t2a'),
      });
      if (!res.ok) { $('s2a-status').textContent = res.error || 'Evaluation failed'; return; }
      const r = res.result;
      window.DITSCharts.renderOfflineGrid(['p2a-0', 'p2a-1', 'p2a-2', 'p2a-3', 'p2a-4', 'p2a-5', 'p2a-6', 'p2a-7'], r);
      $('m2a-err').textContent = `${r.metrics.max_pos_err_m.toFixed(2)} m`;
      $('m2a-ferr').textContent = `${r.metrics.final_pos_err_m.toFixed(3)} m`;
      $('m2a-tilt').textContent = `${r.metrics.max_tilt_deg.toFixed(1)} °`;
      $('m2a-thr').textContent = `${(r.metrics.max_thr * 100).toFixed(1)} %`;
      $('s2a-status').textContent = `${missionId} complete (${((performance.now() - t0) / 1000).toFixed(2)}s · min V=${r.metrics.min_v_batt.toFixed(2)} V).`;
    } finally {
      clearInterval(timer);
      btn.disabled = false;
    }
  }
  ['t2a-ar', 't2a-ap', 't2a-ay', 't2a-aa', 't2a-xy', 't2a-climb', 't2a-yaw', 't2a-tilt', 't2a-autoland'].forEach(id => {
    $(id).oninput = () => writeTuningLabels('t2a', 't2av');
  });
  $('s2a-run').onclick = runOfflineEval;
  $('s2a-mission').onchange = runOfflineEval;

  async function runStage2Gate() {
    const btn = $('s2a-run-gate');
    btn.disabled = true;
    $('s2a-gate-banner').className = 'banner';
    $('s2a-gate-banner').textContent = 'Running M1-M14 offline benchmark gate...';
    $('s2a-gate-progress').classList.remove('hidden');
    try {
      const res = await rpc('/api/step2/run_gate', {tuning: readTuningPair('t2a')});
      if (!res.ok) {
        $('s2a-gate-banner').className = 'banner fail';
        $('s2a-gate-banner').textContent = res.error || 'Stage 2A gate failed';
        return;
      }
      const rep = res.report;
      $('s2a-gate-banner').className = `banner ${rep.passed ? 'pass' : 'fail'}`;
      $('s2a-gate-banner').textContent = `${rep.cases_passed}/${rep.cases_total} Stage 2A Benchmarks Passed`;
      $('s2a-gate-table').innerHTML = `<table><tr><th>Test</th><th>Pos (m)</th><th>Vel (m/s)</th><th>Att (°)</th><th>Rate (°/s)</th><th>Max Thr</th><th>Min V (V)</th><th>Capacity (Ah)</th><th>Capacity (%)</th><th>Status</th><th>Failure / Diagnostic</th></tr>` +
        rep.rows.map(r => {
          const reasons = (r.failure_reasons && r.failure_reasons.length) ? r.failure_reasons.join('; ') : '—';
          return `<tr><td>${r.case}</td><td>${r.max_pos_err_m.toFixed(2)}</td><td>${r.max_vel_err_mps.toFixed(3)}</td><td>${r.max_att_err_deg.toFixed(2)}</td><td>${r.max_rate_err_dps.toFixed(2)}</td><td>${(r.max_thr * 100).toFixed(1)}%</td><td>${(r.min_v_batt || 0).toFixed(2)}</td><td>${Number(r.capacity_spent_ah || 0).toFixed(3)}</td><td>${Number(r.capacity_spent_pct || 0).toFixed(2)}%</td><td>${r.passed ? 'PASS' : 'FAIL'}</td><td>${reasons}</td></tr>`;
        }).join('') + '</table>';
      const m10 = rep.rows.find(r => r.case === 'M10');
      if (m10 && m10.m10_variants) {
        const variants = m10.m10_variants.map(v => `${v.variant}: ${v.passed ? 'PASS' : 'FAIL'} @ ${v.pack_voltage_v.toFixed(1)} V (healthy thr ${(v.healthy_max_thr * 100).toFixed(1)}%, capacity ${Number(v.capacity_spent_ah || 0).toFixed(3)} Ah / ${Number(v.capacity_spent_pct || 0).toFixed(2)}%)`).join('<br>');
        $('s2a-gate-table').insertAdjacentHTML('beforeend', `<p class="note"><b>M10 voltage diagnostics</b><br>${variants}</p>`);
      }
    } finally {
      btn.disabled = false;
    }
  }
  $('s2a-run-gate').onclick = runStage2Gate;

  ['t-ar', 't-ap', 't-ay', 't-aa', 't-xy', 't-climb', 't-yaw', 't-tilt', 't-autoland'].forEach(id => {
    $(id).oninput = () => {
      writeTuningLabels('t', 'tv');
      sendWs(Object.assign({action: 'tuning'}, readTuningPair('t')));
    };
  });
  $('sim-mode').onchange = e => { e.target.blur(); window.DITSCharts.resetHistory(); window.DITSScene.clearTrail(); sendWs({action: 'mode', mode: $('sim-mode').value, mission: $('sim-mission').value}); };
  $('sim-mission').onchange = e => { e.target.blur(); window.DITSCharts.resetHistory(); window.DITSScene.clearTrail(); sendWs({action: 'mode', mode: $('sim-mode').value, mission: $('sim-mission').value}); };
  $('btn-arm').onclick = e => { e.target.blur(); sendWs({action: 'arm'}); };
  $('btn-pause').onclick = e => { e.target.blur(); sendWs({action: 'pause'}); };
  $('btn-step').onclick = e => { e.target.blur(); sendWs({action: 'step'}); };
  $('btn-reset').onclick = e => { e.target.blur(); window.DITSCharts.resetHistory(); window.DITSScene.clearTrail(); sendWs({action: 'reset'}); };

  // ---- Stage 3: Animated 14-Mission Benchmark/Parity Gate + Instant Non-Queuing Replay + Firmware Save ----
  function renderBenchTable(targetId, rep) {
    $(targetId).innerHTML = `<table><tr><th>Test</th><th>Pos err (m)</th><th>Vel err (m/s)</th><th>Att err (°)</th><th>Rate err (°/s)</th><th>Plant Δ pos (m)</th><th>Ctrl Thr Δ</th><th>Capacity (Ah)</th><th>Capacity (%)</th><th>Status</th></tr>` +
      rep.rows.map(r => `<tr><td>${r.case}</td><td>${r.max_pos_err_m.toFixed(2)}</td><td>${r.max_vel_err_mps.toFixed(3)}</td><td>${r.max_att_err_deg.toFixed(2)}</td><td>${r.max_rate_err_dps.toFixed(2)}</td><td>${(r.max_state_pos_delta_m || 0).toExponential(1)}</td><td>${r.max_throttle_delta.toExponential(1)}</td><td>${Number(r.capacity_spent_ah || 0).toFixed(3)}</td><td>${Number(r.capacity_spent_pct || 0).toFixed(2)}%</td><td>${r.passed ? 'PASS' : 'FAIL'}</td></tr>`).join('') +
      '</table>';
  }
  function renderTimingMs(t) {
    if (!t) return;
    if ($('m-sim-lag')) {
      const hzTxt = Number.isFinite(t.sim_hz) ? `${Number(t.sim_hz).toFixed(1)} Hz` : '— Hz';
      const rtfTxt = Number.isFinite(t.rtf) ? `${Number(t.rtf).toFixed(2)}x` : '—x';
      const lagTxt = t.lag_status || 'Idle';
      $('m-sim-lag').textContent = `${hzTxt} (${rtfTxt}) · ${lagTxt}`;
      $('m-sim-lag').style.color = String(lagTxt).startsWith('Slow:') ? '#fbbf24' : '#86efac';
    }
    $('m-rtt').textContent = `${(t.rtt_p50_us / 1000).toFixed(2)} / ${(t.rtt_p95_us / 1000).toFixed(2)} ms`;
    $('m-comp').textContent = `${(t.compute_p95_us / 1000).toFixed(3)} ms`;
    if ($('m-pkt-loss')) {
      const sent = Number(t.packets_sent || 0);
      const lost = Number(t.packet_timeouts || 0) + Number(t.packets_failed || 0);
      $('m-pkt-loss').textContent = `${Number(t.packet_loss_pct || 0).toFixed(2)}% (${lost} / ${sent})`;
      $('m-pkt-loss').style.color = lost > 0 ? '#fca5a5' : '';
    }
    $('m-miss').textContent = String(t.deadline_misses);
    if ($('m-rss')) $('m-rss').textContent = `${Number(t.rss_mb || 0).toFixed(0)} MB`;
    $('m-delay').textContent = `${(t.recommended_ctrl_delay_s * 1000).toFixed(2)} ms`;
  }
  $('s3-run').onclick = async () => {
    const btn = $('s3-run');
    btn.disabled = true;
    const t0 = performance.now();
    $('s3-progress').classList.remove('hidden');
    $('s3-progress-fill').style.width = '0%';
    $('s3-banner').className = 'banner';
    $('s3-banner').textContent = 'Running C++ vs Python 14-Test Suite';
    try {
      const res = await rpc('/api/step3/sitl_gate', {});
      if (!res.ok) { $('s3-banner').textContent = res.error; return; }
      const rep = res.report;
      $('s3-banner').className = `banner ${rep.passed ? 'pass' : 'fail'}`;
      $('s3-banner').textContent = `${rep.cases_passed}/${rep.cases_total} C++ / Python Benchmarks Passed (${((performance.now() - t0) / 1000).toFixed(2)}s)`;
      renderBenchTable('s3-table', rep);
      if (res.px4_artifacts) syncPx4ArtifactsUI(res.px4_artifacts);
    } finally {
      btn.disabled = false;
    }
  };
  async function launchStage3Replay() {
    const myGen = ++replayGen;
    const cKey = $('s3-replay-case').value || 'M1';
    $('s3-replay-note').textContent = `Loading ${cKey} C++ (Solid) vs Python (Ghost)...`;
    const res = await rpc('/api/step3/replay', {case: cKey});
    if (myGen !== replayGen) return; // Superseded by newer selection — jump directly without queuing!
    if (!res.ok) { $('s3-replay-note').textContent = res.error; return; }
    $('chk-ghost').checked = true;
    window.DITSScene.clearTrail();
    window.DITSCharts.resetHistory();
    $('s3-replay-note').textContent = `${res.label}: ${res.passed ? 'PASS' : 'DIFF'} (Plant Pos/Vel/Att/Rate Δ=${res.max_pos_sep.toExponential(1)}m / ${(res.max_vel_sep || 0).toExponential(1)}m/s / ${(res.max_att_sep_deg || 0).toFixed(2)}° / ${(res.max_rate_sep_dps || 0).toFixed(2)}°/s, Ctrl Thr Δ=${res.max_thr_delta.toExponential(1)})`;
  }
  $('s3-replay-btn').onclick = launchStage3Replay;
  $('s3-replay-case').onchange = launchStage3Replay;
  $('s3-replay-reset').onclick = () => { window.DITSScene.clearTrail(); sendWs({action: 'seek', progress: 0}); };
  $('s3-save-sitl').onclick = async () => {
    const p = await askText('Save SITL firmware / controller binary path', 'runs/saved_firmware/px4_sitl_bin');
    if (!p) return;
    const res = await rpc('/api/firmware/export', {target: 'sitl', output_path: p});
    $('s3-replay-note').textContent = res.ok ? `Saved SITL firmware (${res.bytes}B) to ${res.path}` : res.error;
  };

  // ---- Stage 4 PIL (QGC Flashed Firmware + TELEM2 + Protocol/14-Mission Gate + Keyboard/FrSky/Replay) ----
  let pilReplayGen = 0;
  let pilActive = false;
  const TARGET_TO_KEY = {
    'px4_fmu-v6x_pil': 'pil',
    'px4_fmu-v6x_pilmotors': 'pilmotors',
    'px4_fmu-v6x_default': 'default',
  };
  function syncPx4ArtifactsUI(art, force = false, preserveStatus = false) {
    if (!art) return;
    appState = appState || {};
    appState.px4_artifacts = art;
    const target = $('s4-build-target')?.value || 'px4_fmu-v6x_pil';
    const selKey = TARGET_TO_KEY[target] || 'pil';
    const selPath = art[`${selKey}_px4_path`] || '';
    const selSha = art[`${selKey}_build_sha`] || '';
    const px4Path = selPath || art.pil_px4_path || art.pilmotors_px4_path || art.default_px4_path || '';
    const buildSha = selSha || art.pil_build_sha || art.pilmotors_build_sha || art.default_build_sha || '';
    if (force || !$('s4-px4').value) $('s4-px4').value = px4Path;
    if (force || !$('s4-sha').value) $('s4-sha').value = buildSha;
    const statusEl = $('s4-make-status');
    if (statusEl && !preserveStatus && !statusEl.dataset.busy && !statusEl.dataset.result) {
      statusEl.style.color = '';
      if (selPath) {
        statusEl.textContent = `Built ${target} ready (SHA ${String(selSha || buildSha).slice(0, 12)}).`;
      } else if (px4Path) {
        statusEl.textContent = `${target} is not built yet (currently showing existing ${px4Path.split('/').pop()}). Click Make FMU Firmware to build ${target}.`;
      } else {
        statusEl.textContent = 'No .px4 firmware built on this machine yet — click Make FMU Firmware above to build it and auto-fill the path & SHA-256.';
      }
    }
  }
  async function checkPx4Env(target = 'px4_fmu-v6x_pil', elId = 's4-env-status') {
    const el = $(elId);
    if (!el) return;
    try {
      const res = await rpc('/api/px4/check', {target});
      if (res.ok) {
        const pyNote = res.px4_python ? ' · Python PX4 deps OK' : '';
        el.textContent = `Toolchain ready for ${target} (${res.platform}${pyNote})`;
        el.style.color = '#86efac';
      } else if (Array.isArray(res.missing) && res.missing.length === 1 && res.missing[0] === 'PX4-Autopilot') {
        const btnLabel = target === 'px4_sitl_default' ? 'Make SITL Firmware' : 'Make FMU Firmware';
        el.textContent = `PX4-Autopilot not cloned yet (will auto-clone v1.18.0 on ${btnLabel}); build tools ready (${res.platform}).`;
        el.style.color = '#fbbf24';
      } else {
        el.textContent = res.message || `Missing prerequisites for ${target}`;
        el.style.color = '#fca5a5';
      }
    } catch (_) {}
  }
  function populatePortsUI(ports, defaultTelem2, defaultUsb) {
    const sel = $('s4-port-select');
    const usbSel = $('s4b-usb-port');
    const list = ports || [];
    const optionsHtml = !list.length
      ? '<option value="">No serial ports detected — plug in USB/FTDI and click Refresh</option>'
      : '<option value="">-- Select serial port --</option>' + list.map(p => {
        const tag = p.role && p.role !== 'unknown' ? `[${p.role}] ` : '';
        const desc = p.description && p.description !== p.device ? ` · ${p.description}` : '';
        return `<option value="${p.device}">${tag}${p.device}${desc}</option>`;
      }).join('');
    if (sel) {
      sel.innerHTML = optionsHtml;
      const cur = $('s4-port').value.trim() || defaultTelem2 || '';
      if (cur && list.some(p => p.device === cur)) sel.value = cur;
      if (defaultTelem2 && !$('s4-port').value) $('s4-port').value = defaultTelem2;
    }
    if (usbSel) {
      const prevUsb = usbSel.value;
      usbSel.innerHTML = optionsHtml;
      const pick = (prevUsb && list.some(p => p.device === prevUsb))
        ? prevUsb
        : (defaultUsb || (list.find(p => p.role === 'pixhawk_usb') || {}).device || '');
      if (pick) usbSel.value = pick;
    }
  }
  $('s4-port-select')?.addEventListener('change', e => {
    if (e.target.value) $('s4-port').value = e.target.value;
  });
  $('s4-refresh-ports')?.addEventListener('click', async () => {
    const res = await rpc('/api/ports', {});
    if (res.ok) {
      populatePortsUI(res.ports, res.default_telem2, res.default_pixhawk_usb);
      $('s4-note').textContent = res.ports.length
        ? `Detected ${res.ports.length} serial port(s)${res.default_telem2 ? ` · TELEM2 guess: ${res.default_telem2}` : ''}.`
        : 'No serial ports detected. Check USB/FTDI cable & drivers.';
    }
  });
  $('s4-build-target')?.addEventListener('change', e => {
    const target = e.target.value || 'px4_fmu-v6x_pil';
    if ($('s4-make-status')) delete $('s4-make-status').dataset.result;
    if (appState && appState.px4_artifacts) {
      const key = TARGET_TO_KEY[target] || 'pil';
      const p = appState.px4_artifacts[`${key}_px4_path`] || '';
      const s = appState.px4_artifacts[`${key}_build_sha`] || '';
      if (p) $('s4-px4').value = p;
      if (s) $('s4-sha').value = s;
      syncPx4ArtifactsUI(appState.px4_artifacts, false, false);
    }
    checkPx4Env(target);
  });
  $('s4-px4')?.addEventListener('change', async () => {
    const p = $('s4-px4').value.trim();
    if (!p) return;
    const res = await rpc('/api/px4/inspect', {path: p});
    if (res.ok && res.build_sha) $('s4-sha').value = res.build_sha;
  });
  async function makePx4Firmware(target, statusElId, btnEl) {
    const statusEl = $(statusElId);
    const copyEl = $(`${statusElId}-copy`);
    if (copyEl) copyEl.remove();
    if (btnEl) btnEl.disabled = true;
    if (statusEl) {
      statusEl.dataset.busy = '1';
      delete statusEl.dataset.result;
      statusEl.style.color = '';
      statusEl.style.whiteSpace = 'pre-wrap';
      statusEl.textContent = `Checking PX4-Autopilot & building ${target}... (this may take a few minutes on first build)`;
    }
    try {
      const res = await rpc('/api/px4/build', {target});
      if (statusEl) {
        delete statusEl.dataset.busy;
        statusEl.dataset.result = res.ok ? 'ok' : 'err';
        statusEl.style.color = res.ok ? '#86efac' : '#fca5a5';
        statusEl.textContent = res.ok
          ? `Built ${target}: ${res.artifact_path} (sha ${String(res.build_sha || '').slice(0, 12)})`
          : `Build failed during ${res.build_stage || 'build'}${res.exit_code != null ? ` (exit ${res.exit_code})` : ''}: ${res.error || 'unknown error'}`;
        if (!res.ok) addBuildErrorCopyButton(statusEl, res.error_report || `Target: ${target}\n${res.error || 'Unknown build error'}`);
      }
      if (res.ok && target !== 'px4_sitl_default') {
        if (res.artifact_path) $('s4-px4').value = res.artifact_path;
        if (res.build_sha) $('s4-sha').value = res.build_sha;
      }
      if (res.px4_artifacts) syncPx4ArtifactsUI(res.px4_artifacts, false, true);
      checkPx4Env(target, target === 'px4_sitl_default' ? 's3-env-status' : 's4-env-status');
    } catch (err) {
      if (statusEl) {
        delete statusEl.dataset.busy;
        statusEl.dataset.result = 'err';
        statusEl.style.color = '#fca5a5';
        statusEl.textContent = `Build error: ${err.message || err}`;
        addBuildErrorCopyButton(statusEl, err.stack || err.message || String(err));
      }
    } finally {
      if (btnEl) btnEl.disabled = false;
    }
  }
  function addBuildErrorCopyButton(statusEl, report) {
    const button = document.createElement('button');
    button.type = 'button';
    button.id = `${statusEl.id}-copy`;
    button.className = 'secondary';
    button.style.marginTop = '6px';
    button.textContent = 'Copy error report';
    button.onclick = async () => {
      try {
        await navigator.clipboard.writeText(report);
        button.textContent = 'Error report copied';
      } catch (err) {
        const area = document.createElement('textarea');
        area.value = report;
        area.style.position = 'fixed'; area.style.opacity = '0';
        document.body.appendChild(area); area.select();
        const copied = document.execCommand('copy'); area.remove();
        button.textContent = copied ? 'Error report copied' : 'Copy failed; select report in console';
      }
    };
    statusEl.appendChild(document.createElement('br'));
    statusEl.appendChild(button);
  }
  $('s3-make-sitl')?.addEventListener('click', e => makePx4Firmware('px4_sitl_default', 's3-make-status', e.currentTarget));
  $('s4-make-fmu')?.addEventListener('click', e => {
    const target = $('s4-build-target')?.value || 'px4_fmu-v6x_pil';
    makePx4Firmware(target, 's4-make-status', e.currentTarget);
  });
  let ulogData = null;
  let ulogTransferMeta = null;
  let preferUlog4b = false;
  let selectedUlogFile = null;
  let activeUlogTopic = null, ulogPlot = null;
  let live4bBusy = false;
  let live4bDelayMs = 350;
  const P4B_IDS = ['p4b-0', 'p4b-1', 'p4b-2', 'p4b-3', 'p4b-4', 'p4b-5'];

  function ulogSampleRateHz(plots) {
    const t = plots && Array.isArray(plots.t) ? plots.t : [];
    if (t.length < 2) return 0;
    const span = t[t.length - 1] - t[0];
    return span > 0 ? (t.length - 1) / span : 0;
  }

  function render4bMetrics({source, rateHz, readTxt, lossPct}) {
    if ($('m4b-source')) $('m4b-source').textContent = source || 'None';
    if ($('m4b-rate')) $('m4b-rate').textContent = rateHz > 0 ? `${rateHz.toFixed(1)} Hz` : '— Hz';
    if ($('m4b-lag')) $('m4b-lag').textContent = readTxt || '—';
    if ($('m4b-loss')) $('m4b-loss').textContent = `${Number(lossPct || 0).toFixed(2)}%`;
  }

  function populateUlogTopics(res) {
    $('s4-ulog-groups').innerHTML = (res.groups || []).map(group =>
      `<details open><summary><b>${group.name}</b> (${group.topics.length})</summary>` +
      group.topics.map(topic => `<button class="ulog-topic" data-topic="${topic.name}" data-multi="${topic.multi_id}">${topic.name}${topic.multi_id ? ' [' + topic.multi_id + ']' : ''}</button>`).join('') +
      '</details>'
    ).join('');
    document.querySelectorAll('.ulog-topic').forEach(btn => {
      btn.onclick = () => {
        document.querySelectorAll('.ulog-topic').forEach(b => b.classList.remove('active'));
        btn.classList.add('active');
        const topic = ulogData.topics.find(t => t.name === btn.dataset.topic && t.multi_id === Number(btn.dataset.multi));
        renderUlogTopic(topic);
      };
    });
  }

  async function refresh4bView() {
    if (currentStep !== 42 || live4bBusy) return;
    live4bBusy = true;
    try {
      const res = await rpc('/api/step4b/live', {});
      if (currentStep !== 42) return;
      if ($('s4b-live-toggle') && res && typeof res.live_enabled === 'boolean') {
        $('s4b-live-toggle').checked = res.live_enabled;
      }
      const hasLive = Boolean(res && res.ok && res.active && res.traces);
      const hasUlog = Boolean(ulogData && ulogData.plots_4b);
      if (hasUlog && (preferUlog4b || !hasLive)) {
        live4bDelayMs = 800;
        window.DITSCharts.renderPx4Grid(P4B_IDS, ulogData.plots_4b);
        const hz = ulogSampleRateHz(ulogData.plots_4b);
        const tr = ulogTransferMeta;
        const srcLabel = tr ? `USB-C Log #${tr.log_id}` : `ULog (${ulogData.plots_4b.source})`;
        const readTxt = tr
          ? `${tr.transfer_s.toFixed(2)} s (${tr.throughput_kbps.toFixed(0)} KB/s) + ${tr.parse_s.toFixed(2)} s parse`
          : 'Local disk parse';
        const lossPct = tr ? tr.packet_loss_pct : 0.0;
        render4bMetrics({source: srcLabel, rateHz: hz, readTxt, lossPct});
        $('s4b-stream-status').className = 'banner pass';
        $('s4b-stream-status').textContent = `${srcLabel} plotted (${ulogData.plots_4b.t.length} pts · Log Rate: ${hz.toFixed(1)} Hz · ${(ulogData.size_bytes / 1048576).toFixed(2)} MB)`;
        $('s4b-legend-source').textContent = `${srcLabel} · Log Rate: ${hz.toFixed(1)} Hz`;
      } else if (hasLive) {
        window.DITSCharts.renderPx4Grid(P4B_IDS, res.traces);
        const m = res.traces.meta || {};
        const rateTxt = Number.isFinite(m.rate_hz) ? `${Number(m.rate_hz).toFixed(1)} Hz` : '— Hz';
        const thrTxt = m.throttled ? ` (slowed: ${m.throttle_reason || 'load'}, target ${Number(m.target_hz || 1).toFixed(0)} Hz)` : '';
        live4bDelayMs = m.live_enabled ? (m.throttled ? 1000 : 350) : 1000;
        render4bMetrics({
          source: m.live_enabled ? 'Live TELEM2 uORB' : 'Preserved PIL uORB',
          rateHz: Number(m.rate_hz || 0),
          readTxt: m.live_enabled ? (m.throttled ? `Throttled (${m.throttle_reason})` : 'On-time') : 'Stopped / Idle',
          lossPct: m.packet_loss_pct || 0.0,
        });
        $('s4b-stream-status').className = 'banner pass';
        $('s4b-stream-status').textContent = `${m.live_enabled ? 'Live' : 'Preserved'} PX4 uORB (${m.count || 0} samples · Log ${rateTxt}${thrTxt} · seq ${m.seq_id || 0} · PX4 ${m.px4_armed ? 'ARMED' : 'DISARMED'} · Motors ${m.motors_active ? 'LIVE' : 'NaN'}${m.bms_connected ? ' · BMS OK' : ''})`;
        $('s4b-legend-source').textContent = `${m.live_enabled ? 'Live' : 'Preserved'} PX4 uORB (${res.source}) · Log Rate: ${rateTxt}${thrTxt}`;
      } else {
        live4bDelayMs = 800;
        window.DITSCharts.renderPx4Grid(P4B_IDS, null);
        render4bMetrics({source: 'None', rateHz: 0, readTxt: '—', lossPct: 0});
        $('s4b-stream-status').className = 'banner';
        $('s4b-stream-status').textContent = 'No PX4 flight log loaded — read from USB-C or load a .ulg file (Log Rate: 0.0 Hz)';
        $('s4b-legend-source').textContent = 'No PX4 flight log or live uORB loaded (Log Rate: 0.0 Hz) — showing empty plot axes.';
      }
    } catch (_) {
      live4bDelayMs = 800;
      if (ulogData && ulogData.plots_4b) {
        window.DITSCharts.renderPx4Grid(P4B_IDS, ulogData.plots_4b);
      } else {
        window.DITSCharts.renderPx4Grid(P4B_IDS, null);
      }
    } finally {
      live4bBusy = false;
    }
  }
  (function schedule4bRefresh() {
    if (currentStep === 42) {
      refresh4bView().finally(() => setTimeout(schedule4bRefresh, live4bDelayMs));
    } else {
      setTimeout(schedule4bRefresh, 500);
    }
  })();
  function renderUlogTopic(topic) {
    const host = $('s4-ulog-plots');
    if (ulogPlot) { ulogPlot.destroy(); ulogPlot = null; }
    activeUlogTopic = topic;
    host.innerHTML = '';
    if (!topic) return;
    const card = document.createElement('div');
    card.className = 'ulog-plot';
    host.appendChild(card);
    const rect = card.getBoundingClientRect();
    const width = Math.max(320, Math.floor(rect.width || card.clientWidth || 700));
    const height = 240;
    const fields = topic.fields.slice(0, 8);
    const first = fields[0];
    if (!first || !first.time_s.length) return;
    const times = first.time_s;
    const series = [times];
    const labels = ['Time (s)'];
    const colors = ['#38bdf8', '#34d399', '#f472b6', '#fbbf24', '#fb7185', '#a78bfa', '#22d3ee', '#f97316'];
    const stroke = [];
    fields.forEach((field, idx) => {
      labels.push(field.name);
      stroke.push(colors[idx % colors.length]);
      const byTime = new Map(field.time_s.map((t, i) => [t, field.values[i]]));
      series.push(times.map(t => byTime.get(t) ?? null));
    });
    const opts = {
      width,
      height,
      title: `${topic.name} · ${topic.group}`,
      cursor: {drag: {x: true, y: true}, points: {size: 5}},
      legend: {show: true},
      scales: {
        x: {time: false},
        y: {range: (u, dataMin, dataMax) => [dataMin, dataMax]},
      },
      axes: [
        {stroke: '#9fb4cc', font: window.DITSCharts.scaledFont('12px Arial'), labelFont: window.DITSCharts.scaledFont('12px Arial'), size: 40 * window.DITSCharts.fontScale(), labelSize: 20 * window.DITSCharts.fontScale(), grid: {stroke: '#253852', width: 1}, ticks: {stroke: '#253852'}, label: 'Time (s)'},
        {stroke: '#9fb4cc', font: window.DITSCharts.scaledFont('12px Arial'), size: 58 * window.DITSCharts.fontScale(), grid: {stroke: '#253852', width: 1}, ticks: {stroke: '#253852'}},
      ],
      series: [{}, ...fields.map((field, idx) => ({
        label: `${field.name}${field.unit ? ' [' + field.unit + ']' : ''}`,
        stroke: stroke[idx],
        width: 1.5,
      }))],
    };
    ulogPlot = new uPlot(opts, series, card);
  }
  $('s4-ulog-browse').onclick = () => $('s4-ulog-file').click();
  $('s4-ulog-file').onchange = e => {
    selectedUlogFile = e.target.files && e.target.files[0] || null;
    if (selectedUlogFile) $('s4-ulog-path').value = selectedUlogFile.name;
  };
  $('s4-ulog-path').oninput = () => { selectedUlogFile = null; };
  $('s4-ulog-load').onclick = async () => {
    const path = $('s4-ulog-path').value.trim();
    let uploadId = null;
    try {
      let res;
      if (selectedUlogFile) {
        const file = selectedUlogFile;
        if (!file.name.toLowerCase().endsWith('.ulg')) throw new Error('Select a PX4 .ulg file.');
        $('s4-ulog-status').textContent = `Uploading ${file.name} locally...`;
        const started = await rpc('/api/step4/ulog/upload/start', {filename: file.name, size: file.size});
        if (!started.ok) throw new Error(started.error || 'Could not start ULog upload.');
        uploadId = started.upload_id;
        const chunkSize = 256 * 1024;
        for (let offset = 0; offset < file.size; offset += chunkSize) {
          const bytes = new Uint8Array(await file.slice(offset, offset + chunkSize).arrayBuffer());
          let binary = '';
          for (let i = 0; i < bytes.length; i++) binary += String.fromCharCode(bytes[i]);
          const chunk = await rpc('/api/step4/ulog/upload/chunk', {
            upload_id: uploadId,
            offset,
            data: btoa(binary),
          });
          if (!chunk.ok) throw new Error(chunk.error || 'ULog upload failed.');
          $('s4-ulog-status').textContent = `Uploading ${file.name}: ${(chunk.received / file.size * 100).toFixed(0)}%`;
        }
        res = await rpc('/api/step4/ulog/upload/finish', {upload_id: uploadId});
        uploadId = null;
      } else if (path) {
        $('s4-ulog-status').textContent = `Parsing ${path}...`;
        res = await rpc('/api/step4/ulog/load', {path});
      } else {
        const known = await rpc('/api/step4/ulog/list', {});
        $('s4-ulog-status').textContent = known.ok && known.files.length
          ? `Known logs: ${known.files.join(', ')}`
          : 'Browse to a local .ulg file or enter an absolute local path.';
        return;
      }
      if (!res.ok) throw new Error(res.error || 'ULog parse failed');
      ulogData = res;
      ulogTransferMeta = null;
      preferUlog4b = true;
      $('s4-ulog-status').textContent = `Loaded ${res.topics.length} topics / ${(res.size_bytes / 1048576).toFixed(2)} MB`;
      refresh4bView();
      populateUlogTopics(res);
    } catch (error) {
      let message = error.message || 'ULog processing failed';
      if (uploadId) {
        try {
          await rpc('/api/step4/ulog/upload/abort', {upload_id: uploadId});
        } catch (cleanupError) {
          message += `; temporary upload cleanup failed: ${cleanupError.message}`;
        }
      }
      $('s4-ulog-status').textContent = message;
    }
  };

  $('s4b-usb-refresh')?.addEventListener('click', async () => {
    const res = await rpc('/api/ports', {});
    if (res.ok) {
      populatePortsUI(res.ports, res.default_telem2, res.default_pixhawk_usb);
      $('s4b-usb-status').textContent = res.default_pixhawk_usb
        ? `Pixhawk USB-C detected: ${res.default_pixhawk_usb}`
        : `Found ${res.ports.length} port(s); select the Pixhawk USB-C port manually if needed.`;
    }
  });
  $('s4b-usb-scan')?.addEventListener('click', async () => {
    const btn = $('s4b-usb-scan');
    btn.disabled = true;
    $('s4b-usb-status').textContent = 'Querying PX4 SD card flight logs over USB-C...';
    try {
      const port = $('s4b-usb-port')?.value.trim() || '';
      const res = await rpc('/api/step4b/usb/logs', {port});
      if (!res.ok) {
        $('s4b-usb-status').textContent = res.error || 'Failed to read PX4 log list.';
        return;
      }
      const sel = $('s4b-usb-logs');
      if (sel) {
        if (!res.logs || !res.logs.length) {
          sel.innerHTML = '<option value="">No recorded flight logs found on PX4 SD card</option>';
        } else {
          sel.innerHTML = res.logs.map(l =>
            `<option value="${l.id}" data-size="${l.size_bytes}">${l.label}</option>`
          ).join('');
        }
      }
      $('s4b-usb-status').textContent = `Found ${res.count} flight log(s) on ${res.port}${res.retries ? ` (${res.retries} retries)` : ''}. Select one and click Download & Plot.`;
    } finally {
      btn.disabled = false;
    }
  });
  $('s4b-usb-plot')?.addEventListener('click', async () => {
    const sel = $('s4b-usb-logs');
    const opt = sel && sel.selectedOptions && sel.selectedOptions[0];
    const logId = opt ? Number(opt.value) : NaN;
    const size = opt ? Number(opt.dataset.size || 0) : 0;
    if (!Number.isFinite(logId) || size <= 0) {
      $('s4b-usb-status').textContent = 'Click Read PX4 Logs first and select a non-empty log.';
      return;
    }
    const btn = $('s4b-usb-plot');
    btn.disabled = true;
    $('s4b-usb-progress')?.classList.remove('hidden');
    if ($('s4b-usb-progress-fill')) $('s4b-usb-progress-fill').style.width = '0%';
    if ($('s4b-usb-progress-text')) $('s4b-usb-progress-text').textContent = `Downloading log #${logId}...`;
    $('s4b-usb-status').textContent = `Downloading log #${logId} (${(size / 1024).toFixed(1)} KB) over USB-C...`;
    try {
      const port = $('s4b-usb-port')?.value.trim() || '';
      const res = await rpc('/api/step4b/usb/download', {port, log_id: logId, size});
      if (!res.ok) {
        $('s4b-usb-status').textContent = res.error || 'Failed to download log.';
        return;
      }
      ulogData = res;
      ulogTransferMeta = res.transfer || null;
      preferUlog4b = true;
      $('s4-ulog-path').value = res.path || '';
      const tr = res.transfer || {};
      $('s4b-usb-status').textContent = `Downloaded #${logId} in ${Number(tr.transfer_s || 0).toFixed(2)}s (${Number(tr.throughput_kbps || 0).toFixed(0)} KB/s, ${tr.retries || 0} retries, ${Number(tr.packet_loss_pct || 0).toFixed(2)}% loss) · Saved to ${res.path}`;
      refresh4bView();
      populateUlogTopics(res);
    } finally {
      btn.disabled = false;
      $('s4b-usb-progress')?.classList.add('hidden');
    }
  });
  $('s4b-live-toggle')?.addEventListener('change', async e => {
    const enabled = Boolean(e.target.checked);
    if (enabled) preferUlog4b = false;
    await rpc('/api/step4b/live', {enable_live: enabled});
    refresh4bView();
  });
  $('s4b-clear-live')?.addEventListener('click', async () => {
    await rpc('/api/step4b/clear', {});
    refresh4bView();
  });

  async function saveFirmware(variant, defaultName) {
    const p = await askText(`Save ${variant.label} .px4 firmware path`, `runs/saved_firmware/${defaultName}`);
    if (!p) return;
    const art = (appState && appState.px4_artifacts) || {};
    const srcPath = art[`${variant.key}_px4_path`] || $('s4-px4').value;
    const sha = art[`${variant.key}_build_sha`] || $('s4-sha').value;
    const res = await rpc('/api/firmware/export', {target: 'pil', variant: variant.key, source_path: srcPath, build_sha: sha, output_path: p});
    const msg = res.ok ? `Saved ${variant.label} .px4 (${res.bytes}B, SHA-256 ${String(res.build_sha || '').slice(0, 12)}) → ${res.path}` : res.error;
    $('s4-note').textContent = msg;
    if ($('s4-make-status')) $('s4-make-status').textContent = msg;
  }
  $('s4-save-pil').onclick = () => saveFirmware({key: 'pil', label: 'PIL-only'}, 'px4_fmu-v6x_pil.px4');
  $('s4-save-pilmotors').onclick = () => saveFirmware({key: 'pilmotors', label: 'PIL + motor commands + TELEM1 BMS'}, 'px4_fmu-v6x_pilmotors.px4');
  $('s4-plan-outputs').onclick = async () => {
    const res = await rpc('/api/step4/motor_output_plan', {});
    $('s4-output-plan').innerHTML = res.ok
      ? `<table><tr><th>Rotor</th><th>QGC function</th><th>Output</th><th>Output parameter</th><th>ESC scale parameter</th></tr>${res.plan.map(r => `<tr><td>${r.rotor}</td><td>${r.function}</td><td>${r.output}</td><td>${r.param} = ${r.value}</td><td>${r.esc_param} = ${r.esc_scale}</td></tr>`).join('')}</table>`
      : `<span class="banner fail">${res.error}</span>`;
  };
  $('s4-run-tests').onclick = async () => {
    const btn = $('s4-run-tests');
    btn.disabled = true;
    const t0 = performance.now();
    $('s4-progress').classList.remove('hidden');
    $('s4-progress-fill').style.width = '0%';
    $('s4-banner').className = 'banner';
    $('s4-banner').textContent = 'Running PIL Protocol + 14-Test Suite';
    try {
      const res = await rpc('/api/step4/pil_gate', {
        port: $('s4-port').value.trim(),
        build_sha: $('s4-sha').value.trim(),
      });
      if (!res.ok) { $('s4-banner').className = 'banner fail'; $('s4-banner').textContent = res.error; return; }
      const rep = res.report;
      $('s4-banner').className = `banner ${rep.passed ? 'pass' : 'fail'}`;
      $('s4-banner').textContent = `Protocol ${rep.protocol_passed ? 'OK' : 'FAIL'} · ${rep.cases_passed}/${rep.cases_total} PIL Benchmarks Passed (${((performance.now() - t0) / 1000).toFixed(2)}s)`;
      renderBenchTable('s4-table', rep);
      renderTimingMs(rep.timing);
      $('link-pill').textContent = `PIL Suite ${rep.cases_passed}/${rep.cases_total} (${rep.passed ? 'PASS' : 'CHECK'})`;
    } finally {
      btn.disabled = false;
    }
  };
  const poleInput = $('s4-motor-pole');
  function syncMotorPoleUI(val, syncTarget = false) {
    const armedPole = Number(val) >= 1;
    if (poleInput) poleInput.value = armedPole ? '1' : '0';
    $('s4-motor-pole-box')?.classList.toggle('armed-pole', armedPole);
    $('s4-pole-left')?.classList.toggle('active', !armedPole);
    $('s4-pole-right')?.classList.toggle('active', armedPole);
    if ($('s4-pole-confirm')) {
      $('s4-pole-confirm').innerHTML = armedPole
        ? 'Props Off / Drone Tied Down confirmation: <code>px4_fmu-v6x_pilmotors</code> (<code>DITS_OUT_EN=1</code>) will immediately spin motors when DITS Arm or FrSky Ch8 is armed.'
        : 'No Publishing confirmation (Sim-Only · <code>px4_fmu-v6x_pil</code> or <code>DITS_OUT_EN=0</code>): motors will NOT spin.';
    }
    localStorage.setItem('dits_s4_motor_pole', armedPole ? '1' : '0');
    if (syncTarget && $('s4-build-target')) {
      const nextTarget = armedPole ? 'px4_fmu-v6x_pilmotors' : 'px4_fmu-v6x_pil';
      if ($('s4-build-target').value !== nextTarget) {
        $('s4-build-target').value = nextTarget;
        syncPx4ArtifactsUI(appState?.px4_artifacts, true);
        if (currentStep === 4) checkPx4Env(nextTarget);
      }
    }
  }
  if (poleInput) {
    const savedPole = localStorage.getItem('dits_s4_motor_pole');
    syncMotorPoleUI(savedPole === '1' ? 1 : 0, false);
    poleInput.oninput = () => syncMotorPoleUI(poleInput.value, true);
    poleInput.onchange = () => syncMotorPoleUI(poleInput.value, true);
  }
  $('s4-build-target')?.addEventListener('change', e => {
    if (e.target.value === 'px4_fmu-v6x_pilmotors') syncMotorPoleUI(1, false);
    else if (e.target.value === 'px4_fmu-v6x_pil') syncMotorPoleUI(0, false);
  });

  async function launchStage4PIL() {
    const mode = $('s4-mode').value;
    const cKey = $('s4-mission').value || 'M1';
    $('s4-note').textContent = `Connecting Live PIL (${mode}${mode === 'MISSION' ? ' · ' + cKey : ''}) over ${$('s4-port').value.trim()}...`;
    const res = await rpc('/api/step4/start_live', {
      port: $('s4-port').value.trim(),
      build_sha: $('s4-sha').value.trim(),
      mode,
      mission: cKey,
    });
    if (!res.ok) { $('s4-note').textContent = res.error; return; }
    pilActive = true;
    preferUlog4b = false;
    $('chk-ghost').checked = true;
    window.DITSScene.clearTrail();
    window.DITSCharts.resetHistory();
    $('s4-note').textContent = `Live PIL active (${res.mode}${mode === 'MISSION' ? ' · ' + cKey : ''} on ${res.port}) — Pixhawk (Solid) vs Python (Ghost).`;
    $('link-pill').textContent = `PIL Connected (${res.port} · ${res.mode})`;
    requestAnimationFrame(() => $('canvas-wrap').focus({preventScroll: true}));
  }
  $('s4-start-live').onclick = launchStage4PIL;
  $('s4-mode').onchange = e => { e.target.blur(); if (currentStep === 4 && pilActive) launchStage4PIL(); };
  $('s4-mission').onchange = e => { e.target.blur(); if (currentStep === 4 && pilActive && $('s4-mode').value === 'MISSION') launchStage4PIL(); };
  $('s4-arm').onclick = e => { e.target.blur(); sendWs({action: 'arm'}); };
  $('s4-pause').onclick = e => { e.target.blur(); sendWs({action: 'pause'}); };
  $('s4-disconnect').onclick = async () => {
    pilActive = false;
    await rpc('/api/step4/disconnect_pil', {});
    $('s4-note').textContent = 'Stopped PIL session cleanly.';
    $('link-pill').textContent = 'PIL Disconnected';
  };
  $('s4-apply-delay').onclick = async () => {
    const delayMs = parseFloat($('m-delay').textContent);
    const sec = Number.isFinite(delayMs) ? (delayMs / 1000.0) : 0.015;
    await rpc('/api/step4/apply_delay_proxy', {ctrl_delay_s: sec});
    $('s4-note').textContent = `Applied measured latency proxy (${(sec * 1000).toFixed(2)} ms = ${sec.toFixed(4)} s) → 1A Ctrl Delay.`;
  };

  $('s7-connect').onclick = async () => { const res = await rpc('/api/step7/connect_qgc', {connection: $('s7-uri').value}); $('s7-status').textContent = res.ok ? `Listening on ${res.connection}` : res.error; };
  $('s7-zero').onclick = () => rpc('/api/step7/zero_origin', {});

  // ---- Global E-Stop + Project Save/Load + Window-Level Keyboard / Xbox Polling ----
  function fireEstop() {
    sendWs({action: 'estop'});
    rpc('/api/estop', {reason: 'Operator Emergency Stop'}).catch(() => {});
  }
  $('btn-estop').onclick = fireEstop;
  let modalAction = 'save';
  $('btn-save-proj').onclick = () => { modalAction = 'save'; $('modal-title').textContent = 'Save .ditsproj Directory'; $('modal-save').showModal(); };
  $('btn-load-proj').onclick = () => { modalAction = 'load'; $('modal-title').textContent = 'Load .ditsproj Directory'; $('modal-save').showModal(); };
  $('modal-cancel').onclick = () => $('modal-save').close();
  $('modal-ok').onclick = async () => {
    const p = $('modal-path').value.trim();
    if (!p) return;
    $('modal-save').close();
    const res = await rpc(modalAction === 'save' ? '/api/project/save' : '/api/project/load', {path: p});
    if (res.ok && res.project) { appState.project = res.project; populateStep1(appState.project); }
    else if (!res.ok) alert(res.error);
  };

  const FLIGHT_CODES = new Set(['KeyW', 'KeyS', 'KeyA', 'KeyD', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight']);
  function isEditingText(el) {
    const tag = el && el.tagName ? el.tagName.toUpperCase() : '';
    return tag === 'TEXTAREA' || (tag === 'INPUT' && el.type !== 'checkbox' && el.type !== 'range');
  }
  function keyboardAxes() {
    const climbMax = parseFloat($('t-climb').value) || 1.41;
    const yawMaxRad = ((parseFloat($('t-yaw').value) || 31.8) * Math.PI) / 180;
    return [
      (keys.has('KeyW') ? 1 : 0) - (keys.has('KeyS') ? 1 : 0),
      (keys.has('KeyD') ? 1 : 0) - (keys.has('KeyA') ? 1 : 0),
      ((keys.has('ArrowDown') ? 1 : 0) - (keys.has('ArrowUp') ? 1 : 0)) * climbMax,
      ((keys.has('ArrowRight') ? 1 : 0) - (keys.has('ArrowLeft') ? 1 : 0)) * yawMaxRad,
    ];
  }
  function updateFocusHint() {
    const el = $('focus-hint');
    if (!el) return;
    const active = Array.from(keys).filter(c => FLIGHT_CODES.has(c)).map(c => c.replace('Key', '').replace('Arrow', ''));
    el.textContent = active.length ? `Active Keys: [${active.join(' + ')}]` : 'WASD (XY) · Arrows (Climb/Yaw) · Space (Arm) · R (Reset) · K/J/M (Mode)';
  }
  function selectMode2B(next) {
    keys.clear();
    $('sim-mode').value = next;
    $('sim-mode').blur();
    window.DITSCharts.resetHistory();
    window.DITSScene.clearTrail();
    sendWs({action: 'mode', mode: next, mission: $('sim-mission').value});
    sendWs({axes: [0, 0, 0, 0]});
    updateFocusHint();
  }
  $('canvas-wrap').addEventListener('pointerdown', () => {
    if (document.activeElement && document.activeElement !== $('canvas-wrap') && !isEditingText(document.activeElement)) {
      document.activeElement.blur();
    }
    $('canvas-wrap').focus({preventScroll: true});
  });

  // Capture-phase listeners modeled after DigitalTwin _pilot_page.py so <select>/sliders never steal keys
  window.addEventListener('keydown', e => {
    if (isEditingText(document.activeElement)) return;
    if (e.code === 'Space' && currentStep >= 5) { e.preventDefault(); e.stopPropagation(); fireEstop(); return; }
    if (currentStep !== 2 && currentStep !== 4) return;
    const activeModeEl = currentStep === 4 ? $('s4-mode') : $('sim-mode');
    if (FLIGHT_CODES.has(e.code) || e.code === 'Space' || e.code === 'KeyR' || (currentStep === 2 && (e.code === 'KeyK' || e.code === 'KeyJ' || e.code === 'KeyM'))) {
      e.preventDefault();
      e.stopPropagation();
      if (document.activeElement && document.activeElement !== $('canvas-wrap')) document.activeElement.blur();
    }
    if (e.code === 'Space') { if (!e.repeat) sendWs({action: 'arm'}); return; }
    if (e.code === 'KeyR') { if (!e.repeat) { keys.clear(); window.DITSCharts.resetHistory(); window.DITSScene.clearTrail(); sendWs({action: 'reset'}); updateFocusHint(); } return; }
    if (currentStep === 2 && e.code === 'KeyK') { if (!e.repeat) selectMode2B('KEYBOARD'); return; }
    if (currentStep === 2 && e.code === 'KeyJ') { if (!e.repeat) selectMode2B('JOYSTICK'); return; }
    if (currentStep === 2 && e.code === 'KeyM') { if (!e.repeat) selectMode2B('MISSION'); return; }
    if (FLIGHT_CODES.has(e.code) && activeModeEl.value === 'KEYBOARD') {
      keys.add(e.code);
      sendWs({axes: keyboardAxes()});
      updateFocusHint();
    }
  }, true);
  window.addEventListener('keyup', e => {
    const activeModeEl = currentStep === 4 ? $('s4-mode') : $('sim-mode');
    if (keys.delete(e.code)) {
      if ((currentStep === 2 || currentStep === 4) && activeModeEl.value === 'KEYBOARD') sendWs({axes: keyboardAxes()});
      updateFocusHint();
    }
  }, true);
  window.addEventListener('blur', () => { keys.clear(); updateFocusHint(); });

  let prevBtnA = false;
  setInterval(() => {
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    if (currentStep === 1 || currentStep === 11 || currentStep === 20 || currentStep === 3) return;
    const mode = (currentStep === 4 ? $('s4-mode').value : $('sim-mode').value);
    if (mode === 'JOYSTICK' && navigator.getGamepads) {
      const climbMax = parseFloat($('t-climb').value) || 1.41;
      const yawMaxRad = ((parseFloat($('t-yaw').value) || 31.8) * Math.PI) / 180;
      const pad = Array.from(navigator.getGamepads()).find(Boolean);
      let fwd = 0, rgt = 0, dwn = 0, yaw = 0;
      if (pad) {
        const dz = v => (Math.abs(v) < 0.08 ? 0 : v);
        fwd = -dz(pad.axes[1] || 0); rgt = dz(pad.axes[0] || 0);
        dwn = dz(pad.axes[3] || 0) * climbMax; yaw = dz(pad.axes[2] || 0) * yawMaxRad;
        const btnA = Boolean(pad.buttons[0] && pad.buttons[0].pressed);
        if (btnA && !prevBtnA) sendWs({action: 'arm'});
        prevBtnA = btnA;
      }
      sendWs({axes: [fwd, rgt, dwn, yaw]});
    } else if (mode === 'KEYBOARD') {
      sendWs({axes: keyboardAxes()});
    }
  }, 40);

  // ---- Draggable Left Sidebar Width + Responsive Chart Auto-Reflow ----
  (() => {
    const savedW = localStorage.getItem('dits_sidebar_w');
    if (savedW) document.documentElement.style.setProperty('--sidebar-w', `${savedW}px`);
    const bar = $('sidebar-resizer');
    let resizing = false;
    bar.addEventListener('mousedown', e => {
      e.preventDefault();
      resizing = true;
      bar.classList.add('active');
    });
    window.addEventListener('mousemove', e => {
      if (!resizing) return;
      const w = Math.max(240, Math.min(680, Math.round(e.clientX)));
      document.documentElement.style.setProperty('--sidebar-w', `${w}px`);
      localStorage.setItem('dits_sidebar_w', String(w));
      if (window.DITSScene) window.DITSScene.resize();
      if (currentStep === 20 && window.DITSCharts) window.DITSCharts.resizeOfflineGrid();
      if (currentStep === 42 && window.DITSCharts) window.DITSCharts.resizePx4Grid();
    });
    window.addEventListener('mouseup', () => {
      if (resizing) {
        resizing = false;
        bar.classList.remove('active');
        if (window.DITSScene) window.DITSScene.resize();
        if (currentStep === 20 && window.DITSCharts) window.DITSCharts.resizeOfflineGrid();
        if (currentStep === 42 && window.DITSCharts) window.DITSCharts.resizePx4Grid();
      }
    });
    if (window.ResizeObserver) {
      new ResizeObserver(() => {
        if (currentStep === 20 && window.DITSCharts) window.DITSCharts.resizeOfflineGrid();
        if (currentStep === 42 && window.DITSCharts) window.DITSCharts.resizePx4Grid();
        if (window.DITSScene) window.DITSScene.resize();
      }).observe($('viewport-area'));
    }
  })();

  // ---- Replay Timeline Scrubber (Stage 2B Mission & Stage 3 SITL) ----
  $('replay-play').onclick = e => { e.target.blur(); sendWs({action: 'pause'}); };
  $('replay-seek').addEventListener('pointerdown', () => { seekingScrubber = true; });
  $('replay-seek').addEventListener('input', () => {
    window.DITSScene.clearTrail();
    sendWs({action: 'seek', progress: parseFloat($('replay-seek').value) / 1000});
  });
  window.addEventListener('pointerup', () => { seekingScrubber = false; });

  async function boot() {
    appState = await (await fetch('/api/state')).json();
    populateStep1(appState.project);
    syncPx4ArtifactsUI(appState.px4_artifacts);
    if (poleInput) syncMotorPoleUI(poleInput.value, true);
    populatePortsUI(appState.ports, appState.default_telem2, appState.default_pixhawk_usb);
    const wbHtml = (appState.workbench_missions || []).map(m => `<option value="${m.id}">${m.id} · ${m.name}</option>`).join('');
    $('s2a-mission').innerHTML = wbHtml;
    $('sim-mission').innerHTML = wbHtml;
    const canonHtml = (appState.missions || []).map(m => `<option value="${m}">${m} (Canonical)</option>`).join('');
    $('s3-replay-case').innerHTML = wbHtml + canonHtml;
    $('s4-mission').innerHTML = wbHtml + canonHtml;

    const showDisconnected = reason => {
      $('link-pill').textContent = 'DISCONNECTED';
      $('disconnect-msg').textContent = reason || 'The Python backend server exited (Ctrl+C). Simulation stopped.';
      $('disconnect-overlay').classList.remove('hidden');
      try { window.close(); } catch (_) {}
    };
    $('btn-close-tab').onclick = () => { window.close(); };
    $('btn-retry-conn').onclick = () => location.reload();

    const proto = location.protocol === 'https:' ? 'wss' : 'ws';
    ws = new WebSocket(`${proto}://${location.host}/`);
    ws.onopen = () => { $('disconnect-overlay').classList.add('hidden'); $('link-pill').textContent = '100 Hz / 60 FPS · Connected'; setStep(1); };
    ws.onclose = () => showDisconnected('Connection closed — Python backend stopped cleanly (Ctrl+C). You can close this window or restart the app.');
    ws.onerror = () => showDisconnected('Backend WebSocket lost — Python backend exited or unreachable.');
    ws.onmessage = ev => {
      const msg = JSON.parse(ev.data);
      if (msg.action === 'server_shutdown') { showDisconnected(msg.message); return; }
      if (msg.rpc_id) {
        const entry = pendingRpc.get(msg.rpc_id);
        pendingRpc.delete(msg.rpc_id);
        if (entry) entry.resolve(msg.data);
        return;
      }
      if (msg.message) { $('s1-status').textContent = msg.message; return; }
      if (msg.fault) { $('link-pill').textContent = `FAULT: ${msg.fault}`; }
      if (msg.usb_log_progress) {
        const up = msg.usb_log_progress;
        const wrap = $('s4b-usb-progress');
        const fill = $('s4b-usb-progress-fill');
        const txt = $('s4b-usb-progress-text');
        const busy = up.status === 'downloading' || up.status === 'parsing';
        if (wrap && busy) wrap.classList.remove('hidden');
        if (fill && busy) fill.style.width = `${Math.max(0, Math.min(100, up.percent || 0))}%`;
        if (txt && busy) txt.textContent = up.status === 'parsing'
          ? `Parsing log #${up.log_id}...`
          : `Log #${up.log_id}: ${(up.received_bytes / 1024).toFixed(0)} / ${(up.total_bytes / 1024).toFixed(0)} KB (${Number(up.percent || 0).toFixed(0)}%) · ${up.retries || 0} retries`;
      }
      if (msg.suite_progress) {
        const sp = msg.suite_progress;
        const prefix = sp.stage === '2A' ? 's2a-gate' : (sp.stage === '3' ? 's3' : (sp.stage === '4' ? 's4' : null));
        if (prefix) {
          const progress = $(prefix + '-progress');
          const fill = $(prefix + '-progress-fill');
          const text = $(prefix + '-progress-text');
          if (progress) progress.classList.toggle('hidden', sp.status === 'idle');
          if (fill) fill.style.width = `${Math.max(0, Math.min(100, sp.percent || 0))}%`;
          if (text) text.textContent = `${sp.completed}/${sp.total} · ${sp.current} · ${sp.status}`;
        }
      }

      window.DITSScene.update(msg, $('chk-ghost').checked, parseFloat($('rng-ghost-alpha').value));

      if (currentStep >= 2 && currentStep !== 11 && currentStep !== 20) {
        window.DITSCharts.drawLiveCockpit(msg);
        const s = msg.solid.state;
        const modeTxt = msg.step === 3
          ? `SITL REPLAY (${msg.sitl_replay_label || 'IDLE'})`
          : (msg.step === 7 ? 'FLIGHT COMPARISON (6X RECORDED)' : (msg.step === 4 ? (msg.sitl_replay_label ? `PIL REPLAY (${msg.sitl_replay_label})` : `PIL ${msg.input_mode} (PIXHAWK 6X)`) : `${msg.input_mode} (LIVE PYTHON)`));
        $('hud-title').textContent = msg.step === 3 ? 'PYTHON GHOST vs C++ SOLID' : ((msg.step === 4 || msg.step === 7) ? 'PYTHON GHOST vs PIXHAWK 6X SOLID' : `LIVE PYTHON TELEMETRY (${msg.n_rotors}-ROTOR)`);
        $('hud-mode').textContent = modeTxt;
        $('hud-arm').textContent = msg.solid.cutoff ? 'BATTERY CUTOFF' : (msg.autoland_active ? 'AUTOLAND ENGAGED' : (msg.armed ? 'TRUE' : 'DISARMED'));
        $('hud-arm').style.color = msg.solid.cutoff ? '#ff5252' : (msg.autoland_active ? '#fbbf24' : (msg.armed ? '#4caf50' : '#ff9800'));
        $('hud-t').textContent = `${msg.time_s.toFixed(2)} s`;
        $('hud-t-armed').textContent = `${msg.armed_time_s.toFixed(2)} s (${(msg.armed_time_s / 60).toFixed(1)} min)`;
        $('hud-fps').textContent = `${window.DITSScene.getFps()} FPS / ${msg.phys_hz.toFixed(1)} Hz / ${msg.rtf.toFixed(2)}x`;
        $('hud-xyz').textContent = `${s[0].toFixed(2)}, ${s[1].toFixed(2)}, ${s[2].toFixed(2)}`;
        $('hud-vel').textContent = `${Math.hypot(s[6], s[7]).toFixed(2)} / ${s[8].toFixed(2)} m/s`;
        $('hud-ibatt').textContent = `${(msg.solid.i_batt || 0).toFixed(1)} A`;
        $('hud-batt').textContent = `${msg.solid.v_batt.toFixed(2)} V (${(msg.solid.soc || 0).toFixed(1)}%)`;
        $('hud-err').textContent = `${msg.metrics.peak_pos_sep_m.toExponential(1)} / ${msg.metrics.peak_vel_sep_mps.toExponential(1)} / ${msg.metrics.peak_thr_delta.toExponential(1)}`;

        if (msg.k_gains) {
          const kg = msg.k_gains;
          $('hud-gains').textContent =
            `R:[${kg.roll.map(v => v.toFixed(1)).join(',')}]\n` +
            `P:[${kg.pitch.map(v => v.toFixed(1)).join(',')}]\n` +
            `Y:[${kg.yaw.map(v => v.toFixed(2)).join(',')}]  A:[${kg.alt.map(v => v.toFixed(2)).join(',')}]\n` +
            `KP=${msg.kp_pos.toFixed(2)} KD=${msg.kd_pos.toFixed(2)}`;
        }
      }

      if (msg.tandem) {
        $('m7-pos').textContent = `${msg.tandem.pos_sep_m.toFixed(2)} m`;
        $('m7-att').textContent = `${msg.tandem.att_sep_deg.toFixed(1)} °`;
        $('m7-volt').textContent = `${msg.tandem.real_v.toFixed(2)} / ${msg.tandem.ghost_v.toFixed(2)} V`;
        $('m7-age').textContent = msg.tandem.age_s === null ? '—' : `${msg.tandem.age_s.toFixed(2)} s`;
      }
      $('btn-arm').textContent = msg.armed ? 'Disarm' : 'Arm';
      $('btn-pause').textContent = msg.paused ? 'Resume' : 'Pause';
      if ($('s4-arm')) $('s4-arm').textContent = msg.armed ? 'Disarm' : 'Arm';
      if ($('s4-pause')) $('s4-pause').textContent = msg.paused ? 'Resume' : 'Pause';
      const rp = msg.replay;
      const showScrubber = Boolean(rp && rp.active && (currentStep === 3 || currentStep === 4 || (currentStep === 2 && msg.input_mode === 'MISSION')));
      $('replay-scrubber').classList.toggle('hidden', !showScrubber);
      if (showScrubber) {
        if (!seekingScrubber) $('replay-seek').value = String(Math.round(rp.progress * 1000));
        $('replay-time').textContent = `${(rp.tick * 0.01).toFixed(2)} / ${(rp.total * 0.01).toFixed(2)} s (${rp.tick}/${rp.total})`;
        $('replay-play').textContent = msg.paused ? 'Play' : 'Pause';
      }
      $('btn-estop').classList.toggle('latched', Boolean(msg.safety && msg.safety.estop_latched));
      if (msg.timing) renderTimingMs(msg.timing);
    };
  }
  boot();
})();
