/* 1A vehicle specification form: grouped, labeled inputs with units. */
'use strict';

window.DITSSpecForm = (() => {
  // [key, label, unit, step]
  const SECTIONS = [
    {title: 'Airframe', open: true, fields: [
      ['mass_kg', 'Mass', 'kg', 0.01], ['ixx', 'Roll inertia Ixx', 'kg·m²', 0.001],
      ['iyy', 'Pitch inertia Iyy', 'kg·m²', 0.001], ['izz', 'Yaw inertia Izz', 'kg·m²', 0.001],
    ]},
    {title: 'Rotors', open: true, rotors: true},
    {title: 'Battery pack', fields: [
      ['batt_ns', 'Cells in series', 'S', 1], ['batt_mass', 'Pack mass', 'kg', 0.1],
      ['cell_v_max', 'Cell voltage, full', 'V', 0.01], ['cell_v_min', 'Cell voltage, empty', 'V', 0.01],
      ['batt_e_density', 'Energy density', 'Wh/kg', 1], ['batt_c_rate', 'Max discharge rate', 'C', 1],
      ['batt_eff', 'Discharge efficiency', '0–1', 0.01], ['cell_ir', 'Cell internal resistance', 'Ω', 0.0005],
    ], list: ['cell_ocv_vs_soc_poly', 'Cell open-circuit voltage [V] vs state of charge (0–1), polynomial coefficients, highest power first']},
    {title: 'Motor & ESC', fields: [
      ['motor_kv', 'Motor KV', 'rpm/V', 1], ['motor_eff', 'Motor efficiency', '0–1', 0.01],
      ['motor_i_max', 'Motor max current', 'A', 1], ['motor_i_idle', 'Motor idle current', 'A', 0.1],
      ['esc_eff', 'ESC efficiency', '0–1', 0.01], ['esc_i_max', 'ESC max input current', 'A', 1],
      ['esc_phase_i_max', 'ESC max phase current', 'A', 1], ['esc_throttle_cutoff', 'ESC throttle cutoff', '0–1', 0.01],
      ['mixer_throttle_min', 'Mixer idle throttle', '0–1', 0.01],
    ]},
    {title: 'Propeller', fields: [
      ['rotor_d', 'Diameter', 'm', 0.001], ['rotor_pitch', 'Pitch', 'm', 0.001],
      ['nb', 'Blades', '', 1], ['blade_mass', 'Blade mass', 'kg', 0.001],
      ['rotor_ar', 'Blade aspect ratio', '', 0.1], ['rotor_cla', 'Lift slope', '1/rad', 0.01],
      ['rotor_cd0', 'Profile drag Cd0', '', 0.001], ['rotor_k', 'Induced power factor', '', 0.01],
      ['bemt_iters', 'BEMT iterations', '', 1], ['mu_max', 'Max advance ratio', '', 0.01],
      ['lambda_climb_max', 'Max climb inflow', '', 0.01],
    ]},
    {title: 'Flight model & limits', fields: [
      ['lift_to_drag', 'Lift-to-drag at ref. speed', '', 0.1], ['drag_ref_speed', 'Drag reference speed', 'm/s', 0.1],
      ['pilot_xy_speed', 'Pilot horizontal speed', 'm/s', 0.1], ['tilt_max_deg', 'Max tilt', '°', 1],
      ['low_rpm', 'Low-RPM threshold', 'rpm', 10], ['tau_slide', 'Ground slide time constant', 's', 0.01],
      ['rho', 'Air density', 'kg/m³', 0.001], ['g', 'Gravity', 'm/s²', 0.01],
      ['dt', 'Time step', 's', 0.001], ['m_tip_max', 'Max tip Mach', '', 0.01], ['a_sound', 'Speed of sound', 'm/s', 1],
    ]},
    {title: 'Controller design targets', fields: [
      ['alpha_roll', 'α roll', '0–1', 0.05], ['alpha_pitch', 'α pitch', '0–1', 0.05],
      ['alpha_yaw', 'α yaw', '0–1', 0.05], ['alpha_alt', 'α altitude', '0–1', 0.05],
      ['ctrl_delay_s', 'Control delay', 's', 0.001], ['vib_freq_hz', 'Vibration frequency', 'Hz', 1],
      ['vib_gyro_amp', 'Vibration gyro amplitude', 'rad/s', 0.01], ['disk_margin_min', 'Min disk margin', '', 0.05],
      ['drp_max_db', 'Max disk-region peak', 'dB', 0.1], ['damping_min', 'Min damping ratio', '', 0.05],
      ['damping_max', 'Max damping ratio', '', 0.05], ['thr_env_max', 'Throttle envelope', '0–1', 0.01],
      ['batt_i_env_frac', 'Battery current envelope', '0–1', 0.01], ['tilt_env_frac', 'Tilt envelope', '0–1', 0.01],
      ['pos_step_ref_m', 'Position step reference', 'm', 0.1], ['zeta_pos_min', 'Min position damping', '', 0.05],
    ]},
  ];

  let root = null, rotorBody = null;
  const inputs = {};

  function numberField(key, label, unit, step) {
    const wrap = document.createElement('label');
    wrap.className = 'spec-field';
    const name = document.createElement('span');
    name.textContent = label;
    if (unit) { const u = document.createElement('em'); u.textContent = unit; name.append(' ', u); }
    const input = document.createElement('input');
    input.type = 'number'; input.step = String(step); input.dataset.key = key;
    inputs[key] = input;
    wrap.append(name, input);
    return wrap;
  }

  function rotorRow(index, pos, spin, esc) {
    const tr = document.createElement('tr');
    tr.innerHTML = `<td class="rotor-id">${index + 1}</td>
      <td><input type="number" step="0.001" class="r-x"></td>
      <td><input type="number" step="0.001" class="r-y"></td>
      <td><select class="r-spin"><option value="1">CCW</option><option value="-1">CW</option></select></td>
      <td><input type="number" step="0.01" min="0.05" max="1" class="r-esc"></td>`;
    tr.querySelector('.r-x').value = pos[0];
    tr.querySelector('.r-y').value = pos[1];
    tr.querySelector('.r-spin').value = String(spin);
    tr.querySelector('.r-esc').value = esc;
    return tr;
  }

  function rotorSection(body) {
    const table = document.createElement('table');
    table.className = 'rotor-table';
    table.innerHTML = '<thead><tr><th>#</th><th>x fwd [m]</th><th>y right [m]</th><th>Spin</th><th>ESC scale</th></tr></thead>';
    rotorBody = document.createElement('tbody');
    table.append(rotorBody);
    const buttons = document.createElement('div');
    buttons.className = 'row';
    const add = document.createElement('button'); add.className = 'btn-sec'; add.textContent = 'Add rotor';
    const del = document.createElement('button'); del.className = 'btn-sec'; del.textContent = 'Remove last';
    add.onclick = () => rotorBody.append(rotorRow(rotorBody.children.length, [0, 0], 1, 1));
    del.onclick = () => { if (rotorBody.children.length > 3) rotorBody.lastElementChild.remove(); };
    buttons.append(add, del);
    const note = document.createElement('p');
    note.className = 'note';
    note.textContent = 'Position is body frame (x forward, y right) from the center of gravity. Spin is viewed from above. ESC scale 0.8 means that ESC responds like 80% of the commanded throttle; the strongest ESC is always 1.0 (values are normalized on apply).';
    body.append(note, table, buttons);
  }

  function build(container) {
    root = container;
    root.textContent = '';
    const name = numberField('name', 'Vehicle name', '', 1);
    name.querySelector('input').type = 'text';
    root.append(name);
    SECTIONS.forEach(sec => {
      const details = document.createElement('details');
      details.className = 'spec-section';
      details.open = Boolean(sec.open);
      const summary = document.createElement('summary');
      summary.textContent = sec.title;
      const body = document.createElement('div');
      body.className = 'spec-body';
      if (sec.rotors) rotorSection(body);
      if (sec.fields) {
        const grid = document.createElement('div');
        grid.className = 'spec-grid';
        sec.fields.forEach(f => grid.append(numberField(...f)));
        body.append(grid);
      }
      if (sec.list) {
        const wrap = document.createElement('label');
        wrap.className = 'spec-field';
        wrap.textContent = sec.list[1];
        const input = document.createElement('input');
        input.type = 'text'; input.dataset.key = sec.list[0];
        inputs[sec.list[0]] = input;
        wrap.append(input);
        body.append(wrap);
      }
      details.append(summary, body);
      root.append(details);
    });
  }

  function fill(spec) {
    Object.entries(inputs).forEach(([key, input]) => {
      const value = spec[key];
      input.value = Array.isArray(value) ? value.join(', ') : (value ?? '');
    });
    rotorBody.textContent = '';
    spec.rotor_pos.forEach((pos, i) => {
      rotorBody.append(rotorRow(i, pos, spec.rotor_rot[i], (spec.esc_throttle_scale || [])[i] ?? 1));
    });
  }

  // Values the form does not show (airframe type, wings, hidden BEMT calibration) are kept from base.
  function read(base) {
    const spec = Object.assign({}, base);
    Object.entries(inputs).forEach(([key, input]) => {
      if (key === 'name') { spec.name = input.value.trim() || base.name; return; }
      if (key === 'cell_ocv_vs_soc_poly') {
        const coeffs = input.value.split(/[,\s]+/).filter(Boolean).map(Number);
        if (coeffs.length < 2 || coeffs.some(v => !Number.isFinite(v))) throw new Error('OCV polynomial needs at least two numeric coefficients');
        spec[key] = coeffs;
        return;
      }
      const value = parseFloat(input.value);
      if (!Number.isFinite(value)) throw new Error(`"${key}" needs a number`);
      spec[key] = value;
    });
    const rows = [...rotorBody.children];
    spec.rotor_pos = rows.map(r => [parseFloat(r.querySelector('.r-x').value), parseFloat(r.querySelector('.r-y').value)]);
    spec.rotor_rot = rows.map(r => Number(r.querySelector('.r-spin').value));
    spec.esc_throttle_scale = rows.map(r => parseFloat(r.querySelector('.r-esc').value));
    if ([...spec.rotor_pos.flat(), ...spec.esc_throttle_scale].some(v => !Number.isFinite(v))) throw new Error('Rotor table needs numeric values');
    const top = Math.max(...spec.esc_throttle_scale);
    spec.esc_throttle_scale = spec.esc_throttle_scale.map(v => v / top);
    return spec;
  }

  return {build, fill, read};
})();
