/* Stage 1B High-DPI Curves & Stability Margins, Stage 2A 6-Plot Grid, Stage 2B/3 Cockpit */
'use strict';

window.DITSCharts = (() => {
  const AX_COLS = {roll: '#38bdf8', pitch: '#34d399', yaw: '#fbbf24', alt: '#f472b6'};
  const marginHover = {};
  const marginResizeObservers = new WeakMap();
  const sensitivityResizeObservers = new WeakMap();
  const fontScale = () => Number(document.documentElement.style.getPropertyValue('--font-scale')) || 1;
  const scaledFont = font => font.replace(/([\d.]+)px/, (_, size) => `${Number(size) * fontScale()}px`);

  function drawCrosshair(ctx, hp, padL, padR, padT, padB, pw, ph, labelText) {
    if (!hp || hp.x < padL || hp.x > padL + pw || hp.y < padT || hp.y > padT + ph) return;
    ctx.save();
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.55)';
    ctx.lineWidth = 1;
    ctx.setLineDash([3, 3]);
    ctx.beginPath();
    ctx.moveTo(hp.x, padT); ctx.lineTo(hp.x, padT + ph);
    ctx.moveTo(padL, hp.y); ctx.lineTo(padL + pw, hp.y);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.font = scaledFont('10px monospace');
    const tw = ctx.measureText(labelText).width + 10;
    const th = 16;
    const bx = Math.min(padL + pw - tw - 2, Math.max(padL + 2, hp.x + 8));
    const by = Math.max(padT + 2, hp.y - th - 6);
    ctx.fillStyle = 'rgba(12, 21, 34, 0.92)';
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 1;
    ctx.fillRect(bx, by, tw, th);
    ctx.strokeRect(bx, by, tw, th);
    ctx.fillStyle = '#e2e8f0';
    ctx.fillText(labelText, bx + 5, by + 11.5);
    ctx.restore();
  }

  function bindMarginHover(canvasId) {
    const c = document.getElementById(canvasId);
    if (!c || c._marginHoverBound) return;
    c._marginHoverBound = true;
    c.style.cursor = 'crosshair';
    c.addEventListener('mousemove', e => {
      const r = c.getBoundingClientRect();
      marginHover[canvasId] = {x: e.clientX - r.left, y: e.clientY - r.top};
      drawMarginPlots();
    });
    c.addEventListener('mouseleave', () => {
      delete marginHover[canvasId];
      drawMarginPlots();
    });
    if (window.ResizeObserver && !marginResizeObservers.has(c)) {
      const observer = new ResizeObserver(() => drawMarginPlots());
      observer.observe(c);
      marginResizeObservers.set(c, observer);
    }
  }

  function syncDprCanvas(canvas) {
    const rect = canvas.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 3);
    const W = Math.max(220, Math.floor(rect.width || canvas.clientWidth || 360));
    const H = Math.max(180, Math.floor(rect.height || canvas.clientHeight || 240));
    if (canvas.width !== Math.floor(W * dpr) || canvas.height !== Math.floor(H * dpr)) {
      canvas.width = Math.floor(W * dpr);
      canvas.height = Math.floor(H * dpr);
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return {ctx, W, H};
  }

  // ---- 1. Screen 1B Interactive High-DPI Curve Canvas (fixed Y-lims + X/Y grids + optional pts2) ----
  function mountCurveEditor(canvas, opts) {
    let model = opts;
    let pts = (opts.pts || []).map(p => [p[0], p[1]]);
    let pts2 = (opts.pts2 || []).map(p => [p[0], p[1]]);
    let activeSeries = 0, dragIdx = -1;
    let hoverPos = null;

    function bounds() {
      const xs = [...model.x, ...pts.map(p => p[0]), ...pts2.map(p => p[0])];
      let xmin = (typeof model.xMin === 'number') ? model.xMin : Math.min(...xs);
      let xmax = (typeof model.xMax === 'number') ? model.xMax : Math.max(...xs);
      if (xmax <= xmin) xmax = xmin + 1;
      let ymin, ymax;
      if (typeof model.yMin === 'number' && typeof model.yMax === 'number') {
        ymin = model.yMin;
        ymax = model.yMax;
      } else {
        const ys = [...model.y, ...(model.y2 || []), ...pts.map(p => p[1]), ...pts2.map(p => p[1])];
        ymin = Math.max(0, Math.min(...ys) * 0.9);
        ymax = Math.max(...ys) * 1.15;
      }
      if (ymax <= ymin) ymax = ymin + 1;
      return {xmin, xmax, ymin, ymax};
    }

    function solveLeastSquares2(points) {
      if (points.length < 3) return null;
      const A = [[0, 0, 0], [0, 0, 0], [0, 0, 0]], B = [0, 0, 0];
      for (const [x, y] of points) {
        const phi = [x * x, x, 1];
        for (let r = 0; r < 3; r++) {
          B[r] += phi[r] * y;
          for (let c = 0; c < 3; c++) A[r][c] += phi[r] * phi[c];
        }
      }
      const M = A.map((row, i) => [...row, B[i]]);
      for (let i = 0; i < 3; i++) {
        let piv = i;
        for (let r = i + 1; r < 3; r++) if (Math.abs(M[r][i]) > Math.abs(M[piv][i])) piv = r;
        [M[i], M[piv]] = [M[piv], M[i]];
        if (Math.abs(M[i][i]) < 1e-18) return null;
        for (let r = i + 1; r < 3; r++) {
          const f = M[r][i] / M[i][i];
          for (let c = i; c < 4; c++) M[r][c] -= f * M[i][c];
        }
      }
      const c = [0, 0, 0];
      for (let i = 2; i >= 0; i--) {
        let s = M[i][3];
        for (let j = i + 1; j < 3; j++) s -= M[i][j] * c[j];
        c[i] = s / M[i][i];
      }
      return x => c[0] * x * x + c[1] * x + c[2];
    }

    function draw() {
      const {ctx, W, H} = syncDprCanvas(canvas);
      canvas.style.cursor = 'crosshair';
      const padL = 48, padR = 12, padT = model.legend2 ? 40 : 26, padB = 34;
      const pw = W - padL - padR, ph = H - padT - padB;
      const b = bounds();
      const tx = x => padL + ((x - b.xmin) / (b.xmax - b.xmin)) * pw;
      const ty = y => padT + ph - ((y - b.ymin) / (b.ymax - b.ymin)) * ph;

      ctx.fillStyle = '#0c1522'; ctx.fillRect(0, 0, W, H);
      ctx.strokeStyle = '#1e324a'; ctx.lineWidth = 1;
      for (let g = 0; g <= 4; g++) {
        const y = padT + (ph * g) / 4;
        ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(W - padR, y); ctx.stroke();
        const val = b.ymax - ((b.ymax - b.ymin) * g) / 4;
        ctx.fillStyle = '#8fa8c2'; ctx.font = scaledFont('9.5px monospace');
        ctx.fillText(Math.abs(val) >= 100 ? val.toFixed(0) : (Math.abs(val) >= 10 ? val.toFixed(1) : val.toFixed(2)), 4, y + 3);

        const x = padL + (pw * g) / 4;
        ctx.beginPath(); ctx.moveTo(x, padT); ctx.lineTo(x, padT + ph); ctx.stroke();
        const xval = b.xmin + ((b.xmax - b.xmin) * g) / 4;
        const xStr = Math.abs(xval) >= 100 ? xval.toFixed(0) : (Math.abs(xval) >= 10 ? xval.toFixed(1) : xval.toFixed(2));
        ctx.fillText(xStr, Math.min(W - padR - 22, Math.max(padL - 8, x - 10)), padT + ph + 11);
      }
      ctx.strokeStyle = '#334c6b'; ctx.strokeRect(padL, padT, pw, ph);
      ctx.fillStyle = '#dbeafe'; ctx.font = scaledFont('bold 11px sans-serif');
      ctx.fillText(model.title, padL, 14, pw);
      if (model.legend2) {
        ctx.font = scaledFont('10px sans-serif');
        ctx.fillStyle = '#38bdf8'; ctx.fillText(`━━ ${model.legend2[0]}`, padL, 29);
        ctx.fillStyle = '#fb923c'; ctx.fillText(`┅┅ ${model.legend2[1]}`, padL + 115, 29);
      }
      ctx.fillStyle = '#9fb4cb'; ctx.font = scaledFont('10px sans-serif');
      ctx.fillText(model.xLabel, padL + pw * 0.36, H - 5);

      ctx.strokeStyle = '#38bdf8'; ctx.lineWidth = 2.0;
      ctx.beginPath();
      model.x.forEach((xv, i) => {
        const px = tx(xv), py = ty(model.y[i]);
        if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      });
      ctx.stroke();

      if (model.y2 && model.y2.length === model.x.length) {
        ctx.strokeStyle = '#fb923c'; ctx.lineWidth = 1.9; ctx.setLineDash([5, 3]);
        ctx.beginPath();
        model.x.forEach((xv, i) => {
          const px = tx(xv), py = ty(model.y2[i]);
          if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        });
        ctx.stroke(); ctx.setLineDash([]);
      }

      if (model.order === 2) {
        const fn = solveLeastSquares2(pts);
        if (fn) {
          ctx.strokeStyle = '#a3e635'; ctx.lineWidth = 1.3; ctx.setLineDash([3, 3]);
          ctx.beginPath();
          for (let i = 0; i <= 32; i++) {
            const xv = b.xmin + ((b.xmax - b.xmin) * i) / 32;
            const px = tx(xv), py = ty(fn(xv));
            if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
          }
          ctx.stroke(); ctx.setLineDash([]);
        }
      }

      if (model.editable !== false) {
        pts.forEach((p, idx) => {
          const px = tx(p[0]), py = ty(p[1]);
          ctx.fillStyle = (activeSeries === 1 && idx === dragIdx) ? '#fde047' : '#ffffff';
          ctx.strokeStyle = '#0ea5e9'; ctx.lineWidth = 1.8;
          ctx.beginPath(); ctx.arc(px, py, 4.8, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        });

        pts2.forEach((p, idx) => {
          const px = tx(p[0]), py = ty(p[1]);
          ctx.fillStyle = (activeSeries === 2 && idx === dragIdx) ? '#fde047' : '#fb923c';
          ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.2;
          ctx.beginPath();
          ctx.moveTo(px, py - 5); ctx.lineTo(px + 5, py); ctx.lineTo(px, py + 5); ctx.lineTo(px - 5, py);
          ctx.closePath(); ctx.fill(); ctx.stroke();
        });
      }
      if (hoverPos && hoverPos.x >= padL && hoverPos.x <= padL + pw && hoverPos.y >= padT && hoverPos.y <= padT + ph) {
        const xv = b.xmin + ((hoverPos.x - padL) / pw) * (b.xmax - b.xmin);
        const yv = b.ymin + ((padT + ph - hoverPos.y) / ph) * (b.ymax - b.ymin);
        const fmt = v => Math.abs(v) >= 100 ? v.toFixed(0) : (Math.abs(v) >= 10 ? v.toFixed(1) : v.toFixed(2));
        drawCrosshair(ctx, hoverPos, padL, padR, padT, padB, pw, ph, `x=${fmt(xv)} | y=${fmt(yv)}`);
      }
    }

    function canvasPos(e) {
      const rect = canvas.getBoundingClientRect();
      return {x: e.clientX - rect.left, y: e.clientY - rect.top, W: rect.width, H: rect.height};
    }
    canvas.onmousedown = e => {
      if (model.editable === false) return;
      const {x, y, W, H} = canvasPos(e);
      const padL = 48, padR = 12, padT = model.legend2 ? 40 : 26, padB = 34;
      const pw = W - padL - padR, ph = H - padT - padB;
      const b = bounds();
      let bestS = 0, bestI = -1, bestD = 18;
      pts.forEach((p, idx) => {
        const px = padL + ((p[0] - b.xmin) / (b.xmax - b.xmin)) * pw;
        const py = padT + ph - ((p[1] - b.ymin) / (b.ymax - b.ymin)) * ph;
        const d = Math.hypot(x - px, y - py);
        if (d < bestD) { bestD = d; bestS = 1; bestI = idx; }
      });
      pts2.forEach((p, idx) => {
        const px = padL + ((p[0] - b.xmin) / (b.xmax - b.xmin)) * pw;
        const py = padT + ph - ((p[1] - b.ymin) / (b.ymax - b.ymin)) * ph;
        const d = Math.hypot(x - px, y - py);
        if (d < bestD) { bestD = d; bestS = 2; bestI = idx; }
      });
      activeSeries = bestS; dragIdx = bestI;
    };
    canvas.addEventListener('mousemove', e => {
      hoverPos = canvasPos(e);
      if (dragIdx < 0) draw();
    });
    canvas.addEventListener('mouseleave', () => {
      hoverPos = null;
      draw();
    });
    window.addEventListener('mousemove', e => {
      if (dragIdx < 0) return;
      const pos = canvasPos(e);
      hoverPos = pos;
      const {y, H} = pos;
      const padT = model.legend2 ? 40 : 26, padB = 34, ph = H - padT - padB;
      const b = bounds();
      const ny = b.ymin + ((padT + ph - Math.max(padT, Math.min(padT + ph, y))) / ph) * (b.ymax - b.ymin);
      if (activeSeries === 1) pts[dragIdx][1] = ny;
      else if (activeSeries === 2) pts2[dragIdx][1] = ny;
      draw();
    });
    window.addEventListener('mouseup', () => {
      if (dragIdx >= 0) {
        const sUsed = activeSeries;
        dragIdx = -1; activeSeries = 0;
        draw();
        if (sUsed === 1 && model.onChange) model.onChange(pts);
        else if (sUsed === 2 && model.onChange2) model.onChange2(pts2);
      }
    });

    const ro = new ResizeObserver(() => draw());
    ro.observe(canvas);
    draw();
    return {
      update: nextModel => {
        model = Object.assign({}, model, nextModel);
        pts = (model.pts || []).map(p => [p[0], p[1]]);
        pts2 = (model.pts2 || []).map(p => [p[0], p[1]]);
        draw();
      },
      redraw: draw,
    };
  }

  // ---- 1B Bottom Row: Bode |L| + Crossover, Sensitivity |S|/|T|, and Closed-Loop Eigenvalues ----
  let lastMargins = null;
  function drawMarginPlots(polesId = 'mb-poles', bodeMagId = 'mb-bode-mag', phaseId = 'mb-bode-phase', sensId = 'mb-sens', margins) {
    if (margins) lastMargins = margins;
    if (!lastMargins || !lastMargins.w_rad_s) return;
    const m = lastMargins;
    const w = m.w_rad_s;
    const logMin = Math.log10(w[0]), logMax = Math.log10(w[w.length - 1]);
    const axesOrder = ['roll', 'pitch', 'yaw', 'alt'];

    function drawLogMag(canvasId, title, yMin, yMax, fnSeries, hLines, vLines, legendExtras = [], yUnit = 'dB', bandKind = null) {
      const c = document.getElementById(canvasId);
      if (!c) return;
      bindMarginHover(canvasId);
      const {ctx, W, H} = syncDprCanvas(c);
      const padL = 44 * Math.max(1, fontScale()), padR = 12, padT = 40 * Math.max(1, fontScale()), padB = 36 * Math.max(1, fontScale());
      const pw = W - padL - padR, ph = H - padT - padB;
      const tx = wv => padL + ((Math.log10(wv) - logMin) / (logMax - logMin)) * pw;
      const ty = db => padT + ph - ((Math.max(yMin, Math.min(yMax, db)) - yMin) / (yMax - yMin)) * ph;

      ctx.fillStyle = '#0c1522'; ctx.fillRect(0, 0, W, H);
      if (bandKind) {
        axesOrder.forEach(ax => {
          const d = m.axes[ax];
          const values = bandKind === 'gain' ? d.L_db : d.L_deg;
          const margin = Number(bandKind === 'gain' ? d.dgm_db : d.dpm_deg);
          if (!d.poles_re?.length || !d.poles_re.every(v => Number.isFinite(v) && v < 0) ||
              !Number.isFinite(margin) || margin <= 0 || !values || values.length !== w.length ||
              !values.every(Number.isFinite)) return;
          ctx.fillStyle = `${AX_COLS[ax]}33`;
          ctx.beginPath();
          values.forEach((v, i) => {
            if (i === 0) ctx.moveTo(tx(w[i]), ty(v + margin));
            else ctx.lineTo(tx(w[i]), ty(v + margin));
          });
          for (let i = values.length - 1; i >= 0; i--) ctx.lineTo(tx(w[i]), ty(values[i] - margin));
          ctx.closePath();
          ctx.fill();
        });
      }
      ctx.strokeStyle = '#1f334a'; ctx.lineWidth = 1;
      for (let g = 0; g <= 4; g++) {
        const y = padT + (ph * g) / 4;
        ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(W - padR, y); ctx.stroke();
        const db = yMax - ((yMax - yMin) * g) / 4;
        ctx.fillStyle = '#8fa8c2'; ctx.font = scaledFont('9.5px monospace');
        ctx.fillText(`${db.toFixed(0)}${yUnit === 'dB' ? '' : '°'}`, 4, y + 3);
      }
      [0.1, 1, 10, 100].forEach(wk => {
        if (wk >= w[0] && wk <= w[w.length - 1]) {
          const x = tx(wk);
          ctx.beginPath(); ctx.moveTo(x, padT); ctx.lineTo(x, padT + ph); ctx.stroke();
          ctx.fillStyle = '#8fa8c2'; ctx.fillText(`${wk}`, x - 6, padT + ph + 12 * fontScale());
        }
      });
      ctx.strokeStyle = '#334c6b'; ctx.strokeRect(padL, padT, pw, ph);
      // Separated 2-row header above the plot frame (Title row + Legend row, zero curve overlap)
      ctx.fillStyle = '#dbeafe'; ctx.font = scaledFont('bold 11px sans-serif');
      ctx.fillText(title, padL, 14 * fontScale());
      let lx = padL;
      [['roll', 'R'], ['pitch', 'P'], ['yaw', 'Y'], ['alt', 'A']].forEach(([ax, lbl]) => {
        ctx.fillStyle = AX_COLS[ax]; ctx.font = scaledFont('bold 10px sans-serif');
        ctx.fillText(`━ ${lbl}`, lx, 30 * fontScale());
        lx += 30 * fontScale();
      });
      legendExtras.forEach(([col, lbl]) => {
        ctx.fillStyle = col; ctx.font = scaledFont('10px sans-serif');
        ctx.fillText(lbl, lx, 30 * fontScale());
        lx += Math.max(58, lbl.length * 6.5 + 8) * fontScale();
      });
      ctx.fillStyle = '#8fa8c2'; ctx.font = scaledFont('10px sans-serif');
      ctx.fillText('ω (rad/s)', padL + pw * 0.35, H - 3);

      hLines.forEach(([val, col, lbl]) => {
        const y = ty(val);
        ctx.strokeStyle = col; ctx.setLineDash([4, 3]);
        ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(W - padR, y); ctx.stroke();
        ctx.setLineDash([]); ctx.fillStyle = col; ctx.font = scaledFont('9.5px monospace'); ctx.fillText(lbl, padL + 4, y - 3);
      });
      vLines.forEach(([wv, col, lbl], idx) => {
        if (wv >= w[0] && wv <= w[w.length - 1]) {
          const x = tx(wv);
          ctx.strokeStyle = col; ctx.setLineDash([4, 3]);
          ctx.beginPath(); ctx.moveTo(x, padT); ctx.lineTo(x, padT + ph); ctx.stroke();
          ctx.setLineDash([]); ctx.fillStyle = col; ctx.font = scaledFont('9px monospace');
          ctx.fillText(lbl, Math.min(W - padR - 48 * fontScale(), x + 3), padT + (13 + idx * 11) * fontScale());
        }
      });

      fnSeries(ctx, tx, ty, W, H, padL, padT, pw, ph);
      const hp = marginHover[canvasId];
      if (hp && hp.x >= padL && hp.x <= padL + pw && hp.y >= padT && hp.y <= padT + ph) {
        const wv = Math.pow(10, logMin + ((hp.x - padL) / pw) * (logMax - logMin));
        const yv = yMax - ((hp.y - padT) / ph) * (yMax - yMin);
        drawCrosshair(ctx, hp, padL, padR, padT, padB, pw, ph, `ω=${wv.toFixed(2)} rad/s | ${yv.toFixed(1)} ${yUnit}`);
      }
    }

    const crossoverLines = axesOrder
      .filter(ax => m.axes[ax].wc_rps >= w[0] && m.axes[ax].wc_rps <= w[w.length - 1])
      .map(ax => [m.axes[ax].wc_rps, AX_COLS[ax], `${ax.slice(0, 1).toUpperCase()} ωc`]);
    drawLogMag(bodeMagId, 'Open-loop |L| [dB]', -40, 40, (ctx, tx, ty, W, H, padL, padT, pw, ph) => {
      axesOrder.forEach(ax => {
        const d = m.axes[ax];
        ctx.strokeStyle = AX_COLS[ax]; ctx.lineWidth = 1.8; ctx.beginPath();
        d.L_db.forEach((val, i) => { const px = tx(w[i]), py = ty(val); if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py); });
        ctx.stroke();
        if (d.wc_rps >= w[0] && d.wc_rps <= w[w.length - 1]) {
          ctx.fillStyle = AX_COLS[ax]; ctx.beginPath(); ctx.arc(tx(d.wc_rps), ty(0), 4, 0, Math.PI * 2); ctx.fill();
        }
      });
    }, [[0, '#ef4444', '0 dB']], crossoverLines, [], 'dB', 'gain');

    const phaseValues = axesOrder.flatMap(ax => m.axes[ax].L_deg);
    const phaseMin = Math.floor((Math.min(...phaseValues) - 10) / 30) * 30;
    const phaseMax = Math.ceil((Math.max(...phaseValues) + 10) / 30) * 30;
    drawLogMag(phaseId, 'Open-loop phase ∠L [deg]', phaseMin, phaseMax, (ctx, tx, ty) => {
      axesOrder.forEach(ax => {
        const d = m.axes[ax];
        ctx.strokeStyle = AX_COLS[ax]; ctx.lineWidth = 1.8; ctx.beginPath();
        d.L_deg.forEach((val, i) => {
          const px = tx(w[i]), py = ty(val);
          if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        });
        ctx.stroke();
        if (d.wc_rps >= w[0] && d.wc_rps <= w[w.length - 1]) {
          const wcLog = Math.log(d.wc_rps);
          const phaseAtWc = d.L_deg.find((_, i) => Math.log(w[i]) >= wcLog);
          const crossIndex = d.L_deg.findIndex((_, i) => Math.log(w[i]) >= wcLog);
          const phaseBefore = d.L_deg[Math.max(0, crossIndex - 1)];
          const wBefore = Math.log(w[Math.max(0, crossIndex - 1)]);
          const wAfter = Math.log(w[Math.min(w.length - 1, crossIndex)]);
          const phaseAtCross = phaseAtWc === undefined || wAfter === wBefore
            ? phaseBefore
            : phaseBefore + ((wcLog - wBefore) / (wAfter - wBefore)) * (phaseAtWc - phaseBefore);
          ctx.fillStyle = AX_COLS[ax]; ctx.beginPath(); ctx.arc(tx(d.wc_rps), ty(phaseAtCross), 3.5, 0, Math.PI * 2); ctx.fill();
        }
      });
    }, [[-180, '#ef4444', '-180°']], crossoverLines, [], 'deg', 'phase');

    drawLogMag(sensId, 'Sensitivity |S|, |T| [dB]', -35, 10, (ctx, tx, ty) => {
      axesOrder.forEach(ax => {
        const d = m.axes[ax];
        ctx.strokeStyle = AX_COLS[ax]; ctx.lineWidth = 1.7; ctx.beginPath();
        d.S_db.forEach((val, i) => { const px = tx(w[i]), py = ty(val); if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py); });
        ctx.stroke();
        ctx.setLineDash([4, 3]); ctx.beginPath();
        d.T_db.forEach((val, i) => { const px = tx(w[i]), py = ty(val); if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py); });
        ctx.stroke(); ctx.setLineDash([]);
      });
    }, [[-3, '#94a3b8', '-3 dB'], [Number(m.drp_max_db), '#f87171', `DRP ${Number(m.drp_max_db).toFixed(1)}`]], [[m.vib_freq_rps, '#f59e0b', 'Vib']]);

    // Closed-Loop Eigenvalues Plot WITH separated legend row above plot box
    const pc = document.getElementById(polesId);
    if (pc) {
      bindMarginHover(polesId);
      const {ctx, W, H} = syncDprCanvas(pc);
      const padL = 44 * Math.max(1, fontScale()), padR = 12, padT = 52 * Math.max(1, fontScale()), padB = 26 * Math.max(1, fontScale());
      const pw = W - padL - padR, ph = H - padT - padB;
      let rawMaxAbsIm = 0, rawMinRe = 0, rawMaxRe = 0, offScale = 0;
      // Closed-loop poles far beyond the bare-airframe dynamics (control-delay Pade poles) would squash the
      // region of interest; they are counted and drawn at the plot edge instead of setting the axis range.
      const bareReach = Math.max(1, ...axesOrder.flatMap(ax => (m.axes[ax].plant_poles_re || []).map(Math.abs)));
      const inView = (re, im) => Math.hypot(re, im) <= 2.5 * bareReach;
      axesOrder.forEach(ax => {
        const d = m.axes[ax];
        const pts = [
          ...(d.plant_poles_re || []).map((re, i) => [re, d.plant_poles_im[i]]),
          ...d.poles_re.map((re, i) => [re, d.poles_im[i]]).filter(([re, im]) => inView(re, im)),
        ];
        offScale += d.poles_re.length - (pts.length - (d.plant_poles_re || []).length);
        pts.forEach(([re, im]) => {
          rawMinRe = Math.min(rawMinRe, re); rawMaxRe = Math.max(rawMaxRe, re);
          rawMaxAbsIm = Math.max(rawMaxAbsIm, Math.abs(im));
        });
      });
      const niceCeiling = (value, intervals = 5) => {
        const roughStep = Math.max(value / intervals, 1e-6);
        const magnitude = 10 ** Math.floor(Math.log10(roughStep));
        const normalized = roughStep / magnitude;
        const factor = normalized <= 1 ? 1 : normalized <= 2 ? 2 : normalized <= 2.5 ? 2.5 : normalized <= 5 ? 5 : 10;
        const step = factor * magnitude;
        return Math.ceil(value / step) * step;
      };
      const maxAbsIm = Math.max(1, niceCeiling(rawMaxAbsIm));
      const minRe = -Math.max(1, niceCeiling(Math.abs(rawMinRe)));
      const maxRe = Math.max(1, niceCeiling(rawMaxRe));
      const dampingMin = Number(m.damping_min);
      const dampingSlope = Number.isFinite(dampingMin) && dampingMin > 0 && dampingMin < 1
        ? Math.sqrt(1 / (dampingMin * dampingMin) - 1)
        : null;
      const tx = re => padL + ((Math.max(minRe, Math.min(maxRe, re)) - minRe) / (maxRe - minRe)) * pw;
      const ty = im => padT + ph / 2 - (Math.max(-maxAbsIm, Math.min(maxAbsIm, im)) / maxAbsIm) * (ph / 2);

      ctx.fillStyle = '#0c1522'; ctx.fillRect(0, 0, W, H);
      ctx.strokeStyle = '#1f334a'; ctx.lineWidth = 1;
      for (let g = 0; g <= 4; g++) {
        const y = padT + (ph * g) / 4;
        ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(W - padR, y); ctx.stroke();
        const imv = maxAbsIm * (1 - g / 2);
        ctx.fillStyle = '#8fa8c2'; ctx.font = scaledFont('9.5px monospace');
        ctx.fillText(`${imv.toFixed(0)}j`, 4, y + 3);
      }
      for (let g = 0; g <= 4; g++) {
        const re = minRe + ((maxRe - minRe) * g) / 4;
        const x = tx(re);
        ctx.beginPath(); ctx.moveTo(x, padT); ctx.lineTo(x, padT + ph); ctx.stroke();
        ctx.fillStyle = '#8fa8c2'; ctx.fillText(`${re.toFixed(0)}`, x - 8, H - 8);
      }
      ctx.strokeStyle = '#334c6b'; ctx.strokeRect(padL, padT, pw, ph);
      ctx.strokeStyle = '#ef4444'; ctx.setLineDash([4, 3]);
      ctx.beginPath(); ctx.moveTo(tx(0), padT); ctx.lineTo(tx(0), padT + ph); ctx.stroke();
      ctx.setLineDash([]);

      if (dampingSlope !== null) {
        ctx.strokeStyle = '#a78bfa'; ctx.setLineDash([4, 3]); ctx.lineWidth = 1.2;
        const dampingEndRe = Math.max(minRe, -maxAbsIm / dampingSlope);
        for (const sign of [-1, 1]) {
          ctx.beginPath();
          ctx.moveTo(tx(0), ty(0));
          ctx.lineTo(tx(dampingEndRe), ty(sign * -dampingEndRe * dampingSlope));
          ctx.stroke();
        }
        ctx.setLineDash([]);
      }

      ctx.fillStyle = '#dbeafe'; ctx.font = scaledFont('bold 11px sans-serif');
      ctx.fillText('Eigenvalues: bare airframe vs closed loop', padL, 14 * fontScale(), pw);
      let lx = padL;
      [['roll', 'R'], ['pitch', 'P'], ['yaw', 'Y'], ['alt', 'A']].forEach(([ax, nm]) => {
        ctx.fillStyle = AX_COLS[ax]; ctx.font = scaledFont('bold 10px sans-serif');
        ctx.fillText(`${nm}`, lx, 30 * fontScale());
        lx += 22 * fontScale();
      });
      ctx.fillStyle = '#cbd5e1'; ctx.font = scaledFont('10px sans-serif');
      ctx.fillText('○ bare   × closed', lx + 6, 30 * fontScale());
      if (dampingSlope !== null) {
        ctx.fillStyle = '#c4b5fd';
        ctx.fillText(`dashed: ζmin=${dampingMin.toFixed(2)}${offScale ? `  (${offScale} fast poles off-scale)` : ''}`, padL, 45 * fontScale(), pw);
      }

      axesOrder.forEach(ax => {
        const d = m.axes[ax];
        ctx.strokeStyle = AX_COLS[ax]; ctx.lineWidth = 1.6;
        (d.plant_poles_re || []).forEach((re, i) => {
          ctx.beginPath(); ctx.arc(tx(re), ty(d.plant_poles_im[i]), 5.2, 0, Math.PI * 2); ctx.stroke();
        });
        ctx.lineWidth = 2.0;
        d.poles_re.forEach((re, i) => {
          const x = tx(re), y = ty(d.poles_im[i]);
          ctx.beginPath(); ctx.moveTo(x - 4.5, y - 4.5); ctx.lineTo(x + 4.5, y + 4.5);
          ctx.moveTo(x - 4.5, y + 4.5); ctx.lineTo(x + 4.5, y - 4.5); ctx.stroke();
        });
      });
      const hp = marginHover[polesId];
      if (hp && hp.x >= padL && hp.x <= padL + pw && hp.y >= padT && hp.y <= padT + ph) {
        const rev = minRe + ((hp.x - padL) / pw) * (maxRe - minRe);
        const imv = ((padT + ph / 2 - hp.y) / (ph / 2)) * maxAbsIm;
        drawCrosshair(ctx, hp, padL, padR, padT, padB, pw, ph, `σ=${rev.toFixed(2)} | ω=${imv >= 0 ? '+' : ''}${imv.toFixed(2)}j`);
      }
    }
  }

  let lastSensitivity = null;
  function drawSensitivityHeatmap(canvasId, sensitivity) {
    lastSensitivity = sensitivity || null;
    const canvas = document.getElementById(canvasId);
    if (!canvas) return;
    if (window.ResizeObserver && !sensitivityResizeObservers.has(canvas)) {
      const observer = new ResizeObserver(() => drawSensitivityHeatmap(canvasId, lastSensitivity));
      observer.observe(canvas);
      sensitivityResizeObservers.set(canvas, observer);
    }

    const {ctx, W, H} = syncDprCanvas(canvas);
    ctx.fillStyle = '#0c1522'; ctx.fillRect(0, 0, W, H);
    if (!lastSensitivity || !Array.isArray(lastSensitivity.rows) || !Array.isArray(lastSensitivity.values)) {
      ctx.fillStyle = '#8fa8c2'; ctx.font = scaledFont('11px sans-serif');
      ctx.fillText('Sensitivity data unavailable', 10, 22);
      return;
    }

    const rows = lastSensitivity.rows;
    const columns = lastSensitivity.columns || ['K1', 'K2', 'Ka'];
    const values = lastSensitivity.values;
    const scale = fontScale();
    const padL = Math.min(W * 0.6, 118 * scale), padR = 5, headerY = 37 * scale, startY = 45 * scale;
    const rowH = Math.min(22 * scale, (H - startY - 5) / Math.max(rows.length, 1));
    const cellW = (W - padL - padR) / Math.max(columns.length, 1);
    ctx.fillStyle = '#dbeafe'; ctx.font = scaledFont('bold 10px sans-serif');
    ctx.fillText('Normalized local sensitivity · ±1%', 4, 14 * scale, W - 8);
    columns.forEach((column, i) => {
      ctx.fillStyle = '#cbd5e1'; ctx.textAlign = 'center';
      ctx.fillText(column, padL + (i + 0.5) * cellW, headerY);
    });
    ctx.textAlign = 'left';
    rows.forEach((label, row) => {
      const y = startY + row * rowH;
      ctx.fillStyle = '#b7c8dc'; ctx.font = scaledFont('9px sans-serif');
      ctx.fillText(label, 4, y + rowH * 0.68, padL - 8);
      columns.forEach((_, column) => {
        const value = Number(values[row]?.[column]);
        if (!Number.isFinite(value)) return;
        const strength = Math.min(1, Math.abs(value));
        const color = value >= 0 ? '34, 197, 94' : '239, 68, 68';
        const x = padL + column * cellW + 1;
        ctx.fillStyle = `rgba(${color}, ${0.12 + 0.72 * strength})`;
        ctx.fillRect(x, y, Math.max(1, cellW - 2), Math.max(1, rowH - 1));
        ctx.fillStyle = '#f8fafc'; ctx.font = scaledFont('8.5px monospace'); ctx.textAlign = 'center';
        ctx.fillText(`${value >= 0 ? '+' : ''}${value.toFixed(2)}`, x + (cellW - 2) / 2, y + rowH * 0.68);
        ctx.textAlign = 'left';
      });
    });
  }

  // ---- 2. Screen 2A uPlot State Charts ----
  let offlinePlots = [];
  let lastOffline = null;
  function renderOfflineGrid(ids, data) {
    lastOffline = {ids, data};
    offlinePlots.forEach(p => p.destroy());
    offlinePlots = [];
    if (!window.uPlot || !data || !data.t) return;
    const t = data.t;
    const tol = data.tolerances || {pos_m: 0.5, vel_mps: 0.05, att_deg: 1.0, rate_dps: 0.1};
    const rotorColors = ['#38bdf8', '#34d399', '#f472b6', '#fbbf24', '#fb7185', '#a78bfa', '#22d3ee', '#f97316'];
    const rotorSeries = rotors => [{}, ...rotors.map((_, i) => ({
      label: `R${i + 1}`, stroke: rotorColors[i % rotorColors.length], width: 1.7,
    }))];
    const specs = [
      {id: ids[0], title: `1 · Position NED [m] (±${tol.pos_m}m tol)`, yLabel: 'Pos [m]', data: [t, data.pos.x, data.pos.rx, data.pos.y, data.pos.ry, data.pos.z, data.pos.rz],
        bands: [{ref: data.pos.rx, hw: tol.pos_m, fill: 'rgba(56,189,248,0.10)'}, {ref: data.pos.ry, hw: tol.pos_m, fill: 'rgba(52,211,153,0.10)'}, {ref: data.pos.rz, hw: tol.pos_m, fill: 'rgba(244,114,182,0.10)'}],
        series: [{}, {label: 'x N', stroke: '#38bdf8', width: 2}, {label: 'x ref', stroke: '#38bdf8', width: 1.2, dash: [5, 3]}, {label: 'y E', stroke: '#34d399', width: 2}, {label: 'y ref', stroke: '#34d399', width: 1.2, dash: [5, 3]}, {label: 'Alt', stroke: '#f472b6', width: 2}, {label: 'Alt ref', stroke: '#f472b6', width: 1.2, dash: [5, 3]}]},
      {id: ids[1], title: `2 · Velocity NED [m/s] (±${tol.vel_mps}m/s tol)`, yLabel: 'Vel [m/s]', data: [t, data.vel.vx, data.vel.rvx, data.vel.vy, data.vel.rvy, data.vel.vz],
        bands: [{ref: data.vel.rvx, hw: tol.vel_mps, fill: 'rgba(56,189,248,0.10)'}, {ref: data.vel.rvy, hw: tol.vel_mps, fill: 'rgba(52,211,153,0.10)'}, {ref: t.map(() => 0), hw: tol.vel_mps, fill: 'rgba(251,191,36,0.08)'}],
        series: [{}, {label: 'vx', stroke: '#38bdf8', width: 2}, {label: 'vx cmd', stroke: '#38bdf8', width: 1.2, dash: [5, 3]}, {label: 'vy', stroke: '#34d399', width: 2}, {label: 'vy cmd', stroke: '#34d399', width: 1.2, dash: [5, 3]}, {label: 'vz', stroke: '#fbbf24', width: 1.8}]},
      {id: ids[2], title: `3 · Euler Angles [deg] (±${tol.att_deg}° tol)`, yLabel: 'Angle [°]', data: [t, data.att.r, data.att.cr, data.att.p, data.att.cp, data.att.y, data.att.cy],
        bands: [{ref: data.att.cr, hw: tol.att_deg, fill: 'rgba(255,82,82,0.10)'}, {ref: data.att.cp, hw: tol.att_deg, fill: 'rgba(105,240,174,0.10)'}, {ref: data.att.cy, hw: tol.att_deg, fill: 'rgba(56,189,248,0.10)'}],
        series: [{}, {label: 'φ Roll', stroke: '#ff5252', width: 2}, {label: 'φ cmd', stroke: '#ff5252', width: 1.2, dash: [5, 3]}, {label: 'θ Pitch', stroke: '#69f0ae', width: 2}, {label: 'θ cmd', stroke: '#69f0ae', width: 1.2, dash: [5, 3]}, {label: 'ψ Yaw', stroke: '#38bdf8', width: 2}, {label: 'ψ ref', stroke: '#38bdf8', width: 1.2, dash: [5, 3]}]},
      {id: ids[3], title: `4 · Angular Rates [deg/s] (±${tol.rate_dps}°/s tol)`, yLabel: 'Rate [°/s]', data: [t, data.rates.p, data.rates.q, data.rates.r],
        bands: [{ref: t.map(() => 0), hw: tol.rate_dps, fill: 'rgba(148,163,184,0.15)'}],
        series: [{}, {label: 'p Roll', stroke: '#ff5252', width: 1.8}, {label: 'q Pitch', stroke: '#69f0ae', width: 1.8}, {label: 'r Yaw', stroke: '#38bdf8', width: 1.8}]},
      {id: ids[4], title: '5 · Commanded Motor Throttles [0–1]', yLabel: 'Throttle', data: [t, ...data.throttles.rotors],
        series: rotorSeries(data.throttles.rotors)},
      {id: ids[5], title: '6 · Position Error NED [m]', yLabel: 'Error [m]', data: [t, data.power_err.pos_err_x, data.power_err.pos_err_y, data.power_err.pos_err_z, data.power_err.pos_err],
        series: [{}, {label: 'x N', stroke: '#38bdf8', width: 1.7}, {label: 'y E', stroke: '#34d399', width: 1.7}, {label: 'z Down', stroke: '#f472b6', width: 1.7}, {label: 'norm', stroke: '#fbbf24', width: 2}]},
      {id: ids[6], title: '7 · Propeller RPM', yLabel: 'RPM', data: [t, ...data.rpm.rotors],
        series: rotorSeries(data.rpm.rotors)},
      {id: ids[7], title: '8 · Battery Voltage & Current', yLabel: 'Voltage [V]', data: [t, data.power_err.v_batt, data.power_err.i_batt],
        series: [{}, {label: 'Voltage [V]', stroke: '#34d399', width: 1.8}, {label: 'Current [A]', stroke: '#fbbf24', width: 1.8, scale: 'current'}]},
    ];
    specs.forEach((sp, idx) => {
      const el = document.getElementById(sp.id);
      if (!el) return;
      el.innerHTML = '';
      const w = Math.max(240, el.clientWidth - 14);
      const innerH = Math.max(110, el.clientHeight - 20 - 90 * fontScale());
      const yPadRange = (u, min, max) => {
        if (!Number.isFinite(min) || !Number.isFinite(max)) return [-1, 1];
        const span = Math.max(0.2, max - min);
        return [min - span * 0.08, max + span * 0.08];
      };
      const axisValues = (u, vals) => {
        const step = vals.length > 1 ? Math.abs(vals[1] - vals[0]) : 1;
        const decimals = step > 0 ? Math.max(0, Math.min(4, -Math.floor(Math.log10(step)))) : 1;
        return vals.map(v => v.toFixed(decimals));
      };
      const opts = {
        title: sp.title, width: w, height: innerH, padding: [6, 10, 0, 2],
        scales: idx === 7 ? {x: {time: false}, y: {range: yPadRange}, current: {range: yPadRange}} : {x: {time: false}, y: {range: yPadRange}},
        axes: [
          {label: 'Time (s)', labelSize: 16 * fontScale(), size: 28 * fontScale(), stroke: '#9fb4cb', font: scaledFont('10px monospace'), labelFont: scaledFont('12px sans-serif'), grid: {stroke: '#1e293b'}},
          {label: sp.yLabel, labelSize: 16 * fontScale(), size: 54 * fontScale(), stroke: '#9fb4cb', font: scaledFont('10px monospace'), labelFont: scaledFont('12px sans-serif'), grid: {stroke: '#1e293b'}, values: axisValues},
        ],
        series: sp.series,
      };
      if (sp.bands && sp.bands.length) {
        opts.hooks = {
          drawAxes: [u => {
            const ctx = u.ctx;
            ctx.save();
            ctx.beginPath();
            ctx.rect(u.bbox.left, u.bbox.top, u.bbox.width, u.bbox.height);
            ctx.clip();
            sp.bands.forEach(b => {
              if (!b.ref || b.ref.length !== t.length) return;
              ctx.fillStyle = b.fill;
              ctx.beginPath();
              for (let i = 0; i < t.length; i++) {
                const px = u.valToPos(t[i], 'x', true);
                const py = u.valToPos(b.ref[i] + b.hw, 'y', true);
                if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
              }
              for (let i = t.length - 1; i >= 0; i--) {
                const px = u.valToPos(t[i], 'x', true);
                const py = u.valToPos(b.ref[i] - b.hw, 'y', true);
                ctx.lineTo(px, py);
              }
              ctx.closePath();
              ctx.fill();
            });
            ctx.restore();
          }],
        };
      }
      if (idx === 7) opts.axes.push({scale: 'current', side: 1, size: 46 * fontScale(), label: 'Current [A]', labelSize: 16 * fontScale(), stroke: '#fbbf24', font: scaledFont('10px monospace'), labelFont: scaledFont('12px sans-serif'), grid: {show: false}});
      const p = new uPlot(opts, sp.data, el);
      p._cardEl = el;
      offlinePlots.push(p);
    });
  }
  function resizeOfflineGrid() {
    offlinePlots.forEach(p => {
      if (!p._cardEl) return;
      p.setSize({width: Math.max(240, p._cardEl.clientWidth - 14), height: Math.max(110, p._cardEl.clientHeight - 20 - 90 * fontScale())});
    });
  }

  // ---- 2b. Screen 4B PX4 uORB / ULog 6-Plot Grid ----
  let px4Plots = [];
  let lastPx4 = null;
  function renderPx4Grid(ids, data) {
    lastPx4 = {ids, data};
    px4Plots.forEach(p => p.destroy());
    px4Plots = [];
    if (!window.uPlot) return;
    const hasData = Boolean(data && Array.isArray(data.t) && data.t.length > 0);
    const t = hasData ? data.t : [0, 10];
    const emptyArr = [null, null];
    const rotorColors = ['#38bdf8', '#34d399', '#f472b6', '#fbbf24', '#fb7185', '#a78bfa', '#22d3ee', '#f97316'];
    const rotors = hasData && data.throttles && Array.isArray(data.throttles.rotors) && data.throttles.rotors.length
      ? data.throttles.rotors
      : Array.from({length: 8}, () => emptyArr);
    const hasCurrent = Boolean(hasData && data.power && Array.isArray(data.power.i_batt) && data.power.i_batt.some(v => v !== null && Number.isFinite(v)));

    const specs = [
      {
        id: ids[0],
        title: '1 · Position NED [m] (PX4)',
        yLabel: 'Pos [m]',
        fallbackRange: [-5, 5],
        data: hasData
          ? [t, data.pos.x, data.pos.rx, data.pos.y, data.pos.ry, data.pos.z, data.pos.rz]
          : [t, emptyArr, emptyArr, emptyArr, emptyArr, emptyArr, emptyArr],
        series: [{}, {label: 'x N', stroke: '#38bdf8', width: 2}, {label: 'x ref', stroke: '#38bdf8', width: 1.2, dash: [5, 3]}, {label: 'y E', stroke: '#34d399', width: 2}, {label: 'y ref', stroke: '#34d399', width: 1.2, dash: [5, 3]}, {label: 'Alt', stroke: '#f472b6', width: 2}, {label: 'Alt ref', stroke: '#f472b6', width: 1.2, dash: [5, 3]}],
      },
      {
        id: ids[1],
        title: '2 · Velocity NED [m/s] (PX4)',
        yLabel: 'Vel [m/s]',
        fallbackRange: [-3, 3],
        data: hasData
          ? [t, data.vel.vx, data.vel.rvx, data.vel.vy, data.vel.rvy, data.vel.vz]
          : [t, emptyArr, emptyArr, emptyArr, emptyArr, emptyArr],
        series: [{}, {label: 'vx', stroke: '#38bdf8', width: 2}, {label: 'vx cmd', stroke: '#38bdf8', width: 1.2, dash: [5, 3]}, {label: 'vy', stroke: '#34d399', width: 2}, {label: 'vy cmd', stroke: '#34d399', width: 1.2, dash: [5, 3]}, {label: 'vz', stroke: '#fbbf24', width: 1.8}],
      },
      {
        id: ids[2],
        title: '3 · Euler Angles [deg] (PX4)',
        yLabel: 'Angle [°]',
        fallbackRange: [-30, 30],
        data: hasData
          ? [t, data.att.r, data.att.p, data.att.y, data.att.cy]
          : [t, emptyArr, emptyArr, emptyArr, emptyArr],
        series: [{}, {label: 'φ Roll', stroke: '#ff5252', width: 2}, {label: 'θ Pitch', stroke: '#69f0ae', width: 2}, {label: 'ψ Yaw', stroke: '#38bdf8', width: 2}, {label: 'ψ ref', stroke: '#38bdf8', width: 1.2, dash: [5, 3]}],
      },
      {
        id: ids[3],
        title: '4 · Angular Rates [deg/s] (PX4)',
        yLabel: 'Rate [°/s]',
        fallbackRange: [-60, 60],
        data: hasData
          ? [t, data.rates.p, data.rates.q, data.rates.r]
          : [t, emptyArr, emptyArr, emptyArr],
        series: [{}, {label: 'p Roll', stroke: '#ff5252', width: 1.8}, {label: 'q Pitch', stroke: '#69f0ae', width: 1.8}, {label: 'r Yaw', stroke: '#38bdf8', width: 1.8}],
      },
      {
        id: ids[4],
        title: '5 · Commanded Motor Throttles [0–1] (PX4)',
        yLabel: 'Throttle',
        fallbackRange: [0, 1],
        data: [t, ...rotors],
        series: [{}, ...rotors.map((_, i) => ({label: `R${i + 1}`, stroke: rotorColors[i % rotorColors.length], width: 1.7}))],
      },
      {
        id: ids[5],
        title: hasCurrent ? '6 · Battery Voltage & Current (PX4)' : '6 · Battery Voltage [V] (PX4)',
        yLabel: 'Voltage [V]',
        fallbackRange: [30, 52],
        data: hasData
          ? (hasCurrent ? [t, data.power.v_batt, data.power.i_batt] : [t, data.power.v_batt])
          : [t, emptyArr],
        series: hasCurrent
          ? [{}, {label: 'Voltage [V]', stroke: '#34d399', width: 1.8}, {label: 'Current [A]', stroke: '#fbbf24', width: 1.8, scale: 'current'}]
          : [{}, {label: 'Voltage [V]', stroke: '#34d399', width: 1.8}],
      },
    ];

    specs.forEach((sp, idx) => {
      const el = document.getElementById(sp.id);
      if (!el) return;
      el.innerHTML = '';
      const w = Math.max(240, el.clientWidth - 14);
      const innerH = Math.max(110, el.clientHeight - 20 - 90 * fontScale());
      const yPadRange = (u, min, max) => {
        if (!Number.isFinite(min) || !Number.isFinite(max)) return sp.fallbackRange;
        const span = Math.max(0.2, max - min);
        return [min - span * 0.08, max + span * 0.08];
      };
      const axisValues = (u, vals) => {
        const step = vals.length > 1 ? Math.abs(vals[1] - vals[0]) : 1;
        const decimals = step > 0 ? Math.max(0, Math.min(4, -Math.floor(Math.log10(step)))) : 1;
        return vals.map(v => v.toFixed(decimals));
      };
      const opts = {
        title: sp.title, width: w, height: innerH, padding: [6, 10, 0, 2],
        scales: (idx === 5 && hasCurrent)
          ? {x: {time: false}, y: {range: yPadRange}, current: {range: yPadRange}}
          : {x: {time: false}, y: {range: yPadRange}},
        axes: [
          {label: 'Time (s)', labelSize: 16 * fontScale(), size: 28 * fontScale(), stroke: '#9fb4cb', font: scaledFont('10px monospace'), labelFont: scaledFont('12px sans-serif'), grid: {stroke: '#1e293b'}},
          {label: sp.yLabel, labelSize: 16 * fontScale(), size: 54 * fontScale(), stroke: '#9fb4cb', font: scaledFont('10px monospace'), labelFont: scaledFont('12px sans-serif'), grid: {stroke: '#1e293b'}, values: axisValues},
        ],
        series: sp.series,
      };
      if (idx === 5 && hasCurrent) {
        opts.axes.push({scale: 'current', side: 1, size: 46 * fontScale(), label: 'Current [A]', labelSize: 16 * fontScale(), stroke: '#fbbf24', font: scaledFont('10px monospace'), labelFont: scaledFont('12px sans-serif'), grid: {show: false}});
      }
      const p = new uPlot(opts, sp.data, el);
      p._cardEl = el;
      px4Plots.push(p);
    });
  }
  function resizePx4Grid() {
    px4Plots.forEach(p => {
      if (!p._cardEl) return;
      p.setSize({width: Math.max(240, p._cardEl.clientWidth - 14), height: Math.max(110, p._cardEl.clientHeight - 20 - 90 * fontScale())});
    });
  }

  // ---- 3. Screen 2B / 3 Live Cockpit Canvases WITH Dual Y-Axes (Left + Right Labels) ----
  const eulerHist = [];
  function drawLiveCockpit(snap) {
    const ec = document.getElementById('hud-euler-canvas');
    const bc = document.getElementById('hud-bars-canvas');
    const sc = document.getElementById('hud-sticks-canvas');
    if (!ec || !bc || !snap) return;

    const s = snap.solid.state;
    const rDeg = s[3] * 180 / Math.PI, pDeg = s[4] * 180 / Math.PI;
    let yDeg = (s[5] * 180 / Math.PI) % 360;
    if (yDeg > 180) yDeg -= 360; if (yDeg < -180) yDeg += 360;
    eulerHist.push([rDeg, pDeg, yDeg]);
    if (eulerHist.length > 120) eulerHist.shift();

    // Euler plot: Left Y = Roll/Pitch (+-30 deg), Right Y = Yaw (+-180 deg)
    const ectx = ec.getContext('2d');
    const ew = ec.width, eh = ec.height;
    const eL = 28, eR = ew - 30, eW = eR - eL, eT = 6, eB = eh - 8, eH = eB - eT;
    ectx.fillStyle = '#0e141d'; ectx.fillRect(0, 0, ew, eh);
    ectx.strokeStyle = '#253142'; ectx.beginPath(); ectx.moveTo(eL, eT + eH / 2); ectx.lineTo(eR, eT + eH / 2); ectx.stroke();
    ectx.fillStyle = '#ff9e9e'; ectx.font = '8.5px monospace';
    ectx.fillText('+30°', 1, eT + 6); ectx.fillText('0°', 8, eT + eH / 2 + 3); ectx.fillText('-30°', 1, eB);
    ectx.fillStyle = '#40c4ff';
    ectx.fillText('+180', eR + 2, eT + 6); ectx.fillText('0°', eR + 6, eT + eH / 2 + 3); ectx.fillText('-180', eR + 2, eB);
    ['#ff5252', '#69f0ae', '#40c4ff'].forEach((col, ch) => {
      ectx.strokeStyle = col; ectx.lineWidth = 1.6; ectx.beginPath();
      eulerHist.forEach((pt, idx) => {
        const px = eL + (idx / 119) * eW;
        const maxRange = ch === 2 ? 180 : 30;
        const py = eT + eH / 2 - Math.max(-1, Math.min(1, pt[ch] / maxRange)) * (eH * 0.46);
        if (idx === 0) ectx.moveTo(px, py); else ectx.lineTo(px, py);
      });
      ectx.stroke();
    });

    // Rotor RPM + Throttle bar chart: Left Y = RPM (blue), Right Y = Throttle % (green/red)
    const bctx = bc.getContext('2d');
    const bw = bc.width, bh = bc.height;
    const bL = 32, bR = bw - 28, bW = bR - bL, bT = 8, bB = bh - 14, bH = bB - bT;
    bctx.fillStyle = '#0e141d'; bctx.fillRect(0, 0, bw, bh);
    const rpmMax = Math.max(1000, snap.rpm_max || 7500);
    bctx.fillStyle = '#38bdf8'; bctx.font = '8.5px monospace';
    bctx.fillText(`${Math.round(rpmMax / 1000)}k`, 4, bT + 6); bctx.fillText(`${Math.round(rpmMax / 2000)}k`, 4, bT + bH / 2); bctx.fillText('0', 18, bB);
    bctx.fillStyle = '#86efac';
    bctx.fillText('100%', bR + 2, bT + 6); bctx.fillText('50%', bR + 4, bT + bH / 2); bctx.fillText('0%', bR + 8, bB);

    const cutY = bB - (snap.esc_cutoff || 0.2) * bH;
    bctx.strokeStyle = '#f87171'; bctx.setLineDash([3, 3]);
    bctx.beginPath(); bctx.moveTo(bL, cutY); bctx.lineTo(bR, cutY); bctx.stroke(); bctx.setLineDash([]);

    const n = snap.n_rotors || 8;
    const thr = snap.solid.throttle || [], rpm = snap.solid.rpm || [];
    const slotW = bW / Math.max(1, n);
    for (let i = 0; i < n; i++) {
      const th = Math.max(0, Math.min(1, thr[i] || 0));
      const x = bL + 2 + i * slotW;
      const rFrac = Math.max(0, Math.min(1, (rpm[i] || 0) / rpmMax));
      bctx.fillStyle = '#38bdf8';
      bctx.fillRect(x, bB - rFrac * bH, slotW * 0.40, rFrac * bH);
      bctx.fillStyle = snap.rotor_rot && snap.rotor_rot[i] > 0 ? '#00e676' : '#ff5252';
      bctx.fillRect(x + slotW * 0.44, bB - th * bH, slotW * 0.40, th * bH);
      bctx.fillStyle = '#9fb4cb'; bctx.font = '8.5px monospace';
      bctx.fillText(`R${i + 1}`, x + 1, bh - 2);
    }

    if (sc) {
      const sctx = sc.getContext('2d');
      const sw = sc.width, sh = sc.height;
      sctx.clearRect(0, 0, sw, sh);
      const ax = snap.cmd_axes || [0, 0, 0, 0];
      const climbMax = snap.tuning ? snap.tuning.climb_max : 1.41;
      const yawMaxRad = ((snap.tuning ? snap.tuning.yaw_max_deg : 31.8) * Math.PI) / 180;
      const lx = Math.max(-1, Math.min(1, ax[3] / Math.max(yawMaxRad, 0.1)));
      const ly = Math.max(-1, Math.min(1, -ax[2] / Math.max(climbMax, 0.1)));
      const rx = Math.max(-1, Math.min(1, ax[1]));
      const ry = Math.max(-1, Math.min(1, ax[0]));
      const drawPad = (ox, oy, size, px, py, title, lbl) => {
        sctx.fillStyle = '#0e141d'; sctx.strokeStyle = '#334863'; sctx.lineWidth = 1.2;
        sctx.fillRect(ox, oy, size, size); sctx.strokeRect(ox, oy, size, size);
        sctx.strokeStyle = '#25354a'; sctx.beginPath();
        sctx.moveTo(ox + size / 2, oy); sctx.lineTo(ox + size / 2, oy + size);
        sctx.moveTo(ox, oy + size / 2); sctx.lineTo(ox + size, oy + size / 2); sctx.stroke();
        sctx.fillStyle = '#38bdf8';
        sctx.beginPath(); sctx.arc(ox + size / 2 + px * (size * 0.42), oy + size / 2 - py * (size * 0.42), 4.5, 0, Math.PI * 2); sctx.fill();
        sctx.fillStyle = '#cde1f7'; sctx.font = '9px monospace';
        sctx.fillText(title, ox + 2, oy - 3); sctx.fillText(lbl, ox + 2, oy + size + 10);
      };
      const sz = 78;
      drawPad(8, 12, sz, lx, ly, 'VZ / YAW', `vz=${(-ax[2]).toFixed(2)} r=${(ax[3] * 180 / Math.PI).toFixed(0)}°/s`);
      drawPad(sw - sz - 8, 12, sz, rx, ry, 'FWD / SIDE', `f=${ax[0].toFixed(2)} r=${ax[1].toFixed(2)}`);
    }
  }

  return {
    mountCurveEditor,
    drawMarginPlots,
    drawSensitivityHeatmap,
    renderOfflineGrid,
    resizeOfflineGrid,
    redrawOfflineGrid: () => { if (lastOffline) renderOfflineGrid(lastOffline.ids, lastOffline.data); },
    renderPx4Grid,
    resizePx4Grid,
    redrawPx4Grid: () => renderPx4Grid(lastPx4 ? lastPx4.ids : ['p4b-0', 'p4b-1', 'p4b-2', 'p4b-3', 'p4b-4', 'p4b-5'], lastPx4 ? lastPx4.data : null),
    fontScale,
    scaledFont,
    drawLiveCockpit,
    resetHistory: () => { eulerHist.length = 0; },
    redraw1B: () => drawMarginPlots('mb-poles', 'mb-bode-mag', 'mb-bode-phase', 'mb-sens', null),
    update: () => {},
  };
})();
