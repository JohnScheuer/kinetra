// Lightweight Canvas 2D quantitative plots driven directly by recorded telemetry frames.
// Missing values are drawn as gaps (NaN), never as zero.
// Phase 4 palette: telemetry teal, kinetic red, titanium, plus supporting hues.

export const PALETTE = ['#2DD4BF', '#E34848', '#F0A54C', '#5B9CF0', '#57C78B', '#C77DFF', '#E8EEF4'];
const JOINT_COLORS = ['#2DD4BF', '#5B9CF0', '#F0A54C', '#C77DFF', '#57C78B', '#E34848', '#E8EEF4'];

const AXIS_TEXT = '#7D8B99';
const TITLE_TEXT = '#A9B7C4';
const GRID = 'rgba(120, 145, 165, 0.16)';
const NOTE_TEXT = 'rgba(240, 165, 76, 0.95)';
let plotLanguage = 'en';
export function setPlotLanguage(lang) { plotLanguage = lang === 'zh-CN' ? 'zh-CN' : 'en'; }
const PLOT_TEXT = {
  en: { noData: 'no data', position: 'Cartesian pose error', pos: 'position err (mm)', rot: 'orientation err (mrad)', force: 'Contact normal force', trueN: 'true normal (N)', estimate: 'estimated normal (N)', desired: 'desired (N)', normal: 'normal force (N)', free: 'free-space motion · no contact force commanded', joint: 'Joint angles', torque: 'Joint torque commands', compare: 'Force error RMS by scenario' },
  'zh-CN': { noData: '无数据', position: '笛卡尔位姿误差', pos: '位置误差 (mm)', rot: '姿态误差 (mrad)', force: '接触法向力', trueN: '实测法向力 (N)', estimate: '估算法向力 (N)', desired: '期望法向力 (N)', normal: '法向力 (N)', free: '自由空间运动 · 未设定接触力', joint: '关节角度', torque: '关节力矩指令', compare: '各场景力误差 RMS' },
};
export function plotLabel(key) { return plotText(key); }
export function drawEmpty(canvas, title, unit) {
  const { ctx, w, h } = prepCanvas(canvas);
  const pad = drawBase(ctx, w, h, title, unit || '');
  ctx.fillStyle = AXIS_TEXT;
  ctx.font = '10px Inter, Segoe UI, sans-serif';
  ctx.textAlign = 'center';
  ctx.fillText(plotText('noData'), pad.l + (w - pad.l - pad.r) / 2, pad.t + (h - pad.t - pad.b) / 2);
  ctx.textAlign = 'left';
}
function plotText(key) { return PLOT_TEXT[plotLanguage][key]; }

function prepCanvas(canvas) {
  const rect = canvas.getBoundingClientRect();
  const w = Math.max(180, rect.width || canvas.clientWidth || 300);
  const h = Math.max(80, rect.height || canvas.clientHeight || 150);
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h };
}

function drawBase(ctx, w, h, title, yUnit) {
  ctx.clearRect(0, 0, w, h);
  const bg = ctx.createLinearGradient(0, 0, 0, h);
  bg.addColorStop(0, '#141C26');
  bg.addColorStop(1, '#0D131A');
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, w, h);
  const pad = { l: 39, r: 8, t: 22, b: 20 };
  ctx.strokeStyle = GRID;
  ctx.lineWidth = 1;
  for (let k = 0; k <= 3; k++) {
    const y = pad.t + (h - pad.t - pad.b) * (k / 3);
    ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(w - pad.r, y); ctx.stroke();
  }
  ctx.fillStyle = TITLE_TEXT;
  ctx.font = '600 9px Inter, Segoe UI, sans-serif';
  ctx.fillText(String(title).toUpperCase(), pad.l, 12);
  ctx.fillStyle = AXIS_TEXT;
  ctx.font = '9px monospace';
  ctx.textAlign = 'right';
  ctx.fillText(yUnit, w - pad.r, 12);
  ctx.textAlign = 'left';
  return pad;
}

function tickLabel(v) {
  if (!Number.isFinite(v)) return '—';
  if (Math.abs(v) >= 100) return v.toFixed(0);
  if (Math.abs(v) >= 10) return v.toFixed(1);
  return v.toFixed(3);
}

export function drawLinePlot(canvas, opts) {
  const title = opts.title;
  const unit = opts.unit;
  const times = opts.times || [];
  const series = opts.series || [];
  const currentTime = opts.currentTime;
  const zeroLine = opts.zeroLine === true;
  const note = opts.note || '';
  const { ctx, w, h } = prepCanvas(canvas);
  const pad = drawBase(ctx, w, h, title, unit);
  const pw = w - pad.l - pad.r;
  const ph = h - pad.t - pad.b;
  const n = times.length;
  if (n === 0) {
    ctx.fillStyle = AXIS_TEXT;
    ctx.font = '10px Inter, Segoe UI, sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(plotText('noData'), pad.l + pw / 2, pad.t + ph / 2);
    ctx.textAlign = 'left';
    return;
  }
  let ymin = Infinity;
  let ymax = -Infinity;
  for (const s of series) {
    for (const v of s.values) {
      if (!Number.isFinite(v)) continue;
      ymin = Math.min(ymin, v); ymax = Math.max(ymax, v);
    }
  }
  if (!Number.isFinite(ymin)) { ymin = 0; ymax = 1; }
  if (zeroLine) { ymin = Math.min(ymin, 0); ymax = Math.max(ymax, 0); }
  if (Math.abs(ymax - ymin) < 1e-9) { ymax += 1; ymin -= 1; }
  const span = ymax - ymin;
  ymin -= span * 0.10; ymax += span * 0.10;
  const t0 = Number.isFinite(times[0]) ? times[0] : 0;
  const t1 = Number.isFinite(times[n - 1]) ? times[n - 1] : t0 + 1;
  const xOf = (t) => pad.l + ((t - t0) / Math.max(t1 - t0, 1e-9)) * pw;
  const yOf = (v) => pad.t + (1 - (v - ymin) / (ymax - ymin)) * ph;

  ctx.font = '9px monospace';
  ctx.fillStyle = AXIS_TEXT;
  ctx.textAlign = 'right';
  for (let k = 0; k <= 2; k++) {
    const v = ymax - (ymax - ymin) * (k / 2);
    const y = pad.t + ph * (k / 2);
    ctx.fillText(tickLabel(v), pad.l - 5, y + 3);
  }
  ctx.textAlign = 'left';
  ctx.fillText(t0.toFixed(1) + 's', pad.l, h - 6);
  ctx.textAlign = 'right';
  ctx.fillText(t1.toFixed(1) + 's', w - pad.r, h - 6);
  ctx.textAlign = 'left';

  if (n >= 2) {
    for (let si = 0; si < series.length; si++) {
      const s = series[si];
      ctx.beginPath();
      ctx.lineWidth = si === 0 ? 1.6 : 1.2;
      ctx.strokeStyle = s.color || PALETTE[si % PALETTE.length];
      ctx.setLineDash(s.dash || []);
      let started = false;
      for (let i = 0; i < n; i++) {
        const v = s.values[i];
        if (!Number.isFinite(v)) { started = false; continue; }
        const x = xOf(times[i]);
        const y = yOf(v);
        if (!started) { ctx.moveTo(x, y); started = true; } else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.setLineDash([]);
    }
  }
  if (zeroLine && ymin < 0 && ymax > 0) {
    ctx.strokeStyle = 'rgba(160, 190, 210, 0.28)';
    ctx.setLineDash([3, 3]);
    ctx.beginPath(); ctx.moveTo(pad.l, yOf(0)); ctx.lineTo(w - pad.r, yOf(0)); ctx.stroke();
    ctx.setLineDash([]);
  }
  if (Number.isFinite(currentTime)) {
    const x = Math.max(pad.l, Math.min(w - pad.r, xOf(currentTime)));
    ctx.strokeStyle = 'rgba(232, 238, 244, 0.42)';
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, pad.t + ph); ctx.stroke();
  }
  // Legend chips (top-left inside plot).
  let lx = pad.l + 2;
  const ly = pad.t + 10;
  ctx.font = '9px Inter, Segoe UI, sans-serif';
  for (let si = 0; si < series.length; si++) {
    const s = series[si];
    const label = s.name;
    const tw = ctx.measureText(label).width;
    if (lx + tw + 18 > w - pad.r) break;
    ctx.fillStyle = s.color || PALETTE[si % PALETTE.length];
    ctx.fillRect(lx, ly - 4, 8, 2);
    ctx.fillStyle = '#9FB0BF';
    ctx.fillText(label, lx + 11, ly);
    lx += tw + 22;
  }
  if (note) {
    ctx.fillStyle = NOTE_TEXT;
    ctx.font = '10px Inter, Segoe UI, sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(note, pad.l + pw / 2, pad.t + ph / 2 + 4);
    ctx.textAlign = 'left';
  }
}

// Horizontal grouped bar chart: one row per category, one bar per group.
// Non-finite values render as a "—" instead of an empty bar that could read as 0.
export function drawBarGroups(canvas, opts) {
  const groups = opts.groups || [];
  const categories = opts.categories || [];
  if (!categories.length || !groups.length) { drawEmpty(canvas, opts.title || '', opts.unit || ''); return; }
  const { ctx, w, h } = prepCanvas(canvas);
  const pad = drawBase(ctx, w, h, opts.title || '', opts.unit || '');
  const labelW = 108;
  const pw = w - pad.l - pad.r - labelW;
  const ph = h - pad.t - pad.b;
  let vmax = 0;
  for (const g of groups) for (const v of g.values) if (Number.isFinite(v)) vmax = Math.max(vmax, v);
  if (!(vmax > 0)) vmax = 1;
  const rowH = ph / Math.max(categories.length, 1);
  const barH = Math.min(8, Math.max(3, (rowH - 8) / Math.max(groups.length, 1)));
  ctx.font = '9px Inter, Segoe UI, sans-serif';
  for (let c = 0; c < categories.length; c++) {
    const y0 = pad.t + rowH * c;
    ctx.fillStyle = '#9FB0BF';
    ctx.fillText(String(categories[c]).slice(0, 16), pad.l, y0 + rowH / 2 + 3);
    for (let g = 0; g < groups.length; g++) {
      const grp = groups[g];
      const v = grp.values[c];
      const y = y0 + 4 + g * barH;
      ctx.fillStyle = 'rgba(120, 145, 165, 0.12)';
      ctx.fillRect(pad.l + labelW, y, pw, barH - 1);
      if (!Number.isFinite(v)) {
        ctx.fillStyle = AXIS_TEXT;
        ctx.fillText('—', pad.l + labelW + 3, y + barH - 2);
        continue;
      }
      ctx.fillStyle = grp.color || PALETTE[g % PALETTE.length];
      ctx.fillRect(pad.l + labelW, y, Math.max(1, (v / vmax) * pw), barH - 1);
      ctx.fillStyle = '#C7D3DD';
      const tx = pad.l + labelW + Math.max(1, (v / vmax) * pw) + 3;
      if (tx < w - pad.r - 10) ctx.fillText(tickLabel(v), tx, y + barH - 2);
    }
  }
  // Legend at top-right.
  let lx = w - pad.r;
  ctx.textAlign = 'right';
  for (let g = groups.length - 1; g >= 0; g--) {
    const label = groups[g].name;
    const tw = ctx.measureText(label).width;
    ctx.fillStyle = '#9FB0BF';
    ctx.fillText(label, lx, 12);
    ctx.fillStyle = groups[g].color || PALETTE[g % PALETTE.length];
    ctx.fillRect(lx - tw - 10, 8, 7, 3);
    lx -= tw + 20;
  }
  ctx.textAlign = 'left';
}

function finiteOrNaN(v) {
  return Number.isFinite(v) ? v : NaN;
}

function currentTimeOf(frames, index) {
  if (!frames.length) return NaN;
  const i = Math.max(0, Math.min(frames.length - 1, index));
  const f = frames[i];
  return f && Number.isFinite(f.t) ? f.t : NaN;
}

export function drawPositionPlot(canvas, data, index) {
  const frames = data.frames || [];
  if (!frames.length) return;
  const times = frames.map((f) => finiteOrNaN(f.t));
  const pos = frames.map((f) => (Number.isFinite(f.pos_err) ? f.pos_err * 1000 : NaN));
  const rot = frames.map((f) => (Number.isFinite(f.rot_err) ? f.rot_err * 1000 : NaN));
  drawLinePlot(canvas, {
    title: plotText('position'),
    unit: 'mm / mrad',
    times,
    series: [
      { name: plotText('pos'), color: '#2DD4BF', values: pos },
      { name: plotText('rot'), color: '#C77DFF', values: rot },
    ],
    currentTime: currentTimeOf(frames, index),
    zeroLine: true,
  });
}

export function drawForcePlot(canvas, data, index) {
  const frames = data.frames || [];
  if (!frames.length) return;
  const times = frames.map((f) => finiteOrNaN(f.t));
  const ft = frames.map((f) => finiteOrNaN(f.ftn));
  const fe = frames.map((f) => finiteOrNaN(f.fen));
  const fd = frames.map((f) => finiteOrNaN(f.fdes));
  let maxAbs = 0;
  for (let i = 0; i < frames.length; i++) {
    if (Number.isFinite(ft[i])) maxAbs = Math.max(maxAbs, Math.abs(ft[i]));
    if (Number.isFinite(fe[i])) maxAbs = Math.max(maxAbs, Math.abs(fe[i]));
    if (Number.isFinite(fd[i])) maxAbs = Math.max(maxAbs, Math.abs(fd[i]));
  }
  const isContact = maxAbs > 0.15 || data.experiment === 'surface' || data.experiment === 'peg_in_hole';
  drawLinePlot(canvas, {
    title: plotText('force'),
    unit: 'N',
    times,
    series: isContact
      ? [
          { name: plotText('trueN'), color: '#E34848', values: ft },
          { name: plotText('estimate'), color: '#2DD4BF', values: fe, dash: [4, 2] },
          { name: plotText('desired'), color: '#57C78B', values: fd, dash: [2, 3] },
        ]
      : [{ name: plotText('normal'), color: '#7D8B99', values: ft }],

    currentTime: currentTimeOf(frames, index),
    zeroLine: true,
    note: isContact ? '' : plotText('free'),
  });
}

export function drawJointPositionPlot(canvas, data, index) {
  const frames = data.frames || [];
  if (!frames.length) return;
  const times = frames.map((f) => finiteOrNaN(f.t));
  const series = [];
  for (let j = 0; j < 7; j++) {
    series.push({
      name: 'q' + (j + 1), color: JOINT_COLORS[j],
      values: frames.map((f) => (Array.isArray(f.q) ? finiteOrNaN(f.q[j]) : NaN)),
    });
  }
  drawLinePlot(canvas, { title: plotText('joint'), unit: 'rad', times, series, currentTime: currentTimeOf(frames, index), zeroLine: true });
}

export function drawTorquePlot(canvas, data, index) {
  const frames = data.frames || [];
  if (!frames.length) return;
  const times = frames.map((f) => finiteOrNaN(f.t));
  const series = [];
  for (let j = 0; j < 7; j++) {
    series.push({
      name: 'τ' + (j + 1),
      color: JOINT_COLORS[j % JOINT_COLORS.length],
      values: frames.map((f) => (f.tau && Array.isArray(f.tau) ? finiteOrNaN(f.tau[j]) : NaN)),
    });
  }
  drawLinePlot(canvas, {
    title: plotText('torque'),
    unit: 'N·m',
    times,
    series,
    currentTime: currentTimeOf(frames, index),
    zeroLine: true,
  });
}
