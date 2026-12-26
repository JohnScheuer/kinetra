// KINETRA Control Center controller.
// Every value shown is read from a real JSON file (results/…) or, for the
// provenance/benchmark text, from the run directories recorded in Phase 3.
// Missing or invalid data renders as UNKNOWN / "—", never as a healthy value.
import { KinetraScene } from './scene.js';
import { drawLinePlot, drawPositionPlot, drawForcePlot, drawTorquePlot, drawJointPositionPlot, drawBarGroups, setPlotLanguage, plotLabel, drawEmpty } from './plots.js';
import {
  SUMMARY_PATH, RECORDINGS, DERIVED_REPLAYS, derivedReplayEntry, BENCH_EVIDENCE,
  CONTACT_NAMES, PHASE_NAMES, fetchJson, tryFetchJson, isFiniteNumber, num, fmt,
  safetyState, faultText, verdictOf, verdictClass, parseSummary, validateRecording,
  recordingProvenance, verdictForRecording, latencyStats,
} from './data.js';
import { initI18n, t, setLang, onLangChange, applyTranslations, getLang } from './i18n.js';

const VARIANT_COLOR = { hybrid: '#2DD4BF', lowbw: '#F0A54C', adaptive: '#E34848' };
const VARIANT_KEY = { hybrid: 'compare.hybrid', lowbw: 'compare.lowbw', adaptive: 'compare.adaptive' };
const PLOT_REDRAW_MS = 90;

const state = {
  view: 'replay',
  entry: null,
  data: null,
  frames: [],
  frameIndex: 0,
  playing: false,
  speed: 1,
  simT: 0,
  lastTs: 0,
  lastPlotTs: 0,
  loadToken: 0,
  options: { trajectory: true, target: true, force: true, frames: true, trail: true },
  summary: null,
  summaryError: null,
  summaryTried: false,
  summaryPromise: null,
  compareScenario: null,
  compareReady: false,
  perf: null,
  perfPromise: null,
  showcase: null,
  showcaseScene: null,
};

let scene = null;

function $(id) { return document.getElementById(id); }

function clear(node) {
  if (!node) return;
  while (node.firstChild) node.removeChild(node.firstChild);
}

function el(tag, cls, text) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text !== undefined && text !== null) e.textContent = text;
  return e;
}

function setText(id, text) {
  const e = $(id);
  if (!e) return;
  e.removeAttribute('data-i18n');
  e.textContent = text;
}

function setTag(id, text, cls) {
  const e = $(id);
  if (!e) return;
  e.removeAttribute('data-i18n');
  e.className = 'tag' + (cls ? ' ' + cls : '');
  e.textContent = text;
}

function kb(n) {
  if (!isFiniteNumber(n)) return '—';
  if (Math.abs(n) >= 1e6) return n.toExponential(2);
  if (Math.abs(n) >= 1000) return n.toFixed(0);
  return n.toFixed(2);
}

function basename(p) {
  if (typeof p !== 'string') return '—';
  const parts = p.split('/');
  return parts[parts.length - 1] || p;
}

function showLoading(text) {
  const o = $('loadingOverlay');
  if (text) setText('loadingText', text);
  if (o) o.classList.remove('hidden');
}

function hideLoading() {
  const o = $('loadingOverlay');
  if (o) o.classList.add('hidden');
}

// ---------------------------------------------------------------------------
// Replay view
// ---------------------------------------------------------------------------

function buildReplayButtons() {
  for (const rec of RECORDINGS) {
    const host = $('variants-' + rec.group);
    if (!host) continue;
    const btn = el('button', 'exp-btn');
    btn.dataset.id = rec.id;
    btn.appendChild(el('span', null, rec.label));
    btn.appendChild(el('small', null, rec.sub));
    btn.title = rec.label + ' · ' + rec.sub;
    btn.addEventListener('click', () => loadRecording(rec));
    host.appendChild(btn);
  }
  const hostE = $('variants-E');
  for (const name of DERIVED_REPLAYS) {
    const entry = derivedReplayEntry(name);
    const btn = el('button', 'exp-btn derived');
    btn.dataset.id = entry.id;
    btn.appendChild(el('span', null, entry.label));
    btn.appendChild(el('small', 'v-tag v-' + entry.variant, entry.variant));
    btn.title = entry.label + ' · ' + entry.variant;
    btn.addEventListener('click', () => loadRecording(entry));
    hostE.appendChild(btn);
  }
}

// A browser cannot list a directory: probe each derived replay and hide the
// ones that are not on disk, reporting honestly when none is found.
function probeDerivedReplays() {
  let found = 0;
  let checked = 0;
  const total = DERIVED_REPLAYS.length;
  DERIVED_REPLAYS.forEach((name) => {
    const entry = derivedReplayEntry(name);
    fetch(entry.file, { method: 'HEAD', cache: 'no-store' })
      .then((res) => {
        // 405 = server refuses HEAD; keep the button (load will report the truth).
        if (!res.ok && res.status !== 405) hideDerivedButton(entry);
        else found += 1;
      })
      .catch(() => hideDerivedButton(entry))
      .then(() => {
        checked += 1;
        if (checked === total && found === 0) {
          const miss = $('variantsEMissing');
          if (miss) miss.classList.remove('hidden');
        }
      });
  });
}

function hideDerivedButton(entry) {
  const btn = document.querySelector('.exp-btn[data-id="' + entry.id + '"]');
  if (btn) btn.classList.add('hidden');
}

function markActiveButton(entry) {
  const btns = document.querySelectorAll('.exp-btn');
  for (let i = 0; i < btns.length; i++) {
    const on = entry && btns[i].dataset.id === entry.id;
    btns[i].classList.toggle('active', !!on);
  }
}

function stopPlayback() {
  state.playing = false;
  state.lastTs = 0;
  updatePlayButton();
}

function updatePlayButton() {
  const b = $('playBtn');
  if (!b) return;
  b.textContent = state.playing ? '⏸' : '▶';
  b.title = state.playing ? t('timeline.pause') : t('timeline.play');
}

function showLoadFailure(entry, message) {
  state.entry = entry;
  state.data = null;
  state.frames = [];
  state.frameIndex = 0;
  stopPlayback();
  markActiveButton(null);
  if (scene) scene.loadRecording({ frames: [], scene: {} });
  const slider = $('frameSlider');
  if (slider) { slider.min = '0'; slider.max = '0'; slider.value = '0'; slider.disabled = true; }
  setText('summaryController', '—');
  setText('summaryScenario', entry ? entry.label : '—');
  setText('summaryText', t('common.loadError') + ' ' + (entry ? entry.label : '') + ' ' + t('common.dash') + ' ' + message);
  clear($('metricGrid'));
  setText('notesBox', t('common.serverHint'));
  setTag('replaySourceTag', t('badge.unknown'), 'unknown');
  setText('hudExperiment', '—');
  setText('hudTime', '—');
  setText('hudContact', t('common.unknown'));
  setText('hudPhase', t('common.unknown'));
  setTag('safetyTag', t('status.unknown'));
  setSafetyCard('UNKNOWN');
  setText('safetyState', t('status.unknown'));
  setText('contactState', t('common.unknown'));
  setText('inContact', t('common.unknown'));
  setText('phaseName', t('common.unknown'));
  setText('toolContacts', t('common.unknown'));
  setText('faultBits', t('common.unknown'));
  ['latCtrlMed', 'latCtrlP95', 'latCtrlMax', 'latTickP95', 'latFrames',
    'latCtrlPeriod', 'latPhysDt', 'latSample', 'latPlayback'].forEach((id) => setText(id, '—'));
  setText('posPlotTag', '—');
  setText('forcePlotTag', '—');
  const empty = { title: '', unit: '', times: [], series: [] };
  drawLinePlot($('posPlot'), empty);
  drawLinePlot($('forcePlot'), empty);
  drawLinePlot($('torquePlot'), empty);
}

function loadRecording(entry) {
  const token = ++state.loadToken;
  stopPlayback();
  showLoading(t('loading.default'));
  tryFetchJson(entry.file).then((res) => {
    if (token !== state.loadToken) return;
    hideLoading();
    if (!res.ok) { showLoadFailure(entry, res.error); return; }
    const data = res.data;
    const problems = validateRecording(data);
    if (!Array.isArray(data.frames) || data.frames.length === 0) {
      showLoadFailure(entry, problems.join('; ') || 'invalid recording');
      return;
    }
    state.entry = entry;
    state.data = data;
    state.frames = data.frames;
    state.frameIndex = 0;
    state.simT = isFiniteNumber(data.frames[0].t) ? data.frames[0].t : 0;
    state.problems = problems;
    if (entry.local) state.sourceKind = 'offline';
    else if (entry.derived || recordingProvenance(data)) state.sourceKind = 'derived';
    else state.sourceKind = 'real';

    if (scene) {
      scene.loadRecording(data);
      scene.setOptions(state.options);
    }
    const slider = $('frameSlider');
    slider.min = '0';
    slider.max = String(state.frames.length - 1);
    slider.value = '0';
    slider.disabled = false;
    markActiveButton(entry);
    updatePlayButton();
    renderRecordingSummary();
    renderLatency();
    updateFrame(0, true);
  });
}

function renderRecordingSummary() {
  const data = state.data;
  const entry = state.entry;
  if (!data) return;
  setText('summaryController', (data.config && data.config.controller) || '—');
  setText('summaryScenario', entry.scenario || data.experiment || entry.label);
  const prov = recordingProvenance(data);
  if (state.sourceKind === 'offline') setTag('replaySourceTag', t('badge.offline'), '');
  else if (state.sourceKind === 'derived') setTag('replaySourceTag', t('badge.derived'), '');
  else setTag('replaySourceTag', t('badge.real'), '');

  setText('summaryText', typeof data.summary === 'string' && data.summary ? data.summary : '—');
  renderMetricCards(prov);

  // Engineering notes: provenance block for derived replays, integrity for the rest.
  const notes = $('notesBox');
  clear(notes);
  if (prov) {
    appendNote(notes, t('notes.provenance'), null);
    appendProv(notes, t('notes.source'), prov.source_csv || t('notes.unknown'));
    appendProv(notes, t('notes.controller'), (data.config && data.config.controller) || t('notes.unknown'));
    appendProv(notes, t('notes.seed'), (data.config && isFiniteNumber(data.config.seed)) ? String(data.config.seed) : ((prov.scenario && prov.scenario.seed) || t('notes.unknown')));
    appendProv(notes, t('notes.downsample'), (prov.reconstruction && isFiniteNumber(prov.reconstruction.downsample_s)) ? prov.reconstruction.downsample_s + ' s' : t('notes.unknown'));
    appendProv(notes, t('notes.fkDeviation'), (prov.reconstruction && isFiniteNumber(prov.reconstruction.max_fk_tcp_deviation_m)) ? prov.reconstruction.max_fk_tcp_deviation_m.toExponential(2) + ' m' : t('notes.unknown'));
    appendProv(notes, t('notes.terminal'), prov.reconstruction ? String(prov.reconstruction.terminal_frame || t('notes.unknown')) : t('notes.unknown'));
    appendProv(notes, t('notes.generator'), prov.generator || t('notes.unknown'));
    appendProv(notes, t('notes.note'), prov.note || t('notes.unknown'));
  } else {
    appendNote(notes, t('notes.integrity'), null);
    appendProv(notes, t('notes.source'), entry.file ? basename(entry.file) : t('notes.unknown'));
    appendProv(notes, t('notes.controller'), (data.config && data.config.controller) || t('notes.unknown'));
    appendProv(notes, t('notes.seed'), (data.config && isFiniteNumber(data.config.seed)) ? String(data.config.seed) : t('notes.unknown'));
    const sm = parseSummary(data.summary || '');
    appendProv(notes, 'status', sm.status !== undefined ? sm.status : t('notes.unknown'));
    appendProv(notes, 'fault', sm.fault !== undefined ? sm.fault : t('notes.unknown'));
    if (data.planner) appendProv(notes, 'planner', JSON.stringify(data.planner).slice(0, 120));
    appendProv(notes, t('notes.integrity'), state.problems.length ? state.problems.join('; ') : t('notes.none'));
  }
}

function appendNote(host, text, cls) {
  const h = el('h4', null, text);
  host.appendChild(h);
}

function appendProv(host, key, value) {
  const row = el('div', 'prov-kv');
  row.appendChild(el('span', null, key));
  row.appendChild(el('b', null, value));
  host.appendChild(row);
}

function renderMetricCards(prov) {
  const host = $('metricGrid');
  clear(host);
  const data = state.data;
  if (!data) return;
  const sm = parseSummary(data.summary || '');
  const cards = [];
  if (prov) {
    if (prov.reconstruction && isFiniteNumber(prov.reconstruction.max_fk_tcp_deviation_m)) {
      cards.push(['FK TCP dev', prov.reconstruction.max_fk_tcp_deviation_m.toExponential(2) + ' m']);
    }
    if (sm.force_err_rms) cards.push(['force err RMS', sm.force_err_rms]);
    if (sm.peak_force) cards.push(['peak force', sm.peak_force]);
    if (sm.contact_duty) cards.push(['contact duty', sm.contact_duty]);
    if (sm.stable_samples) cards.push(['stable samples', sm.stable_samples]);
    if (sm.terminal_safety_state) cards.push(['terminal safety', sm.terminal_safety_state]);
  } else {
    const order = ['rms_pos_err', 'max_pos_err', 'rms_rot_err', 'mean_true_force', 'force_err_rms', 'peak_force', 'contact_duty', 'settling_s', 'insertion_depth', 'insert_force_mean', 'plan_ms', 'nodes', 'min_clearance', 'link_collisions', 'tcp_length'];
    for (const k of order) {
      if (sm[k] !== undefined && cards.length < 8) cards.push([k.replace(/_/g, ' '), sm[k]]);
    }
  }
  if (cards.length === 0) {
    host.appendChild(el('div', 'metric-card', t('notes.unknown')));
    return;
  }
  for (const c of cards) {
    const card = el('div', 'metric-card');
    card.appendChild(el('small', null, c[0]));
    card.appendChild(el('b', null, c[1]));
    host.appendChild(card);
  }
}

function renderLatency() {
  const s = latencyStats(state.frames);
  setText('latCtrlMed', isFiniteNumber(s.ctrlMedian) ? fmt(s.ctrlMedian, 2) + ' µs' : '—');
  setText('latCtrlP95', isFiniteNumber(s.ctrlP95) ? fmt(s.ctrlP95, 2) + ' µs' : '—');
  setText('latCtrlMax', isFiniteNumber(s.ctrlMax) ? fmt(s.ctrlMax, 2) + ' µs' : '—');
  setText('latTickP95', isFiniteNumber(s.tickP95) ? fmt(s.tickP95, 2) + ' µs' : '—');
  setText('latFrames', String(s.frames));

  // Controller period: exported per recording as config.control_dt (seconds).
  const controlDt = state.data && state.data.config ? state.data.config.control_dt : undefined;
  setText('latCtrlPeriod', isFiniteNumber(controlDt) ? fmt(controlDt * 1000, 3) + ' ms' : '—');

  // Physics timestep: only known from experiment_summary.json, which declares
  // it once for the simulation. Never inferred from frame spacing.
  const physicsDt = state.summary ? state.summary.physics_dt : undefined;
  setText('latPhysDt', isFiniteNumber(physicsDt) ? fmt(physicsDt * 1000, 3) + ' ms' : '—');

  // Recording sample interval: median spacing between stored frames. This is
  // what the file contains; it is 10 ms in downsampled exports even though the
  // controller ran at 1 ms.
  setText('latSample', isFiniteNumber(s.dt) ? fmt(s.dt * 1000, 2) + ' ms' : '—');

  setText('latPlayback', fmt(state.speed, 2) + '×');
}

function setSafetyCard(kind) {
  const card = $('safetyCard');
  if (!card) return;
  card.className = 'status-card' + (kind === 'NORMAL' ? ' normal' : kind === 'FAULTED' ? ' fault' : ' unknown');
}

function updateFrame(index, forcePlots) {
  if (!state.frames.length) return;
  const n = state.frames.length;
  const idx = Math.max(0, Math.min(n - 1, index));
  state.frameIndex = idx;
  const f = state.frames[idx];
  if (scene) scene.setFrame(idx);

  setText('hudExperiment', (state.data && state.data.experiment) || '—');
  setText('hudTime', isFiniteNumber(f.t) ? fmt(f.t, 2) + ' s' : '—');
  const csName = isFiniteNumber(f.cs) && CONTACT_NAMES[f.cs] ? CONTACT_NAMES[f.cs] : null;
  if (!csName) setText('hudContact', t('common.unknown'));
  else setText('hudContact', csName);
  const phName = isFiniteNumber(f.ph) && PHASE_NAMES[f.ph] ? PHASE_NAMES[f.ph] : null;
  setText('hudPhase', phName || t('common.unknown'));
  const term = $('hudTerminal');
  if (term) term.classList.toggle('hidden', idx !== n - 1);

  // Tri-state safety: validity 0 → UNKNOWN, positive fault evidence wins.
  const ss = safetyState(f);
  setText('safetyState', ss.state === 'NORMAL' ? t('status.normal') : ss.state === 'FAULTED' ? t('status.faulted') : t('status.unknown'));
  setText('safetyTag', ss.state === 'NORMAL' ? t('status.normal') : ss.state === 'FAULTED' ? t('status.faulted') : t('status.unknown'));
  setSafetyCard(ss.state);
  const tag = $('safetyTag');
  if (tag) tag.className = 'tag tag-state ' + (ss.state === 'NORMAL' ? 'ok' : ss.state === 'FAULTED' ? 'fail' : 'unknown');

  // Fault bits only when the fault field is valid.
  if (f.fault_valid === 1 && isFiniteNumber(f.fault)) setText('faultBits', faultText(f.fault));
  else setText('faultBits', t('common.unknown'));

  // Contact card + tri-state in-contact.
  if (csName) {
    setText('contactState', csName);
    $('contactCard').className = 'status-card' + (f.cs === 3 ? ' contact-on' : '');
  } else {
    setText('contactState', t('common.unknown'));
    $('contactCard').className = 'status-card unknown';
  }
  if (isFiniteNumber(f.contacts)) setText('inContact', f.contacts > 0 ? t('status.yes') : t('status.no'));
  else setText('inContact', t('common.unknown'));
  setText('toolContacts', isFiniteNumber(f.contacts) ? String(f.contacts) : t('common.unknown'));
  setText('phaseName', phName || t('common.unknown'));

  // Timeline readouts.
  const slider = $('frameSlider');
  if (slider && String(slider.value) !== String(idx)) slider.value = String(idx);
  setText('timeCurrent', isFiniteNumber(f.t) ? fmt(f.t, 2) + ' s' : '—');
  const last = state.frames[n - 1];
  setText('timeTotal', last && isFiniteNumber(last.t) ? fmt(last.t, 2) + ' s' : '—');

  const now = performance.now();
  if (forcePlots || !state.playing || now - state.lastPlotTs > PLOT_REDRAW_MS) {
    state.lastPlotTs = now;
    drawReplayPlots();
  }
}

function drawReplayPlots() {
  if (!state.data) return;
  drawPositionPlot($('posPlot'), state.data, state.frameIndex);
  drawForcePlot($('forcePlot'), state.data, state.frameIndex);
  drawTorquePlot($('torquePlot'), state.data, state.frameIndex);
  drawJointPositionPlot($('jointPlot'), state.data, state.frameIndex);
  setText('posPlotTag', 'pos · rot · ' + t('common.mm'));
  setText('forcePlotTag', 'N');
}

function stepFrame(delta) {
  if (!state.frames.length) return;
  stopPlayback();
  updateFrame(state.frameIndex + delta, true);
}

function togglePlay() {
  if (!state.frames.length) return;
  if (state.playing) { stopPlayback(); return; }
  if (state.frameIndex >= state.frames.length - 1) updateFrame(0, true);
  state.playing = true;
  state.lastTs = 0;
  updatePlayButton();
}

function tick(ts) {
  requestAnimationFrame(tick);
  if (!state.playing || !state.frames.length) return;
  const f = state.frames[state.frameIndex];
  if (!state.lastTs) { state.lastTs = ts; return; }
  const dt = Math.min(0.1, (ts - state.lastTs) / 1000);
  state.lastTs = ts;
  const ft = isFiniteNumber(f.t) ? f.t : state.simT;
  state.simT = ft + dt * state.speed;
  let idx = state.frameIndex;
  while (idx + 1 < state.frames.length && isFiniteNumber(state.frames[idx + 1].t) && state.frames[idx + 1].t <= state.simT) idx += 1;
  if (idx !== state.frameIndex) updateFrame(idx, false);
  if (state.frameIndex >= state.frames.length - 1) {
    stopPlayback();
  }
}

function wireReplay() {
  $('playBtn').addEventListener('click', togglePlay);
  $('restartBtn').addEventListener('click', () => { stopPlayback(); updateFrame(0, true); });
  $('stepBackBtn').addEventListener('click', () => stepFrame(-1));
  $('stepFwdBtn').addEventListener('click', () => stepFrame(1));
  $('speedSelect').addEventListener('change', (e) => {
    state.speed = Number(e.target.value) || 1;
    renderLatency();
  });
  $('frameSlider').addEventListener('input', (e) => { stopPlayback(); updateFrame(Number(e.target.value), true); });
  $('resetCameraBtn').addEventListener('click', () => { if (scene) scene.resetCamera(); });
  const optMap = { optTrajectory: 'trajectory', optTarget: 'target', optForce: 'force', optFrames: 'frames', optTrail: 'trail' };
  Object.keys(optMap).forEach((id) => {
    $(id).addEventListener('change', (e) => {
      state.options[optMap[id]] = e.target.checked;
      if (scene) scene.setOptions(state.options);
      if (scene) scene.setFrame(state.frameIndex);
    });
  });
  $('missionSearch').addEventListener('input', (e) => {
    const query = e.target.value.trim().toLowerCase();
    document.querySelectorAll('.exp-btn').forEach((button) => {
      button.classList.toggle('hidden', !!query && button.textContent.toLowerCase().indexOf(query) < 0);
    });
  });
  $('fileInput').addEventListener('change', (e) => {
    const file = e.target.files && e.target.files[0];
    if (!file) return;
    const reader = new FileReader();
    reader.onload = () => {
      let data = null;
      try { data = JSON.parse(String(reader.result)); } catch (err) {
        showLoadFailure({ id: 'local', label: file.name, file: '' }, String(err && err.message ? err.message : err));
        return;
      }
      const entry = { id: 'local_' + file.name, group: 'local', label: file.name, sub: 'local file', file: '', local: true, scenario: (data && data.experiment) || file.name };
      const problems = validateRecording(data);
      if (!data || !Array.isArray(data.frames) || data.frames.length === 0) {
        showLoadFailure(entry, problems.join('; ') || 'invalid recording');
        return;
      }
      const keepToken = ++state.loadToken;
      state.entry = entry;
      state.data = data;
      state.frames = data.frames;
      state.frameIndex = 0;
      state.simT = isFiniteNumber(data.frames[0].t) ? data.frames[0].t : 0;
      state.problems = problems;
      state.sourceKind = 'offline';
      if (scene) { scene.loadRecording(data); scene.setOptions(state.options); }
      const slider = $('frameSlider');
      slider.min = '0'; slider.max = String(data.frames.length - 1); slider.value = '0'; slider.disabled = false;
      markActiveButton(null);
      switchView('replay');
      updatePlayButton();
      renderRecordingSummary();
      renderLatency();
      updateFrame(0, true);
      void keepToken;
    };
    reader.onerror = () => showLoadFailure({ id: 'local', label: file.name }, 'read error');
    reader.readAsText(file);
  });
}

// ---------------------------------------------------------------------------
// experiment_summary.json
// ---------------------------------------------------------------------------

function ensureSummary() {
  if (state.summaryPromise) return state.summaryPromise;
  state.summaryTried = true;
  state.summaryPromise = tryFetchJson(SUMMARY_PATH, { cache: 'memory' }).then((res) => {
    if (res.ok) state.summary = res.data;
    else state.summaryError = res.error;
    return res;
  });
  return state.summaryPromise;
}

// ---------------------------------------------------------------------------
// Compare view
// ---------------------------------------------------------------------------

function surfaceName(name) {
  return String(name || '').replace(/^surface_/, '').replace(/_/g, ' ');
}

function renderCompare() {
  const ms = state.summary && state.summary.E_multiseed;
  const scenariosHost = $('compareScenarios');
  clear(scenariosHost);
  if (!ms || !Array.isArray(ms.scenarios) || ms.scenarios.length === 0) {
    setTag('compareSourceTag', t('common.unknown'), 'unknown');
    setTag('compareSeedsTag', '—');
    setText('compareScenarioTitle', '—');
    setTag('compareKindTag', t('common.unknown'), 'unknown');
    setText('compareTableBody', '');
    clear($('compareTableBody'));
    clear($('compareRunsBody'));
    clear($('compareHighlights'));
    drawEmpty($('compareChart'), t('plot.compareTitle'), 'N');
    return;
  }
  setTag('compareSourceTag', 'experiment_summary.json', '');
  const seeds = Array.isArray(ms.evaluation_seeds) ? ms.evaluation_seeds.join('–') : '—';
  setTag('compareSeedsTag', t('compare.seeds') + ': ' + seeds, '');
  if (!state.compareScenario || !ms.scenarios.some((s) => s.name === state.compareScenario)) {
    state.compareScenario = ms.scenarios[0].name;
  }
  for (const s of ms.scenarios) {
    const btn = el('button', 'scenario-btn' + (s.name === state.compareScenario ? ' active' : ''), surfaceName(s.name));
    btn.title = s.name;
    btn.addEventListener('click', () => { state.compareScenario = s.name; renderCompare(); });
    scenariosHost.appendChild(btn);
  }
  const current = ms.scenarios.filter((s) => s.name === state.compareScenario)[0] || ms.scenarios[0];
  renderCompareScenario(current);
  renderVerdictTable();
}

function renderCompareScenario(scenario) {
  setText('compareScenarioTitle', surfaceName(scenario.name));
  setTag('compareKindTag', t('compare.multiSeedTag'), '');
  const body = $('compareTableBody');
  clear(body);
  const aggregates = Array.isArray(scenario.aggregate) ? scenario.aggregate : [];
  for (const a of aggregates) {
    const tr = el('tr');
    const nameTd = el('td', 'name');
    nameTd.appendChild(el('span', null, t(VARIANT_KEY[a.variant] || a.variant)));
    tr.appendChild(nameTd);
    const vTd = el('td');
    const bits = [];
    if (isFiniteNumber(a.pass) && a.pass > 0) bits.push(el('span', 'ok', String(a.pass) + ' ' + t('compare.pass')));
    if (isFiniteNumber(a.degraded) && a.degraded > 0) bits.push(el('span', 'warn', String(a.degraded) + ' ' + t('compare.degraded')));
    if (isFiniteNumber(a.fail) && a.fail > 0) bits.push(el('span', 'fail', String(a.fail) + ' ' + t('compare.fail')));
    if (bits.length === 0) vTd.appendChild(el('span', 'unknown', 'n=' + fmt(a.n, 0)));
    bits.forEach((b, i) => { if (i) vTd.appendChild(document.createTextNode(' · ')); vTd.appendChild(b); });
    tr.appendChild(vTd);
    tr.appendChild(el('td', 'num', fmt(a.force_err_rms_mean_N, 4)));
    tr.appendChild(el('td', 'num', fmt(a.peak_normal_force_max_N, 3)));
    tr.appendChild(el('td', 'num', fmt(a.contact_duty_mean, 2)));
    body.appendChild(tr);
  }
  // Evidence cards compare the explicit single-seed Phase 3 E result, not the
  // multi-seed aggregate, and only render when both measurements are present.
  const highlights = $('compareHighlights');
  clear(highlights);
  const historical = Array.isArray(state.summary.E) ? state.summary.E : [];
  const hybridHigh = historical.filter((r) => r.name === 'surface_high_friction_mu0p7')[0];
  const adaptiveHigh = historical.filter((r) => r.name === 'surface_high_friction_mu0p7_adaptive')[0];
  if (hybridHigh && adaptiveHigh && isFiniteNumber(hybridHigh.force_err_rms_N) && isFiniteNumber(adaptiveHigh.force_err_rms_N) && hybridHigh.force_err_rms_N !== 0) {
    const reduction = (hybridHigh.force_err_rms_N - adaptiveHigh.force_err_rms_N) / hybridHigh.force_err_rms_N * 100;
    const card = el('article', 'compare-highlight');
    card.appendChild(el('small', null, t('compare.highFriction')));
    card.appendChild(el('b', null, fmt(reduction, 1) + '%'));
    card.appendChild(el('p', null, t('compare.singleSeedTag') + ' · ' + fmt(hybridHigh.force_err_rms_N, 3) + ' → ' + fmt(adaptiveHigh.force_err_rms_N, 3) + ' N'));
    highlights.appendChild(card);
  }
  // Chart: RMS across every scenario, one group per controller variant.
  const ms = state.summary.E_multiseed;
  const categories = ms.scenarios.map((s) => surfaceName(s.name));
  const groups = ['hybrid', 'lowbw', 'adaptive'].map((variant) => ({
    name: t(VARIANT_KEY[variant]),
    color: VARIANT_COLOR[variant],
    values: ms.scenarios.map((s) => {
      const agg = (s.aggregate || []).filter((a) => a.variant === variant)[0];
      return agg ? num(agg.force_err_rms_mean_N) : NaN;
    }),
  }));
  drawBarGroups($('compareChart'), { title: plotLabel('compare'), unit: 'N', categories, groups });

  const runsBody = $('compareRunsBody');
  clear(runsBody);
  for (const r of scenario.runs || []) {
    const tr = el('tr');
    tr.appendChild(el('td', null, t(VARIANT_KEY[r.variant] || r.variant)));
    tr.appendChild(el('td', 'num', isFiniteNumber(r.seed) ? String(Math.trunc(r.seed)) : '—'));
    const v = verdictOf(r);
    tr.appendChild(el('td', null, null)).appendChild(el('span', verdictClass(v), v));
    tr.appendChild(el('td', 'num', fmt(r.force_err_rms_N, 4)));
    tr.appendChild(el('td', 'num', fmt(r.peak_normal_force_N, 3)));
    tr.appendChild(el('td', 'num', fmt(r.contact_duty, 2)));
    runsBody.appendChild(tr);
  }
}

function renderVerdictTable() {
  const body = $('verdictTableBody');
  clear(body);
  const s = state.summary;
  if (!s) {
    const tr = el('tr');
    const td = el('td', 'unknown', t('verdicts.missing'));
    td.colSpan = 3;
    tr.appendChild(td);
    body.appendChild(tr);
    return;
  }
  const rows = [];
  for (const a of s.A || []) {
    rows.push({
      condition: 'A · ' + (a.controller || '?'),
      verdict: verdictOf(a),
      metricText: 'rms pos ' + fmt(isFiniteNumber(a.rms_pos_err_m) ? a.rms_pos_err_m * 1000 : NaN, 3) + ' mm · rms rot ' + fmt(isFiniteNumber(a.rms_rot_err_rad) ? a.rms_rot_err_rad * 1000 : NaN, 2) + ' mrad',
    });
  }
  for (const b of s.B || []) {
    rows.push({
      condition: 'B · ' + (b.name || '?'),
      verdict: verdictOf(b),
      metricText: 'RMS ' + fmt(b.force_err_rms_N, 3) + ' N · peak ' + fmt(b.peak_normal_force_N, 3) + ' N',
    });
  }
  for (const c of s.C || []) {
    rows.push({
      condition: 'C · ' + (c.name || '?'),
      verdict: verdictOf(c),
      metricText: 'depth ' + fmt(c.insertion_depth_mm, 2) + ' mm · peak ' + fmt(c.peak_normal_force_N, 3) + ' N',
    });
  }
  if (s.D && typeof s.D === 'object' && !Array.isArray(s.D)) {
    rows.push({ condition: 'D · obstacle_planning', verdict: verdictOf(s.D), metricText: 'plan ' + fmt(s.D.plan_ms, 2) + ' ms · collisions ' + fmt(s.D.link_collisions, 0) });
  }
  for (const e of s.E || []) {
    // Only the base scenarios here; the suffixed controller variants are in Compare.
    if (/_(adaptive|lowbw)$/.test(e.name || '')) continue;
    const isPeg = e.kind === 'peg';
    rows.push({
      condition: 'E · ' + (e.name || '?'),
      verdict: verdictOf(e),
      metricText: isPeg ? 'depth ' + fmt(e.insertion_depth_mm, 2) + ' mm · peak ' + fmt(e.peak_normal_force_N, 3) + ' N' : 'RMS ' + fmt(e.force_err_rms_N, 4) + ' N · duty ' + fmt(e.contact_duty, 2),
    });
  }
  for (const r of rows) {
    const tr = el('tr');
    tr.appendChild(el('td', 'name', r.condition));
    const vTd = el('td');
    vTd.appendChild(el('span', verdictClass(r.verdict), r.verdict));
    tr.appendChild(vTd);
    tr.appendChild(el('td', r.metricText));
    body.appendChild(tr);
  }
}

// ---------------------------------------------------------------------------
// Performance Lab
// ---------------------------------------------------------------------------

function loadPerf() {
  if (state.perfPromise) return state.perfPromise;
  const jobs = [];
  const p = { baseline: [], final: [], meta: null, sched: [], rss: [], missing: [] };
  ['baseline', 'final'].forEach((key) => {
    const ev = BENCH_EVIDENCE[key];
    ev.runs.forEach((run) => {
      const dir = ev.dir + '/' + run;
      jobs.push(tryFetchJson(dir + '/benchmark.json').then((res) => {
        if (res.ok) p[key].push({ run, data: res.data });
        else p.missing.push(dir + '/benchmark.json');
      }));
      jobs.push(tryFetchJson(dir + '/benchmark_meta.json').then((res) => {
        if (res.ok) p.sched.push({ key, run, data: res.data });
      }));
      jobs.push(tryFetchJson(dir + '/benchmark_resources.json').then((res) => {
        if (res.ok) p.rss.push({ key, run, data: res.data });
      }));
    });
  });
  jobs.push(fetch(BENCH_EVIDENCE.baseline.dir + '/meta.txt', { cache: 'no-store' })
    .then((res) => (res.ok ? res.text() : null))
    .then((txt) => { p.meta = txt; })
    .catch(() => { p.meta = null; }));
  state.perfPromise = Promise.all(jobs).then(() => {
    state.perf = p;
    return p;
  });
  return state.perfPromise;
}

function parseMeta(txt) {
  const out = {};
  if (!txt) return out;
  for (const line of txt.split(/\r?\n/)) {
    const i = line.indexOf(':');
    if (i <= 0) continue;
    out[line.slice(0, i).trim()] = line.slice(i + 1).trim();
  }
  return out;
}

function median(arr) {
  const v = arr.filter((x) => isFiniteNumber(x)).sort((a, b) => a - b);
  if (!v.length) return NaN;
  const m = Math.floor(v.length / 2);
  return v.length % 2 ? v[m] : (v[m - 1] + v[m]) / 2;
}

function renderPerf() {
  const p = state.perf;
  if (!p) return;
  const stat = $('perfStat').value || 'median_us';
  const baseRuns = p.baseline;
  const finalRuns = p.final;
  if (baseRuns.length === 0 && finalRuns.length === 0) {
    setTag('perfSourceTag', t('common.unknown'), 'unknown');
    clear($('perfTableBody'));
    const tr = el('tr');
    const td = el('td', 'unknown', t('perf.missing'));
    td.colSpan = 5;
    tr.appendChild(td);
    $('perfTableBody').appendChild(tr);
    setText('perfMissing', t('perf.missingHint'));
    return;
  }
  setTag('perfSourceTag', 'benchmark.json', '');
  // Union of benchmark names, order from the first run that has it.
  const names = [];
  const units = {};
  const pushFrom = (runs) => {
    for (const r of runs) {
      for (const b of r.data.benchmarks || []) {
        if (names.indexOf(b.name) === -1) names.push(b.name);
        units[b.name] = b.unit;
      }
    }
  };
  pushFrom(baseRuns);
  pushFrom(finalRuns);

  const lookup = (runs, name) => {
    for (const r of runs) {
      for (const b of r.data.benchmarks || []) if (b.name === name) return b;
    }
    return null;
  };
  const val = (bench, key) => (bench && isFiniteNumber(bench[key]) ? bench[key] : NaN);

  const highlights = $('perfHighlights');
  clear(highlights);
  const pickHighlight = (needle, labelKey) => {
    const name = names.filter((n) => n.toLowerCase().indexOf(needle) >= 0)[0];
    if (!name) return;
    const before = median(baseRuns.map((r) => val(lookup([r], name), 'median_us')));
    const after = median(finalRuns.map((r) => val(lookup([r], name), 'median_us')));
    if (!isFiniteNumber(before) || !isFiniteNumber(after)) return;
    const card = el('article', 'perf-highlight');
    card.appendChild(el('small', null, t(labelKey)));
    card.appendChild(el('b', null, fmt(before, 2) + ' → ' + fmt(after, 2) + ' ' + (units[name] || '')));
    card.appendChild(el('p', null, t('perf.highlightProvenance') + ' · ' + name));
    highlights.appendChild(card);
  };
  pickHighlight('mass', 'perf.highlightMass');
  pickHighlight('hybrid', 'perf.highlightHybrid');
  pickHighlight('adaptive', 'perf.highlightAdaptive');
  const body = $('perfTableBody');
  clear(body);
  for (const name of names) {
    const tr = el('tr');
    tr.appendChild(el('td', 'name', name));
    tr.appendChild(el('td', null, units[name] || '—'));
    const bCells = baseRuns.length ? baseRuns.map((r) => val(lookup([r], name), stat)) : [NaN];
    const fCells = finalRuns.length ? finalRuns.map((r) => val(lookup([r], name), stat)) : [NaN];
    const bTd = el('td', 'num');
    bTd.textContent = bCells.map((v) => fmt(v, 2)).join(' · ') || '—';
    tr.appendChild(bTd);
    const fTd = el('td', 'num');
    fTd.textContent = fCells.map((v) => fmt(v, 2)).join(' · ') || '—';
    tr.appendChild(fTd);
    // Δ is always on the median, whichever statistic the table shows.
    const bMed = median(baseRuns.map((r) => val(lookup([r], name), 'median_us')));
    const fMed = median(finalRuns.map((r) => val(lookup([r], name), 'median_us')));
    const dTd = el('td', 'num');
    if (!isFiniteNumber(bMed) || !isFiniteNumber(fMed)) {
      const baseHas = baseRuns.some((r) => lookup([r], name));
      dTd.textContent = baseHas ? '—' : t('perf.notMeasured');
      dTd.className = 'num unknown';
    } else {
      const d = fMed - bMed;
      const pct = bMed !== 0 ? (d / bMed) * 100 : NaN;
      dTd.textContent = (d >= 0 ? '+' : '') + fmt(d, 2) + (isFiniteNumber(pct) ? ' (' + (pct >= 0 ? '+' : '') + pct.toFixed(0) + '%)' : '');
      dTd.className = 'num ' + (d < -0.05 ? 'delta-good' : d > 0.05 ? 'delta-worse' : 'delta-flat');
    }
    tr.appendChild(dTd);
    body.appendChild(tr);
  }

  const notes = [];
  if (p.missing.length) notes.push(t('perf.partial') + ' (' + p.missing.length + ')');
  if (baseRuns.length && baseRuns.length < BENCH_EVIDENCE.baseline.runs.length) notes.push(t('perf.partial'));
  if (finalRuns.length && finalRuns.length < BENCH_EVIDENCE.final.runs.length) notes.push(t('perf.partial'));
  setText('perfMissing', notes.length ? notes.join(' · ') : t('perf.note'));

  renderPerfProvenance();
}

function renderPerfProvenance() {
  const p = state.perf;
  const host = $('perfProvenance');
  clear(host);
  const meta = parseMeta(p.meta);
  const add = (label, value) => {
    if (!value) return;
    const row = el('div');
    row.appendChild(el('dt', null, label));
    row.appendChild(el('dd', null, value));
    host.appendChild(row);
  };
  add(t('perf.compiler'), meta.compiler);
  add(t('perf.build'), meta.flags);
  // meta.cores is nproc: logical processors, not physical cores. The CPU name
  // itself carries the physical core count ("6-Core Processor").
  add(t('perf.cpu'), meta.cpu
    ? meta.cpu + (meta.cores ? ' · ' + meta.cores + ' logical processors' : '')
    : null);
  add(t('perf.kernel'), meta.kernel);
  add(t('perf.os'), meta.os);
  add(t('perf.gitHead'), meta.git_head
    ? meta.git_head + (meta.git_dirty ? ' · ' + meta.git_dirty : '')
    : null);
  add(t('perf.command'), meta.command);
  add(t('perf.tests'), meta.tests);
  if (p.sched.length) {
    const per = p.sched.map((x) => (x.data.scheduler_period_us !== undefined ? x.data.scheduler_period_us : '?'));
    const miss = p.sched.map((x) => (x.data.scheduler_deadline_misses !== undefined ? x.data.scheduler_deadline_misses : '?'));
    add(t('perf.scheduler'), per.join('/') + ' µs · misses ' + miss.join('/'));
  }
  if (p.rss.length) {
    add(t('perf.rss'), p.rss.map((x) => fmt(x.data.max_rss_kb, 0) + ' kB').join(' · '));
  }
  if (!host.firstChild) {
    host.appendChild(el('div', 'hint', t('common.unknown')));
  }
}

// ---------------------------------------------------------------------------
// Showcase
// ---------------------------------------------------------------------------

const SHOWCASE_ORDER = ['A_hybrid', 'B_flat', 'C_offset', 'D_obstacle', 'E_surface_nominal_adaptive', 'E_surface_high_friction_mu0p7_adaptive'];

function entryById(id) {
  const rec = RECORDINGS.filter((r) => r.id === id)[0];
  if (rec) return rec;
  if (id.indexOf('E_') === 0) return derivedReplayEntry(id.slice(2));
  return null;
}

function ensureShowcase() {
  if (state.showcase) return state.showcase;
  if (!state.showcaseScene) state.showcaseScene = new KinetraScene($('showcaseViewport'));
  state.showcase = {
    queue: SHOWCASE_ORDER.map(entryById).filter(Boolean),
    index: 0,
    playing: false,
    idleLoaded: false,
    speed: 1,
    data: null,
    frames: [],
    frameIndex: 0,
    simT: 0,
    lastTs: 0,
    holdUntil: 0,
    token: 0,
    cameraFrom: null,
    cameraTo: null,
    cameraStart: 0,
    cameraDuration: 900,
    failed: {},
    capture: false,
  };
  $('showcaseStartBtn').addEventListener('click', showcaseStart);
  $('showcaseStopBtn').addEventListener('click', showcaseStop);
  $('showcaseRestartBtn').addEventListener('click', () => {
    const sc = state.showcase;
    if (!sc) return;
    sc.index = 0; sc.failed = {}; sc.playing = true; sc.idleLoaded = false; sc.frames = []; sc.lastTs = 0; sc.holdUntil = 0;
    loadShowcaseItem();
  });
  $('showcaseExitBtn').addEventListener('click', () => {
    if (document.fullscreenElement && document.exitFullscreen) document.exitFullscreen();
    showcaseStop();
    switchView('replay');
  });
  window.addEventListener('keydown', (event) => {
    if (state.view !== 'showcase') return;
    const typing = /INPUT|SELECT|BUTTON/.test(document.activeElement && document.activeElement.tagName || '');
    if ((event.key === 'c' || event.key === 'C') && !typing) { toggleShowcaseCapture(); return; }
    if (event.key === 'Escape' && state.showcase && state.showcase.capture) { toggleShowcaseCapture(); return; }
    if (event.key === 'Escape' && document.fullscreenElement) document.exitFullscreen();
    if (event.key === ' ' && !typing) {
      event.preventDefault(); $('showcasePauseBtn').dispatchEvent(new Event('click'));
    }
  });
  document.addEventListener('fullscreenchange', () => {
    const btn = $('showcaseFullscreenBtn');
    if (btn) setText('showcaseFullscreenBtn', document.fullscreenElement ? t('showcase.exitFullscreen') : t('showcase.fullscreen'));
    if (state.showcaseScene) state.showcaseScene.resize();
  });

  $('showcaseFullscreenBtn').addEventListener('click', () => {
    const stage = document.querySelector('.showcase-stage');
    if (document.fullscreenElement) document.exitFullscreen();
    else if (stage && stage.requestFullscreen) stage.requestFullscreen();
  });
  $('showcasePauseBtn').addEventListener('click', () => {
    const sc = state.showcase;
    if (!sc) return;
    sc.playing = !sc.playing;
    sc.lastTs = 0;
    setText('showcasePauseBtn', sc.playing ? t('showcase.pause') : t('showcase.resume'));
  });
  $('showcaseStage').addEventListener('mousemove', () => {
    const stage = $('showcaseStage');
    stage.classList.remove('controls-hidden');
    clearTimeout(state.showcase.hideTimer);
    if (state.showcase.playing) state.showcase.hideTimer = setTimeout(() => stage.classList.add('controls-hidden'), 2600);
  });
  $('showcaseCaptureBtn').addEventListener('click', toggleShowcaseCapture);
  $('showcaseSpeed').addEventListener('change', (e) => {
    if (state.showcase) state.showcase.speed = Number(e.target.value) || 1;
  });
  renderShowcaseQueue();
  loadShowcaseIdle();
  return state.showcase;
}

// Load the first valid queue recording while idle so the Showcase stage shows
// the robot and a "Now playing" title before the owner presses Start.
// Playback still only begins on Start.
function loadShowcaseIdle() {
  const sc = state.showcase;
  if (!sc || sc.playing || sc.idleLoaded) return;
  const entry = sc.queue[sc.index];
  if (!entry) return;
  sc.idleLoaded = true;
  setText('showcaseNow', entry.label + ' · ' + (entry.sub || ''));
  tryFetchJson(entry.file).then((res) => {
    if (!res.ok || !Array.isArray(res.data.frames) || res.data.frames.length === 0) {
      sc.failed[entry.id] = true;
      sc.idleLoaded = false;
      sc.index += 1;
      renderShowcaseQueue();
      loadShowcaseIdle();
      return;
    }
    if (sc.playing) return; // Start pressed while loading; its own load wins.
    sc.data = res.data;
    sc.frames = res.data.frames;
    sc.frameIndex = 0;
    if (state.showcaseScene) {
      state.showcaseScene.loadRecording(res.data);
      frameShowcaseCamera(res.data);
      setShowcaseTelemetry(sc.frames[0]);
      state.showcaseScene.setOptions({ trajectory: true, target: true, force: true, frames: false, trail: true });
      state.showcaseScene.setFrame(0);
    }
    renderShowcaseQueue();
    updateShowcaseOutcome(res.data, entry, sc.token);
  });
}

function toggleShowcaseCapture() {
  const sc = state.showcase;
  const stage = $('showcaseStage');
  if (!sc || !stage) return;
  sc.capture = !sc.capture;
  stage.classList.toggle('capture-mode', sc.capture);
  const btn = $('showcaseCaptureBtn');
  if (btn) {
    setText('showcaseCaptureBtn', t(sc.capture ? 'showcase.exitCapture' : 'showcase.capture'));
    btn.setAttribute('aria-pressed', sc.capture ? 'true' : 'false');
  }
}

function setShowcaseTelemetry(frame) {
  if (!frame) return;
  setText('showcaseTime', isFiniteNumber(frame.t) ? fmt(frame.t, 2) + ' s' : '—');
  const phase = isFiniteNumber(frame.ph) ? PHASE_NAMES[frame.ph] : null;
  setText('showcasePhase', phase || t('common.unknown'));
  const normal = Array.isArray(frame.ft) ? Math.hypot(frame.ft[0], frame.ft[1], frame.ft[2]) : num(frame.ftn);
  setText('showcaseForce', isFiniteNumber(normal) ? fmt(normal, 2) + ' N' : '—');
  const contact = isFiniteNumber(frame.contacts) ? (frame.contacts > 0 ? t('status.yes') : t('status.no')) : t('common.unknown');
  setText('showcaseContact', contact);
}

function frameShowcaseCamera(data) {
  const sc = state.showcaseScene;
  if (!sc || !sc.controls || !sc.camera) return;
  const min = [Infinity, Infinity, Infinity], max = [-Infinity, -Infinity, -Infinity];
  const identity = [1, 0, 0, 0, 1, 0, 0, 0, 1];
  const finite3 = (p) => Array.isArray(p) && p.length >= 3 && p.slice(0, 3).every(Number.isFinite);
  const add = (p, pad) => {
    if (!finite3(p)) return;
    for (let k = 0; k < 3; k++) { min[k] = Math.min(min[k], p[k] - pad); max[k] = Math.max(max[k], p[k] + pad); }
  };
  // Oriented box whose local centre is `local` relative to `origin`.
  const addBox = (origin, R, local, half) => {
    if (!finite3(origin) || !finite3(local) || !finite3(half)) return;
    const rot = Array.isArray(R) && R.length === 9 ? R : identity;
    const lx = local[0], ly = local[1], lz = local[2];
    const center = [
      origin[0] + rot[0] * lx + rot[3] * ly + rot[6] * lz,
      origin[1] + rot[1] * lx + rot[4] * ly + rot[7] * lz,
      origin[2] + rot[2] * lx + rot[5] * ly + rot[8] * lz,
    ];
    const worldHalf = [0, 0, 0];
    for (let k = 0; k < 3; k++) {
      worldHalf[k] = Math.abs(rot[k]) * half[0] + Math.abs(rot[3 + k]) * half[1] + Math.abs(rot[6 + k]) * half[2];
    }
    for (let k = 0; k < 3; k++) {
      min[k] = Math.min(min[k], center[k] - worldHalf[k]);
      max[k] = Math.max(max[k], center[k] + worldHalf[k]);
    }
  };

  // Pedestal, plinth, collar, column and bolts.
  add([0, 0, 0], 0.16);

  // Recorded robot hulls. Link-shell and joint-housing radii mirror the
  // decorative meshes in scene.js so a large housing is not clipped.
  const jointRadii = [0.078, 0.066, 0.060, 0.055, 0.048, 0.040, 0.032];
  const adjacentShellRadii = [0.072, 0.060, 0.050, 0.042, 0.036, 0.030, 0.024];
  for (const f of data.frames || []) {
    const pts = [];
    if (Array.isArray(f.links)) for (const p of f.links) if (finite3(p)) pts.push(p);
    if (finite3(f.tcp)) pts.push(f.tcp);
    for (let i = 0; i < pts.length - 1 && i < jointRadii.length; i++) {
      const r = jointRadii[i];
      const halfLength = Math.max(adjacentShellRadii[i] + 0.008, r * 0.56);
      const capHeight = r * 0.20, bossHeight = r * 0.22;
      const housingExtent = halfLength + capHeight + bossHeight + 0.002;
      add(pts[i], Math.max(r, housingExtent));
    }
    if (Array.isArray(f.links)) {
      for (const p of f.links) add(p, 0.075);
    }
    add(f.tcp, 0.12); // stylus, flange, marker and contact ring
    add(f.ref, 0.16); // target marker and axes triad
  }

  // Match the static geometry rendered by KinetraScene.loadRecording().
  const sceneData = data.scene || {};
  const boxes = sceneData.boxes || [];
  for (const b of boxes) {
    if (!b || b.name === 'floor' || b.kind === 'floor') continue;
    if (!finite3(b.pos) || !finite3(b.half)) continue;
    addBox(b.pos, b.R, [0, 0, 0], b.half);
  }
  for (const s of sceneData.spheres || []) {
    if (s && finite3(s.center) && Number.isFinite(s.radius)) add(s.center, Math.max(0, s.radius));
  }
  const fx = sceneData.fixture;
  if (fx && fx.enabled && finite3(fx.pos || [0, 0, 0])
      && Number.isFinite(fx.hole_side) && Number.isFinite(fx.wall) && Number.isFinite(fx.depth)) {
    const h = fx.hole_side * 0.5, w = fx.wall, d = fx.depth * 0.5;
    const origin = fx.pos || [0, 0, 0];
    const walls = [
      { p: [h + w, 0, -d], half: [w, h + w, d] },
      { p: [-(h + w), 0, -d], half: [w, h + w, d] },
      { p: [0, h + w, -d], half: [h, w, d] },
      { p: [0, -(h + w), -d], half: [h, w, d] },
      { p: [0, 0, -fx.depth - 0.01], half: [h + w, h + w, 0.01] },
    ];
    for (const wd of walls) addBox(origin, fx.R, wd.p, wd.half);
  }
  if (!Number.isFinite(min[0])) {
    // Still centre the stage on the robot base when a recording has no poses.
    min[0] = min[1] = min[2] = 0;
    max[0] = max[1] = max[2] = 0;
  }

  const center = min.map((v, k) => (v + max[k]) * 0.5);
  const radius = Math.max(0.22, Math.hypot((max[0] - min[0]) * 0.5, (max[1] - min[1]) * 0.5, (max[2] - min[2]) * 0.5));
  const camera = sc.camera;
  const vHalf = Math.max(0.12, (Number(camera.fov) || 42) * Math.PI / 360);
  const aspect = Math.max(0.5, Number(camera.aspect) || 1);
  const hHalf = Math.atan(Math.tan(vHalf) * aspect);
  const dist = Math.max(0.8, radius * 1.3 / Math.sin(Math.min(vHalf, hHalf)));
  const norm = Math.hypot(1.25, -1.5, 0.95);
  const dir = [1.25 / norm, -1.5 / norm, 0.95 / norm];
  sc.controls.target.set(center[0], center[1], center[2]);
  camera.position.set(center[0] + dir[0] * dist, center[1] + dir[1] * dist, center[2] + dir[2] * dist);
  sc.controls.update();
}

function renderShowcaseQueue() {
  const sc = state.showcase;
  const host = $('showcaseQueue');
  if (!sc || !host) return;
  clear(host);
  sc.queue.forEach((entry, i) => {
    const cls = 'showcase-chip' + (i < sc.index ? ' done' : i === sc.index ? ' current' : '') + (sc.failed[entry.id] ? ' missing' : '');
    host.appendChild(el('span', cls, entry.label + ' · ' + (entry.sub || '')));
  });
}

function showcaseStart() {
  const sc = ensureShowcase();
  if (sc.playing) return;
  if (sc.index >= sc.queue.length) { sc.index = 0; sc.failed = {}; }
  sc.playing = true;
  sc.idleLoaded = false;
  sc.lastTs = 0;
  sc.holdUntil = 0;
  loadShowcaseItem();
}

function showcaseStop() {
  const sc = state.showcase;
  if (!sc) return;
  sc.playing = false;
  sc.idleLoaded = false;
  loadShowcaseIdle();
}

function loadShowcaseItem() {
  const sc = state.showcase;
  if (!sc.playing) return;
  if (sc.index >= sc.queue.length) {
    sc.playing = false;
    setText('showcaseNow', '—');
    const bar = $('showcaseBar');
    if (bar) bar.style.width = '100%';
    return;
  }
  const entry = sc.queue[sc.index];
  const token = ++sc.token;
  renderShowcaseQueue();
  setText('showcaseNow', entry.label + ' · ' + (entry.sub || ''));
  tryFetchJson(entry.file).then((res) => {
    if (token !== sc.token || !sc.playing) return;
    if (!res.ok || !Array.isArray(res.data.frames) || res.data.frames.length === 0) {
      // Skip honestly: mark the chip and continue, never fake a recording.
      sc.failed[entry.id] = true;
      sc.index += 1;
      loadShowcaseItem();
      return;
    }
    sc.data = res.data;
    sc.frames = res.data.frames;
    sc.frameIndex = 0;
    sc.simT = isFiniteNumber(sc.frames[0].t) ? sc.frames[0].t : 0;
    sc.lastTs = 0;
    sc.holdUntil = 0;
    if (state.showcaseScene) {
      state.showcaseScene.loadRecording(res.data);
      frameShowcaseCamera(res.data);
      state.showcaseScene.setOptions({ trajectory: true, target: true, force: true, frames: false, trail: true });
      state.showcaseScene.setFrame(0);
    }
    setShowcaseTelemetry(sc.frames[0]);
    updateShowcaseOutcome(res.data, entry, token);
  });
}

function updateShowcaseOutcome(data, entry, token) {
  const sc = state.showcase;
  if (!sc) return;
  setText('showcaseOutcome', t('common.unknown'));
  ensureSummary().then(() => {
    if (token !== sc.token || sc.data !== data || sc.queue[sc.index] !== entry) return;
    const summary = verdictForRecording(data, state.summary);
    setText('showcaseOutcome', summary
      ? summary.verdict + ' · ' + (summary.verdict_reason || t('common.unknown'))
      : t('common.unknown'));
  });
}

function showcaseTick(ts) {
  const sc = state.showcase;
  if (!sc || !sc.playing) return;
  if (!sc.frames.length) return;
  if (sc.holdUntil) {
    if (ts < sc.holdUntil) return;
    sc.holdUntil = 0;
    sc.index += 1;
    loadShowcaseItem();
    return;
  }
  if (!sc.lastTs) { sc.lastTs = ts; return; }
  const dt = Math.min(0.1, (ts - sc.lastTs) / 1000);
  sc.lastTs = ts;
  const f = sc.frames[sc.frameIndex];
  const ft = isFiniteNumber(f.t) ? f.t : sc.simT;
  sc.simT = ft + dt * sc.speed;
  let idx = sc.frameIndex;
  while (idx + 1 < sc.frames.length && isFiniteNumber(sc.frames[idx + 1].t) && sc.frames[idx + 1].t <= sc.simT) idx += 1;
  if (idx !== sc.frameIndex) {
    sc.frameIndex = idx;
    if (state.showcaseScene) state.showcaseScene.setFrame(idx);
    setShowcaseTelemetry(sc.frames[idx]);
  }
  const last = sc.frames[sc.frames.length - 1];
  const tEnd = last && isFiniteNumber(last.t) ? last.t : sc.simT;
  const frac = tEnd > 0 ? Math.min(1, sc.simT / tEnd) : 0;
  const bar = $('showcaseBar');
  if (bar) bar.style.width = (((sc.index + frac) / sc.queue.length) * 100).toFixed(1) + '%';
  if (sc.frameIndex >= sc.frames.length - 1) {
    sc.holdUntil = ts + 900;
    sc.lastTs = 0;
  }
}

// ---------------------------------------------------------------------------
// Views
// ---------------------------------------------------------------------------

function switchView(view) {
  state.view = view;
  const tabs = document.querySelectorAll('.view-tab');
  for (let i = 0; i < tabs.length; i++) tabs[i].classList.toggle('active', tabs[i].dataset.view === view);
  const views = ['replay', 'compare', 'perf', 'showcase'];
  for (const v of views) {
    const node = $('view-' + v);
    if (node) node.classList.toggle('active', v === view);
  }
  if (scene) scene.setActive(view === 'replay');
  if (view === 'compare') {
    ensureSummary().then(() => { state.compareReady = true; renderCompare(); });
  }
  if (view === 'perf') {
    loadPerf().then(() => renderPerf());
  }
  if (view === 'showcase') {
    const sc = ensureShowcase();
    if (sc && state.showcaseScene) state.showcaseScene.setActive(true);
    renderShowcaseQueue();
  } else if (state.showcaseScene) {
    state.showcaseScene.setActive(false);
  }
}

// ---------------------------------------------------------------------------
// Language
// ---------------------------------------------------------------------------

function wireLanguage() {
  const btns = document.querySelectorAll('.lang-btn');
  for (let i = 0; i < btns.length; i++) {
    btns[i].classList.toggle('active', btns[i].dataset.lang === getLang());
    btns[i].addEventListener('click', () => setLang(btns[i].dataset.lang));
  }
  onLangChange((lang) => {
    const all = document.querySelectorAll('.lang-btn');
    for (let i = 0; i < all.length; i++) all[i].classList.toggle('active', all[i].dataset.lang === lang);
    refreshDynamicText();
  });
}

// Re-render everything whose text app.js writes (applyTranslations only covers
// static [data-i18n] nodes).
function refreshDynamicText() {
  setPlotLanguage(getLang());
  updatePlayButton();
  if (state.data) {
    renderRecordingSummary();
    renderLatency();
    updateFrame(state.frameIndex, true);
  }
  if (state.compareReady) renderCompare();
  if (state.perf) renderPerf();
  if (state.showcase) {
    const captureBtn = $('showcaseCaptureBtn');
    if (captureBtn) setText('showcaseCaptureBtn', t(state.showcase.capture ? 'showcase.exitCapture' : 'showcase.capture'));
    if (state.showcase.data && state.showcase.index < state.showcase.queue.length) {
      const item = state.showcase.queue[state.showcase.index];
      updateShowcaseOutcome(state.showcase.data, item, state.showcase.token);
    }
  }
}

// ---------------------------------------------------------------------------
// Boot
// ---------------------------------------------------------------------------

function main() {
  initI18n();
  applyTranslations();
  buildReplayButtons();
  probeDerivedReplays();
  scene = new KinetraScene($('viewport'));
  wireReplay();
  wireLanguage();

  const tabs = document.querySelectorAll('.view-tab');
  for (let i = 0; i < tabs.length; i++) tabs[i].addEventListener('click', () => switchView(tabs[i].dataset.view));
  $('perfStat').addEventListener('change', () => { if (state.perf) renderPerf(); });

  requestAnimationFrame(function loop(ts) {
    requestAnimationFrame(loop);
    tick(ts);
    showcaseTick(ts);
  });

  // The physics timestep is declared once in experiment_summary.json, so fetch
  // it up front for the timing panel (the Compare view reuses the same fetch).
  ensureSummary().then(() => { if (state.data) renderLatency(); });

  // Open the first baseline recording so the dashboard starts populated.
  loadRecording(RECORDINGS[0]);
}

main();
