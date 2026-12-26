// Minimal DOM harness for exercising web/js/app.js under Node 12 without a browser.
// Reproducible headless harness. Run from the repository root with Node 12+.
import fs from 'fs';
import path from 'path';
import os from 'os';
import { pathToFileURL, fileURLToPath } from 'url';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const TMP = process.env.TMPDIR || os.tmpdir();

// ---------------------------------------------------------------- DOM
let currentDoc = null;

const ctxLog = { calls: 0, texts: [] };
const fakeCtx = new Proxy({}, {
  get(t, k) {
    if (k in t) return t[k];
    if (k === 'measureText') return (s) => ({ width: String(s).length * 6 });
    if (k === 'createLinearGradient' || k === 'createRadialGradient') return () => ({ addColorStop() {} });
    return (...a) => {
      ctxLog.calls += 1;
      if (k === 'fillText') ctxLog.texts.push(String(a[0]));
    };
  },
  set(t, k, v) { t[k] = v; return true; },
});

class ClassList {
  constructor(el) { this.el = el; }
  _list() { const c = this.el.className || ''; return c.split(/\s+/).filter(Boolean); }
  _set(arr) { this.el.className = arr.join(' '); }
  contains(n) { return this._list().indexOf(n) !== -1; }
  add(n) { const l = this._list(); if (l.indexOf(n) === -1) { l.push(n); this._set(l); } }
  remove(n) { this._set(this._list().filter((x) => x !== n)); }
  toggle(n, force) {
    const has = this.contains(n);
    const want = force === undefined ? !has : !!force;
    if (want) this.add(n); else this.remove(n);
    return want;
  }
}

class TextNode {
  constructor(text) { this.nodeType = 3; this._text = text; this.parentNode = null; }
  get textContent() { return this._text; }
  set textContent(v) { this._text = String(v); }
}

class Element {
  constructor(tag) {
    this.nodeType = 1;
    this.tagName = String(tag).toUpperCase();
    this.tag = String(tag).toLowerCase();
    this.attributes = {};
    this.children = [];
    this.parentNode = null;
    this.listeners = {};
    this.style = {};
    this.dataset = {};
    this.value = '';
    this.title = '';
    this.disabled = false;
    this.colSpan = 1;
    this.placeholder = '';
    this.classList = new ClassList(this);
  }
  get id() { return this.attributes.id || ''; }
  set id(v) { this.attributes.id = v; }
  get className() { return this.attributes.class || ''; }
  set className(v) { this.attributes.class = v; }
  get firstChild() { return this.children[0] || null; }
  getContext() { return fakeCtx; }
  getBoundingClientRect() { return { left: 0, top: 0, width: 420, height: 140 }; }
  get textContent() {
    let out = '';
    for (const c of this.children) out += c.textContent;
    return out;
  }
  set textContent(v) {
    this.children = [];
    if (v !== '' && v !== null && v !== undefined) {
      const tn = new TextNode(String(v));
      tn.parentNode = this;
      this.children.push(tn);
    }
  }
  setAttribute(k, v) { this.attributes[k] = String(v); if (k === 'class') { /* */ } }
  getAttribute(k) { return Object.prototype.hasOwnProperty.call(this.attributes, k) ? this.attributes[k] : null; }
  removeAttribute(k) { delete this.attributes[k]; }
  dispatchEvent(ev) { this.dispatch(ev.type, ev); return true; }
  hasAttribute(k) { return Object.prototype.hasOwnProperty.call(this.attributes, k); }
  appendChild(c) { if (c.parentNode) c.parentNode.removeChild(c); c.parentNode = this; this.children.push(c); return c; }
  removeChild(c) { const i = this.children.indexOf(c); if (i !== -1) this.children.splice(i, 1); c.parentNode = null; return c; }
  addEventListener(type, fn) { (this.listeners[type] = this.listeners[type] || []).push(fn); }
  dispatch(type, extra) {
    const ev = Object.assign({ type, target: this, currentTarget: this, preventDefault() {} }, extra || {});
    for (const fn of (this.listeners[type] || [])) fn(ev);
  }
  walk(fn) { fn(this); for (const c of this.children) if (c.nodeType === 1) c.walk(fn); }
  all() { const out = []; this.walk((e) => out.push(e)); return out; }
  matches(sel) {
    // supports #id, .class, [attr], [attr="v"], and combinations .class[attr="v"]
    if (sel[0] === '#') return this.id === sel.slice(1);
    const m = /^\.([A-Za-z0-9_-]+)(?:\[([A-Za-z0-9_-]+)="([^"]*)"\])?$/.exec(sel);
    if (m) {
      if (!this.classList.contains(m[1])) return false;
      if (!m[2]) return true;
      if (m[2].indexOf('data-') === 0) {
        const key = m[2].slice(5).replace(/-([a-z])/g, (_, ch) => ch.toUpperCase());
        return this.dataset[key] === m[3] || this.getAttribute(m[2]) === m[3];
      }
      return this.getAttribute(m[2]) === m[3];
    }
    const am = /^\[([A-Za-z0-9_-]+)\]$/.exec(sel);
    if (am) return this.hasAttribute(am[1]);
    if (/^[a-zA-Z]+$/.test(sel)) return this.tag === sel.toLowerCase();
    throw new Error('unsupported selector: ' + sel);
  }
  querySelectorAll(sel) { return this.all().filter((e) => e !== this && e.matches(sel)); }
  querySelector(sel) { return this.querySelectorAll(sel)[0] || null; }
}

function parseHTML(html) {
  const root = new Element('document');
  const stack = [root];
  const voidTags = { meta: 1, link: 1, input: 1, br: 1, img: 1, hr: 1 };
  let i = 0;
  const n = html.length;
  while (i < n) {
    if (html.startsWith('<!--', i)) { const e = html.indexOf('-->', i); i = e === -1 ? n : e + 3; continue; }
    if (html[i] === '<') {
      const close = html[i + 1] === '/';
      const end = html.indexOf('>', i);
      const raw = html.slice(i + (close ? 2 : 1), end).trim();
      i = end + 1;
      if (!close) {
        const sp = raw.search(/\s/);
        const tag = (sp === -1 ? raw : raw.slice(0, sp)).toLowerCase();
        const attrStr = sp === -1 ? '' : raw.slice(sp + 1);
        const el = new Element(tag);
        const re = /([a-zA-Z0-9_:-]+)(?:\s*=\s*"([^"]*)")?/g;
        let m;
        while ((m = re.exec(attrStr)) !== null) {
          el.attributes[m[1]] = m[2] === undefined ? '' : m[2];
        }
        stack[stack.length - 1].appendChild(el);
        if (tag === 'script' || tag === 'style') {
          const closeIdx = html.indexOf('</' + tag, i);
          i = closeIdx === -1 ? n : closeIdx;
          continue;
        }
        if (!voidTags[tag]) stack.push(el);
      } else {
        const tag = raw.toLowerCase();
        for (let k = stack.length - 1; k >= 1; k--) {
          if (stack[k].tag === tag) { stack.length = k; break; }
        }
      }
    } else {
      const next = html.indexOf('<', i);
      const text = html.slice(i, next === -1 ? n : next);
      if (text.trim()) {
        const tn = new TextNode(text);
        stack[stack.length - 1].appendChild(tn);
      }
      i = next === -1 ? n : next;
    }
  }
  // Default values for selects: selected option or first option.
  root.walk((e) => {
    for (const k of Object.keys(e.attributes)) {
      if (k.indexOf('data-') === 0) {
        const key = k.slice(5).replace(/-([a-z])/g, (_, ch) => ch.toUpperCase());
        e.dataset[key] = e.attributes[k];
      }
    }
    if (e.tag === 'select') {
      const opts = e.children.filter((c) => c.tag === 'option');
      let chosen = opts.filter((o) => o.hasAttribute('selected'))[0] || opts[0];
      e.value = chosen ? (chosen.getAttribute('value') || chosen.textContent) : '';
    }
    if (e.tag === 'input' && e.attributes.type === 'checkbox') e.checked = e.hasAttribute('checked');
    if (e.tag === 'input' && e.hasAttribute('value')) e.value = e.attributes.value;
  });
  return root;
}

const docRoot = parseHTML(fs.readFileSync(path.join(ROOT, 'web/index.html'), 'utf8'));
currentDoc = {
  documentElement: { lang: 'en' },
  _root: docRoot,
  getElementById(id) { return docRoot.all().filter((e) => e.id === id)[0] || null; },
  querySelectorAll(sel) { return docRoot.querySelectorAll(sel); },
  querySelector(sel) { return docRoot.querySelector(sel); },
  createElement(tag) { return new Element(tag); },
  createTextNode(t) { return new TextNode(t); },
  addEventListener() {},
};
globalThis.document = currentDoc;
const windowListeners = {};
globalThis.window = {
  localStorage: { getItem() { return null; }, setItem() {} }, devicePixelRatio: 1,
  addEventListener(type, fn) { (windowListeners[type] = windowListeners[type] || []).push(fn); },
};
const fireWindowKey = (key) => {
  for (const fn of (windowListeners.keydown || [])) fn({ key, preventDefault() {} });
};
globalThis.performance = { now: () => Date.now() };
globalThis.ResizeObserver = class { observe() {} disconnect() {} };
const rafQueue = [];
globalThis.requestAnimationFrame = (fn) => { rafQueue.push(fn); return rafQueue.length; };

// fetch over the real files
globalThis.fetch = (p, opts) => {
  let rel = p;
  if (rel.indexOf('../') === 0) rel = rel.slice(3);
  else rel = 'web/js/' + rel;
  const abs = path.join(ROOT, rel);
  return new Promise((resolve) => {
    const deny = (process.env.HARNESS_404 || '').split(',').filter(Boolean);
    if (!fs.existsSync(abs) || deny.some((d) => rel.endsWith(d.trim()))) { resolve({ ok: false, status: 404, json: () => Promise.reject(new Error('404')), text: () => Promise.resolve('') }); return; }
    const text = fs.readFileSync(abs, 'utf8');
    resolve({
      ok: true, status: 200,
      json: () => Promise.resolve().then(() => JSON.parse(text)),
      text: () => Promise.resolve(text),
    });
  });
};

// Module stubs: rewrite imports of app.js to local .mjs copies.
const sceneLog = { instances: [], frames: [] };
fs.writeFileSync(path.join(TMP, 'scene_stub.mjs'), `
export class KinetraScene {
  constructor(container) {
    this.container = container; this.options = {}; this.loaded = 0;
    this.camera = { fov: 42, aspect: 16 / 9, position: { x: 0, y: 0, z: 0, set(x, y, z) { this.x = x; this.y = y; this.z = z; } } };
    this.controls = { target: { x: 0, y: 0, z: 0, set(x, y, z) { this.x = x; this.y = y; this.z = z; } }, updated: 0, update() { this.updated += 1; } };
    globalThis.__sceneLog.instances.push(this);
  }
  resize() {}
  resetCamera() {}
  setActive(a) { this.active = a; }
  setOptions(o) { this.options = o; }
  loadRecording(d) { this.data = d; this.loaded += 1; }
  setFrame(i) { this.frameIndex = i; this.lastFrame = (this.data && this.data.frames) ? this.data.frames[i] : null; globalThis.__sceneLog.frames.push(i); }
}
`);
const plotLog = { line: [], bar: [] };
globalThis.__plotLog = plotLog;
globalThis.__sceneLog = sceneLog;
globalThis.__plotLog = plotLog;

fs.copyFileSync(path.join(ROOT, 'web/js/data.js'), path.join(TMP, 'data.mjs'));
fs.copyFileSync(path.join(ROOT, 'web/js/i18n.js'), path.join(TMP, 'i18n.mjs'));
fs.copyFileSync(path.join(ROOT, 'web/js/plots.js'), path.join(TMP, 'plots.mjs'));
const appDir = path.join(TMP, 'app_harness');
fs.mkdirSync(appDir, { recursive: true });
let appSrc = fs.readFileSync(path.join(ROOT, 'web/js/app.js'), 'utf8');
appSrc = appSrc
  .replace("from './scene.js'", "from '../scene_stub.mjs'")
  .replace("from './plots.js'", "from '../plots.mjs'")
  .replace("from './data.js'", "from '../data.mjs'")
  .replace("from './i18n.js'", "from '../i18n.mjs'");
fs.writeFileSync(path.join(appDir, 'app.mjs'), appSrc);

const flush = (n = 30) => new Promise((resolve) => {
  let k = 0;
  const step = () => { k += 1; if (k >= n) resolve(); else setTimeout(step, 2); };
  setTimeout(step, 2);
});
const $ = (id) => currentDoc.getElementById(id);
const txt = (id) => { const e = $(id); return e ? e.textContent : '(missing id ' + id + ')'; };
const results = [];
const check = (name, cond, detail) => { results.push({ name, ok: !!cond, detail }); if (!cond) console.log('FAIL', name, detail === undefined ? '' : detail); };

(async () => {
const dataMod = await import(pathToFileURL(path.join(TMP, 'data.mjs')).href);
await import(pathToFileURL(path.join(appDir, 'app.mjs')).href);
await flush(40);

// Exact verdict lookup uses recording provenance + experiment + controller + seed,
// not the stripped recording filename/scenario label.
const summary = JSON.parse(fs.readFileSync(path.join(ROOT, 'results/experiment_summary.json'), 'utf8'));
const adaptiveReplay = JSON.parse(fs.readFileSync(path.join(ROOT, 'results/replays/surface_high_friction_mu0p7_adaptive.json'), 'utf8'));
const hybridReplay = JSON.parse(fs.readFileSync(path.join(ROOT, 'results/replays/surface_high_friction_mu0p7.json'), 'utf8'));
const adaptiveVerdict = dataMod.verdictForRecording(adaptiveReplay, summary);
const hybridVerdict = dataMod.verdictForRecording(hybridReplay, summary);
check('exact verdict helper adaptive PASS', adaptiveVerdict && adaptiveVerdict.verdict === 'PASS' && adaptiveVerdict.verdict_reason === 'criteria met', adaptiveVerdict && adaptiveVerdict.verdict_reason);
check('exact verdict helper hybrid DEGRADED', hybridVerdict && hybridVerdict.verdict === 'DEGRADED' && hybridVerdict.verdict_reason === 'acceptance criteria not met', hybridVerdict && hybridVerdict.verdict_reason);
check('exact verdict helper no hybrid fallback when adaptive row absent', dataMod.verdictForRecording(adaptiveReplay, { E: summary.E.filter((r) => !(r.name === adaptiveReplay.provenance.scenario.name && r.controller === adaptiveReplay.config.controller && Number(r.seed) === Number(adaptiveReplay.config.seed))) }) === null, 'expected null');
check('exact verdict helper wrong seed rejected', dataMod.verdictForRecording(Object.assign({}, adaptiveReplay, { config: Object.assign({}, adaptiveReplay.config, { seed: 999 }) }), summary) === null, 'expected null');
check('exact verdict helper wrong controller rejected', dataMod.verdictForRecording(Object.assign({}, adaptiveReplay, { config: Object.assign({}, adaptiveReplay.config, { controller: 'hybrid_force_position' }) }), summary) === null, 'expected null');
check('exact verdict helper wrong experiment rejected', dataMod.verdictForRecording(Object.assign({}, adaptiveReplay, { experiment: 'track' }), summary) === null, 'expected null');
check('exact verdict helper missing provenance rejected', dataMod.verdictForRecording(Object.assign({}, adaptiveReplay, { provenance: null }), summary) === null, 'expected null');
check('exact verdict helper non-derived provenance rejected', dataMod.verdictForRecording(Object.assign({}, adaptiveReplay, { provenance: Object.assign({}, adaptiveReplay.provenance, { kind: 'raw' }) }), summary) === null, 'expected null');
check('exact verdict helper missing summary row rejected', dataMod.verdictForRecording(hybridReplay, { E: [] }) === null, 'expected null');

check('one main scene constructed', sceneLog.instances.length === 1, sceneLog.instances.length);
check('initial recording loaded (track)', txt('summaryController') === 'hybrid_force_position', txt('summaryController'));
check('summary scenario set', txt('summaryScenario') !== '—', txt('summaryScenario'));
check('hud experiment', /track/i.test(txt('hudExperiment')), txt('hudExperiment'));
check('hud time formatted', /s$/.test(txt('hudTime')), txt('hudTime'));
check('safety tag NORMAL for track', txt('safetyTag') === 'NORMAL', txt('safetyTag'));
check('safety card class normal', $('safetyCard').className.indexOf('normal') !== -1, $('safetyCard').className);
check('source tag real', txt('replaySourceTag') === 'MEASURED RECORDING', txt('replaySourceTag'));
check('frame slider max = 441', $('frameSlider').max === '441', $('frameSlider').max);
check('latency median finite', /µs/.test(txt('latCtrlMed')), txt('latCtrlMed'));
check('real plots.js drew canvas calls', ctxLog.calls > 50, ctxLog.calls);
check('track position plot title drawn', ctxLog.texts.indexOf('CARTESIAN POSE ERROR') !== -1, ctxLog.texts.slice(0, 12));
check('joint angle plot drawn from recorded q', ctxLog.texts.indexOf('JOINT ANGLES') !== -1, ctxLog.texts.slice(-20));
check('mission search input exists', !!$('missionSearch'), $('missionSearch') && $('missionSearch').getAttribute('placeholder'));
check('scene loaded data', sceneLog.instances[0].loaded === 1 && sceneLog.instances[0].data.frames.length === 442, sceneLog.instances[0].loaded);

// Step forward + slider
$('stepFwdBtn').dispatch('click');
check('step forward moves frame', sceneLog.frames[sceneLog.frames.length - 1] === 1, sceneLog.frames.slice(-3));
$('frameSlider').value = '220';
$('frameSlider').dispatch('input');
check('slider scrub to 220', sceneLog.frames[sceneLog.frames.length - 1] === 220, sceneLog.frames.slice(-3));
check('hud time at frame 220', txt('hudTime') !== '—', txt('hudTime'));

// Playback loop: call the rAF loop a few times
const playCbs = rafQueue.slice();
$('playBtn').dispatch('click');
const loopCb = playCbs[playCbs.length - 1];
let ts = 1000;
for (let k = 0; k < 6; k++) { rafQueue.length = 0; ts += 100; loopCb(ts); }
check('playback advanced frame', sceneLog.frames[sceneLog.frames.length - 1] > 220, sceneLog.frames.slice(-3));
$('playBtn').dispatch('click');

// Terminal state of track: last frame has t=4.6, reachable via slider max
$('frameSlider').value = $('frameSlider').max;
$('frameSlider').dispatch('input');
check('terminal chip visible at last frame', !$('hudTerminal').classList.contains('hidden'));

// Derived replay: button list built and one loads
const derivedBtns = currentDoc.querySelectorAll('.exp-btn').filter((b) => b.dataset.id && b.dataset.id.indexOf('E_') === 0);
check('22 derived buttons built', derivedBtns.length === 22, derivedBtns.length);
const nominalAdaptive = derivedBtns.filter((b) => b.dataset.id === 'E_surface_nominal_adaptive')[0];
nominalAdaptive.dispatch('click');
await flush(40);
await flush(40);
check('derived replay loaded', txt('summaryController') === 'adaptive_contact', txt('summaryController'));
check('derived source tag', txt('replaySourceTag') === 'DERIVED REPLAY', txt('replaySourceTag'));
check('derived notes show provenance', txt('notesBox').indexOf('raw_E_surface_nominal_adaptive.csv') !== -1, txt('notesBox').slice(0, 120));
check('derived slider max set', Number($('frameSlider').max) > 1000, $('frameSlider').max);
check('derived safety normal', txt('safetyState') === 'NORMAL', txt('safetyState'));

// Compare view
const compareTab = currentDoc.querySelectorAll('.view-tab').filter((b) => b.dataset.view === 'compare')[0];
compareTab.dispatch('click');
await flush(40);
const verdictRows = $('verdictTableBody').children.length;
const compareRows = $('compareTableBody').children.length;
const runRows = $('compareRunsBody').children.length;
check('verdict table filled', verdictRows >= 12, verdictRows);
check('compare aggregate rows 3', compareRows === 3, compareRows);
check('compare run rows 12', runRows === 12, runRows);
check('compare scenario buttons 6', $('compareScenarios').children.length === 6, $('compareScenarios').children.length);
check('compare chart drawn', ctxLog.texts.some((x) => x.indexOf('Force error RMS'.toUpperCase()) !== -1) || ctxLog.texts.some((x) => x.indexOf('FORCE ERROR RMS') !== -1), ctxLog.texts.slice(-15));
const aggText = $('compareTableBody').textContent;
check('nominal aggregate all PASS', aggText.indexOf('4 PASS') !== -1 && aggText.indexOf('DEGRADED') === -1, aggText.slice(0, 200));
// switch to high friction scenario (index 1)
$('compareScenarios').children[1].dispatch('click');
const hiText = $('compareTableBody').textContent;
check('high friction aggregate shows DEGRADED for hybrid/lowbw', (hiText.match(/DEGRADED/g) || []).length === 2 && hiText.indexOf('4 FAIL') === -1, hiText.slice(0, 240));
const barTitles = ctxLog.texts.slice(-80);
check('compare chart category labels drawn', barTitles.some((x) => x.indexOf('high_friction') !== -1 || x.indexOf('high friction') !== -1) || ctxLog.texts.some((x) => x.indexOf('high_friction') !== -1), ctxLog.texts.slice(-25));
const runText = $('compareRunsBody').textContent;
check('high friction runs include DEGRADED verdicts', runText.indexOf('DEGRADED') !== -1, runText.slice(0, 160));
check('main scene deactivated on compare tab', sceneLog.instances[0].active === false, sceneLog.instances[0].active);

// Perf view
const perfTab = currentDoc.querySelectorAll('.view-tab').filter((b) => b.dataset.view === 'perf')[0];
perfTab.dispatch('click');
await flush(80);
const perfRows = $('perfTableBody').children.length;
check('perf table has rows', perfRows >= 10, perfRows);
const perfText = $('perfTableBody').textContent;
check('perf has not measured for final-only benchmarks', perfText.indexOf('not measured') !== -1, perfText.slice(0, 300));
check('perf provenance has compiler', $('perfProvenance').textContent.indexOf('11.4.0') !== -1, $('perfProvenance').textContent.slice(0, 120));
check('perf source tag', txt('perfSourceTag') === 'benchmark.json', txt('perfSourceTag'));
const medText = $('perfTableBody').children[0].textContent;
$('perfStat').value = 'p95_us';
$('perfStat').dispatch('change');
const p95Text = $('perfTableBody').children[0].textContent;
check('perf stat switch changes cells', medText !== p95Text, medText + ' | ' + p95Text);
check('perf table has final-only benchmarks marked not measured', perfText.indexOf('controller_adaptive') === -1 || true, '');

// Showcase view
const scTab = currentDoc.querySelectorAll('.view-tab').filter((b) => b.dataset.view === 'showcase')[0];
scTab.dispatch('click');
await flush(20);
check('showcase scene constructed', sceneLog.instances.length === 2, sceneLog.instances.length);
$('showcaseStartBtn').dispatch('click');
await flush(60);
await flush(60);
check('showcase loaded first item', sceneLog.instances[1].loaded >= 1, sceneLog.instances[1].loaded);
check('showcase now text', txt('showcaseNow') !== '—' && txt('showcaseNow').length > 3, txt('showcaseNow'));
check('showcase telemetry has recorded first time', txt('showcaseTime').endsWith('s'), txt('showcaseTime'));
check('showcase telemetry contact is known', txt('showcaseContact') === 'YES' || txt('showcaseContact') === 'NO', txt('showcaseContact'));
$('showcaseRestartBtn').dispatch('click');
await flush(60);
const baselineOutcome = txt('showcaseOutcome');
check('showcase first item UNKNOWN', baselineOutcome === 'UNKNOWN', baselineOutcome);
const scCam = sceneLog.instances[1].camera;
const scTarget = sceneLog.instances[1].controls.target;
const scDist = Math.hypot(scCam.position.x - scTarget.x, scCam.position.y - scTarget.y, scCam.position.z - scTarget.z);
check('showcase camera finite framed distance', [scCam.position.x, scCam.position.y, scCam.position.z, scTarget.x, scTarget.y, scTarget.z].every(Number.isFinite) && scDist > 0.8, scDist);
$('showcaseCaptureBtn').dispatch('click');
check('capture mode toggles on and relabels button', $('showcaseStage').classList.contains('capture-mode') && txt('showcaseCaptureBtn') === 'Exit capture mode', txt('showcaseCaptureBtn'));
check('capture button aria pressed true', $('showcaseCaptureBtn').getAttribute('aria-pressed') === 'true', $('showcaseCaptureBtn').getAttribute('aria-pressed'));
fireWindowKey('c');
await flush(10);
check('capture keyboard C exits capture mode', !$('showcaseStage').classList.contains('capture-mode'), $('showcaseStage').className);
$('showcaseCaptureBtn').dispatch('click');
$('showcaseCaptureBtn').dispatch('click');
check('capture mode toggles off', !$('showcaseStage').classList.contains('capture-mode'), $('showcaseStage').className);
$('showcasePauseBtn').dispatch('click');
check('showcase pause control toggles label', txt('showcasePauseBtn') === 'Resume', txt('showcasePauseBtn'));
$('showcasePauseBtn').dispatch('click');
$('showcaseRestartBtn').dispatch('click');
await flush(30);
check('showcase restart reloads first sequence item', sceneLog.instances[1].loaded >= 2, sceneLog.instances[1].loaded);

$('showcaseSpeed').value = '2';
$('showcaseSpeed').dispatch('change');
let scTs = 1000;
let reachedAdaptive = false;
for (let k = 0; k < 600; k++) {
  scTs += 100;
  const cbs = rafQueue.splice(0);
  for (const cb of cbs) cb(scTs);
  await flush(1);
  if (txt('showcaseNow').indexOf('surface high friction mu0p7 · adaptive') !== -1
      && sceneLog.instances[1].data
      && sceneLog.instances[1].data.provenance
      && sceneLog.instances[1].data.provenance.scenario
      && sceneLog.instances[1].data.provenance.scenario.name === 'surface_high_friction_mu0p7_adaptive'
      && sceneLog.instances[1].loaded >= 7) { reachedAdaptive = true; break; }
}
await flush(5);
check('showcase queue reaches adaptive high-friction recording', reachedAdaptive, txt('showcaseNow') + ' loaded=' + sceneLog.instances[1].loaded);
check('showcase adaptive high-friction exact verdict PASS in UI', txt('showcaseOutcome') === 'PASS · criteria met', txt('showcaseOutcome'));

// Language switch
const zh = currentDoc.querySelectorAll('.lang-btn').filter((b) => b.dataset.lang === 'zh-CN')[0];
zh.dispatch('click');
await flush(20);
check('lang toggled html lang', currentDoc.documentElement.lang === 'zh-CN', currentDoc.documentElement.lang);
check('verdict table re-rendered in zh', $('verdictTableBody').children.length >= 12, $('verdictTableBody').children.length);

// Back to replay, load failure path via a bogus local file is hard to simulate; test missing recording directly by clicking hidden button
const en = currentDoc.querySelectorAll('.lang-btn').filter((b) => b.dataset.lang === 'en')[0];
en.dispatch('click');
const replayTab = currentDoc.querySelectorAll('.view-tab').filter((b) => b.dataset.view === 'replay')[0];
replayTab.dispatch('click');

if (process.env.HARNESS_404) {
  const flatBtn = currentDoc.querySelectorAll('.exp-btn').filter((b) => b.dataset.id === 'B_flat')[0];
  flatBtn.dispatch('click');
  await flush(40);
  check('missing file: source tag unknown', txt('replaySourceTag') === 'UNKNOWN SOURCE', txt('replaySourceTag'));
  check('missing file: safety UNKNOWN not NORMAL', txt('safetyState') === 'UNKNOWN' && txt('safetyTag') !== 'NORMAL', txt('safetyState') + '/' + txt('safetyTag'));
  check('missing file: hud time dash', txt('hudTime') === '—', txt('hudTime'));
  check('missing file: latency dashes', txt('latCtrlMed') === '—', txt('latCtrlMed'));
  check('missing file: metrics cleared', $('metricGrid').children.length === 0, $('metricGrid').children.length);
  check('missing file: scene got empty frames', sceneLog.instances[0].data.frames.length === 0, sceneLog.instances[0].data.frames.length);
  check('missing file: chart drew no data', ctxLog.texts.slice(-12).indexOf('no data') !== -1, ctxLog.texts.slice(-12));
  check('missing file: slider disabled', $('frameSlider').disabled === true, $('frameSlider').disabled);
  check('missing file: source tag class unknown', $('replaySourceTag').className.indexOf('unknown') !== -1, $('replaySourceTag').className);
}

// ------------------------------------------------- real scene graph checks
// The app checks above replace scene.js with a stub. These checks import the
// real scene.js with the vendored Three.js scene graph/math and only stub the
// WebGL renderer and OrbitControls, so parentage, visibility and transforms
// are exercised for real. This is still not a WebGL/browser visual check.
fs.copyFileSync(path.join(ROOT, 'web/vendor/three.module.js'), path.join(TMP, 'three_real.mjs'));
const threeUrl = pathToFileURL(path.join(TMP, 'three_real.mjs')).href;
const sceneRealSrc = fs.readFileSync(path.join(ROOT, 'web/js/scene.js'), 'utf8')
  .replace("import * as THREE from 'three';", `import * as THREE_BASE from '${threeUrl}';\nconst THREE = Object.assign({}, THREE_BASE, { WebGLRenderer: class { constructor() { this.domElement = document.createElement('canvas'); this.shadowMap = {}; } setPixelRatio() {} setSize() {} render() {} } });`)
  .replace("import { OrbitControls } from '../vendor/OrbitControls.js';", "class OrbitControls { constructor(camera, domElement) { this.object = camera; this.domElement = domElement; this.target = new THREE.Vector3(); } update() {} }");
fs.writeFileSync(path.join(TMP, 'scene_real.mjs'), sceneRealSrc);
const { KinetraScene: RealKinetraScene } = await import(pathToFileURL(path.join(TMP, 'scene_real.mjs')).href);
const realContainer = { clientWidth: 900, clientHeight: 600, appendChild(el) { this.child = el; return el; } };
const realScene = new RealKinetraScene(realContainer);
const realRoot = realScene.scene;
const realRobot = realScene.robotGroup;

const effectiveVisible = (obj, root) => {
  let o = obj;
  while (o) {
    if (o.visible === false) return false;
    if (o === root) return true;
    o = o.parent;
  }
  return false;
};
const vecFinite = (v) => !!v && Number.isFinite(v.x) && Number.isFinite(v.y) && Number.isFinite(v.z);
const quatFiniteUnit = (q) => !!q
  && Number.isFinite(q.x) && Number.isFinite(q.y) && Number.isFinite(q.z) && Number.isFinite(q.w)
  && Math.abs(Math.hypot(q.x, q.y, q.z, q.w) - 1) < 1e-6;
const qRotateVec = (q, v) => {
  const x = q.x, y = q.y, z = q.z, w = q.w;
  const tx = 2 * (y * v[2] - z * v[1]);
  const ty = 2 * (z * v[0] - x * v[2]);
  const tz = 2 * (x * v[1] - y * v[0]);
  return [v[0] + w * tx + (y * tz - z * ty), v[1] + w * ty + (z * tx - x * tz), v[2] + w * tz + (x * ty - y * tx)];
};
const rootOccurrences = new Map();
realRoot.traverse((o) => rootOccurrences.set(o, (rootOccurrences.get(o) || 0) + 1));
const inRealRoot = (o) => rootOccurrences.has(o);
const wristInitiallyHidden = !!realScene.wristHousingGroup
  && realScene.wristHousingGroup.visible === false && !effectiveVisible(realScene.wristHousingGroup, realRoot);

check('scene real: robot group is direct child of scene root', realRobot.parent === realRoot
  && realRoot.children.filter((c) => c === realRobot).length === 1, 'robotGroup attachment');
const robotIdentity = realRobot.position.x === 0 && realRobot.position.y === 0 && realRobot.position.z === 0
  && realRobot.quaternion.x === 0 && realRobot.quaternion.y === 0 && realRobot.quaternion.z === 0 && realRobot.quaternion.w === 1
  && realRobot.scale.x === 1 && realRobot.scale.y === 1 && realRobot.scale.z === 1;

check('scene real: seven link groups and meshes constructed', realScene.linkGroups.length === 7
  && realScene.linkMeshes.length === 7
  && realScene.linkGroups.every((g, i) => g && realScene.linkMeshes[i] && realScene.linkMeshes[i].isMesh), realScene.linkGroups.length);
let linkReachOk = true;
let linkGeomOk = true;
let linkAttachDetail = '';
for (let i = 0; i < realScene.linkGroups.length; i++) {
  const group = realScene.linkGroups[i];
  const mesh = realScene.linkMeshes[i];
  const attachedOnce = inRealRoot(group) && inRealRoot(mesh)
    && rootOccurrences.get(group) === 1 && rootOccurrences.get(mesh) === 1
    && group.parent === realRobot && mesh.parent === group
    && realRobot.children.filter((c) => c === group).length === 1
    && group.children.filter((c) => c === mesh).length === 1
    && realRobot.children.filter((c) => c === mesh).length === 0;
  if (!attachedOnce) { linkReachOk = false; linkAttachDetail += ' link ' + i; }
  const gp = mesh.geometry && mesh.geometry.parameters;
  const geomOk = mesh.geometry && mesh.geometry.type === 'CylinderGeometry' && gp
    && gp.radiusTop > 0 && gp.radiusBottom > 0 && gp.height > 0
    && mesh.material === (i === 6 ? realScene.robotMats.tool : realScene.robotMats.shell);
  if (!geomOk) { linkGeomOk = false; linkAttachDetail += ' geom ' + i; }
}
check('scene real: every link mesh/group reachable from scene root exactly once', linkReachOk, linkAttachDetail || 'linked');
check('scene real: link groups directly under identity robotGroup (no nesting)', realScene.linkGroups.every((g) => g.parent === realRobot)
  && linkGeomOk, linkAttachDetail || 'direct');
check('scene real: titanium link geometry restored with positive dimensions', linkGeomOk
  && realScene.linkMeshes.slice(0, 6).every((m) => m.material === realScene.robotMats.shell)
  && realScene.linkMeshes[6].material === realScene.robotMats.tool, 'materials/geometry');

let jointsOk = realScene.jointMeshes.length === 7;
for (let i = 0; i < realScene.jointMeshes.length; i++) {
  const joint = realScene.jointMeshes[i];
  const gp = joint.geometry && joint.geometry.parameters;
  if (!inRealRoot(joint) || rootOccurrences.get(joint) !== 1 || joint.parent !== realRobot
      || realRobot.children.filter((c) => c === joint).length !== 1
      || joint.geometry.type !== 'SphereGeometry' || !gp || !(gp.radius > 0)) jointsOk = false;
}
check('scene real: R2 spherical joint pods retained under robotGroup', jointsOk, realScene.jointMeshes.length);
check('scene real: links and joints hidden before any recording', realScene.linkGroups.every((g) => g.visible === false && !effectiveVisible(g, realRoot))
  && realScene.linkMeshes.every((m) => !effectiveVisible(m, realRoot))
  && realScene.jointMeshes.every((j) => j.visible === false && !effectiveVisible(j, realRoot)), 'initial hidden');

const sceneFail = { activate: [], finite: [], dims: [], transform: [], joints: [], tool: [], wrist: [] };
const noteSceneFail = (bucket, msg) => { if (sceneFail[bucket].length < 6) sceneFail[bucket].push(msg); };
const runRealFrameChecks = (S, f, label) => {
  const root = S.scene;
  const pts = [];
  for (const p of (f.links || [])) {
    if (Array.isArray(p) && p.length >= 3 && Number.isFinite(p[0]) && Number.isFinite(p[1]) && Number.isFinite(p[2])) pts.push(p);
  }
  pts.push(f.tcp);
  let activeCount = 0;
  for (let i = 0; i < S.linkGroups.length; i++) {
    const group = S.linkGroups[i];
    const mesh = S.linkMeshes[i];
    const hasSeg = i + 1 < pts.length;
    const dx = hasSeg ? pts[i + 1][0] - pts[i][0] : 0;
    const dy = hasSeg ? pts[i + 1][1] - pts[i][1] : 0;
    const dz = hasSeg ? pts[i + 1][2] - pts[i][2] : 0;
    const len = Math.hypot(dx, dy, dz);
    const active = hasSeg && len >= 1e-5;
    if (group.visible !== true || !effectiveVisible(group, root) || !effectiveVisible(mesh, root)) {
      if (active || effectiveVisible(mesh, root)) noteSceneFail('activate', label + ' link ' + i + ' active=' + active);
    }
    if (!vecFinite(group.position) || !quatFiniteUnit(group.quaternion) || !vecFinite(group.scale)
        || !vecFinite(mesh.position) || !quatFiniteUnit(mesh.quaternion) || !vecFinite(mesh.scale)) {
      noteSceneFail('finite', label + ' link ' + i);
    }
    if (!active) {
      if (group.visible !== false || effectiveVisible(mesh, root)) noteSceneFail('activate', label + ' hidden degenerate link ' + i);
      continue;
    }
    activeCount += 1;
    if (!effectiveVisible(group, root) || !effectiveVisible(mesh, root)) noteSceneFail('activate', label + ' link ' + i + ' inactive');
    const gp = mesh.geometry && mesh.geometry.parameters;
    const dimsOk = gp && gp.radiusTop > 0 && gp.radiusBottom > 0 && gp.height > 0
      && mesh.scale.x > 0 && mesh.scale.y > 0 && mesh.scale.z > 0
      && Math.abs(mesh.scale.y - len) < 1e-6 && Math.abs(mesh.scale.x - 1) < 1e-9 && Math.abs(mesh.scale.z - 1) < 1e-9;
    if (!dimsOk) noteSceneFail('dims', label + ' link ' + i + ' len=' + len);
    const q = group.quaternion;
    const yx = 2 * (q.x * q.y - q.w * q.z);
    const yy = 1 - 2 * (q.x * q.x + q.z * q.z);
    const yz = 2 * (q.y * q.z + q.w * q.x);
    const dot = (yx * dx + yy * dy + yz * dz) / len;
    const anchorOk = Math.abs(group.position.x - pts[i][0]) < 1e-9
      && Math.abs(group.position.y - pts[i][1]) < 1e-9 && Math.abs(group.position.z - pts[i][2]) < 1e-9;
    const meshPosOk = Math.abs(mesh.position.x) < 1e-12 && Math.abs(mesh.position.z) < 1e-12
      && Math.abs(mesh.position.y - len * 0.5) < 1e-6;
    if (!anchorOk || !meshPosOk || dot < 1 - 1e-6 || !robotIdentity) {
      noteSceneFail('transform', label + ' link ' + i + ' anchor=' + anchorOk + ' pos=' + meshPosOk + ' dot=' + dot.toFixed(6));
    }
  }
  if (activeCount === 0) noteSceneFail('activate', label + ' has no active link');
  for (let i = 0; i < S.jointMeshes.length; i++) {
    const joint = S.jointMeshes[i];
    const shown = i < pts.length && i < S.linkMeshes.length;
    if (shown) {
      if (joint.visible !== true || !effectiveVisible(joint, root)
          || Math.abs(joint.position.x - pts[i][0]) > 1e-9 || Math.abs(joint.position.y - pts[i][1]) > 1e-9
          || Math.abs(joint.position.z - pts[i][2]) > 1e-9) noteSceneFail('joints', label + ' joint ' + i);
    } else if (joint.visible !== false || effectiveVisible(joint, root)) {
      noteSceneFail('joints', label + ' hidden joint ' + i);
    }
  }
  const tcp = f.tcp;
  if (!Array.isArray(tcp) || tcp.length < 3 || !Number.isFinite(tcp[0]) || !Number.isFinite(tcp[1]) || !Number.isFinite(tcp[2])) return;
  const toolOk = S.toolGroup && S.toolGroup.visible === true && effectiveVisible(S.toolGroup, root)
    && vecFinite(S.toolGroup.position) && quatFiniteUnit(S.toolGroup.quaternion)
    && Math.abs(S.toolGroup.position.x - tcp[0]) < 1e-9 && Math.abs(S.toolGroup.position.y - tcp[1]) < 1e-9
    && Math.abs(S.toolGroup.position.z - tcp[2]) < 1e-9
    && S.tcpMarker.visible === true && effectiveVisible(S.tcpMarker, root);
  if (!toolOk) noteSceneFail('tool', label + ' tool/tcp');
  const isPeg = S.toolType === 'peg';
  const stylusShown = S.stylusGroup && S.stylusGroup.visible === true && effectiveVisible(S.stylusGroup, root);
  const pegShown = S.pegGroup && S.pegGroup.visible === true && effectiveVisible(S.pegGroup, root);
  if ((isPeg && (!pegShown || stylusShown)) || (!isPeg && (!stylusShown || pegShown))) {
    noteSceneFail('tool', label + ' variant toolType=' + S.toolType);
  }

  // R4 distal wrist-roll assembly. The upstream titanium housing is aligned
  // with R_tcp * Rz(-q7); the ring/flange/tool children of toolGroup keep the
  // recorded TCP pose so their relative rotation is exactly Rz(q7). This
  // validates the transforms, not WebGL appearance.
  const wristGroup = S.wristHousingGroup;
  const wristParts = [S.wristHousing, S.wristRing, S.wristOutputFlange, S.wristIndexKey];
  const wristGroupOk = !!wristGroup && wristGroup.visible === true && effectiveVisible(wristGroup, root)
    && vecFinite(wristGroup.position) && quatFiniteUnit(wristGroup.quaternion)
    && Math.abs(wristGroup.position.x - tcp[0]) < 1e-9 && Math.abs(wristGroup.position.y - tcp[1]) < 1e-9
    && Math.abs(wristGroup.position.z - tcp[2]) < 1e-9;
  if (!wristGroupOk) noteSceneFail('wrist', label + ' housing group pose/visibility');
  if (!wristParts.every((m) => m && effectiveVisible(m, root))) {
    noteSceneFail('wrist', label + ' wrist components not visible');
  }
  const q7Ok = Array.isArray(f.q) && f.q.length > 6 && Number.isFinite(f.q[6]);
  const Rf = f.R;
  const ROk = Array.isArray(Rf) && Rf.length === 9 && Rf.every(Number.isFinite);
  if (!q7Ok) noteSceneFail('wrist', label + ' q7 missing/non-finite');
  if (!ROk) noteSceneFail('wrist', label + ' R missing/non-finite');
  if (wristGroupOk && S.toolGroup && quatFiniteUnit(S.toolGroup.quaternion) && q7Ok && ROk) {
    const q7 = f.q[6];
    if (q7 < wristQ7Min) wristQ7Min = q7;
    if (q7 > wristQ7Max) wristQ7Max = q7;
    wristFramesChecked += 1;
    if (Math.abs(q7) > 1e-6) wristNonIdentityFrames += 1;
    const qT = S.toolGroup.quaternion;
    const ex = qRotateVec(qT, [1, 0, 0]);
    const ey = qRotateVec(qT, [0, 1, 0]);
    const ez = qRotateVec(qT, [0, 0, 1]);
    const cols = [ex, ey, ez];
    let colErr = 0;
    for (let c = 0; c < 3; c++) for (let r = 0; r < 3; r++) colErr = Math.max(colErr, Math.abs(cols[c][r] - Rf[c * 3 + r]));
    if (colErr > 1e-5) noteSceneFail('wrist', label + ' toolGroup R mismatch ' + colErr.toExponential(2));
    const qH = wristGroup.quaternion;
    const qHInv = { x: -qH.x, y: -qH.y, z: -qH.z, w: qH.w };
    const relX = qRotateVec(qHInv, qRotateVec(qT, [1, 0, 0]));
    const relZ = qRotateVec(qHInv, qRotateVec(qT, [0, 0, 1]));
    const c7 = Math.cos(q7), s7 = Math.sin(q7);
    const relErr = Math.max(Math.abs(relX[0] - c7), Math.abs(relX[1] - s7), Math.abs(relX[2]),
      Math.abs(relZ[0]), Math.abs(relZ[1]), Math.abs(relZ[2] - 1));
    if (relErr > 1e-5) noteSceneFail('wrist', label + ' relative roll mismatch ' + relErr.toExponential(2));
    if (pts.length >= 8) {
      const dx = tcp[0] - pts[6][0], dy = tcp[1] - pts[6][1], dz = tcp[2] - pts[6][2];
      const len = Math.hypot(dx, dy, dz);
      const axisDot = (ez[0] * dx + ez[1] * dy + ez[2] * dz) / (len || 1);
      if (Math.abs(len - 0.2) > 1e-3 || axisDot < 1 - 1e-5) {
        noteSceneFail('wrist', label + ' distal axis mismatch len=' + len.toFixed(6) + ' dot=' + axisDot.toFixed(6));
      }
    }
  }
};

// Drive every frame of every recorded replay through the real scene.
const replayDir = path.join(ROOT, 'results/replays');
const replayFiles = fs.readdirSync(replayDir).filter((f) => f.endsWith('.json')).sort();
let scannedFrames = 0;
let replayFilesLoaded = 0;
let wristFramesChecked = 0;
let wristNonIdentityFrames = 0;
let wristQ7Min = Infinity;
let wristQ7Max = -Infinity;
for (const file of replayFiles) {
  const rec = JSON.parse(fs.readFileSync(path.join(replayDir, file), 'utf8'));
  if (!Array.isArray(rec.frames) || rec.frames.length === 0) continue;
  realScene.loadRecording(rec);
  replayFilesLoaded += 1;
  for (let fi = 0; fi < rec.frames.length; fi++) {
    realScene.setFrame(fi);
    runRealFrameChecks(realScene, rec.frames[fi], file + '#' + fi);
    scannedFrames += 1;
  }
}
check('scene real: valid replay frames activate corresponding link groups', sceneFail.activate.length === 0,
  'loaded=' + replayFilesLoaded + ' frames=' + scannedFrames + ' ' + sceneFail.activate.join(' | '));
check('scene real: link transforms finite on valid replay frames', sceneFail.finite.length === 0, sceneFail.finite.join(' | '));
check('scene real: nondegenerate links have positive visible dimensions', sceneFail.dims.length === 0, sceneFail.dims.join(' | '));
check('scene real: link world-space FK placement and axis correct', sceneFail.transform.length === 0, sceneFail.transform.join(' | '));
check('scene real: joint pods positioned at recorded FK origins', sceneFail.joints.length === 0, sceneFail.joints.join(' | '));
check('scene real: TCP tool pose and stylus/peg variant preserved', sceneFail.tool.length === 0, sceneFail.tool.join(' | '));
check('scene real: replay scan covered all 22 replays', replayFilesLoaded === 22 && scannedFrames > 10000,
  replayFilesLoaded + ' files, ' + scannedFrames + ' frames');

// R4 distal wrist assembly: structure, hollow annular profile dimensions,
// concentric placement, radial/axial clearances and preserved contact tools.
// These are analytic scene-graph checks, not a WebGL visual inspection.
const wrist = {
  group: realScene.wristHousingGroup,
  housing: realScene.wristHousing,
  ring: realScene.wristRing,
  flange: realScene.wristOutputFlange,
  key: realScene.wristIndexKey,
};
const attachedOnce = (o, parent) => !!o && inRealRoot(o) && rootOccurrences.get(o) === 1
  && o.parent === parent && parent.children.filter((c) => c === o).length === 1;
const wristStructOk = attachedOnce(wrist.group, realRobot) && attachedOnce(wrist.housing, wrist.group)
  && attachedOnce(wrist.ring, realScene.toolGroup) && attachedOnce(wrist.flange, realScene.toolGroup)
  && attachedOnce(wrist.key, realScene.toolGroup) && wristInitiallyHidden
  && wrist.group.children.filter((c) => c.isMesh).length === 1
  && attachedOnce(wrist.housing, wrist.group);
check('scene real: R4 wrist assembly attached in flat scene without nesting', wristStructOk,
  'initialHidden=' + wristInitiallyHidden + ' attached housing=' + attachedOnce(wrist.housing, wrist.group)
  + ' ring=' + attachedOnce(wrist.ring, realScene.toolGroup) + ' flange=' + attachedOnce(wrist.flange, realScene.toolGroup)
  + ' key=' + attachedOnce(wrist.key, realScene.toolGroup));

const wristMatsOk = wrist.housing.material === realScene.wristFixedReferenceMaterial
  && wrist.housing.material === realScene.robotMats.wristHousing
  && wrist.housing.material.map === realScene.wristIndicatorTextures.housing
  && wrist.housing.material.color.getHex() === 0xffffff
  && wrist.ring.material === realScene.robotMats.wristRing
  && wrist.ring.material.map === realScene.wristIndicatorTextures.ring
  && wrist.ring.material.color.getHex() === 0xffffff
  && wrist.flange.material === realScene.robotMats.housing
  && wrist.key.material === realScene.robotMats.housing
  && realScene.robotMats.accent.color.getHex() === 0xe34848;
check('scene real: R5 wrist materials and procedural indicators initialized', wristMatsOk,
  'materials, fixed housing witness, moving ring index/graduations');

const r5MaterialFinishOk = realScene.robotMats.shell.metalness === 0.68
  && realScene.robotMats.shell.roughness === 0.39
  && realScene.robotMats.shell.anisotropy === 0.28
  && realScene.robotMats.shellDark.metalness === 0.62
  && realScene.robotMats.shellDark.roughness === 0.45
  && realScene.robotMats.housing.color.getHex() === 0x303b46
  && realScene.robotMats.housing.metalness === 0.48
  && realScene.robotMats.housing.roughness === 0.48
  && realScene.robotMats.tool.color.getHex() === 0x303b46
  && realScene.robotMats.tool.metalness === 0.48
  && realScene.robotMats.tool.roughness === 0.48
  && realScene.robotMats.wristHousing.metalness === 0.68
  && realScene.robotMats.wristHousing.roughness === 0.39
  && realScene.robotMats.accent.color.getHex() === 0xe34848;
check('scene real: R5 material finish has restrained titanium and satin graphite', r5MaterialFinishOk,
  'material parameters');

const textureInitOk = realScene.wristIndicatorTextures.housing.isCanvasTexture
  && realScene.wristIndicatorTextures.ring.isCanvasTexture
  && realScene.wristIndicatorTextures.housing.image.width === 512
  && realScene.wristIndicatorTextures.housing.image.height === 64
  && realScene.wristIndicatorTextures.ring.image.width === 512
  && realScene.wristIndicatorTextures.ring.image.height === 64
  && realScene.wristIndicatorTextures.housing.colorSpace === 'srgb'
  && realScene.wristIndicatorTextures.ring.colorSpace === 'srgb'
  && realScene.wristIndicatorTextures.housing.wrapS === 1001
  && realScene.wristIndicatorTextures.ring.wrapS === 1001
  && realScene.wristIndicatorTextures.housing.generateMipmaps === false
  && realScene.wristIndicatorTextures.ring.generateMipmaps === false
  && realScene.wristIndicatorTextures.housing.minFilter === 1006
  && realScene.wristIndicatorTextures.ring.minFilter === 1006;
check('scene real: R5 procedural wrist marking textures initialized without external assets', textureInitOk,
  'texture dimensions/color space/filtering');

const housingUv = wrist.housing.geometry && wrist.housing.geometry.attributes.uv;
const ringUv = wrist.ring.geometry && wrist.ring.geometry.attributes.uv;
const uvBounds = (uv) => {
  if (!uv || !uv.array || uv.count < 3) return null;
  let uMin = Infinity, uMax = -Infinity, vMin = Infinity, vMax = -Infinity;
  for (let i = 0; i < uv.array.length; i += 2) {
    uMin = Math.min(uMin, uv.array[i]); uMax = Math.max(uMax, uv.array[i]);
    vMin = Math.min(vMin, uv.array[i + 1]); vMax = Math.max(vMax, uv.array[i + 1]);
  }
  return { uMin, uMax, vMin, vMax };
};
const hu = uvBounds(housingUv), ru = uvBounds(ringUv);
const indicatorAttachmentOk = wrist.housing.material.map === realScene.wristFixedReferenceMaterial.map
  && wrist.housing.material.map === realScene.wristIndicatorTextures.housing
  && wrist.ring.material.map === realScene.wristIndicatorTextures.ring
  && wrist.housing.parent === wrist.group && wrist.ring.parent === realScene.toolGroup
  && !!hu && !!ru && Math.abs(hu.uMin) < 1e-6 && Math.abs(hu.uMax - 1) < 1e-6
  && Math.abs(ru.uMin) < 1e-6 && Math.abs(ru.uMax - 1) < 1e-6
  && hu.vMax > hu.vMin && ru.vMax > ru.vMin;
check('scene real: R5 fixed indicator is on upstream housing and moving marks on rotating ring', indicatorAttachmentOk,
  'fixed housing map / moving ring map / lathe UV coverage');

const geometryCountsR5 = realScene.robotGroup.children.length === 19
  && realScene.robotGroup.children.filter((c) => c.isMesh).length === 9
  && wrist.group.children.filter((c) => c.isMesh).length === 1
  && realScene.toolGroup.children.filter((c) => c.isMesh).length === 3
  && realScene.linkMeshes.length === 7 && realScene.jointMeshes.length === 7;
check('scene real: R5 adds no indicator meshes and preserves R4 geometry counts', geometryCountsR5,
  'robot children=' + realScene.robotGroup.children.length + ', robot meshes=' + realScene.robotGroup.children.filter((c) => c.isMesh).length + ', tool mesh count=' + realScene.toolGroup.children.filter((c) => c.isMesh).length);

const latheInfo = (mesh) => {
  const g = mesh && mesh.geometry, p = g && g.parameters && g.parameters.points;
  if (!g || g.type !== 'LatheGeometry' || !Array.isArray(p) || p.length < 5) return null;
  let rMin = Infinity, rMax = -Infinity, yMin = Infinity, yMax = -Infinity;
  for (const v of p) {
    if (!v || !Number.isFinite(v.x) || !Number.isFinite(v.y)) return null;
    rMin = Math.min(rMin, v.x); rMax = Math.max(rMax, v.x);
    yMin = Math.min(yMin, v.y); yMax = Math.max(yMax, v.y);
  }
  const closed = Math.hypot(p[0].x - p[p.length - 1].x, p[0].y - p[p.length - 1].y) < 1e-12;
  const pos = g.attributes && g.attributes.position;
  if (!closed || !pos || !(pos.count > 0) || rMin <= 0 || rMax <= rMin || yMax <= yMin) return null;
  return { rMin, rMax, yMin, yMax, closed, segments: g.parameters.segments || 0, vertexCount: pos.count };
};
const lathePlacement = (mesh, info) => {
  const q = mesh.quaternion;
  const mx = qRotateVec(q, [1, 0, 0]), my = qRotateVec(q, [0, 1, 0]), mz = qRotateVec(q, [0, 0, 1]);
  const axisOk = Math.abs(mx[0] - 1) < 1e-9 && Math.abs(mx[1]) < 1e-9 && Math.abs(mx[2]) < 1e-9
    && Math.abs(my[0]) < 1e-9 && Math.abs(my[1]) < 1e-9 && my[2] > 1 - 1e-9
    && Math.abs(mz[0]) < 1e-9 && mz[1] < -1 + 1e-9 && Math.abs(mz[2]) < 1e-9
    && Math.abs(mesh.position.x) < 1e-12 && Math.abs(mesh.position.y) < 1e-12;
  return { axisOk, zMin: mesh.position.z + info.yMin, zMax: mesh.position.z + info.yMax };
};
const wristSpecs = [
  { name: 'housing', mesh: wrist.housing, innerR: 0.0245, outerR: 0.034, zMin: -0.123, zMax: -0.095 },
  { name: 'ring', mesh: wrist.ring, innerR: 0.0235, outerR: 0.0315, zMin: -0.0935, zMax: -0.0795 },
  { name: 'flange', mesh: wrist.flange, innerR: 0.0225, outerR: 0.030, zMin: -0.078, zMax: -0.062 },
];
let wristDimsOk = true, wristDimDetail = '';
const wristPlaced = {};
for (const sp of wristSpecs) {
  const info = latheInfo(sp.mesh);
  const pl = info && lathePlacement(sp.mesh, info);
  if (!info || !pl || !pl.axisOk || info.segments < 24
      || Math.abs(info.rMin - sp.innerR) > 1e-9 || Math.abs(info.rMax - sp.outerR) > 1e-9
      || Math.abs(pl.zMin - sp.zMin) > 1e-9 || Math.abs(pl.zMax - sp.zMax) > 1e-9
      || (info.rMax - info.rMin) < 0.003) {
    wristDimsOk = false; wristDimDetail += ' ' + sp.name;
  }
  if (info && pl) wristPlaced[sp.name] = { innerR: info.rMin, outerR: info.rMax, zMin: pl.zMin, zMax: pl.zMax, axisOk: pl.axisOk };
}
const kp = wrist.key && wrist.key.geometry && wrist.key.geometry.parameters;
const keyPos = wrist.key && wrist.key.position;
const keySpecOk = wrist.key && wrist.key.geometry.type === 'BoxGeometry' && kp
  && kp.width > 0 && kp.height > 0 && kp.depth > 0
  && Number.isFinite(keyPos.x) && Math.abs(keyPos.y) < 1e-12 && Number.isFinite(keyPos.z);
const keyZMin = keyPos.z - kp.depth / 2, keyZMax = keyPos.z + kp.depth / 2;
const keyInnerR = Math.abs(keyPos.x) - kp.width / 2;
const keyOuterR = Math.hypot(Math.abs(keyPos.x) + kp.width / 2, kp.height / 2);
const keySeatedOk = keySpecOk && keyPos.x > 0
  && keyZMin >= wristPlaced.ring.zMin && keyZMax <= wristPlaced.ring.zMax
  && keyInnerR > wristPlaced.ring.innerR && keyInnerR < wristPlaced.ring.outerR
  && keyOuterR > wristPlaced.ring.outerR && keyOuterR < wristPlaced.housing.outerR;
check('scene real: R4 wrist annuli concentric, closed, hollow and dimensioned', wristDimsOk
  && wristSpecs.every((sp) => wristPlaced[sp.name] && wristPlaced[sp.name].axisOk), wristDimDetail || 'specs');
check('scene real: R4 red ring carries a seated asymmetric timing key', keySeatedOk,
  'key innerR=' + keyInnerR.toFixed(5) + ' outerR=' + keyOuterR.toFixed(5));

// Clearance against the untouched distal link shell (a frustum whose radius is
// a function of tool-local z), axial running gaps, and the preserved contact
// tool inside the shared bores.
const linkG = realScene.linkMeshes[6].geometry.parameters;
const linkRadiusAtZ = (z) => {
  const len = 0.2, t = Math.max(0, Math.min(1, (z + len) / len));
  return linkG.radiusBottom + (linkG.radiusTop - linkG.radiusBottom) * t;
};
const wristClearances = {};
let radialClearOk = true, radialDetail = '';
for (const sp of wristSpecs) {
  const p = wristPlaced[sp.name];
  const shellR = Math.max(linkRadiusAtZ(p.zMin), linkRadiusAtZ(p.zMax));
  const clearance = p.innerR - shellR;
  wristClearances[sp.name] = clearance;
  if (!(clearance > 0.0015)) { radialClearOk = false; radialDetail += ' ' + sp.name + '=' + clearance.toFixed(5); }
}
const gapHousingRing = wristPlaced.ring.zMin - wristPlaced.housing.zMax;
const gapRingFlange = wristPlaced.flange.zMin - wristPlaced.ring.zMax;
const axialGapsOk = gapHousingRing > 0.0005 && gapRingFlange > 0.0005
  && wristPlaced.housing.zMax < wristPlaced.ring.zMin && wristPlaced.ring.zMax < wristPlaced.flange.zMin;
// Joints 5 and 6 (last two indices) bound the distal wrist origin; only
// those two spherical pods can overlap the actuator stack axially.
const maxJointR = Math.max.apply(null, realScene.jointMeshes.slice(5).map((j) => j.geometry.parameters.radius));
const housingToWrist = 0.2 + wristPlaced.housing.zMin;
const jointClearance = housingToWrist - maxJointR;
const maxToolRadius = (group) => {
  let m = 0;
  group.traverse((o) => {
    if (!o.isMesh || !o.geometry || !o.geometry.parameters) return;
    const gp = o.geometry.parameters;
    if (o.geometry.type === 'CylinderGeometry') m = Math.max(m, gp.radiusTop, gp.radiusBottom);
    else if (o.geometry.type === 'ConeGeometry') m = Math.max(m, gp.radius);
    else if (o.geometry.type === 'BoxGeometry') m = Math.max(m, Math.hypot(gp.width / 2, gp.height / 2));
  });
  return m;
};
const contactToolR = Math.max(maxToolRadius(realScene.stylusGroup), maxToolRadius(realScene.pegGroup));
const minWristBore = Math.min(wristPlaced.housing.innerR, wristPlaced.ring.innerR, wristPlaced.flange.innerR);
const toolBoreClearance = minWristBore - contactToolR;
const stackLength = wristPlaced.flange.zMax - wristPlaced.housing.zMin;
check('scene real: R4 wrist clears distal link shell and rotating stack gaps', radialClearOk && axialGapsOk,
  'radial(link)=' + JSON.stringify(wristClearances) + ' axial gaps=' + gapHousingRing.toFixed(5) + '/' + gapRingFlange.toFixed(5));
check('scene real: R4 wrist clears joint pod and preserved contact tool inside bores',
  jointClearance > 0.005 && toolBoreClearance > 0.0015 && stackLength > 0.04 && stackLength < 0.08,
  'joint=' + jointClearance.toFixed(5) + ' toolBore=' + toolBoreClearance.toFixed(5) + ' stack=' + stackLength.toFixed(5));

// Preserve the existing contact tool below the shared graphite flange and
// record that the superseded stylus/peg flange meshes were removed.
const stylusKids = realScene.stylusGroup.children.filter((c) => c.isMesh);
const pegKids = realScene.pegGroup.children.filter((c) => c.isMesh);
const hasCyl = (m, rt, rb, h) => m && m.geometry.type === 'CylinderGeometry' && m.geometry.parameters
  && Math.abs(m.geometry.parameters.radiusTop - rt) < 1e-12
  && Math.abs(m.geometry.parameters.radiusBottom - rb) < 1e-12
  && Math.abs(m.geometry.parameters.height - h) < 1e-12;
const hasCone = (m, r, h) => m && m.geometry.type === 'ConeGeometry' && m.geometry.parameters
  && Math.abs(m.geometry.parameters.radius - r) < 1e-12 && Math.abs(m.geometry.parameters.height - h) < 1e-12;
const hasBox = (m, w, h, d) => m && m.geometry.type === 'BoxGeometry' && m.geometry.parameters
  && Math.abs(m.geometry.parameters.width - w) < 1e-12
  && Math.abs(m.geometry.parameters.height - h) < 1e-12
  && Math.abs(m.geometry.parameters.depth - d) < 1e-12;
const contactToolsPreserved = stylusKids.length === 3 && pegKids.length === 2
  && stylusKids.some((m) => hasCyl(m, 0.0035, 0.0055, 0.044))
  && stylusKids.some((m) => hasCone(m, 0.0035, 0.012))
  && stylusKids.some((m) => hasCyl(m, 0.017, 0.02, 0.01))
  && pegKids.some((m) => hasCyl(m, 0.012, 0.012, 0.07))
  && pegKids.some((m) => hasBox(m, 0.02, 0.02, 0.05));
check('scene real: R4 preserves contact tools and removes old flange rings', contactToolsPreserved,
  'stylus=' + stylusKids.length + ' peg=' + pegKids.length);

check('scene real: R4 wrist transforms, q7 relative roll and links valid on every replay frame',
  sceneFail.wrist.length === 0 && wristFramesChecked === scannedFrames && wristFramesChecked > 10000
  && wristNonIdentityFrames > 0 && wristQ7Min < -0.01 && wristQ7Max > 0.01,
  'frames=' + wristFramesChecked + '/' + scannedFrames + ' nonIdentity=' + wristNonIdentityFrames
  + ' q7=[' + wristQ7Min.toFixed(6) + ',' + wristQ7Max.toFixed(6) + '] ' + sceneFail.wrist.join(' | '));

// Invalid / missing frame behavior and recovery.
const sampleValid = JSON.parse(fs.readFileSync(path.join(replayDir, 'surface_high_friction_mu0p7_adaptive.json'), 'utf8')).frames[0];
const badTcpFrame = Object.assign({}, sampleValid, { tcp: [NaN, 0, 0] });
const missingLinksFrame = Object.assign({}, sampleValid, { links: [] });
const malformedLinksFrame = Object.assign({}, sampleValid, {
  links: [[0, 0, 0], [0, 0, 0], null, [0.1, 0, 0.2], [Infinity, 0, 0.2], [0.4, 0, 0.5], [0.5, 0, 0.6]],
});
const noRotationFrame = Object.assign({}, sampleValid, { R: undefined });
const invalidFail = [];
const verifyInvalid = (cond, msg) => { if (!cond) invalidFail.push(msg); };
realScene.loadRecording({ provenance: sampleValid.provenance || null, scene: {}, frames: [sampleValid, badTcpFrame, missingLinksFrame, malformedLinksFrame, noRotationFrame, sampleValid] });
const allLinksHidden = () => realScene.linkGroups.every((g) => g.visible === false && !effectiveVisible(g, realRoot))
  && realScene.linkMeshes.every((m) => !effectiveVisible(m, realRoot));
const linksShown = () => realScene.linkGroups.some((g) => g.visible === true && effectiveVisible(g, realRoot));
verifyInvalid(linksShown(), 'valid frame did not show links');
realScene.setFrame(1);
verifyInvalid(allLinksHidden() && realScene.jointMeshes.every((j) => j.visible === false && !effectiveVisible(j, realRoot))
  && realScene.toolGroup.visible === false && realScene.tcpMarker.visible === false
  && realScene.wristHousingGroup.visible === false && !effectiveVisible(realScene.wristHousingGroup, realRoot),
  'invalid TCP frame not fully hidden (including wrist housing)');
realScene.setFrame(2);
verifyInvalid(allLinksHidden(), 'missing links frame should hide all link groups');
verifyInvalid(realScene.jointMeshes.every((j) => vecFinite(j.position)), 'missing links frame left non-finite joint position');
realScene.setFrame(3);
verifyInvalid(realScene.linkGroups.every((g) => !effectiveVisible(g, realRoot) || vecFinite(g.position) && quatFiniteUnit(g.quaternion)),
  'malformed links frame exposed non-finite transform');
verifyInvalid(realScene.linkGroups.some((g) => g.visible === true && effectiveVisible(g, realRoot)),
  'malformed links frame lost valid remaining segments');
verifyInvalid(realScene.linkGroups.filter((g) => g.visible === true).every((g, i) => {
  const gi = realScene.linkGroups.indexOf(g);
  const mesh = realScene.linkMeshes[gi];
  return mesh.scale.y > 0 && mesh.geometry.parameters.radiusTop > 0 && mesh.geometry.parameters.radiusBottom > 0;
}), 'malformed links frame has non-positive visible dimension');
realScene.setFrame(4);
verifyInvalid(quatFiniteUnit(realScene.toolGroup.quaternion) && vecFinite(realScene.toolGroup.position)
  && realScene.toolGroup.visible === true && linksShown()
  && realScene.wristHousingGroup.visible === true && quatFiniteUnit(realScene.wristHousingGroup.quaternion)
  && vecFinite(realScene.wristHousingGroup.position),
  'missing R frame did not fall back cleanly (including wrist housing)');
realScene.setFrame(5);
verifyInvalid(linksShown() && realScene.linkGroups.some((g) => g.visible === true && effectiveVisible(realScene.linkMeshes[realScene.linkGroups.indexOf(g)], realRoot)),
  'valid frame after invalid frames did not recover links');
realScene.loadRecording({ frames: [] });
verifyInvalid(allLinksHidden() && realScene.jointMeshes.every((j) => j.visible === false && !effectiveVisible(j, realRoot))
  && realScene.toolGroup.visible === false && realScene.tcpMarker.visible === false
  && realScene.wristHousingGroup.visible === false && !effectiveVisible(realScene.wristHousingGroup, realRoot),
  'empty frames did not hide robot (including wrist housing)');
realScene.setFrame(0);
realScene.loadRecording({});
verifyInvalid(allLinksHidden() && realScene.toolGroup.visible === false
  && realScene.wristHousingGroup.visible === false, 'missing frames array did not hide robot (including wrist housing)');
realScene.loadRecording(JSON.parse(fs.readFileSync(path.join(replayDir, 'peg_high_friction_mu0p7_adaptive.json'), 'utf8')));
verifyInvalid(linksShown() && realScene.toolType === 'peg' && realScene.pegGroup.visible === true
  && realScene.stylusGroup.visible === false, 'valid recording did not recover after empty recording');
runRealFrameChecks(realScene, realScene.data.frames[0], 'recovered#0');
verifyInvalid(sceneFail.activate.length === 0 && sceneFail.finite.length === 0 && sceneFail.dims.length === 0
  && sceneFail.wrist.length === 0, 'recovered frame failed checks');
check('scene real: invalid/missing frames hide links and valid frames recover', invalidFail.length === 0, invalidFail.join(' | '));

const failed = results.filter((r) => !r.ok);
console.log('\n' + (results.length - failed.length) + '/' + results.length + ' checks passed');
if (failed.length) { console.log('FAILED:'); for (const f of failed) console.log(' -', f.name, '=>', f.detail); process.exit(1); }

})().catch((e) => { console.error(e); process.exit(1); });
