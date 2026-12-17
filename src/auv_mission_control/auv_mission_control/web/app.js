'use strict';
/* AUV Mission Control. Talks only to the Jetson that served this page; no internet needed. */

const $ = (sel, el = document) => el.querySelector(sel);
const $$ = (sel, el = document) => Array.from(el.querySelectorAll(sel));
const esc = (s) => String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const clone = (o) => JSON.parse(JSON.stringify(o));
const num = (v, d = 2) => (v === null || v === undefined || Number.isNaN(Number(v)) ? '–' : Number(v).toFixed(d));
const OBJECTIVE_TYPES = ['BUOY', 'GATE', 'BIN_DROP', 'TORPEDO', 'PATH'];
const ENUMS = {
  type: OBJECTIVE_TYPES,
  camera: ['front', 'bottom'],
  pattern: ['SWEEP', 'LAWNMOWER'],
  action_type: ['NONE', 'DROP_MARKER', 'FIRE_TORPEDO'],
  start_position: ['middle of an edge', 'corner, pool to its right', 'corner, pool to its left'],
};
const END_STAGES = ['MISSION_COMPLETE', 'SAFETY_SURFACE_COMPLETE', 'ABORTED_BEFORE_START'];
const COLORS = ['#0b5cad', '#d9480f', '#2b8a3e', '#862e9c', '#c2255c', '#1098ad', '#5c940d', '#e67700'];
const HINTS = {
  total_timeout_sec: 'Time limit for the whole mission. The objectives stop early enough to reach the octagon.',
  tick_rate_hz: 'How often the behaviour tree runs.',
  odom_state_timeout_sec: 'Odometry older than this counts as missing.',
  vision_state_timeout_sec: 'A detection older than this counts as not seen.',
  dvl_lost_abort_sec: 'Abort if the DVL lock is lost for longer than this.',
  octagon_reserve_speed_mps: 'Speed assumed when working out the time needed to reach the octagon.',
  octagon_reserve_fixed_sec: 'Extra time kept for turning, finishing a task and surfacing.',
  default_cruise_depth: 'Depth while travelling to the octagon (m).',
  surface_depth_m: 'Depth target when surfacing (m).',
  min_sightings: 'Sightings that must agree before the octagon counts as found.',
  max_correction_m: 'Ignore sightings further than this from the octagon waypoint (m).',
  look_timeout_sec: 'Time for one turn on the spot looking for it.',
  safe_min_depth_m: 'Shallowest depth a waypoint should use (m).',
  length_ahead_m: 'Pool size straight ahead of the AUV at the start (m).',
  width_across_m: 'Pool size across the AUV at the start (m).',
  start_position: 'Where the AUV is when the Pi daemon starts, facing into the pool.',
  start_from_wall_m: 'Wall behind the AUV to the AUV centre at the start (m). Also used for the side wall when starting in a corner.',
  wall_margin_m: 'Keep this far from the walls when fitting the abort boundary (m).',
  safe_max_depth_m: 'Going deeper than this aborts the mission (m).',
  pos_tolerance_m: 'The waypoint counts as reached within this distance (m).',
  yaw_tolerance_deg: 'Heading counts as reached within this many degrees.',
  max_retries: 'Times the search and alignment are retried.',
  radius_m: 'Size of the search pattern (m).',
  sweep: 'Bin: fly the search pattern when the bin is not in view. Off: never sweep. Either way, a bin that was seen and then lost is first looked for where it was last seen.',
  open_sec: 'Bin: keep the dropper open and hold position over the bin this long (s), then close it and finish (task mode then surfaces).',
  hold_timeout_sec: 'Longest wait for control and payload arming before the payload acts (s).',
  look_sec: 'Bin: hold still and watch this long after going back to where the bin was last seen, or (sweep off) instead of the sweep (s).',
  pixel_err_tol_px: 'Aligned when the target centre is within this many pixels.',
  hold_duration_sec: 'Must stay aligned this long.',
  vision_coast_timeout_sec: 'During alignment, keep steering on the last detection this long after it is missed, then hold still (s).',
  align_gain: 'Bin: speed (m/s) per metre between the dropper and the target while aligning. Lower is slower but overshoots less.',
  align_speed_mps: 'Fastest speed while lining up with the target (m/s).',
  fallback_tol_m: 'Bin: if the alignment times out, drop anyway when the dropper is this close (m) and the target was seen in the last second. 0 = off.',
  fallback_tol_px: 'The same fallback when there is no height above the floor (pixels). 0 = off.',
  min_height_m: 'Bin: camera closer than this to the target means the height reading is not trusted; align in pixels instead (m).',
  min_depth_m: 'Bin: shallower than this (for example out of water on the bench), align in pixels instead (m).',
  target_class: 'YOLO class name to look for.',
  marker_class: 'YOLO class name of the marker in the bin.',
  aim_class: 'YOLO class name to aim the torpedo at.',
  camera: 'Camera whose images go to YOLO during this objective.',
  min_detection_confidence: 'Detections below this confidence are ignored.',
};

const S = {
  defaults: null,
  cfg: null, // {mission_config, guidance, launch}
  profileName: '',
  dirty: false,
  validation: { errors: [], warnings: [] },
  placing: null, // objective index waiting for a map click
  openObjectives: new Set(),
  state: null,
  lastOk: 0,
  track: [],
  trackSince: 0,
  trackRunId: null,
  cam: '',
  runs: [],
  runId: null,
  run: null,
  runCfg: null,
  cursorT: null,
  tab: 'setup',
  sub: 'objectives',
};

// ======================= API, dialogs =======================
async function api(method, path, body, timeoutMs = 10000) {
  const ctrl = new AbortController();
  const timer = setTimeout(() => ctrl.abort(), timeoutMs);
  try {
    const res = await fetch(path, {
      method, signal: ctrl.signal, cache: 'no-store',
      headers: body !== undefined ? { 'Content-Type': 'application/json' } : {},
      body: body !== undefined ? JSON.stringify(body) : undefined,
    });
    const data = await res.json().catch(() => ({}));
    if (!res.ok) {
      const err = new Error(data.error || `${res.status} ${res.statusText}`);
      err.details = data.details || {};
      throw err;
    }
    return data;
  } catch (e) {
    if (e.name === 'AbortError') throw new Error('No answer from the Jetson (timed out)');
    throw e;
  } finally {
    clearTimeout(timer);
  }
}

let toastTimer = null;
function toast(msg, fail = false) {
  const el = $('#toast');
  el.textContent = msg;
  el.className = 'toast' + (fail ? ' fail' : '');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => el.classList.add('hidden'), fail ? 7000 : 3500);
}

function dialog(title, html, { ok = 'OK', danger = false, cancel = 'Cancel', input = null } = {}) {
  return new Promise((resolve) => {
    $('#modalTitle').textContent = title;
    $('#modalBody').innerHTML = html + (input !== null
      ? `<input type="text" id="modalInput" value="${esc(input)}" style="margin-top:.6rem">` : '');
    const okBtn = $('#modalOk');
    okBtn.textContent = ok;
    okBtn.className = 'btn ' + (danger ? 'danger' : 'primary');
    $('#modalCancel').textContent = cancel;
    $('#modal').classList.remove('hidden');
    const field = $('#modalInput');
    if (field) { field.focus(); field.select(); }
    const done = (value) => {
      $('#modal').classList.add('hidden');
      okBtn.onclick = $('#modalCancel').onclick = null;
      resolve(value);
    };
    okBtn.onclick = () => done(input !== null ? $('#modalInput').value.trim() : true);
    $('#modalCancel').onclick = () => done(input !== null ? null : false);
  });
}

// ======================= tabs =======================
function showTab(tab) {
  S.tab = tab;
  $$('#tabs button').forEach((b) => b.classList.toggle('active', b.dataset.tab === tab));
  $$('.tab').forEach((t) => t.classList.toggle('active', t.id === `tab-${tab}`));
  if (tab === 'results') loadRuns();
  redrawAll();
}
$$('#tabs button').forEach((b) => (b.onclick = () => showTab(b.dataset.tab)));
$$('#setupTabs button').forEach((b) => (b.onclick = () => {
  S.sub = b.dataset.sub;
  $$('#setupTabs button').forEach((x) => x.classList.toggle('active', x === b));
  $$('[data-subpanel]').forEach((p) => p.classList.toggle('hidden', p.dataset.subpanel !== S.sub));
  if (S.sub === 'yaml') refreshYaml();
}));

// ======================= config helpers =======================
function planner(cfg = S.cfg) {
  const mc = cfg.mission_config || (cfg.mission_config = {});
  const root = mc.bt_mission_planner || (mc.bt_mission_planner = {});
  return root.ros__parameters || (root.ros__parameters = {});
}
function objectives(cfg = S.cfg) {
  const p = planner(cfg);
  if (!Array.isArray(p.objectives)) p.objectives = [];
  return p.objectives;
}
function enabledObjectives(cfg = S.cfg) {
  return objectives(cfg).filter((o) => o.enabled !== false);
}

let validateTimer = null;
function changed({ rerender = false } = {}) {
  S.dirty = true;
  $('#dirty').classList.remove('hidden');
  localStorage.setItem('auvmc.draft', JSON.stringify({ cfg: S.cfg, profileName: S.profileName }));
  if (rerender) renderSetup();
  drawSetupMap();
  updateTaskObjectives();
  clearTimeout(validateTimer);
  validateTimer = setTimeout(validate, 350);
}

/* Profiles saved before a search or payload setting existed get it from the default objective of the same type */
function addNewSearchSettings(cfg) {
  const templates = planner(S.defaults).objectives || [];
  for (const obj of planner(cfg).objectives || []) {
    const t = templates.find((o) => o.type === obj.type);
    if (!t) continue;
    for (const group of ['search', 'payload']) {
      if (!t[group] || !obj[group]) continue;
      for (const [k, v] of Object.entries(t[group])) if (!(k in obj[group])) obj[group][k] = clone(v);
    }
  }
}

function setConfig(cfg, profileName, dirty = false) {
  S.cfg = clone(cfg);
  addNewSearchSettings(S.cfg);
  S.cfg.launch = Object.assign({}, S.defaults.launch, S.cfg.launch || {});
  S.profileName = profileName;
  S.dirty = dirty;
  poolMessage = '';
  S.placing = null;
  $('#dirty').classList.toggle('hidden', !dirty);
  if (!dirty) localStorage.removeItem('auvmc.draft');
  renderSetup();
  renderLaunchForm();
  validate();
  refreshProfileSelect();
}

// ======================= generic form =======================
function label(key) { return key.replace(/_/g, ' '); }

function makeInput(obj, key, onChange) {
  const value = obj[key];
  let el;
  const options = ENUMS[key];
  if (options && (typeof value === 'string' || value === undefined)) {
    el = document.createElement('select');
    const list = options.includes(value) || value === undefined ? options : [value, ...options];
    el.innerHTML = list.map((o) => `<option${o === value ? ' selected' : ''}>${esc(o)}</option>`).join('');
    el.onchange = () => { obj[key] = el.value; onChange(); };
  } else if (typeof value === 'boolean') {
    el = document.createElement('input');
    el.type = 'checkbox';
    el.checked = value;
    el.onchange = () => { obj[key] = el.checked; onChange(); };
  } else if (typeof value === 'number') {
    el = document.createElement('input');
    el.type = 'number';
    el.step = 'any';
    el.value = value;
    el.oninput = () => { if (el.value !== '' && !Number.isNaN(Number(el.value))) { obj[key] = Number(el.value); onChange(); } };
  } else if (Array.isArray(value)) {
    el = document.createElement('input');
    el.type = 'text';
    const primitive = value.every((v) => v === null || typeof v !== 'object');
    if (primitive) {
      el.value = value.join(', ');
      el.placeholder = 'comma separated';
      el.oninput = () => {
        obj[key] = el.value.split(',').map((s) => s.trim()).filter((s) => s !== '')
          .map((s) => (s !== '' && !Number.isNaN(Number(s)) ? Number(s) : s));
        onChange();
      };
    } else {
      el = document.createElement('textarea');
      el.className = 'mono';
      el.value = JSON.stringify(value, null, 1);
      el.onchange = () => { try { obj[key] = JSON.parse(el.value); onChange(); el.style.borderColor = ''; } catch { el.style.borderColor = 'var(--fail)'; } };
    }
  } else {
    el = document.createElement('input');
    el.type = 'text';
    el.value = value ?? '';
    el.oninput = () => { obj[key] = el.value === '' && value === null ? null : el.value; onChange(); };
  }
  return el;
}

function renderFields(container, obj, onChange, { skip = [], depth = 0 } = {}) {
  for (const key of Object.keys(obj)) {
    if (skip.includes(key)) continue;
    const value = obj[key];
    if (value && typeof value === 'object' && !Array.isArray(value)) {
      if (isPoint(value)) { container.appendChild(pointRow(key, value, onChange)); continue; }
      const det = document.createElement('details');
      det.className = 'group';
      det.open = depth < 1 && Object.keys(value).length <= 8;
      det.innerHTML = `<summary>${esc(label(key))}</summary>`;
      renderFields(det, value, onChange, { depth: depth + 1 });
      container.appendChild(det);
      continue;
    }
    const row = document.createElement('div');
    row.className = 'form-row';
    row.innerHTML = `<label title="${esc(key)}">${esc(label(key))}</label>`;
    row.appendChild(makeInput(obj, key, onChange));
    if (HINTS[key]) row.insertAdjacentHTML('beforeend', `<div class="hint">${esc(HINTS[key])}</div>`);
    container.appendChild(row);
  }
}

function isPoint(v) { return ['x', 'y'].every((k) => typeof v[k] === 'number') && Object.keys(v).every((k) => ['x', 'y', 'z', 'yaw_deg'].includes(k)); }
function pointRow(key, value, onChange) {
  const row = document.createElement('div');
  row.className = 'form-row';
  row.innerHTML = `<label>${esc(label(key))}</label>`;
  const box = document.createElement('div');
  box.className = 'inline-fields';
  for (const k of ['x', 'y', 'z', 'yaw_deg']) {
    if (!(k in value)) continue;
    const l = document.createElement('label');
    l.textContent = k === 'yaw_deg' ? 'yaw°' : (k === 'z' ? 'depth z' : k);
    const input = makeInput(value, k, onChange);
    input.dataset.point = `${key}.${k}`;
    l.appendChild(input);
    box.appendChild(l);
  }
  row.appendChild(box);
  return row;
}

// ======================= setup tab =======================
function renderSetup() {
  renderObjectives();
  const p = planner();
  const mission = $('#missionForm');
  mission.innerHTML = '';
  renderPoolLayout();
  renderFields(mission, p, () => changed(), { skip: ['objectives', 'pool_layout'] });

  const guidance = $('#guidanceForm');
  guidance.innerHTML = '';
  const g = S.cfg.guidance || (S.cfg.guidance = {});
  for (const node of Object.keys(g)) {
    const params = g[node] && g[node].ros__parameters;
    const h = document.createElement('h3');
    h.textContent = node;
    guidance.appendChild(h);
    renderFields(guidance, params || g[node], () => changed());
  }

  const other = $('#otherForm');
  other.innerHTML = '';
  const mc = S.cfg.mission_config;
  const keys = Object.keys(mc).filter((k) => k !== 'bt_mission_planner');
  if (!keys.length) other.innerHTML = '<p class="muted">None.</p>';
  for (const node of keys) {
    const h = document.createElement('h3');
    h.textContent = node;
    other.appendChild(h);
    renderFields(other, (mc[node] && mc[node].ros__parameters) || mc[node], () => changed());
  }
  drawSetupMap();
  updateTaskObjectives();
}

function renderObjectives() {
  const box = $('#objectives');
  box.innerHTML = '';
  const list = objectives();
  let order = 0;
  list.forEach((obj, i) => {
    const on = obj.enabled !== false;
    if (on) order += 1;
    const card = document.createElement('div');
    card.className = 'obj' + (on ? '' : ' off') + (S.placing === i ? ' placing' : '');
    const wp = obj.waypoint || {};
    card.innerHTML = `
      <div class="obj-head">
        <span class="obj-num" style="background:${on ? COLORS[(order - 1) % COLORS.length] : '#9aa6b8'}">${on ? order : '–'}</span>
        <input type="checkbox" title="Switch on/off for this run" ${on ? 'checked' : ''} data-act="toggle">
        <span class="obj-title">${esc(obj.id || '(no id)')}</span>
        <span class="tag">${esc(obj.type || '?')}</span>
        <span class="muted small">(${num(wp.x, 1)}, ${num(wp.y, 1)}) · ${num(wp.z, 1)} m · ${num(obj.timeout_sec, 0)} s</span>
        <span style="flex:1"></span>
        <button class="btn icon" data-act="place" title="Click the map to set the waypoint">${S.placing === i ? 'Click map…' : 'Place'}</button>
        <button class="btn icon" data-act="up" title="Earlier" ${i === 0 ? 'disabled' : ''}>↑</button>
        <button class="btn icon" data-act="down" title="Later" ${i === list.length - 1 ? 'disabled' : ''}>↓</button>
        <button class="btn icon" data-act="dup" title="Duplicate">Copy</button>
        <button class="btn icon" data-act="del" title="Delete">✕</button>
        <button class="btn icon" data-act="open">${S.openObjectives.has(i) ? 'Hide' : 'Edit'}</button>
      </div>`;
    if (S.openObjectives.has(i)) {
      const body = document.createElement('div');
      body.className = 'obj-body';
      renderFields(body, obj, () => { changed(); updateCardSummary(card, obj); }, { skip: ['enabled'] });
      card.appendChild(body);
    }
    card.querySelector('.obj-head').onclick = (ev) => {
      const act = ev.target.dataset.act;
      if (!act) return;
      if (act === 'toggle') { obj.enabled = ev.target.checked; changed({ rerender: true }); return; }
      if (act === 'open') { S.openObjectives.has(i) ? S.openObjectives.delete(i) : S.openObjectives.add(i); renderObjectives(); return; }
      if (act === 'place') { S.placing = S.placing === i ? null : i; renderObjectives(); drawSetupMap(); placingHint(); return; }
      if (act === 'up' || act === 'down') {
        const j = act === 'up' ? i - 1 : i + 1;
        [list[i], list[j]] = [list[j], list[i]];
        S.openObjectives.clear();
        changed({ rerender: true });
        return;
      }
      if (act === 'dup') {
        const copy = clone(obj);
        copy.id = uniqueId(obj.id || 'objective');
        list.splice(i + 1, 0, copy);
        S.openObjectives.clear();
        changed({ rerender: true });
        return;
      }
      if (act === 'del') {
        dialog('Delete objective?', `<p>Delete <b>${esc(obj.id)}</b> from this profile? Switching it off keeps it for later.</p>`, { ok: 'Delete', danger: true })
          .then((yes) => { if (yes) { list.splice(i, 1); S.openObjectives.clear(); S.placing = null; changed({ rerender: true }); } });
      }
    };
    box.appendChild(card);
  });
  if (!list.length) box.innerHTML = '<p class="muted">No objectives yet.</p>';
}

function updateCardSummary(card, obj) {
  const wp = obj.waypoint || {};
  const title = card.querySelector('.obj-title');
  if (title) title.textContent = obj.id || '(no id)';
  const tag = card.querySelector('.tag');
  if (tag) tag.textContent = obj.type || '?';
  const info = card.querySelector('.obj-head .muted');
  if (info) info.textContent = `(${num(wp.x, 1)}, ${num(wp.y, 1)}) · ${num(wp.z, 1)} m · ${num(obj.timeout_sec, 0)} s`;
}

function uniqueId(base) {
  const ids = new Set(objectives().map((o) => o.id));
  const stem = String(base).replace(/_\d+$/, '');
  for (let n = 2; ; n += 1) if (!ids.has(`${stem}_${n}`)) return `${stem}_${n}`;
}

function placingHint() {
  const i = S.placing;
  $('#placingHint').innerHTML = i === null
    ? 'Numbers are the objective order. The green arrow is the start point (0, 0). Arrows show the waypoint heading.'
    : `<b>Click the map to place ${esc(objectives()[i].id)}.</b> Press Place again to cancel.`;
}

$('#addObjective').onclick = () => {
  const type = $('#newObjType').value;
  const template = (planner(S.defaults).objectives || []).find((o) => o.type === type);
  const obj = template ? clone(template) : {
    id: type.toLowerCase(), type, camera: type === 'BIN_DROP' ? 'bottom' : 'front', target_class: '',
    waypoint: { x: 5.0, y: 5.0, z: 1.0, yaw_deg: 0.0 }, pos_tolerance_m: 0.4, yaw_tolerance_deg: 10.0,
    timeout_sec: 120.0, max_retries: 3,
    search: { pattern: 'SWEEP', radius_m: 2.0, timeout_sec: 60.0 },
    servo: { enabled: true, timeout_sec: 60.0, hold_duration_sec: 1.0, pixel_err_tol_px: 20.0 },
    payload: { required: false, action_type: 'NONE' },
  };
  obj.id = objectives().some((o) => o.id === obj.id) ? uniqueId(obj.id) : obj.id;
  obj.enabled = true;
  objectives().push(obj);
  S.openObjectives = new Set([objectives().length - 1]);
  changed({ rerender: true });
};

// ======================= validation =======================
async function validate() {
  if (!S.cfg) return;
  try {
    S.validation = await api('POST', '/api/validate', S.cfg);
  } catch (e) {
    S.validation = { errors: [`Could not check: ${e.message}`], warnings: [] };
  }
  const { errors, warnings } = S.validation;
  const parts = [];
  if (!errors.length && !warnings.length) parts.push('<div class="banner ok" style="margin:0">No problems found</div>');
  if (errors.length) parts.push(`<h3 style="color:var(--fail)">Errors (block the launch)</h3><ul class="msgs errors">${errors.map((m) => `<li>${esc(m)}</li>`).join('')}</ul>`);
  if (warnings.length) parts.push(`<h3 style="color:var(--warn)">Warnings</h3><ul class="msgs warnings">${warnings.map((m) => `<li>${esc(m)}</li>`).join('')}</ul>`);
  $('#validation').innerHTML = parts.join('');
  updateLaunchButtons();
}

// ======================= raw YAML =======================
async function refreshYaml() {
  try {
    $('#yamlMission').value = (await api('POST', '/api/yaml/dump', { data: S.cfg.mission_config })).text;
    $('#yamlGuidance').value = (await api('POST', '/api/yaml/dump', { data: S.cfg.guidance })).text;
  } catch (e) { toast(e.message, true); }
}
$('#yamlRefresh').onclick = refreshYaml;
$('#yamlApply').onclick = async () => {
  try {
    const mission = (await api('POST', '/api/yaml/parse', { text: $('#yamlMission').value })).data;
    const guidance = (await api('POST', '/api/yaml/parse', { text: $('#yamlGuidance').value })).data;
    S.cfg.mission_config = mission;
    S.cfg.guidance = guidance;
    changed({ rerender: true });
    toast('YAML applied');
  } catch (e) { toast(e.message, true); }
};

// ======================= profiles =======================
async function refreshProfileSelect() {
  let profiles = [];
  try { profiles = (await api('GET', '/api/profiles')).profiles; } catch (e) { /* offline */ }
  const sel = $('#profileSelect');
  sel.innerHTML = '<option value="">(installed YAML files)</option>' + profiles.map((p) =>
    `<option value="${esc(p.name)}">${esc(p.name)}${p.saved_at ? ' — ' + new Date(p.saved_at * 1000).toLocaleString() : ''}</option>`).join('');
  sel.value = S.profileName;
}
$('#profileLoad').onclick = async () => {
  if (S.dirty && !(await dialog('Discard changes?', '<p>Your unsaved edits will be lost.</p>', { ok: 'Discard', danger: true }))) return;
  const name = $('#profileSelect').value;
  try {
    const cfg = name ? await api('GET', `/api/profiles/${encodeURIComponent(name)}`) : S.defaults;
    setConfig(cfg, name);
    toast(name ? `Loaded ${name}` : 'Loaded the installed files');
  } catch (e) { toast(e.message, true); }
};
async function saveProfile(name) {
  try {
    await api('PUT', `/api/profiles/${encodeURIComponent(name)}`, S.cfg);
    S.profileName = name;
    S.dirty = false;
    $('#dirty').classList.add('hidden');
    localStorage.removeItem('auvmc.draft');
    await refreshProfileSelect();
    toast(`Saved ${name}`);
  } catch (e) { toast(e.message, true); }
}
$('#profileSave').onclick = () => (S.profileName ? saveProfile(S.profileName) : $('#profileSaveAs').onclick());
$('#profileSaveAs').onclick = async () => {
  const name = await dialog('Save profile as', '<p>Letters, digits, _ and - only.</p>', { ok: 'Save', input: S.profileName || 'pool_test' });
  if (name) saveProfile(name);
};
$('#profileDelete').onclick = async () => {
  const name = $('#profileSelect').value;
  if (!name) { toast('The installed files cannot be deleted', true); return; }
  if (!(await dialog('Delete profile?', `<p>Delete profile <b>${esc(name)}</b>?</p>`, { ok: 'Delete', danger: true }))) return;
  try {
    await api('DELETE', `/api/profiles/${encodeURIComponent(name)}`);
    if (S.profileName === name) S.profileName = '';
    refreshProfileSelect();
    toast(`Deleted ${name}`);
  } catch (e) { toast(e.message, true); }
};
$('#resetDefaults').onclick = async () => {
  if (!(await dialog('Reset?', '<p>Discard your edits and load the installed mission_config.yaml and guidance_params.yaml?</p>', { ok: 'Reset', danger: true }))) return;
  setConfig(S.defaults, '');
};

// ======================= map =======================
function setupCanvas(canvas) {
  const ratio = window.devicePixelRatio || 1;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (!w || !h) return null;
  if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) {
    canvas.width = Math.round(w * ratio);
    canvas.height = Math.round(h * ratio);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return { ctx, w, h };
}

function niceStep(range, target) {
  const raw = range / Math.max(target, 1);
  const p = 10 ** Math.floor(Math.log10(raw || 1));
  const f = raw / p;
  return (f < 1.5 ? 1 : f < 3 ? 2 : f < 7 ? 5 : 10) * p;
}

/* Pool map: x to the right, y up. Returns the transform for click handling. */
// ---- pool layout (map only; the planner never sees it) ----
// The AUV's start is (0, 0): x straight ahead, y to its right, as the Pi measures it.
function poolRect(cfg) {
  const pl = planner(cfg).pool_layout;
  if (!pl) return null;
  const L = Number(pl.length_ahead_m) || 0, W = Number(pl.width_across_m) || 0, gap = Number(pl.start_from_wall_m) || 0;
  if (L <= 0 || W <= 0) return null;
  const x0 = -gap, x1 = L - gap;
  if (pl.start_position === 'corner, pool to its right') return { x0, x1, y0: -gap, y1: W - gap };
  if (pl.start_position === 'corner, pool to its left') return { x0, x1, y0: -(W - gap), y1: gap };
  return { x0, x1, y0: -W / 2, y1: W / 2 };
}
const round2 = (v) => Math.round(v * 100) / 100;
let poolMessage = '';
const START_CLEARANCE_M = 0.15;

function renderPoolLayout() {
  const box = $('#poolLayout');
  box.innerHTML = '';
  const p = planner();
  const det = document.createElement('details');
  det.className = 'group';
  det.open = true;
  det.innerHTML = '<summary>Pool layout</summary><p class="muted small">Draws the real pool on the map around the start point (0, 0). '
    + 'Map only: the planner uses the abort boundary below.</p>';
  box.appendChild(det);
  if (!p.pool_layout) {
    const add = document.createElement('button');
    add.className = 'btn';
    add.textContent = 'Describe the pool';
    add.onclick = () => {
      p.pool_layout = { length_ahead_m: 4.0, width_across_m: 3.0, start_position: 'middle of an edge', start_from_wall_m: 0.3, wall_margin_m: 0.3 };
      changed({ rerender: true });
    };
    det.appendChild(add);
    return;
  }
  renderFields(det, p.pool_layout, () => changed());
  const row = document.createElement('div');
  row.className = 'row';
  row.style.flexWrap = 'wrap';
  const objs = enabledObjectives();
  row.innerHTML = `<button class="btn" data-pool="fit">Fit the abort boundary to the pool</button>
    <span class="row" style="gap:.3rem"><button class="btn" data-pool="centre">Put at the pool centre:</button>
    <select id="poolCentreObj">${objs.map((o) => `<option>${esc(o.id)}</option>`).join('')}</select></span>
    <button class="btn" data-pool="octagon">Surface at the start point</button>
    <button class="btn" data-pool="remove">Remove pool layout</button>`;
  det.appendChild(row);
  const result = document.createElement('div');
  result.className = 'muted small';
  result.textContent = poolMessage;
  det.appendChild(result);
  row.onclick = (e) => {
    const act = e.target.dataset && e.target.dataset.pool;
    if (!act) return;
    const r = poolRect();
    if (act === 'remove') { delete p.pool_layout; changed({ rerender: true }); return; }
    if (!r) { result.textContent = 'Set the pool length and width first.'; return; }
    let message = '';
    if (act === 'fit') {
      const m = Math.max(0, Number(p.pool_layout.wall_margin_m) || 0);
      p.arena = p.arena || {};
      // never closer than START_CLEARANCE_M to the start point, or a small drift there would abort
      const c = START_CLEARANCE_M;
      Object.assign(p.arena, {
        min_x_m: round2(Math.min(r.x0 + m, -c)), max_x_m: round2(Math.max(r.x1 - m, c)),
        min_y_m: round2(Math.min(r.y0 + m, -c)), max_y_m: round2(Math.max(r.y1 - m, c)),
      });
      message = `Abort boundary: x ${p.arena.min_x_m} … ${p.arena.max_x_m}, y ${p.arena.min_y_m} … ${p.arena.max_y_m}`;
    } else if (act === 'centre') {
      const obj = objs.find((o) => o.id === $('#poolCentreObj').value);
      if (!obj) { result.textContent = 'No objective is switched on.'; return; }
      obj.waypoint = obj.waypoint || { x: 0, y: 0, z: 1.0, yaw_deg: 0 };
      obj.waypoint.x = round2((r.x0 + r.x1) / 2);
      obj.waypoint.y = round2((r.y0 + r.y1) / 2);
      message = `${obj.id} waypoint: x ${obj.waypoint.x}, y ${obj.waypoint.y}`;
    } else if (act === 'octagon') {
      p.mission = p.mission || {};
      p.mission.octagon_waypoint = Object.assign({ z: 0.05, yaw_deg: 0 }, p.mission.octagon_waypoint || {}, { x: 0, y: 0 });
      message = 'Surfacing point (octagon) set to the start point.';
    }
    poolMessage = message;
    changed({ rerender: true });
  };
}

function drawMap(canvas, { cfg, track = [], pose = null, cursor = null, placing = null } = {}) {
  const c = setupCanvas(canvas);
  if (!c || !cfg) return null;
  const { ctx, w, h } = c;
  const p = planner(cfg);
  const arena = p.arena || {};
  const mission = p.mission || {};
  const objs = (p.objectives || []).filter((o) => o.enabled !== false && o.waypoint);
  // The pool is drawn only when described: where it sits depends on where the AUV starts
  const pool = poolRect(cfg);
  const xs = [0, arena.min_x_m, arena.max_x_m], ys = [0, arena.min_y_m, arena.max_y_m];
  if (pool) { xs.push(pool.x0, pool.x1); ys.push(pool.y0, pool.y1); }
  objs.forEach((o) => { xs.push(o.waypoint.x); ys.push(o.waypoint.y); });
  if (mission.octagon_waypoint) { xs.push(mission.octagon_waypoint.x); ys.push(mission.octagon_waypoint.y); }
  track.forEach((t) => { xs.push(t[1]); ys.push(t[2]); });
  if (pose) { xs.push(pose.x); ys.push(pose.y); }
  const fx = xs.filter((v) => typeof v === 'number' && Number.isFinite(v)), fy = ys.filter((v) => typeof v === 'number' && Number.isFinite(v));
  const span = Math.max(Math.max(...fx) - Math.min(...fx), Math.max(...fy) - Math.min(...fy), 1);
  const edge = Math.min(1, Math.max(0.3, span * 0.08));  // room around a small pool without shrinking it
  let minX = Math.min(...fx) - edge, maxX = Math.max(...fx) + edge, minY = Math.min(...fy) - edge, maxY = Math.max(...fy) + edge;
  const pad = 26;
  const scale = Math.min((w - 2 * pad) / (maxX - minX || 1), (h - 2 * pad) / (maxY - minY || 1));
  const ox = (w - scale * (maxX - minX)) / 2, oy = (h - scale * (maxY - minY)) / 2;
  const X = (x) => ox + (x - minX) * scale, Y = (y) => h - oy - (y - minY) * scale;
  const toWorld = (px, py) => ({ x: minX + (px - ox) / scale, y: minY + (h - oy - py) / scale });

  // grid
  const step = niceStep(Math.max(maxX - minX, maxY - minY), 10);
  ctx.strokeStyle = '#e8ecf2'; ctx.lineWidth = 1; ctx.fillStyle = '#8a94a6'; ctx.font = '11px system-ui';
  for (let gx = Math.ceil(minX / step) * step; gx <= maxX; gx += step) {
    ctx.beginPath(); ctx.moveTo(X(gx), Y(minY)); ctx.lineTo(X(gx), Y(maxY)); ctx.stroke();
    ctx.fillText(`${+gx.toFixed(1)}`, X(gx) + 2, h - 4);
  }
  for (let gy = Math.ceil(minY / step) * step; gy <= maxY; gy += step) {
    ctx.beginPath(); ctx.moveTo(X(minX), Y(gy)); ctx.lineTo(X(maxX), Y(gy)); ctx.stroke();
    ctx.fillText(`${+gy.toFixed(1)}`, 3, Y(gy) - 2);
  }
  ctx.fillText('x →', w - 30, h - 4);
  ctx.fillText('y ↑', 3, 12);
  // pool and safe area
  if (pool) {
    ctx.fillStyle = 'rgba(11,92,173,0.05)'; ctx.strokeStyle = '#7fa6d1'; ctx.lineWidth = 2;
    ctx.fillRect(X(pool.x0), Y(pool.y1), (pool.x1 - pool.x0) * scale, (pool.y1 - pool.y0) * scale);
    ctx.strokeRect(X(pool.x0), Y(pool.y1), (pool.x1 - pool.x0) * scale, (pool.y1 - pool.y0) * scale);
  }
  // start point: where the Pi daemon was started, facing +x
  {
    const sx = X(0), sy = Y(0), k = 9;
    ctx.beginPath(); ctx.moveTo(sx + k, sy); ctx.lineTo(sx - k * 0.7, sy - k * 0.7); ctx.lineTo(sx - k * 0.7, sy + k * 0.7); ctx.closePath();
    ctx.fillStyle = '#2b8a3e'; ctx.fill();
    ctx.font = 'bold 11px system-ui'; ctx.fillText('start', sx - 14, sy - 12);
  }
  if (['min_x_m', 'max_x_m', 'min_y_m', 'max_y_m'].every((k) => typeof arena[k] === 'number')) {
    ctx.setLineDash([6, 4]); ctx.strokeStyle = '#b42318'; ctx.lineWidth = 1.2;
    ctx.strokeRect(X(arena.min_x_m), Y(arena.max_y_m), (arena.max_x_m - arena.min_x_m) * scale, (arena.max_y_m - arena.min_y_m) * scale);
    ctx.setLineDash([]);
    ctx.fillStyle = '#b42318'; ctx.fillText('abort boundary', X(arena.min_x_m) + 4, Y(arena.max_y_m) + 13);
  }
  // octagon
  if (mission.octagon_waypoint) {
    // A marker, not to scale; faded in single-task mode, which surfaces in place
    const o = mission.octagon_waypoint, r = Math.max(7, Math.min(0.35 * scale, 18));
    const unused = cfg.launch && cfg.launch.mode === 'task';
    ctx.globalAlpha = unused ? 0.4 : 1;
    ctx.beginPath();
    for (let k = 0; k < 8; k += 1) {
      const a = Math.PI / 8 + (k * Math.PI) / 4;
      ctx[k ? 'lineTo' : 'moveTo'](X(o.x) + r * Math.cos(a), Y(o.y) - r * Math.sin(a));
    }
    ctx.closePath(); ctx.fillStyle = 'rgba(134,46,156,0.12)'; ctx.fill(); ctx.strokeStyle = '#862e9c'; ctx.lineWidth = 2; ctx.stroke();
    ctx.fillStyle = '#862e9c'; ctx.font = 'bold 12px system-ui';
    ctx.fillText(unused ? 'octagon (not used: single task)' : 'octagon', X(o.x) - 22, Y(o.y) + r + 14);
    ctx.globalAlpha = 1;
  }
  // path between objectives
  ctx.setLineDash([4, 4]); ctx.strokeStyle = '#9aa6b8'; ctx.lineWidth = 1.2; ctx.beginPath();
  objs.forEach((o, i) => ctx[i ? 'lineTo' : 'moveTo'](X(o.waypoint.x), Y(o.waypoint.y)));
  if (mission.octagon_waypoint && objs.length) ctx.lineTo(X(mission.octagon_waypoint.x), Y(mission.octagon_waypoint.y));
  ctx.stroke(); ctx.setLineDash([]);
  // track, coloured from blue (start) to orange (end)
  if (track.length > 1) {
    ctx.lineWidth = 2.2;
    const t0 = track[0][0], t1 = track[track.length - 1][0] || 1;
    for (let i = 1; i < track.length; i += 1) {
      const f = (track[i][0] - t0) / ((t1 - t0) || 1);
      ctx.strokeStyle = `rgb(${Math.round(11 + f * 206)},${Math.round(92 - f * 20)},${Math.round(173 - f * 158)})`;
      ctx.beginPath(); ctx.moveTo(X(track[i - 1][1]), Y(track[i - 1][2])); ctx.lineTo(X(track[i][1]), Y(track[i][2])); ctx.stroke();
    }
  }
  // objectives
  objs.forEach((o, i) => {
    const color = COLORS[i % COLORS.length];
    const px = X(o.waypoint.x), py = Y(o.waypoint.y);
    if (o.search && o.search.radius_m && o.search.sweep !== false) {
      ctx.beginPath(); ctx.arc(px, py, o.search.radius_m * scale, 0, 2 * Math.PI);
      ctx.strokeStyle = color + '40'; ctx.lineWidth = 1; ctx.stroke();
    }
    if (o.pos_tolerance_m) {
      ctx.beginPath(); ctx.arc(px, py, o.pos_tolerance_m * scale, 0, 2 * Math.PI);
      ctx.fillStyle = color + '22'; ctx.fill();
    }
    const yaw = ((o.waypoint.yaw_deg || 0) * Math.PI) / 180;
    ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(px, py);
    ctx.lineTo(px + 22 * Math.cos(yaw), py - 22 * Math.sin(yaw)); ctx.stroke();
    ctx.beginPath(); ctx.arc(px, py, 10, 0, 2 * Math.PI); ctx.fillStyle = color; ctx.fill();
    ctx.fillStyle = '#fff'; ctx.font = 'bold 11px system-ui'; ctx.textAlign = 'center'; ctx.fillText(String(i + 1), px, py + 4);
    ctx.textAlign = 'left'; ctx.fillStyle = color; ctx.font = '12px system-ui'; ctx.fillText(o.id, px + 13, py - 8);
  });
  const vehicle = (x, y, yaw, color) => {
    const px = X(x), py = Y(y);
    ctx.save(); ctx.translate(px, py); ctx.rotate(-yaw);
    ctx.beginPath(); ctx.moveTo(14, 0); ctx.lineTo(-9, 8); ctx.lineTo(-5, 0); ctx.lineTo(-9, -8); ctx.closePath();
    ctx.fillStyle = color; ctx.fill(); ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.5; ctx.stroke(); ctx.restore();
  };
  if (pose) vehicle(pose.x, pose.y, pose.yaw || 0, '#111827');
  if (cursor) vehicle(cursor[1], cursor[2], cursor[4] || 0, '#d9480f');
  if (!pool) {
    ctx.fillStyle = '#8a94a6'; ctx.font = '12px system-ui';
    ctx.fillText('Pool walls not drawn: describe the pool in Setup → Mission & arena → Pool layout', 34, h - 22);
  }
  if (placing !== null) { ctx.fillStyle = '#d9480f'; ctx.font = 'bold 13px system-ui'; ctx.fillText('Click to place the waypoint', 34, 18); }
  return { toWorld };
}

let setupMapT = null;
function drawSetupMap() { if (S.cfg && S.tab === 'setup') setupMapT = drawMap($('#setupMap'), { cfg: S.cfg, placing: S.placing }); }
$('#setupMap').addEventListener('click', (ev) => {
  if (S.placing === null || !setupMapT) return;
  const r = ev.target.getBoundingClientRect();
  const wpt = setupMapT.toWorld(ev.clientX - r.left, ev.clientY - r.top);
  const obj = objectives()[S.placing];
  obj.waypoint = Object.assign({ z: 1.0, yaw_deg: 0.0 }, obj.waypoint || {}, { x: Math.round(wpt.x * 10) / 10, y: Math.round(wpt.y * 10) / 10 });
  S.placing = null;
  placingHint();
  changed({ rerender: true });
});
$('#setupMap').addEventListener('mousemove', (ev) => {
  const tip = $('#setupMapTip');
  if (!setupMapT) return;
  const r = ev.target.getBoundingClientRect();
  const wpt = setupMapT.toWorld(ev.clientX - r.left, ev.clientY - r.top);
  tip.textContent = `x ${wpt.x.toFixed(1)}  y ${wpt.y.toFixed(1)}`;
  tip.style.left = `${ev.clientX - r.left + 12}px`; tip.style.top = `${ev.clientY - r.top + 12}px`;
  tip.classList.remove('hidden');
});
$('#setupMap').addEventListener('mouseleave', () => $('#setupMapTip').classList.add('hidden'));

// ======================= plots =======================
/* series: [{name, color, points: [[t, v], ...]}]. Hover shows values; onHover(t) syncs other plots. */
function plot(canvas, { series, invert = false, unit = '', bands = [], cursor = null, onHover = null, yMin = null, yMax = null }) {
  const c = setupCanvas(canvas);
  if (!c) return;
  const { ctx, w, h } = c;
  const L = 46, R = 8, T = 8, B = 20;
  const pts = series.flatMap((s) => s.points.filter((p) => p[1] !== null && p[1] !== undefined));
  ctx.font = '11px system-ui';
  if (!pts.length) { ctx.fillStyle = '#8a94a6'; ctx.fillText('No data', w / 2 - 20, h / 2); canvas._plot = null; return; }
  let t0 = Math.min(...pts.map((p) => p[0])), t1 = Math.max(...pts.map((p) => p[0]));
  if (t1 === t0) t1 = t0 + 1;
  let v0 = yMin ?? Math.min(...pts.map((p) => p[1])), v1 = yMax ?? Math.max(...pts.map((p) => p[1]));
  if (v1 === v0) { v0 -= 0.5; v1 += 0.5; }
  const padV = (v1 - v0) * 0.08; v0 -= padV; v1 += padV;
  const X = (t) => L + ((t - t0) / (t1 - t0)) * (w - L - R);
  const Y = (v) => (invert ? T + ((v - v0) / (v1 - v0)) * (h - T - B) : h - B - ((v - v0) / (v1 - v0)) * (h - T - B));
  bands.forEach((b) => { ctx.fillStyle = b.color; ctx.fillRect(X(b.start), T, Math.max(1, X(b.end) - X(b.start)), h - T - B); });
  ctx.strokeStyle = '#e8ecf2'; ctx.fillStyle = '#5b6474'; ctx.lineWidth = 1;
  const vs = niceStep(v1 - v0, 4);
  for (let v = Math.ceil(v0 / vs) * vs; v <= v1; v += vs) {
    ctx.beginPath(); ctx.moveTo(L, Y(v)); ctx.lineTo(w - R, Y(v)); ctx.stroke();
    ctx.fillText(`${+v.toFixed(2)}${unit}`, 2, Y(v) + 4);
  }
  const ts = niceStep(t1 - t0, 8);
  for (let t = Math.ceil(t0 / ts) * ts; t <= t1; t += ts) ctx.fillText(fmtT(t), X(t) - 10, h - 5);
  series.forEach((s) => {
    ctx.strokeStyle = s.color; ctx.lineWidth = s.width || 1.6; ctx.setLineDash(s.dash || []); ctx.beginPath();
    let pen = false;
    s.points.forEach((p) => {
      if (p[1] === null || p[1] === undefined) { pen = false; return; }
      ctx[pen ? 'lineTo' : 'moveTo'](X(p[0]), Y(p[1])); pen = true;
    });
    ctx.stroke(); ctx.setLineDash([]);
  });
  if (cursor !== null && cursor >= t0 && cursor <= t1) {
    ctx.strokeStyle = '#d9480f'; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(X(cursor), T); ctx.lineTo(X(cursor), h - B); ctx.stroke();
  }
  canvas._plot = { series, t0, t1, L, R, w, unit, onHover };
}
function fmtT(t) { const s = Math.round(t); const m = Math.floor(Math.abs(s) / 60); return `${s < 0 ? '-' : ''}${m}:${String(Math.abs(s) % 60).padStart(2, '0')}`; }
function valueAt(points, t) {
  let lo = 0, hi = points.length - 1;
  if (hi < 0) return null;
  while (lo < hi) { const mid = (lo + hi) >> 1; if (points[mid][0] < t) lo = mid + 1; else hi = mid; }
  const a = points[Math.max(0, lo - 1)], b = points[lo];
  return Math.abs(a[0] - t) < Math.abs(b[0] - t) ? a : b;
}
document.addEventListener('mousemove', (ev) => {
  const canvas = ev.target;
  if (!(canvas instanceof HTMLCanvasElement) || !canvas._plot) return;
  const pl = canvas._plot, r = canvas.getBoundingClientRect();
  const t = pl.t0 + ((ev.clientX - r.left - pl.L) / (pl.w - pl.L - pl.R)) * (pl.t1 - pl.t0);
  const tip = canvas.parentElement.querySelector('.tooltip');
  if (tip) {
    tip.innerHTML = `<b>${fmtT(t)}</b><br>` + pl.series.map((s) => {
      const p = valueAt(s.points, t);
      return `<span style="color:${s.color}">■</span> ${esc(s.name)}: ${p ? num(p[1], 2) + pl.unit : '–'}`;
    }).join('<br>');
    tip.style.left = `${Math.min(ev.clientX - r.left + 12, r.width - 150)}px`; tip.style.top = '4px';
    tip.classList.remove('hidden');
  }
  if (pl.onHover) pl.onHover(t);
});
document.addEventListener('mouseout', (ev) => {
  if (ev.target instanceof HTMLCanvasElement && ev.target._plot) {
    const tip = ev.target.parentElement.querySelector('.tooltip');
    if (tip) tip.classList.add('hidden');
  }
});

// ======================= launch tab =======================
const LAUNCH_FIELDS = [
  ['use_remote_yolo', 'YOLO on the second Jetson', 'Images go to the YOLO server over the cable'],
  ['inference_host', 'YOLO server address', 'e.g. 192.168.20.2 over the USB cable'],
  ['inference_port', 'YOLO server port'],
  ['launch_yolo', 'YOLO on this Jetson', 'Run the model here instead'],
  ['yolo_model_path', 'Model file (local YOLO)'],
  ['launch_vision', 'Start the cameras'],
  ['front_camera', 'Front camera device', 'Only opened if an objective uses the front camera; leave empty if none is fitted'],
  ['down_camera', 'Bottom camera device', 'Only opened if an objective uses the bottom camera'],
  ['bin_class', 'YOLO class id of the bin'],
  ['target_marker_class', 'YOLO class id of the marker'],
  ['serial_port', 'Pi UART device'],
  ['serial_baud', 'Pi UART baud'],
  ['record_bag', 'Also record a rosbag', 'Telemetry is always recorded; a bag adds every message'],
  ['record_video', 'Record the YOLO detection video', 'YOLO\'s frames with the boxes, plus a panel with each detection (confidence, x/y error), the guidance setpoint and the thruster PWM. Watch it under Results; about 2–5 MB a minute'],
  ['video_fps', 'Video frames per second', '1–30. YOLO frames beyond this are skipped'],
  ['auto_stop_after_sec', 'Stop the nodes after the mission ends (s)', '0 keeps them running until you press Stop'],
];
function renderLaunchForm() {
  const box = $('#launchForm');
  box.innerHTML = '';
  const launch = S.cfg.launch;
  for (const [key, text, hint] of LAUNCH_FIELDS) {
    if (!(key in launch)) continue;
    const row = document.createElement('div');
    row.className = 'form-row';
    row.innerHTML = `<label>${esc(text)}</label>`;
    row.appendChild(makeInput(launch, key, () => changed()));
    if (hint) row.insertAdjacentHTML('beforeend', `<div class="hint">${esc(hint)}</div>`);
    box.appendChild(row);
  }
  $$('input[name=mode]').forEach((r) => { r.checked = r.value === launch.mode; });
  $('#skipTransit').checked = !!launch.skip_transit;
  updateTaskObjectives();
}
$$('input[name=mode]').forEach((r) => (r.onchange = () => { S.cfg.launch.mode = r.value; changed(); }));
$('#skipTransit').onchange = () => { S.cfg.launch.skip_transit = $('#skipTransit').checked; changed(); };
$('#taskObjective').onchange = () => { S.cfg.launch.objective_id = $('#taskObjective').value; changed(); };

function updateTaskObjectives() {
  if (!S.cfg) return;
  const sel = $('#taskObjective');
  const ids = enabledObjectives().map((o) => o.id);
  if (S.cfg.launch.mode === 'task' && !ids.includes(S.cfg.launch.objective_id) && ids.length) S.cfg.launch.objective_id = ids[0];
  sel.innerHTML = ids.map((id) => `<option${id === S.cfg.launch.objective_id ? ' selected' : ''}>${esc(id)}</option>`).join('');
  const task = S.cfg.launch.mode === 'task';
  $('#taskRow').classList.toggle('hidden', !task);
  $('#skipRow').classList.toggle('hidden', !task);
}

$('#hwCheck').onclick = async () => {
  $('#hwChecks').innerHTML = '<li class="muted">Checking…</li>';
  try {
    const { checks } = await api('POST', '/api/hardware', S.cfg, 15000);
    $('#hwChecks').innerHTML = checksHtml(checks);
  } catch (e) { $('#hwChecks').innerHTML = `<li>${esc(e.message)}</li>`; }
};
function checksHtml(checks) {
  return checks.map((c) => `<li><span class="dot ${c.level}"></span><span>${esc(c.label)}</span><span class="muted small">${esc(c.detail)}</span></li>`).join('');
}

$('#launchBtn').onclick = async () => {
  await validate();
  if (S.validation.errors.length) { showTab('setup'); toast('Fix the errors under Checks first', true); return; }
  const mode = S.cfg.launch.mode === 'task' ? `objective <b>${esc(S.cfg.launch.objective_id)}</b> only` : `the full mission (${enabledObjectives().length} objectives, then the octagon)`;
  const warn = S.validation.warnings.length ? `<p class="small" style="color:var(--warn)">${S.validation.warnings.length} warning(s) under Setup → Checks.</p>` : '';
  if (!(await dialog('Launch the nodes?', `<p>Starts every node for ${mode}. The thrusters stay at neutral until you press Start.</p>${warn}`, { ok: 'Launch' }))) return;
  try {
    const run = await api('POST', '/api/launch', Object.assign({}, S.cfg, { profile_name: S.profileName, notes: $('#runNotes').value }), 20000);
    $('#launchMsg').innerHTML = `<div class="banner info">Run ${esc(run.run_id)} launched.</div>`;
    toast('Nodes launched');
    poll();
  } catch (e) {
    const errs = (e.details && e.details.errors) || [];
    $('#launchMsg').innerHTML = `<div class="banner fail">${esc(e.message)}${errs.length ? '<ul class="msgs">' + errs.map((m) => `<li>${esc(m)}</li>`).join('') + '</ul>' : ''}</div>`;
  }
};
$('#stopBtn').onclick = async () => {
  const st = S.state && S.state.live.status && S.state.live.status.data;
  const underway = st && st.mission_started && !END_STAGES.includes(st.active_stage);
  const text = underway
    ? '<p><b>The mission is still running.</b> Stopping the nodes cuts the thrusters at once; use <b>Abort &amp; surface</b> to come up under control.</p>'
    : '<p>Stop every node of this run. The recording is closed and the results are saved.</p>';
  if (!(await dialog('Stop the nodes?', text, { ok: 'Stop nodes', danger: true }))) return;
  try { await api('POST', '/api/stop', {}); toast('Stopping…'); } catch (e) { toast(e.message, true); }
};
$('#startBtn').onclick = async () => {
  const delay = Math.max(0, Number($('#startDelay').value) || 0);
  const ready = S.state && S.state.preflight.find((c) => c.id === 'ready');
  const zeroing = $('#zeroAtStart').checked;  // a position outside the boundary is fixed by the zeroing
  const failing = S.state ? S.state.preflight.filter((c) => c.level === 'fail' && !(zeroing && c.id === 'position')).map((c) => c.label) : [];
  const warn = failing.length ? `<p style="color:var(--fail)"><b>Failing checks:</b> ${esc(failing.join(', '))}. The planner will not start until they pass.</p>` : '';
  const notReady = ready && ready.level !== 'ok' ? `<p class="small">${esc(ready.detail)}: it starts as soon as it is ready.</p>` : '';
  const zero = zeroing;
  const zeroText = zero ? '<p>When the countdown ends, the position is zeroed: the AUV must then be at the start, facing into the pool.</p>' : '';
  if (!(await dialog('Start the mission?', `<p>The thrusters will start <b>${delay} s</b> after you press Start. Is the AUV in the water, and is everyone clear?</p>${zeroText}${warn}${notReady}`, { ok: `Start in ${delay} s`, danger: true }))) return;
  try { await api('POST', '/api/start', { delay_sec: delay, zero_position: zero }); poll(); } catch (e) { toast(e.message, true); }
};
$('#zeroBtn').onclick = async () => {
  try { await api('POST', '/api/zero_position', {}); toast('Zero position sent: the Odometry check should show x 0, y 0'); poll(); } catch (e) { toast(e.message, true); }
};
$('#cancelStart').onclick = async () => { try { await api('POST', '/api/cancel_start', {}); poll(); } catch (e) { toast(e.message, true); } };
async function abort() {
  if (!(await dialog('Abort the mission?', '<p>Ends the mission for good and runs the emergency surface.</p>', { ok: 'ABORT & SURFACE', danger: true }))) return;
  try { await api('POST', '/api/abort', {}); toast('Abort sent'); } catch (e) { toast(`Abort failed: ${e.message}`, true); }
}
$('#abortBtn').onclick = abort;
$('#abortTop').onclick = abort;

$$('[data-cam]').forEach((b) => (b.onclick = () => {
  S.cam = b.dataset.cam;
  $('#camBox').classList.toggle('hidden', !S.cam);
  $('#camInfo').textContent = S.cam ? 'Updating about once a second…' : '';
  refreshCamera();
}));
function refreshCamera() {
  if (!S.cam || S.tab !== 'launch') return;
  const img = $('#camImg');
  img.onerror = () => { $('#camInfo').textContent = 'No image yet: the camera node starts with the launch.'; };
  img.onload = () => { $('#camInfo').textContent = `${S.cam} camera, ${new Date().toLocaleTimeString()}`; };
  img.src = `/api/camera/${S.cam}.jpg?ts=${Date.now()}`;
}
setInterval(refreshCamera, 1000);

function updateLaunchButtons() {
  const st = S.state;
  const running = st && st.process.running;
  $('#launchBtn').disabled = !!running || !!(st && st.process.stopping);
  $('#launchBtn').title = S.validation.errors.length ? 'The configuration has errors (see Setup → Checks)' : '';
  $('#stopBtn').disabled = !running;
  const started = st && st.run && st.run.start_command_at;
  $('#startBtn').disabled = !running || !!started;
  $('#zeroBtn').disabled = !running || !!started;
}

// ======================= polling =======================
async function poll() {
  try {
    S.state = await api('GET', '/api/state', undefined, 4000);
    S.lastOk = Date.now();
  } catch (e) { /* shown by the connection pill */ }
  renderState();
}
setInterval(poll, 700);

async function pollTrack() {
  if (!S.state || !['live', 'launch'].includes(S.tab)) return;
  const runId = S.state.run ? S.state.run.run_id : null;
  if (runId !== S.trackRunId) { S.track = []; S.trackSince = 0; S.trackRunId = runId; }
  try {
    const { points } = await api('GET', `/api/track?since=${S.trackSince}`, undefined, 4000);
    if (points.length) { S.track.push(...points); S.trackSince = points[points.length - 1][0]; }
    if (S.track.length > 8000) S.track = S.track.slice(-6000);
  } catch (e) { /* offline */ }
}
setInterval(pollTrack, 1000);

function renderState() {
  const st = S.state;
  const age = (Date.now() - S.lastOk) / 1000;
  const conn = $('#conn');
  if (!S.lastOk) { conn.className = 'pill warn'; conn.textContent = 'Connecting…'; }
  else if (age < 3) { conn.className = 'pill ok'; conn.textContent = 'Jetson connected'; }
  else { conn.className = 'pill fail'; conn.textContent = `No connection ${Math.round(age)} s`; }
  if (!st) return;
  const status = st.live.status && st.live.status.data;
  const pill = $('#runPill');
  const underway = status && status.mission_started && !END_STAGES.includes(status.active_stage);
  if (st.countdown) { pill.className = 'pill warn'; pill.textContent = `Starting in ${Math.ceil(st.countdown.remaining_sec)} s`; }
  else if (underway) { pill.className = 'pill ok'; pill.textContent = `Mission: ${status.active_stage}`; }
  else if (st.process.stopping) { pill.className = 'pill warn'; pill.textContent = 'Stopping…'; }
  else if (st.process.running) { pill.className = 'pill'; pill.textContent = status ? `Nodes up: ${status.active_stage}` : 'Nodes starting'; }
  else if (st.run) { pill.className = 'pill warn'; pill.textContent = 'Saving results…'; }
  else { pill.className = 'pill'; pill.textContent = 'Idle'; }
  $('#abortTop').classList.toggle('hidden', !(st.process.running || underway));
  const vid = $('#videoPill');
  vid.classList.toggle('hidden', !st.video);
  if (st.video) {
    const n = st.video.frames_written || 0;
    vid.className = `pill ${n ? 'fail' : 'warn'}`;
    vid.textContent = n ? `REC video ${fmtT(n / (st.video.fps || 10))}` : 'Video: waiting for YOLO frames';
  }

  // launch tab
  $('#preflight').innerHTML = checksHtml(st.preflight);
  $('#startIdle').classList.toggle('hidden', !!st.countdown || !!(st.run && st.run.start_command_at));
  $('#startCounting').classList.toggle('hidden', !st.countdown);
  $('#startDone').classList.toggle('hidden', !(st.run && st.run.start_command_at));
  if (st.countdown) $('#countdown').textContent = Math.ceil(st.countdown.remaining_sec);
  if (st.run && st.run.start_command_at) {
    $('#startDoneText').textContent = status && status.mission_started
      ? `Mission running since ${new Date(st.run.start_command_at * 1000).toLocaleTimeString()}`
      : 'Start sent: waiting for the planner to enable the thrusters…';
  }
  renderLog(st.log_tail);
  updateLaunchButtons();
  if (S.tab === 'live') renderLive();
}

function renderLog(lines) {
  const pre = $('#log');
  const atBottom = pre.scrollTop + pre.clientHeight >= pre.scrollHeight - 10;
  const problems = $('#logProblems').checked;
  const shown = problems ? lines.filter((l) => /ERROR|WARN|FATAL|Traceback|Error:|died/.test(l)) : lines;
  pre.innerHTML = shown.map((l) => {
    const cls = /ERROR|FATAL|Traceback|died/.test(l) ? 'e' : (/WARN/.test(l) ? 'w' : '');
    return cls ? `<span class="${cls}">${esc(l)}</span>` : esc(l);
  }).join('\n') || '<span class="muted">Nothing yet.</span>';
  if (atBottom) pre.scrollTop = pre.scrollHeight;
}

// ======================= live tab =======================
function renderLive() {
  const st = S.state;
  const age = (Date.now() - S.lastOk) / 1000;
  const banner = $('#liveBanner');
  const L = (st && st.live) || {};
  const status = L.status && L.status.data;
  if (!st || age > 3) {
    banner.className = 'banner fail';
    banner.textContent = `No connection to the Jetson for ${Math.round(age)} s. The AUV carries on by itself; its run is recorded on the Jetson. Reconnect after it surfaces and open Results.`;
  } else if (!status) {
    banner.className = 'banner info'; banner.textContent = 'No mission planner running. Launch the nodes on the Launch tab.';
  } else if (status.abort_reason) {
    banner.className = 'banner fail'; banner.textContent = `Aborted: ${status.abort_reason} — stage ${status.active_stage}`;
  } else if (END_STAGES.includes(status.active_stage)) {
    banner.className = 'banner ok'; banner.textContent = `${status.active_stage}. See the Results tab.`;
  } else {
    banner.className = status.mission_started ? 'banner ok' : 'banner info';
    banner.textContent = status.mission_started ? `Running: ${status.active_stage}` : `Waiting: ${status.active_stage}`;
  }
  const odom = L.odom && L.odom.data;
  const ctrl = L.control && L.control.data;
  const tiles = [
    ['Stage', status ? status.active_stage : '–', 'sm wide'],
    ['Mission time', status && status.mission_started ? fmtT(status.elapsed_sec) : '–'],
    ['Time left', status && status.mission_started ? fmtT(status.time_left_sec) : '–'],
    ['Depth', odom ? `${num(odom.z)} m` : '–'],
    ['Heading', odom ? `${num((odom.yaw * 180) / Math.PI, 0)}°` : '–'],
    ['Position', odom ? `${num(odom.x, 1)}, ${num(odom.y, 1)}` : '–', 'sm'],
    ['DVL lock', L.dvl ? (L.dvl.data ? 'yes' : 'NO') : '–'],
    ['Altitude', L.altitude ? `${num(L.altitude.data)} m` : '–'],
    ['Pi', ctrl ? ctrl.status_msg + (ctrl.fault ? ' (FAULT)' : '') : 'no data', 'sm'],
    ['YOLO camera', L.camera ? L.camera.data : '–', 'sm'],
    ['Octagon seen', status ? (status.octagon_confirmed ? 'yes' : 'no') : '–'],
    ['Odometry age', L.odom ? `${num(L.odom.age, 1)} s` : '–'],
  ];
  $('#liveTiles').innerHTML = tiles.map(([k, v, cls]) => `<div class="tile ${cls && cls.includes('wide') ? 'wide' : ''}"><div class="k">${esc(k)}</div><div class="v ${cls && cls.includes('sm') ? 'sm' : ''}">${esc(v)}</div></div>`).join('');
  const objs = (status && status.objectives) || [];
  $('#liveObjectives').innerHTML = objs.length
    ? '<tr><th>#</th><th>Objective</th><th>Type</th><th>Result</th></tr>' + objs.map((o, i) => `<tr><td>${i + 1}</td><td>${esc(o.id)}</td><td>${esc(o.type)}</td><td><span class="result ${esc(o.result)}">${esc(o.result)}</span></td></tr>`).join('')
    : '<tr><td class="muted">No objective data.</td></tr>';
  const pwm = (L.pwm && L.pwm.data) || [];
  $('#pwmBars').innerHTML = pwm.length ? pwm.map((p, i) => {
    const d = Math.max(-400, Math.min(400, p - 1500)) / 400;
    const left = d >= 0 ? 50 : 50 + d * 50, width = Math.abs(d) * 50;
    return `<div class="pwm"><span>${i < 6 ? 'T' + (i + 1) : 'Grip'}</span><div class="bar"><div class="fill ${d < 0 ? 'neg' : ''}" style="left:${left}%;width:${width}%"></div></div><span class="mono">${p}</span></div>`;
  }).join('') : '<p class="muted">No PWM data.</p>';
  const sp = L.setpoint && L.setpoint.data;
  $('#setpointText').textContent = sp ? `Setpoint ${sp.mode}${sp.valid ? '' : ' (not valid)'}: vx ${num(sp.vx_des)} vy ${num(sp.vy_des)} m/s, depth ${num(sp.z_des)} m, yaw ${num((sp.yaw_des * 180) / Math.PI, 0)}°` : '';
  const dets = (L.targets && L.targets.data) || [];
  $('#liveDetections').innerHTML = dets.length
    ? '<tr><th>Class</th><th>Camera</th><th class="num">Conf</th><th class="num">u, v px</th><th class="num">Offset x, y, z m</th></tr>' + dets.map((d) => `<tr><td>${esc(d.class)}</td><td>${esc(d.camera)}</td><td class="num">${num(d.conf)}</td><td class="num">${num(d.u, 0)}, ${num(d.v, 0)}</td><td class="num">${num(d.x)}, ${num(d.y)}, ${num(d.z)}</td></tr>`).join('')
    : `<tr><td class="muted">${L.targets ? `Nothing detected (${num(L.targets.age, 1)} s ago)` : 'No vision data.'}</td></tr>`;
  drawLive();
}
function drawLive() {
  if (S.tab !== 'live' || !S.cfg) return;
  const L = (S.state && S.state.live) || {};
  const odom = L.odom && L.odom.data;
  const now = S.track.length ? S.track[S.track.length - 1][0] : 0;
  drawMap($('#liveMap'), { cfg: S.cfg, track: S.track, pose: odom });
  const recent = S.track.filter((p) => p[0] > now - 180).map((p) => [p[0] - now, p[3]]);
  plot($('#liveDepth'), { series: [{ name: 'depth', color: COLORS[0], points: recent }], invert: true, unit: ' m' });
}

// ======================= results tab =======================
async function loadRuns() {
  try { S.runs = (await api('GET', '/api/runs')).runs; } catch (e) { toast(e.message, true); return; }
  const ul = $('#runs');
  ul.innerHTML = S.runs.length ? S.runs.map((r) => {
    const v = r.verdict || (r.live ? { level: 'info', text: 'Recording now' } : { level: 'info', text: 'No summary' });
    const when = r.started_at ? new Date(r.started_at * 1000) : null;
    const what = r.mode === 'task' ? `task: ${r.objective_id}` : 'full mission';
    return `<li data-run="${esc(r.run_id)}" class="${r.run_id === S.runId ? 'active' : ''}">
      <div class="when">${when ? esc(when.toLocaleDateString()) + ' ' + esc(when.toLocaleTimeString()) : esc(r.run_id)}</div>
      <div class="small">${esc(what)}${r.profile ? ' · ' + esc(r.profile) : ''}${r.mission_duration_sec ? ' · ' + fmtT(r.mission_duration_sec) : ''}</div>
      <div><span class="pill ${esc(v.level)} plain small">${esc(v.text)}</span>${r.video ? ' <span class="pill plain small">video</span>' : ''}</div>
      ${r.notes ? `<div class="small muted">${esc(r.notes)}</div>` : ''}</li>`;
  }).join('') : '<li class="muted">No runs yet.</li>';
  $$('#runs li[data-run]').forEach((li) => (li.onclick = () => openRun(li.dataset.run)));
}
$('#runsRefresh').onclick = () => { loadRuns(); if (S.runId) openRun(S.runId); };

const STAGE_COLORS = {};
function stageColor(stage, objIds) {
  const id = stage.includes(':') ? stage.split(':')[0] : null;
  if (id && objIds.includes(id)) return COLORS[objIds.indexOf(id) % COLORS.length];
  if (stage.startsWith('OCTAGON')) return '#862e9c';
  if (stage.startsWith('SAFETY') || stage.startsWith('ABORT')) return '#b42318';
  if (stage.startsWith('WAIT') || stage === 'INIT') return '#c3cad5';
  if (stage === 'MISSION_COMPLETE') return '#0f7b3d';
  return STAGE_COLORS[stage] || '#5b6474';
}

async function openRun(runId) {
  S.runId = runId;
  $$('#runs li').forEach((li) => li.classList.toggle('active', li.dataset.run === runId));
  $('#runDetail').innerHTML = '<div class="panel muted">Loading…</div>';
  try {
    [S.run, S.runCfg] = await Promise.all([api('GET', `/api/runs/${runId}`, undefined, 30000), api('GET', `/api/runs/${runId}/config`)]);
  } catch (e) { $('#runDetail').innerHTML = `<div class="panel banner fail">${esc(e.message)}</div>`; return; }
  S.cursorT = null;
  renderRun();
}

function renderRun() {
  const r = S.run, meta = r.meta || {};
  S.onPlotClick = null;
  const objIds = (r.objectives || []).map((o) => o.id);
  const total = Math.max(r.recorded_sec || 0, 1);
  const files = ['telemetry.jsonl', 'launch.log', 'mission_config.yaml', 'guidance_params.yaml', 'run.json', 'summary.json'];
  if (r.video) files.unshift(r.video.file, 'video_frames.jsonl');
  const tiles = [
    ['Mission time', r.mission_duration_sec !== null && r.mission_duration_sec !== undefined ? fmtT(r.mission_duration_sec) : '–'],
    ['Distance', `${num(r.distance_m, 1)} m`],
    ['Max depth', `${num(r.max_depth_m)} m`],
    ['DVL lock lost', `${r.dvl_lost_count}× (${num(r.dvl_lost_sec, 0)} s)`],
    ['Payload actions', r.payload_actions],
    ['Octagon seen', r.octagon_confirmed ? 'yes' : 'no'],
    ['Final stage', r.final_stage || '–', 'sm wide'],
    ['Recorded', fmtT(r.recorded_sec)],
  ];
  const stagesLegend = [...new Set(r.stages.map((s) => (s.stage.includes(':') ? s.stage.split(':')[0] : s.stage)))];
  $('#runDetail').innerHTML = `
    <div class="banner ${esc(r.verdict.level)}">${esc(r.verdict.text)}${r.live ? ' — still recording' : ''}</div>
    <div class="tiles">${tiles.map(([k, v, c = '']) => `<div class="tile ${c.includes('wide') ? 'wide' : ''}"><div class="k">${esc(k)}</div><div class="v ${c.includes('sm') ? 'sm' : ''}">${esc(v)}</div></div>`).join('')}</div>
    <div class="panel">
      <h2>Objectives</h2>
      <table><tr><th>#</th><th>Objective</th><th>Type</th><th>Result</th><th class="num">Time</th><th>Stages reached</th></tr>
      ${(r.objectives || []).map((o, i) => `<tr><td>${i + 1}</td><td>${esc(o.id)}</td><td>${esc(o.type)}</td><td><span class="result ${esc(o.result)}">${esc(o.result)}</span></td><td class="num">${o.time_sec ? fmtT(o.time_sec) : '–'}</td><td class="small">${esc((o.stages || []).join(' → ') || '–')}</td></tr>`).join('') || '<tr><td class="muted" colspan="6">No objective data recorded.</td></tr>'}
      </table>
      <h3>Timeline</h3>
      <div class="gantt">${r.stages.map((s) => `<div title="${esc(s.stage)} ${fmtT(s.start)}–${fmtT(s.end)} (${num(s.duration, 1)} s)" style="left:${(s.start / total) * 100}%;width:${Math.max(0.15, (s.duration / total) * 100)}%;background:${stageColor(s.stage, objIds)}"></div>`).join('')}</div>
      <div class="gantt-legend">${stagesLegend.map((s) => `<span style="--c:${stageColor(objIds.includes(s) ? s + ':' : s, objIds)}">${esc(s)}</span>`).join('')}</div>
    </div>
    ${r.video ? videoPanelHtml(r) : ''}
    <div class="grid2" style="grid-template-columns:minmax(0,1fr) minmax(0,1fr)">
      <div class="panel"><h2>Track</h2><div class="canvas-wrap"><canvas id="runMap" class="map"></canvas></div>
        <p class="muted small">Blue at the start to orange at the end. Hover a plot to see where the AUV was.</p></div>
      <div class="panel">
        <h2>Depth</h2><div class="legend"><span style="--c:${COLORS[0]}">measured</span><span style="--c:${COLORS[1]}">setpoint</span><span style="--c:${COLORS[2]}">altitude (DVL)</span></div>
        <div class="canvas-wrap"><canvas id="plotDepth" class="plot"></canvas><div class="tooltip hidden"></div></div>
        <h2 style="margin-top:.8rem">Heading</h2>
        <div class="canvas-wrap"><canvas id="plotYaw" class="plot"></canvas><div class="tooltip hidden"></div></div>
        <h2 style="margin-top:.8rem">Thruster PWM</h2>
        <div class="legend">${['T1', 'T2', 'T3', 'T4', 'T5', 'T6', 'Grip'].map((t, i) => `<span style="--c:${COLORS[i]}">${t}</span>`).join('')}</div>
        <div class="canvas-wrap"><canvas id="plotPwm" class="plot"></canvas><div class="tooltip hidden"></div></div>
      </div>
    </div>
    <div class="grid2" style="grid-template-columns:minmax(0,1fr) minmax(0,1fr)">
      <div class="panel"><h2>Events</h2><div style="max-height:420px;overflow:auto"><table>
        <tr><th class="num">Time</th><th>Event</th></tr>
        ${r.events.map((e) => `<tr><td class="num mono">${fmtT(e.t)}</td><td class="${['abort', 'fault'].includes(e.kind) ? 'result FAILED' : ''}">${esc(e.text)}</td></tr>`).join('')}
      </table></div></div>
      <div class="panel"><h2>Detections</h2><table>
        <tr><th>Class</th><th>Camera</th><th class="num">Frames</th><th class="num">Best conf</th><th class="num">First seen</th></tr>
        ${(r.detections || []).map((d) => `<tr><td>${esc(d.class)}</td><td>${esc(d.cameras.join(', '))}</td><td class="num">${d.frames}</td><td class="num">${num(d.max_conf)}</td><td class="num">${fmtT(d.first_t)}</td></tr>`).join('') || '<tr><td class="muted" colspan="5">Nothing was detected.</td></tr>'}
      </table>
      <h2 style="margin-top:1rem">Warnings and errors in the log</h2>
      <pre class="log" style="max-height:220px">${r.log_problems.length ? r.log_problems.map((l) => esc(l)).join('\n') : 'None.'}</pre></div>
    </div>
    <div class="panel">
      <h2>Notes</h2>
      <textarea id="runNotesEdit" placeholder="What happened, what to change next time">${esc(meta.notes || '')}</textarea>
      <div class="row" style="margin-top:.5rem">
        <button class="btn" id="saveNotes">Save notes</button>
        <button class="btn primary" id="loadRunCfg">Load this run's settings into Setup</button>
        <span style="flex:1"></span>
        ${files.map((f) => `<a class="btn" href="/api/runs/${esc(r.run_id || meta.run_id)}/files/${f}">${f}</a>`).join('')}
        <button class="btn danger" id="deleteRun" ${r.live ? 'disabled' : ''}>Delete run</button>
      </div>
      <p class="muted small">Command: <span class="mono">${esc((meta.command || []).join(' '))}</span></p>
    </div>`;
  const runId = meta.run_id;
  $('#saveNotes').onclick = async () => {
    try { await api('PUT', `/api/runs/${runId}/notes`, { notes: $('#runNotesEdit').value }); toast('Notes saved'); loadRuns(); } catch (e) { toast(e.message, true); }
  };
  $('#loadRunCfg').onclick = async () => {
    if (S.dirty && !(await dialog('Replace your edits?', '<p>Your unsaved Setup edits will be replaced by this run\'s settings.</p>', { ok: 'Replace', danger: true }))) return;
    setConfig(S.runCfg, '', true);
    showTab('setup');
    toast(`Loaded the settings of ${runId}`);
  };
  $('#deleteRun').onclick = async () => {
    if (!(await dialog('Delete this run?', `<p>Delete run <b>${esc(runId)}</b> and all its files from the Jetson?</p>`, { ok: 'Delete', danger: true }))) return;
    try { await api('DELETE', `/api/runs/${runId}`); S.runId = null; $('#runDetail').innerHTML = ''; loadRuns(); } catch (e) { toast(e.message, true); }
  };
  drawRun();
  if (r.video) setupVideo(r);
}

// ---- detection video: the video moves the cursor on the plots; clicking a plot moves the video ----
function videoPanelHtml(r) {
  const v = r.video;
  const src = `/api/runs/${esc(r.meta.run_id)}/files/${esc(v.file)}?inline=1`;
  const player = v.browser
    ? `<video id="runVideo" controls preload="metadata" src="${src}"></video>`
    : `<div class="banner warn">This video was written as ${esc(v.codec)}, which browsers cannot play. Download it (button below) and open it in VLC.</div>`;
  return `<div class="panel">
    <h2>Detection video</h2>
    <div class="video-grid">
      <div>${player}
        <p class="muted small">${num(v.duration_sec, 0)} s · ${esc(v.fps)} fps · ${num(v.size_mb, 1)} MB · ${esc(v.codec)}${v.dropped ? ` · ${v.dropped} frames dropped (Jetson busy)` : ''}.
        Playing moves the orange cursor on the plots and the map; click a plot to jump the video there.</p></div>
      <div id="videoInfo" class="video-info muted small">Loading the frame data…</div>
    </div></div>`;
}

async function setupVideo(r) {
  const runId = r.meta.run_id;
  S.videoFrames = [];
  S.onPlotClick = null;
  try {
    const res = await fetch(`/api/runs/${runId}/files/video_frames.jsonl?inline=1`);
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    const text = await res.text();
    if (S.runId !== runId) return;
    S.videoFrames = text.split('\n').filter((l) => l.trim()).map((l) => { try { return JSON.parse(l); } catch (e) { return null; } }).filter(Boolean);
  } catch (e) {
    const box = $('#videoInfo');
    if (box) box.textContent = `No frame data: ${e.message}`;
    return;
  }
  const video = $('#runVideo');
  const t0 = r.t0 || 0;
  const show = () => {
    const f = frameAtVideoTime(video ? video.currentTime : 0);
    renderVideoInfo(f);
    if (f) { S.cursorT = f.t - t0; drawRun(); }
  };
  if (video) {
    let pending = false;
    const sync = () => { if (!pending) { pending = true; requestAnimationFrame(() => { pending = false; show(); }); } };
    video.addEventListener('timeupdate', sync);
    video.addEventListener('seeked', sync);
    S.onPlotClick = (t) => {
      const f = frameAtRunTime(t0 + t);
      if (f && $('#runVideo') === video) video.currentTime = f.video_t + 0.001;
    };
  }
  renderVideoInfo(S.videoFrames[0]);
}

function frameAtVideoTime(vt) {
  const fr = S.videoFrames || [];
  if (!fr.length) return null;
  let lo = 0, hi = fr.length - 1;
  while (lo < hi) { const mid = (lo + hi + 1) >> 1; if (fr[mid].video_t <= vt + 1e-6) lo = mid; else hi = mid - 1; }
  return fr[lo];
}
function frameAtRunTime(t) {
  const fr = S.videoFrames || [];
  if (!fr.length) return null;
  let best = fr[0];
  for (const f of fr) { if (Math.abs(f.t - t) < Math.abs(best.t - t)) best = f; if (f.t > t) break; }
  return best;
}

function renderVideoInfo(f) {
  const box = $('#videoInfo');
  if (!box) return;
  if (!f) { box.textContent = 'No frames.'; return; }
  box.classList.remove('muted');
  const deg = (r) => (r === null || r === undefined ? '–' : num((r * 180) / Math.PI, 0) + '°');
  const sp = f.setpoint || {}, o = f.odom || {}, pwm = f.pwm || [];
  const dets = (f.detections || []).map((d) => `<tr><td>${esc(d.class)}</td><td class="num">${num(d.conf)}</td>
      <td class="num">${num(d.u, 0)}, ${num(d.v, 0)}</td><td class="num">${num(d.err_u, 0)}, ${num(d.err_v, 0)}</td>
      <td class="num">${num(d.area, 0)}</td><td class="num">${d.x || d.y || d.z ? `${num(d.x)}, ${num(d.y)}, ${num(d.z)}` : '–'}</td></tr>`).join('');
  box.innerHTML = `
    <div class="row" style="justify-content:space-between"><b>${fmtT(f.run_t || 0)} · ${esc(new Date(f.t * 1000).toLocaleTimeString())}</b><span class="mono">${esc(f.stage || '–')}</span></div>
    <h3>Detections${f.camera ? ` (${esc(f.camera)} camera)` : ''}</h3>
    <table><tr><th>Class</th><th class="num">Conf</th><th class="num">Centre u, v (px)</th><th class="num">Error x, y (px)</th><th class="num">Area</th><th class="num">Offset x, y, z (m)</th></tr>
    ${dets || '<tr><td colspan="6" class="muted">None in this frame</td></tr>'}</table>
    <h3>Guidance setpoint</h3>
    <table><tr><th>Mode</th><th class="num">vx</th><th class="num">vy</th><th class="num">z</th><th class="num">Yaw</th><th class="num">Yaw rate</th></tr>
    <tr><td>${esc(sp.mode || '–')}</td><td class="num">${num(sp.vx_des)}</td><td class="num">${num(sp.vy_des)}</td><td class="num">${num(sp.z_des)}</td><td class="num">${deg(sp.yaw_des)}</td><td class="num">${deg(sp.yaw_rate_des)}/s</td></tr></table>
    <h3>Thrusters (PWM µs)</h3>
    <table><tr>${['T1', 'T2', 'T3', 'T4', 'T5', 'T6', 'Grip'].map((t) => `<th class="num">${t}</th>`).join('')}</tr>
    <tr>${[0, 1, 2, 3, 4, 5, 6].map((i) => `<td class="num">${pwm[i] ?? (i === 6 && f.gripper !== undefined && f.gripper !== null ? f.gripper : '–')}</td>`).join('')}</tr></table>
    <h3>Vehicle</h3>
    <table><tr><th class="num">x</th><th class="num">y</th><th class="num">Depth</th><th class="num">Yaw</th><th class="num">Altitude</th><th>DVL</th></tr>
    <tr><td class="num">${num(o.x)}</td><td class="num">${num(o.y)}</td><td class="num">${num(o.z)}</td><td class="num">${deg(o.yaw)}</td><td class="num">${num(f.altitude)}</td><td>${f.dvl === true ? 'lock' : f.dvl === false ? '<span class="result FAILED">no lock</span>' : '–'}</td></tr></table>`;
}

document.addEventListener('click', (ev) => {
  const canvas = ev.target;
  if (!(canvas instanceof HTMLCanvasElement) || !canvas._plot || !S.onPlotClick || S.tab !== 'results') return;
  const pl = canvas._plot, rect = canvas.getBoundingClientRect();
  S.onPlotClick(pl.t0 + ((ev.clientX - rect.left - pl.L) / (pl.w - pl.L - pl.R)) * (pl.t1 - pl.t0));
});

function drawRun() {
  if (S.tab !== 'results' || !S.run || !$('#runMap')) return;
  const r = S.run, sr = r.series;
  const objIds = (r.objectives || []).map((o) => o.id);
  const bands = r.stages.filter((s) => !s.stage.startsWith('WAIT') && s.stage !== 'INIT')
    .map((s) => ({ start: s.start, end: s.end, color: stageColor(s.stage, objIds) + '18' }));
  const hover = (t) => { S.cursorT = t; drawRun(); };
  const cursorPoint = S.cursorT !== null && sr.track.length ? valueAt(sr.track, S.cursorT) : null;
  drawMap($('#runMap'), { cfg: S.runCfg, track: sr.track, cursor: cursorPoint });
  plot($('#plotDepth'), {
    series: [
      { name: 'depth', color: COLORS[0], points: sr.depth },
      { name: 'setpoint', color: COLORS[1], points: sr.depth_setpoint, dash: [5, 3] },
      { name: 'altitude', color: COLORS[2], points: sr.altitude, width: 1 },
    ], invert: true, unit: ' m', bands, cursor: S.cursorT, onHover: hover,
  });
  plot($('#plotYaw'), { series: [{ name: 'heading', color: COLORS[3], points: sr.yaw_deg }], unit: '°', bands, cursor: S.cursorT, onHover: hover });
  const pwmSeries = [0, 1, 2, 3, 4, 5, 6].map((i) => ({ name: i < 6 ? `T${i + 1}` : 'Grip', color: COLORS[i], width: 1.2, points: sr.pwm.map((p) => [p[0], p[i + 1] ?? null]) }));
  plot($('#plotPwm'), { series: pwmSeries, unit: '', bands, cursor: S.cursorT, onHover: hover });
}

function redrawAll() {
  if (S.tab === 'setup') drawSetupMap();
  if (S.tab === 'live') renderLive();
  if (S.tab === 'results') drawRun();
}
window.addEventListener('resize', redrawAll);
$('#logProblems').onchange = () => S.state && renderLog(S.state.log_tail);

// ======================= start-up =======================
(async function init() {
  try {
    S.defaults = await api('GET', '/api/defaults');
  } catch (e) {
    $('#validation').innerHTML = `<div class="banner fail">Could not load the mission files from the Jetson: ${esc(e.message)}</div>`;
    return;
  }
  let draft = null;
  try { draft = JSON.parse(localStorage.getItem('auvmc.draft') || 'null'); } catch { draft = null; }
  if (draft && draft.cfg) {
    setConfig(draft.cfg, draft.profileName || '', true);
    toast('Restored your unsaved edits from this browser');
  } else {
    setConfig(S.defaults, '');
  }
  poll();
})();
