// Hex Customiser: a live preview of his eyes (the engine, as WebAssembly) and every setting of the real Hex,
// which hears each change over the USB-C cable and keeps it. The controls are built from the engine's own settings
// table (core/src/pet_params.h: key, label, group, range, default), shown where the board has that setting.
// The protocol: firmware/main/link.h and wallclock.h. Answers come as "hex" events (without the "@hex "), his log as "log".

import { makeHex, everyFrame, EVENT, TYPE } from './hex.js';

const T = window.__TAURI__;
const invoke = T.core.invoke, listen = T.event.listen;
const report = (what) => invoke('log', { text: String((what && what.stack) || what) }).catch(() => {});
addEventListener('error', (e) => report(e.error || e.message));
addEventListener('unhandledrejection', (e) => report(e.reason));

const $ = (s, el = document) => el.querySelector(s);
const h = (tag, attrs = {}, ...kids) => {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k.startsWith('on')) el.addEventListener(k.slice(2), v);
    else if (k === 'style') el.style.cssText = v;
    else if (v !== false && v != null) el.setAttribute(k, v === true ? '' : v);
  }
  for (const kid of kids.flat()) if (kid != null) el.append(kid.nodeType ? kid : document.createTextNode(kid));
  return el;
};
const hex = (c) => '#' + ((Math.round(c) >>> 0) & 0xffffff).toString(16).padStart(6, '0');
const unhex = (s) => parseInt(s.replace('#', ''), 16);

// ---- the preview
window.hexTheme?.(); // (the header's theme button)
const canvas = $('#face');
const css = canvas.getBoundingClientRect().width || 300;
const H = await makeHex(Math.min(640, Math.round(css * Math.min(devicePixelRatio || 1, 2))));
canvas.width = canvas.height = H.N;
const ctx = canvas.getContext('2d');
H.mute(true); // (the real Hex makes the sounds)
const value = (key) => H.get(key);
const LOOK_GROUPS = new Set(['Layout', 'Shape', 'Color', 'Pupil']);
const lookOnly = (vals) => Object.fromEntries(Object.entries(vals).filter(([k]) => LOOK_GROUPS.has(H.byKey[k]?.group)));

// ---- the link
let connected = false;
let boardKeys = null; // the settings the board has (from "get"), once connected
let lastPort = null;
const fresh = (k) => performance.now() - (touched.get(k) || -1e9) < 1500;
let incoming = null; // values from a "get", until "end"
const fetchAll = () => { incoming = {}; return send('get'); };
const send = (line) => (connected ? invoke('link_send', { line }).catch((e) => note(String(e))) : Promise.resolve());

// sets go out a moment after the last change (a slider being dragged would otherwise send 60 a second)
const pending = new Map();
let flushTimer = 0;
const asText = (key, v) => (H.byKey[key].type === TYPE.FLOAT ? String(+v.toFixed(5)) : String(Math.round(v)));
const touched = new Map(); // key -> when it was last changed here (his echoes of older values are ignored a while)
function queueSet(values) {
  if (!connected) return;
  for (const k of Object.keys(values)) touched.set(k, performance.now());
  for (const [k, v] of Object.entries(values)) if (H.byKey[k] && (!boardKeys || boardKeys.has(k))) pending.set(k, v);
  if (!flushTimer) flushTimer = setTimeout(flush, 70);
}
function flush() {
  flushTimer = 0;
  for (const [k, v] of pending) send(`set ${k} ${asText(k, v)}`);
  pending.clear();
}
function change(values, seconds = 0) {
  H.set(values, seconds);
  queueSet(values);
  refresh();
}

let noteTimer = 0;
function note(text) {
  const el = $('#note');
  el.textContent = text || ' ';
  clearTimeout(noteTimer);
  noteTimer = setTimeout(() => { el.textContent = ' '; }, 5000);
}

// ---- what's in each tab. Labels here are friendlier than the engine's; anything not listed keeps its own.
const LABEL = {
  'eye.color': 'Eyes', 'pupil.color': 'Pupils', 'bg.color': 'Screen', 'pupil.odd': 'Odd pupils', 'pupil.color2': 'Other pupil',
  'pupil.on': 'Pupils', 'pupil.shape': 'Shape', 'pupil.size': 'Size', 'pupil.aspect': 'Width', 'pupil.x': 'Rest inward', 'pupil.y': 'Rest height',
  'shape.tilt': 'Tilt', 'shape.lid': 'Lid line', 'shape.lid_slant': 'Lid slant', 'shape.lid_curve': 'Lid curve',
  'shape.point_top': 'Point at the top', 'shape.point_bottom': 'Point at the bottom', 'shape.pinch': 'Corner pinch',
  'layout.y': 'Height on his face', 'layout.mirror': 'Mirror the left eye',
  'pers.daysleep': 'Naps after, by day', 'pers.bodyclock': 'Sleepy at night', 'pers.holidays': 'Holiday eyes',
  'pers.moments': 'Head tilts & turns', 'motion.stretch': 'Squash & stretch',
  'd3.yaw': 'Head turn', 'd3.pitch': 'Head nod', 'd3.perspective': 'Perspective', 'd3.travel': 'How far his eyes roll',
  'clock.24h': '24-hour clock', 'sound.volume': 'Volume', 'look.style': 'Art style',
  'd3.depth': 'Pupil depth', 'd3.eyeball': 'Pupil roll', 'd3.range': 'How far they look', 'd3.radius': 'Face curve',
  'sense.jiggle': 'Jiggle when dragged', 'sense.shake': 'Shake sensitivity',
};
const HINT = {
  'shape.squareness': 'round to square', 'shape.tilt': 'tops out, or in', 'pupil.x': 'cross-eyed, or apart',
  'pers.daysleep': 'with nothing going on', 'pers.bodyclock': 'learns your hours', 'pers.holidays': 'pumpkins, snow… by the date',
  'pers.curious': 'how much he looks about', 'pers.attention': 'how long things hold him', 'pers.idle': 'little stories when he\'s bored',
  'motion.drift': 'floating about', 'motion.saccade': 'little darts', 'motion.pulse': 'pupils breathing',
  'd3.depth': 'sunk in, or standing out', 'd3.eyeball': 'they squash as he looks aside', 'd3.range': 'across his eyes',
  'd3.radius': 'low is rounder', 'sense.jiggle': 'his eyes wobble as he moves', 'sense.shake': 'how hard a shake makes him dizzy',
};
const FORMAT = {
  'shape.tilt': (v) => `${Math.round(v)}°`, 'd3.yaw': (v) => `${Math.round(v)}°`, 'd3.pitch': (v) => `${Math.round(v)}°`,
  'pers.daysleep': (v) => (v >= 3600 ? '1 hr' : `${Math.round(v / 60)} min`),
  'pers.blink': (v) => `${v.toFixed(1)}×`, 'sound.volume': (v) => `${Math.round(v * 100)}%`,
  'sense.shake': (v) => `${v.toFixed(1)}×`,
};
// pupil shapes, without the star (not for everyday)
const PUPIL_ICON = {
  Round: '<circle cx="8" cy="8" r="6"/>', Pip: '<circle cx="8" cy="8" r="2.6"/>', Slit: '<ellipse cx="8" cy="8" rx="2.4" ry="7"/>', Dome: '<path d="M2 12A6 6 0 0 1 14 12Z"/>',
  Heart: '<path d="M8 14 2.6 8.6A3.2 3.2 0 0 1 8 4.3a3.2 3.2 0 0 1 5.4 4.3Z"/>',
  Ring: '<circle cx="8" cy="8" r="4.8" fill="none" stroke="currentColor" stroke-width="2.6"/>', Diamond: '<path d="M8 1l6 7-6 7-6-7z"/>',
  Keyhole: '<circle cx="8" cy="5.8" r="3.6"/><path d="M6.2 7.5 4.8 15h6.4L9.8 7.5z"/>',
  Flower: '<circle cx="8" cy="4.6" r="3"/><circle cx="8" cy="11.4" r="3"/><circle cx="4.6" cy="8" r="3"/><circle cx="11.4" cy="8" r="3"/>',
  Plus: '<path d="M6 2h4v4h4v4h-4v4H6v-4H2V6h4z"/>', Bolt: '<path d="M9.5 1 3 9h4.6L6.4 15 13 6.6H8.4z"/>',
};
// colour pairs (eyes, pupils): his everyday palettes from the engine's line-up
const PALETTES = [
  ['Seafoam', 0x9cf2d2, 0x1f6f5a], ['Butter', 0xffe89a, 0x7a5a12], ['Milk', 0xf1ece2, 0x2b2a28], ['Sky', 0x9fd3ff, 0x1e4f8c],
  ['Peach', 0xffc3a1, 0x8a3b1c], ['Sage', 0xc9ddb0, 0x44582c], ['Lavender', 0xd3c2ff, 0x4b3591], ['Coral', 0xff9c8a, 0x7a1f17],
  ['Lime', 0xd6f57a, 0x4a6312], ['Cobalt', 0x3d6bff, 0xbfd0ff], ['Tomato', 0xff5a3c, 0xffd9c9], ['Orchid', 0xe09bff, 0x5b1a80],
  ['Teal', 0x24c7b0, 0x063d36], ['Cocoa', 0x9a6a44, 0xf6d9a8], ['Flamingo', 0xff6fb1, 0xfff0f6], ['Ink', 0x1e1e2e, 0x9ae6ff],
  ['Marigold', 0xffb000, 0x4a2200], ['Ice', 0xe3fbff, 0x58b9e0], ['Periwinkle', 0x7268de, 0x9ee07a], ['Honey', 0xd8a63a, 0xb0205e],
  ['Spearmint', 0x98d8c0, 0x7a2418], ['Snowcone', 0xf0f0ee, 0xe03428], ['Lagoon', 0x3aa8b2, 0x6222c8], ['Merlot', 0xa84858, 0xe8dca8],
];

const TABS = [
  { name: 'Look', intro: 'His <em>eyes</em>: colours, pupils, outline and spacing.', groups: [
    { title: 'Colours', keys: ['@palettes', '@flip', 'eye.color', 'pupil.color', 'pupil.odd', 'pupil.color2', 'bg.color'] },
    { title: 'Ready-made looks', keys: ['@presets'] },
    { title: 'Pupils', keys: ['pupil.on', '@pupils', 'pupil.size', 'pupil.aspect', 'pupil.x', 'pupil.y'] },
    { title: 'Ready-made shapes', keys: ['@shapes'] },
    { title: 'Outline', keys: ['shape.squareness', 'shape.top', 'shape.bottom', 'shape.taper', 'shape.pinch'] },
    { title: 'Points & lean', keys: ['shape.point_top', 'shape.point_bottom', 'shape.slant', 'shape.tilt'] },
    { title: 'Lids', keys: ['shape.lid', 'shape.lid_slant', 'shape.lid_curve'] },
    { title: 'Size & spacing', keys: ['layout.spacing', 'layout.width', 'layout.height', 'layout.y', 'layout.mirror'] },
    { title: 'Depth', keys: ['d3.depth', 'd3.eyeball', 'd3.range', 'd3.yaw', 'd3.pitch', 'd3.perspective', 'd3.travel', 'd3.radius'] },
    { title: 'Style', keys: ['look.style'] },
  ] },
  { name: 'Personality', intro: 'Who he <em>is</em>: how curious, how sleepy, how he moves.', groups: [
    { title: 'Character', keys: ['pers.curious', 'pers.attention', 'pers.idle', 'pers.moments', 'pers.blink'] },
    { title: 'Sleep', keys: ['pers.daysleep', 'pers.bodyclock'] },
    { title: 'Friends', keys: ['pers.friends', 'pers.friendside'] },
    { title: 'Extras', keys: ['pers.holidays'] },
    { title: 'Speed', keys: ['motion.eye', 'motion.head', 'motion.expr', 'motion.damping'] },
    { title: 'Little movements', keys: ['motion.breath', 'motion.drift', 'motion.saccade', 'motion.pulse', 'motion.stretch'] },
  ] },
  { name: 'Senses', intro: 'What he <em>notices</em>: sounds, being moved, the cold.', groups: [
    { title: 'Hearing', keys: ['sense.ears', 'sense.ears_flip', 'sense.dance', 'sense.loud', 'sense.startle'] },
    { title: 'Moving him', keys: ['sense.shake', 'sense.tilt', 'sense.googly', 'sense.jiggle', 'sense.haptics'] },
    { title: 'Temperature', keys: ['sense.cold', 'sense.chill'] },
  ] },
  { name: 'Clock', intro: 'His <em>clock</em>, timers and alarms.', groups: [
    { title: 'Clock', keys: ['clock.24h', '@sync'] },
    { title: 'Timer', keys: ['@timer'] },
    { title: 'Alarms & voice commands', keys: ['@say'] },
  ] },
  { name: 'Sound', intro: 'His little <em>chirps</em> and chimes.', groups: [
    { title: 'Sound', keys: ['@muted', 'sound.volume'] },
  ] },
];
const HIDDEN = new Set(['sense.level']); // (unused)
Object.assign(LABEL, {
  'pers.friends': 'Plays with other Hexes', 'pers.friendside': 'His friend is on his', 'sense.ears': 'Turns toward sounds',
  'sense.ears_flip': 'Swap left and right', 'sense.dance': 'Dances to music', 'sense.loud': 'Loud', 'sense.startle': 'Startle',
  'sense.tilt': 'Looks downhill', 'sense.googly': 'Googly pupils', 'sense.haptics': 'Buzz strength', 'sense.jiggle': 'Jiggle when shaken',
  'sense.cold': 'Cold below', 'sense.chill': 'Chilly drop',
});
Object.assign(HINT, {
  'sense.loud': 'dB over the room', 'sense.startle': 'how big a bang makes him jump (dB)', 'sense.tilt': 'when you tilt him',
  'sense.cold': 'he shivers', 'sense.chill': '°C drop in a few minutes', 'sense.jiggle': 'his eyes wobble as he moves',
});
Object.assign(FORMAT, {
  'sense.cold': (v) => `${Math.round(v)} °C`, 'sense.chill': (v) => `${v.toFixed(1)} °C`,
  'sense.loud': (v) => `${Math.round(v)} dB`, 'sense.startle': (v) => `${Math.round(v)} dB`,
});
// every setting appears somewhere: any the tabs don't name go at the end of the tab for their group
{
  const named = new Set(TABS.flatMap((t) => t.groups.flatMap((g) => g.keys)));
  const tabFor = (g) => (['Personality', 'Motion'].includes(g) ? 1 : g === 'Senses' ? 2 : g === 'Clock & sound' ? 4 : 0);
  const extra = new Map();
  for (const p of H.params) {
    if (named.has(p.key) || HIDDEN.has(p.key)) continue;
    const t = tabFor(p.group);
    if (!extra.has(t)) extra.set(t, []);
    extra.get(t).push(p.key);
  }
  for (const [t, keys] of extra) TABS[t].groups.push({ title: 'More', keys });
}

// ---- controls. Each returns [element, update()] so it can follow changes made elsewhere.
const fmt = (key, v, p) => FORMAT[key]?.(v) ?? (p.max - p.min >= 10 ? v.toFixed(1) : v.toFixed(2));
function rowEl(label, hint, control) {
  return h('div', { class: 'row' }, h('div', { class: 'row-label' }, label, hint ? h('small', {}, hint) : null), control);
}
function sliderEl(min, max, step, get, set, show) {
  const input = h('input', { type: 'range', min, max, step });
  const out = h('output');
  const paint = (v) => { input.style.setProperty('--fill', `${((v - min) / (max - min)) * 100}%`); out.textContent = show(v); };
  input.addEventListener('input', () => { const v = +input.value; paint(v); set(v); });
  return [h('div', { class: 'slider' }, input, out), () => { const v = get(); if (document.activeElement !== input) input.value = v; paint(+input.value); }];
}
function switchEl(get, set) {
  const b = h('button', { class: 'switch', role: 'switch', onclick: () => set(!get()) });
  return [b, () => b.setAttribute('aria-checked', String(!!get()))];
}

function paramControl(key) {
  const p = H.byKey[key];
  if (!p) return null;
  const label = LABEL[key] ?? p.label, hint = HINT[key];
  if (p.type === TYPE.FLOAT) {
    const step = p.max - p.min >= 100 ? 10 : p.max - p.min >= 10 ? 0.5 : 0.01;
    const [el, up] = sliderEl(p.min, p.max, step, () => value(key), (v) => change({ [key]: v }), (v) => fmt(key, v, p));
    const row = rowEl(label, hint, el);
    row.addEventListener('dblclick', (e) => { if (e.target.closest('.row-label')) change({ [key]: p.def }, 0.4); });
    row.title = 'Double-click the name to reset';
    return [row, up];
  }
  if (p.type === TYPE.BOOL) {
    const [el, up] = switchEl(() => value(key) > 0.5, (v) => change({ [key]: v ? 1 : 0 }, 0.4));
    return [rowEl(label, hint, el), up];
  }
  if (p.type === TYPE.ENUM) {
    const chips = p.options.map((name, i) => {
      if (key === 'pupil.shape' && name === 'Star') return null;
      const icon = key === 'pupil.shape' && PUPIL_ICON[name];
      const c = h('button', { class: 'chip', onclick: () => change({ [key]: i }, 0.5) });
      if (icon) c.innerHTML = `<svg viewBox="0 0 16 16" aria-hidden="true">${icon}</svg>`;
      c.append(name.split(' (')[0]);
      return [c, i];
    }).filter(Boolean);
    return [rowEl(label, hint, h('div', { class: 'chips' }, chips.map(([c]) => c))),
      () => { const v = Math.round(value(key)); chips.forEach(([c, i]) => c.setAttribute('aria-pressed', String(i === v))); }];
  }
  if (p.type === TYPE.COLOR) {
    const input = h('input', { type: 'color' }), code = h('code');
    input.addEventListener('input', () => { code.textContent = input.value; change({ [key]: unhex(input.value) }); });
    return [rowEl(label, hint, h('div', { class: 'colour' }, input, code)),
      () => { const c = hex(value(key)); if (document.activeElement !== input) input.value = c; code.textContent = c; }];
  }
  return null;
}

// what the board says (filled in by the "hex" listener below)
const board = { muted: false, state: {} };
const logBoxes = [];
function logLine(text) {
  for (const box of logBoxes) {
    box.append(text + '\n');
    while (box.childNodes.length > 60) box.firstChild.remove();
    box.scrollTop = box.scrollHeight;
  }
}

function special(key) {
  if (key === '@palettes') {
    const btns = PALETTES.map(([name, eye, pupil]) => [h('button', {
      class: 'swatch', title: name, 'aria-label': name, style: `--c:${hex(eye)};--p:${hex(pupil)}`,
      onclick: () => { change({ 'eye.color': eye, 'pupil.color': pupil }, 0.6); H.expr(1, 1.2); },
    }), eye, pupil]);
    return [rowEl('Palettes', 'eyes and pupils together', h('div', { class: 'swatches' }, btns.map(([b]) => b))),
      () => { const e = value('eye.color'), p = value('pupil.color'); btns.forEach(([b, eye, pupil]) => b.setAttribute('aria-pressed', String((e === eye && p === pupil) || (e === pupil && p === eye)))); }];
  }
  if (key === '@flip') {
    // eyes and pupils swap colours (a palette, inside out)
    const b = h('button', { class: 'pill pill-line', onclick: () => {
      change({ 'eye.color': value('pupil.color'), 'pupil.color': value('eye.color') }, 0.6);
      H.expr(5, 0.8);
    } }, 'flip');
    return [rowEl('Flip colours', 'eyes and pupils swap', h('div', {}, b)), () => {}];
  }
  if (key === '@presets') {
    const chips = H.presets().map((name, i) => (name === 'Starry' ? null : h('button', {
      class: 'chip', onclick: () => change(lookOnly(H.presetValues(i)), 0.8),
    }, name))).filter(Boolean);
    return [h('div', { class: 'chips', style: 'padding:6px 0' }, chips), () => {}];
  }
  if (key === '@pupils') {
    const ORDER = ['Round', 'Pip', 'Slit', 'Dome', 'Heart', 'Ring', 'Diamond', 'Keyhole', 'Flower', 'Plus', 'Bolt'];
    const shapeNames = H.byKey['pupil.shape'].options;
    const styles = new Map(H.pupils().map((s) => [s.name, s.values]));
    const chips = ORDER.map((name) => {
      const shape = shapeNames.indexOf(name), values = styles.get(name) ?? (shape >= 0 ? { 'pupil.on': 1, 'pupil.shape': shape } : null);
      if (!values) return null;
      const c = h('button', { class: 'chip', onclick: () => change(values, 0.5) });
      c.innerHTML = `<svg viewBox="0 0 16 16" aria-hidden="true">${PUPIL_ICON[name] ?? ''}</svg>`;
      c.append(name);
      return [c, name, values['pupil.shape']];
    }).filter(Boolean);
    return [rowEl('Shape', null, h('div', { class: 'chips' }, chips.map(([c]) => c))), () => {
      const v = Math.round(value('pupil.shape')), small = value('pupil.size') < 0.25;
      chips.forEach(([c, name, shape]) => c.setAttribute('aria-pressed', String(shape === v && (name === 'Pip' ? small : name === 'Round' ? !small : true))));
    }];
  }
  if (key === '@shapes') {
    const ORDER = ['Oval', 'Round', 'Egg', 'Tall', 'Wide', 'Almond', 'Pill', 'Bean', 'Droplet', 'Lemon', 'Button', 'Square',
      'Shield', 'Kite', 'Sly', 'Sleepy', 'Droopy'];
    const rank = (n) => (ORDER.includes(n) ? ORDER.indexOf(n) : ORDER.length);
    const shapes = H.shapes().slice().sort((a, b) => rank(a.name) - rank(b.name));
    const chips = shapes.map(({ name, values }) => [h('button', { class: 'chip', onclick: () => change(values, 0.6) }, name), values]);
    return [h('div', { class: 'chips', style: 'padding:6px 0' }, chips.map(([c]) => c)), () => {
      chips.forEach(([c, values]) => c.setAttribute('aria-pressed', String(Object.entries(values).every(([k, v]) => Math.abs(value(k) - v) < 1e-3))));
    }];
  }
  if (key === '@muted') {
    const [el, up] = switchEl(() => !board.muted, (on) => send(`mute ${on ? 0 : 1}`));
    return [rowEl('Sounds', 'his chirps, ticks and chimes', el), up];
  }
  if (key === '@sync') {
    const b = h('button', { class: 'pill pill-line', onclick: syncClock }, 'sync clock');
    return [rowEl('Set his clock', 'to this computer\'s time and time zone', h('div', {}, b)), () => { b.disabled = !connected; }];
  }
  if (key === '@timer') {
    const min = h('input', { class: 'field num', type: 'number', min: 1, max: 600, value: 5 });
    const start = h('button', { class: 'pill pill-line', onclick: () => send(`timer ${Math.max(1, Math.round(+min.value || 1))}`).then(() => note('timer started')) }, 'start');
    const stop = h('button', { class: 'pill pill-line', onclick: () => send('timer 0').then(() => note('timer stopped')) }, 'stop');
    return [rowEl('Timer', 'minutes; he watches it go round', h('div', { class: 'inline' }, min, start, stop)),
      () => { start.disabled = stop.disabled = !connected; }];
  }
  if (key === '@say') {
    const input = h('input', { class: 'field wide', type: 'text', placeholder: 'set an alarm for 7', maxlength: 60 });
    const go = () => { const w = input.value.trim(); if (w) { send(`say ${w}`); logLine(`> ${w}`); input.value = ''; } };
    input.addEventListener('keydown', (e) => { if (e.key === 'Enter') go(); });
    const b = h('button', { class: 'pill pill-line', onclick: go }, 'tell him');
    const examples = ['set an alarm for 7', 'my alarms', 'what time is it', 'set a timer for 10 minutes']
      .map((w) => h('button', { class: 'chip', onclick: () => { input.value = w; go(); } }, w));
    const box = h('pre', { class: 'logbox' });
    logBoxes.push(box);
    const wrap = h('div', {},
      h('p', { class: 'offline-note' }, 'Anything you could say to him, typed: he acts as if he heard it.'),
      h('div', { class: 'inline', style: 'margin-top:10px' }, input, b),
      h('div', { class: 'chips', style: 'margin-top:10px' }, examples), box);
    return [wrap, () => { b.disabled = input.disabled = !connected; examples.forEach((c) => { c.disabled = !connected; }); }];
  }
  return null;
}

// ---- build the tabs
const updaters = [];
const visibleWhen = []; // rows that only make sense with another setting on, or that the board has
const tabs = $('#tabs'), pages = $('#pages');
TABS.forEach((tab, ti) => {
  const page = h('div', { class: 'page', role: 'tabpanel', hidden: ti !== 0 });
  page.append(h('p', { class: 'page-intro' }));
  page.firstChild.innerHTML = tab.intro;
  for (const g of tab.groups) {
    const resettable = g.keys.filter((k) => !k.startsWith('@') && H.byKey[k]);
    const head = h('div', { class: 'group-title' }, h('h3', {}, g.title),
      resettable.length ? h('button', { class: 'reset', onclick: () => change(Object.fromEntries(resettable.map((k) => [k, H.byKey[k].def])), 0.5) }, 'reset') : null);
    const group = h('div', { class: 'group' }, head);
    for (const key of g.keys) {
      if (HIDDEN.has(key)) continue;
      const made = key.startsWith('@') ? special(key) : paramControl(key);
      if (!made) continue;
      group.append(made[0]);
      updaters.push(made[1]);
      const onBoard = () => key.startsWith('@') || !boardKeys || boardKeys.has(key);
      let when = onBoard;
      if (key === 'pupil.color2') when = () => onBoard() && value('pupil.odd') > 0.5;
      const pupilOnly = (key.startsWith('pupil.') && !['pupil.on', 'pupil.color', 'pupil.odd', 'pupil.color2'].includes(key))
        || ['@pupils', 'd3.depth', 'd3.eyeball', 'd3.range'].includes(key);
      if (pupilOnly) when = () => onBoard() && value('pupil.on') > 0.5;
      visibleWhen.push([made[0], when]);
    }
    page.append(group);
  }
  pages.append(page);
  tabs.append(h('button', { class: 'tab', role: 'tab', 'aria-selected': String(ti === 0), onclick: () => {
    [...tabs.children].forEach((o, i) => o.setAttribute('aria-selected', String(i === ti)));
    [...pages.children].forEach((o, i) => { o.hidden = i !== ti; });
    pages.scrollTop = 0;
  } }, tab.name));
});

const halo = $('#halo');
function refresh() {
  for (const up of updaters) up();
  for (const [row, on] of visibleWhen) row.hidden = !on();
  halo.style.setProperty('--glow', hex(value('eye.color')));
  for (const id of ['roll', 'sync', 'mute', 'battery']) $('#' + id).disabled = !connected;
  $('#mute').textContent = board.muted ? 'unmute' : 'mute';
}

// ---- the preview does what he's doing: his mood, asleep or not (asked for every second and a half)
const EXPRS = H.exprs();
function follow(s) {
  const e = s.asleep === '1' ? EXPRS.asleep : EXPRS[(s.mood || '').toLowerCase()];
  if (e != null) H.expr(e, 2.4); // (held a little longer than until the next answer)
}

// ---- his state, under him
function showState() {
  const s = board.state, el = $('#state');
  if (!connected || !s.mood) { el.innerHTML = '&nbsp;'; return; }
  const bits = [`<b>${s.asleep === '1' ? 'asleep' : s.mood}</b>`];
  if (s.battery != null && +s.battery >= 0) bits.push(`battery ${Math.round(+s.battery)}%${s.plugged === '1' ? ' · charging' : ''}`);
  if (s.muted === '1') bits.push('muted');
  if (+s.days > 0) bits.push(`${s.days} day${s.days === '1' ? '' : 's'} together`);
  el.innerHTML = bits.join(' · ');
}

// ---- the clock: this computer's time, its time-zone rule (so he follows summer time) and 12/24 hours
function posixTZ() {
  // worked out from this year's offsets, for when the system doesn't say (Windows)
  const y = new Date().getFullYear();
  const off = (t) => -new Date(t).getTimezoneOffset(); // minutes east of UTC
  const name = (m) => { const w = -m, a = Math.abs(w); return (w < 0 ? '-' : '') + Math.floor(a / 60) + (a % 60 ? ':' + String(a % 60).padStart(2, '0') : ''); };
  const changes = [];
  let t = Date.UTC(y, 0, 1), prev = off(t);
  for (let d = 1; d <= 366; d++) {
    const u = Date.UTC(y, 0, 1 + d), o = off(u);
    if (o !== prev) {
      let lo = t, hi = u; // the minute it changes
      while (hi - lo > 60000) { const mid = lo + Math.floor((hi - lo) / 120000) * 60000; if (off(mid) === prev) lo = mid; else hi = mid; }
      changes.push({ at: hi, from: prev, to: o });
      prev = o;
    }
    t = u;
  }
  if (changes.length !== 2) return `STD${name(off(Date.now()))}`;
  const std = Math.min(changes[0].from, changes[0].to), dst = Math.max(changes[0].from, changes[0].to);
  const rule = ({ at, from }) => {
    const w = new Date(at + from * 60000); // wall time just before the change
    const day = w.getUTCDate(), dim = new Date(Date.UTC(w.getUTCFullYear(), w.getUTCMonth() + 1, 0)).getUTCDate();
    const week = day + 7 > dim ? 5 : Math.ceil(day / 7);
    const hm = w.getUTCHours() + (w.getUTCMinutes() ? ':' + String(w.getUTCMinutes()).padStart(2, '0') : '');
    return `M${w.getUTCMonth() + 1}.${week}.${w.getUTCDay()}/${hm}`;
  };
  const toDst = changes.find((c) => c.to === dst), toStd = changes.find((c) => c.to === std);
  return `STD${name(std)}DST${dst - std === 60 ? '' : name(dst)},${rule(toDst)},${rule(toStd)}`;
}
async function syncClock() {
  const local = await invoke('local_clock').catch(() => ({}));
  const tz = local.tz || posixTZ();
  const cycle = new Intl.DateTimeFormat(undefined, { hour: 'numeric' }).resolvedOptions().hourCycle;
  const h24 = local.h24 ?? (cycle === 'h23' || cycle === 'h24');
  await send(`time ${Math.floor(Date.now() / 1000)} ${tz} ${h24 ? 24 : 12}`);
  awaitingClock = true;
  note('setting his clock…');
  setTimeout(fetchAll, 800); // (the 12/24 setting may have changed)
}
let awaitingClock = false;

// ---- the buttons under him
$('#roll').addEventListener('click', () => {
  send('roll');
  // (he rolls his own: the preview takes on what he got once the new eyes are in)
  H.expr(5, 1.5);
  note('new eyes…');
  setTimeout(fetchAll, 2200);
});
$('#sync').addEventListener('click', syncClock);
$('#mute').addEventListener('click', () => send(`mute ${board.muted ? 0 : 1}`));
$('#battery').addEventListener('click', () => send('battery').then(() => send('state')));

// ---- what he says
listen('hex', ({ payload: line }) => {
  const [word, ...rest] = line.split(' ');
  if (word === 'p' && incoming) { const v = +rest[1]; if (Number.isFinite(v)) incoming[rest[0]] = v; return; }
  if (word === 'end' && incoming) {
    const got = incoming;
    incoming = null;
    boardKeys = new Set(Object.keys(got));
    const known = Object.fromEntries(Object.entries(got).filter(([k]) => H.byKey[k] && !pending.has(k) && !fresh(k)));
    H.set(known, 0.6);
    refresh();
    return;
  }
  if (word === 'ok' && rest[0] === 'mute') { board.muted = rest[1] === '1'; refresh(); note(board.muted ? 'muted' : 'sounds on'); return; }
  if (word === 'ok' && H.byKey[rest[0]] && rest.length >= 2) {
    // (as he applied it: he may have clamped it)
    const k = rest[0], v = +rest[1];
    if (!pending.has(k) && !fresh(k) && Number.isFinite(v) && Math.abs(value(k) - v) > 1e-4) { H.set({ [k]: v }); refresh(); }
    return;
  }
  if (word === 'state') {
    board.state = Object.fromEntries(rest.map((kv) => kv.split('=')));
    follow(board.state);
    board.muted = board.state.muted === '1';
    showState();
    refresh();
    return;
  }
  if (word === 'err') { note(line.slice(4)); logLine(line); return; }
});
listen('log', ({ payload: line }) => {
  // his log: show what answers a command (the clock, voice commands, timers, alarms)
  const msg = line.replace(/^[IWE] \(\d+\) /, '');
  if (/clock set|clock:/i.test(msg) && awaitingClock) { awaitingClock = false; note('his clock is set'); }
  if (/say|alarm|timer|clock|command/i.test(msg)) logLine(msg);
});

function setLink(s) {
  const was = connected;
  connected = !!s.connected;
  const el = $('#link');
  el.dataset.on = connected ? 'true' : s.problem ? 'busy' : 'false';
  el.lastChild.textContent = connected ? `connected · ${s.port.replace(/^\/dev\//, '')}` : s.problem ? 'can\'t connect' : 'not connected';
  el.title = s.problem || s.port || '';
  $('#hint').textContent = connected ? 'changes go straight to your Hex, and he keeps them'
    : s.problem || 'plug Hex in with a USB-C cable: he connects by himself';
  if (connected && (!was || s.port !== lastPort)) {
    lastPort = s.port;
    fetchAll();
    send('state');
    H.expr(1, 1.2);
  }
  if (!connected) { boardKeys = null; board.state = {}; incoming = null; pending.clear(); }
  showState();
  refresh();
}
listen('link', ({ payload }) => setLink(payload));
setLink(await invoke('link_status'));
setInterval(() => { if (connected) send('state'); }, 1500);

// ---- the Animate studio (animate/studio.js), made the first time it's opened
const hexListeners = new Set(), linkListeners = new Set();
listen('hex', ({ payload }) => { for (const f of hexListeners) f(payload); });
listen('link', ({ payload }) => { for (const f of linkListeners) f(!!payload.connected); });
let studio = null;
async function setMode(animate) {
  $('#mode-settings').setAttribute('aria-pressed', String(!animate));
  $('#mode-animate').setAttribute('aria-pressed', String(animate));
  $('main.app').hidden = animate;
  $('#animate').hidden = !animate;
  if (animate && !studio) {
    const { mountStudio } = await import('./animate/studio.js');
    studio = await mountStudio({
      root: $('#animate'), makeHex, everyFrame, send, isConnected: () => connected,
      onHex: (f) => hexListeners.add(f), onLink: (f) => linkListeners.add(f), lookValues: () => H.values(),
    });
  }
  studio?.show(animate);
}
$('#mode-settings').addEventListener('click', () => setMode(false));
$('#mode-animate').addEventListener('click', () => setMode(true));

// ---- he watches your cursor in here, and you can poke him
let cursor = null, movedAt = -1e9;
document.addEventListener('pointermove', (e) => { cursor = [e.clientX, e.clientY]; movedAt = performance.now(); });
document.addEventListener('pointerleave', () => { cursor = null; });
canvas.addEventListener('click', (e) => {
  const r = canvas.getBoundingClientRect();
  if (e.detail >= 2) H.event(EVENT.GIGGLE);
  else H.poke(((e.clientX - r.left) / r.width) * 2 - 1, 1 - ((e.clientY - r.top) / r.height) * 2);
});

everyFrame((dt) => {
  const r = canvas.getBoundingClientRect(), rad = r.width / 2;
  if (cursor && rad > 0 && performance.now() - movedAt < 3000) { // (hidden, in Animate: no size, so he looks ahead)
    let dx = (cursor[0] - (r.left + rad)) / (rad * 3), dy = -(cursor[1] - (r.top + rad)) / (rad * 3);
    const l = Math.hypot(dx, dy);
    if (l > 1) { dx /= l; dy /= l; }
    H.look(dx, dy, 1);
  } else H.look(0, 0, 0);
  H.tick(dt);
  H.draw(ctx);
});

refresh();
await T.window.getCurrentWindow().show();

// ---- updates: a newer Hex Customiser on GitHub (signed with the project's updater key). It looks at launch and every
// 4 hours. A newer one shows as a pill in the header (a click installs it now), and it installs by itself once the
// app has been left alone for 2 minutes, so it never restarts under your hands. (The studio saves every edit as it
// goes, so nothing is lost.) Installing restarts it as the new version.
{
  const b = $('#update');
  const EVERY = 4 * 60 * 60 * 1000, QUIET = 2 * 60 * 1000;
  let found = null, installing = false, lastTouch = Date.now();
  for (const ev of ['pointerdown', 'pointermove', 'keydown', 'wheel']) addEventListener(ev, () => { lastTouch = Date.now(); }, { passive: true, capture: true });
  const install = () => {
    if (installing) return;
    installing = true;
    b.disabled = true;
    b.textContent = 'updating…';
    invoke('update_install').catch((e) => {
      // (failed: offline, a broken download, a full disk. The pill still lets you try now; by itself it waits for the
      // next 4-hourly look instead of downloading it again every 15 s)
      installing = false;
      found = null;
      b.disabled = false;
      b.textContent = 'update failed, try again';
      report(e);
    });
  };
  b.onclick = install;
  const check = () => invoke('update_check').then((v) => {
    if (!v || installing) return;
    found = v;
    b.textContent = `update to ${v}`;
    b.hidden = false;
  }).catch(() => {}); // (offline, or a dev build: no updates)
  check();
  setInterval(check, EVERY);
  setInterval(() => { if (found && !installing && Date.now() - lastTouch > QUIET) install(); }, 15 * 1000);
}
