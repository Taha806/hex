// The Animate studio: Hex's poses, animations, idles and reactions, made by hand and sent to him as a Hex pack.
// Library on the left, him in the middle (with handles on his eyes to pose him), the timeline under him, the
// inspector on the right. Everything is kept by model.js; format.js writes the pack.

import { CHANNELS, CH, N, EASE, EASES, TRIGGERS, VOICE, MOODS, FACES, SOUNDS, ACTIONS, ACTION, poseAt, cutCapped, ease as easeAt } from './format.js';
import { makeModel, newId } from './model.js';
import { makeSync } from './sync.js';

const h = (tag, attrs = {}, ...kids) => {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (k.startsWith('on')) el.addEventListener(k.slice(2), v);
    else if (k === 'style') el.style.cssText = v;
    else if (k === 'html') el.innerHTML = v;
    else if (v !== false && v != null) el.setAttribute(k, v === true ? '' : v);
  }
  for (const kid of kids.flat()) if (kid != null && kid !== false) el.append(kid.nodeType ? kid : document.createTextNode(kid));
  return el;
};
const svg = (tag, attrs = {}) => {
  const el = document.createElementNS('http://www.w3.org/2000/svg', tag);
  for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, v);
  return el;
};
const capture = (el, id) => { try { el.setPointerCapture(id); } catch { /* (WebKit: not a live pointer) */ } };
const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const copy = (o) => JSON.parse(JSON.stringify(o));
const fmtT = (t) => `${t.toFixed(2)}s`;

export async function mountStudio({ root, makeHex, everyFrame, send, isConnected, onHex, onLink, lookValues }) {
  // ---- his preview (its own engine) and a little one for the keys' pictures
  const canvas = h('canvas', { class: 'a-face' });
  const H = await makeHex(520);
  canvas.width = canvas.height = H.N;
  const ctx = canvas.getContext('2d', { willReadFrequently: true });
  const mini = await makeHex(96);
  H.mute(true); mini.mute(true);
  const syncLook = () => { const v = lookValues(); H.set(v); mini.set(v); };
  syncLook();

  const engine = {
    stories: () => H.stories(), storyKeys: (id) => H.storyKeys(id), facePose: (i) => H.facePose(i), faceName: (i) => H.faceName(i),
  };
  const model = makeModel(engine);
  const P = () => model.project;

  // ---- talking to him
  let boardOk = null; // null: not asked yet; false: firmware too old for packs
  let statusEl;
  const sync = makeSync({
    send, listen: (f) => onHex(f),
    onStatus: (s) => {
      if (!statusEl) return;
      const text = { sending: `sending to Hex${s.progress ? ` ${Math.round(s.progress * 100)}%` : '…'}`, synced: 'on your Hex ✓',
        offline: 'kept here · plug Hex in to send', error: `couldn't send: ${s.message}` }[s.state];
      statusEl.textContent = boardOk === false ? 'update Hex\'s firmware to send animations' : text;
      statusEl.dataset.state = boardOk === false ? 'error' : s.state;
    },
  });
  let boardSeek = false; // (firmware that can pause part-way into an animation: protocol 3)
  onHex((line) => { if (line.startsWith('pack ')) boardOk = true; const m = /^hello (\d+)/.exec(line); if (m) boardSeek = +m[1] >= 3; });
  const askBoard = () => {
    if (!isConnected()) return;
    boardOk = null;
    send('hello');
    send('pack info');
    setTimeout(() => { if (boardOk === null) { boardOk = false; sync.push(new Uint8Array(0), false); statusEl.textContent = 'update Hex\'s firmware to send animations'; statusEl.dataset.state = 'error'; } else push(); }, 1500);
  };
  onLink((on) => { if (on) { sync.forget(); askBoard(); } else sync.push(new Uint8Array(0), false); });

  let pushTimer = 0;
  function push() {
    clearTimeout(pushTimer);
    pushTimer = setTimeout(() => {
      const bytes = model.pack();
      H.customLoad(bytes);
      if (boardOk !== false) Promise.resolve(sync.push(bytes, isConnected())).then(() => { if (shown && !playing && seekShown) liveHold(); }); // (he's paused on the new version)
    }, 450);
  }
  model.on(() => {
    // (undo past the first change to one of his animations: back to his own, still open)
    const redo = sel.kind === 'clip' && sel.story != null ? model.redoOf(sel.story) : null;
    if (redo && redo.id !== sel.id) { transient = null; sel.id = redo.id; sel.key = redo.keys.find((k) => Math.abs(k.t - playhead) < 0.026)?.id ?? null; tsel.clear(); } // (redo: his edited one again)
    if (sel.kind === 'clip' && !currentClip()) {
      if (sel.story != null) { transient = model.storyClip(sel.story); sel.id = transient.id; sel.key = transient.keys.find((k) => Math.abs(k.t - playhead) < 0.026)?.id ?? null; }
      else Object.assign(sel, { kind: 'welcome', id: null, key: null, event: null });
      tsel.clear();
    }
    push(); render();
  });

  // ---- what's open
  const sel = { kind: 'welcome', id: null, key: null, event: null, story: null };
  let transient = null; // one of his animations, opened but not changed yet
  let playhead = 0, playing = false, playStart = 0;
  let linked = true, whichEye = 1; // editing both eyes, or one (0 his left on screen, 1 right)

  const currentClip = () => (sel.kind === 'clip' ? model.clip(sel.id) || (transient && transient.id === sel.id ? transient : null) : null);
  function commit(why) { // a change: an opened animation of his becomes the owner's redo of it
    if (transient && sel.kind === 'clip' && sel.id === transient.id) { P().clips.push(transient); transient = null; }
    model.changed(why);
  }

  // the pose being edited: a key's, a library pose's, or one of his faces
  function editedPose() {
    if (sel.kind === 'clip') { // the selected pose card's, or (no card at the playhead) how he is there, which a change turns into a card
      const c = currentClip(); if (!c) return null;
      const k = keyHere(c);
      return k ? k.v : (sel.event || sel.seg ? null : poseAt(c.keys, playhead));
    }
    if (sel.kind === 'pose') { const p = P().poses.find((x) => x.id === sel.id); return p ? p.v : null; }
    if (sel.kind === 'face') return (P().faces[sel.id] || {}).v || H.facePose(+sel.id);
    return null;
  }
  function setPoseValue(ch, v, eye = null) {
    let pose = editedPose();
    if (!pose) return;
    if (sel.kind === 'face' && !P().faces[sel.id]) { P().faces[sel.id] = { v: copy(pose), onlyMine: false }; pose = P().faces[sel.id].v; }
    if (sel.kind === 'clip' && transient && sel.id === transient.id) { commitSilently(); pose = editedPose(); }
    if (sel.kind === 'clip') pose = ensureKey();
    const c = CHANNELS[ch];
    v = clamp(v, c.min, c.max);
    if (eye == null ? linked : false) pose[0][ch] = pose[1][ch] = v;
    else pose[eye ?? whichEye][ch] = v;
  }
  // the pose card being changed: the one picked, or else the one under the playhead
  function keyHere(c) {
    if (!c) return null;
    return c.keys.find((x) => x.id === sel.key) || (sel.event || sel.seg ? null : c.keys.find((x) => Math.abs(x.t - playhead) < 0.026)) || null;
  }
  function commitSilently() { if (transient) { P().clips.push(transient); transient = null; } }
  // auto-key: changing him where there's no pose card yet puts one there (at the playhead), as he is there
  function ensureKey() {
    if (transient) commitSilently();
    const c = currentClip();
    let k = keyHere(c);
    if (!k) {
      {
        k = { id: newId('k'), t: +playhead.toFixed(2), v: poseAt(c.keys, playhead) || H.facePose(0), ease: EASE.BEZIER, h: EASES[0].h.slice(), name: 'Pose' };
        c.keys.push(k);
        queueMicrotask(() => renderTimeline());
      }
      sel.key = k.id; sel.seg = false; sel.event = null;
    }
    return k.v;
  }
  // after scrubbing: the card under the playhead (if any) is the one being changed
  function selectAtPlayhead() {
    const c = currentClip();
    if (!c) return;
    const k = c.keys.find((x) => Math.abs(x.t - playhead) < 0.026);
    sel.key = k ? k.id : null; sel.seg = false; sel.event = null;
  }

  // ---- layout
  const lib = h('aside', { class: 'a-lib' });
  const stage = h('div', { class: 'a-stage' });
  const overlay = svg('svg', { class: 'a-handles', viewBox: '0 0 1000 1000' });
  const faceWrap = h('div', { class: 'a-facewrap' }, canvas, overlay);
  const bar = h('div', { class: 'a-bar' });
  const board = h('div', { class: 'a-board' });
  const timeline = h('div', { class: 'a-timeline' });
  const work = h('div', { class: 'a-work' }, bar, h('div', { class: 'a-center' }, stage, board), timeline);
  const insp = h('aside', { class: 'a-insp' });
  stage.append(faceWrap);
  root.replaceChildren(lib, work, insp);
  // (every slider in the studio shows its filled part, the ones built without a --fill of their own too)
  const fillOf = (r) => { const lo = +r.min || 0, hi = r.max === '' ? 100 : +r.max; r.style.setProperty('--fill', `${hi > lo ? ((+r.value - lo) / (hi - lo)) * 100 : 0}%`); };
  root.addEventListener('input', (e) => { if (e.target.type === 'range') fillOf(e.target); });
  let fillQueued = false;
  new MutationObserver(() => {
    if (fillQueued) return; fillQueued = true;
    requestAnimationFrame(() => { fillQueued = false; root.querySelectorAll('input[type="range"]').forEach(fillOf); });
  }).observe(root, { childList: true, subtree: true });
  statusEl = h('span', { class: 'a-status', 'data-state': 'offline' }, 'kept here · plug Hex in to send');

  // ---- the library
  // the library: tabs (animations, poses, reactions, idles), a search, his animations in groups that fold
  let libTab = localStorage.getItem('hex-animate-tab') || 'anims', libQuery = '', libEdited = false;
  const libOpen = new Set(JSON.parse(localStorage.getItem('hex-animate-groups') || '[]'));
  const libSearch = h('input', { class: 'a-search', type: 'search', placeholder: 'Search', spellcheck: 'false' });
  libSearch.addEventListener('input', () => { libQuery = libSearch.value.trim().toLowerCase(); renderLib(); });
  libSearch.addEventListener('keydown', (e) => { if (e.key === 'Escape') { libSearch.value = ''; libQuery = ''; renderLib(); libSearch.blur(); } e.stopPropagation(); });
  function renderLib() {
    if (sel.kind === 'rules' || sel.kind === 'idles') libTab = sel.kind;
    else if (libTab === 'rules' || libTab === 'idles') libTab = sel.kind === 'pose' || sel.kind === 'face' ? 'poses' : 'anims';
    const match = (name) => !libQuery || name.toLowerCase().includes(libQuery);
    const item = (label, on, active, extra) => h('button', { class: 'a-item', 'aria-current': active ? 'true' : null, onclick: on, title: label }, h('span', {}, label), extra);
    const head = (title, add, addTitle) => h('h4', {}, title, add ? h('button', { class: 'a-add', title: addTitle || 'New', onclick: add }, '+') : null);
    const tabs = h('div', { class: 'a-libtabs', role: 'tablist' }, ...[['anims', 'Animations'], ['poses', 'Poses'], ['rules', 'Reactions'], ['idles', 'Idles']].map(([id, name]) =>
      h('button', { role: 'tab', 'aria-selected': String(libTab === id), onclick: () => {
        libTab = id; localStorage.setItem('hex-animate-tab', id);
        if (id === 'rules' || id === 'idles') open(id); else if (sel.kind === 'rules' || sel.kind === 'idles') open('welcome'); else renderLib();
      } }, name, id === 'rules' && P().rules.length ? h('small', {}, String(P().rules.length)) : id === 'idles' && P().idles.length ? h('small', {}, String(P().idles.length)) : null)));
    const body = h('div', { class: 'a-libbody' });
    if (libTab === 'anims') {
      const mine = P().clips.filter((c) => c.story == null && match(c.name));
      body.append(h('section', {}, head('Yours', newClip, 'New animation'),
        ...(mine.length ? mine.map((c) => item(c.name, () => open('clip', c.id, c.keys[0]?.id), sel.kind === 'clip' && sel.id === c.id))
          : [h('p', { class: 'a-empty' }, libQuery ? 'None match' : 'None yet: press + to make one')])));
      const groups = {};
      for (const st of model.stories) if (match(st.name) && (!libEdited || model.redoOf(st.id))) (groups[st.group] ||= []).push(st);
      const edits = model.stories.filter((st) => model.redoOf(st.id)).length;
      body.append(h('div', { class: 'a-libhis' }, h('h4', {}, 'His'),
        h('button', { class: 'a-chip', 'aria-pressed': String(libEdited), title: 'Only the ones you\'ve changed', onclick: () => { libEdited = !libEdited; renderLib(); } }, `edited${edits ? ` ${edits}` : ''}`)));
      const entries = Object.entries(groups);
      if (!entries.length) body.append(h('p', { class: 'a-empty' }, libEdited ? 'None changed yet' : 'None match'));
      for (const [g, list] of entries) {
        const has = list.some((st) => isOpenStory(st.id));
        const det = h('details', { class: 'a-fold', open: libQuery || libEdited || has || libOpen.has(g) ? true : null },
          h('summary', {}, h('span', {}, g), h('small', {}, String(list.length))),
          ...list.map((st) => item(st.name, () => openStory(st.id), isOpenStory(st.id), model.redoOf(st.id) ? h('i', { class: 'a-edited' }, 'edited') : null)));
        det.addEventListener('toggle', () => {
          if (libQuery || libEdited) return;
          det.open ? libOpen.add(g) : libOpen.delete(g);
          localStorage.setItem('hex-animate-groups', JSON.stringify([...libOpen]));
        });
        body.append(det);
      }
    } else if (libTab === 'poses') {
      const mine = P().poses.filter((p) => match(p.name));
      body.append(h('section', {}, head('Yours', newPose, 'New pose'),
        ...(mine.length ? mine.map((p) => item(p.name, () => open('pose', p.id), sel.kind === 'pose' && sel.id === p.id))
          : [h('p', { class: 'a-empty' }, libQuery ? 'None match' : 'None yet: press + to make one')])));
      body.append(h('section', {}, head('His faces'), ...FACES.map((name, i) => [name, i]).filter(([name]) => match(name)).map(([name, i]) =>
        item(name, () => open('face', String(i)), sel.kind === 'face' && sel.id === String(i), P().faces[i] ? h('i', { class: 'a-edited' }, 'edited') : null))));
    } else {
      body.append(h('p', { class: 'a-empty a-libnote' }, libTab === 'rules'
        ? 'What he does when something happens: a poke, a shake, music, a time of day… Set them up on the right.'
        : 'What he gets up to when nothing\'s going on: switch his own idles on or off, or add yours.'));
    }
    const keep = libTab === 'anims' || libTab === 'poses';
    lib.replaceChildren(tabs, keep ? libSearch : '', body,
      h('div', { class: 'a-files' },
        h('button', { class: 'pill pill-line', onclick: exportFile, title: 'Save all of it to a file, to keep or share' }, 'export'),
        h('button', { class: 'pill pill-line', onclick: importFile, title: 'Load a .hexpack file' }, 'import')));
    requestAnimationFrame(() => lib.querySelector('.a-item[aria-current="true"]')?.scrollIntoView({ block: 'nearest' }));
  }
  function isOpenStory(id) {
    if (sel.kind !== 'clip') return false;
    const redo = model.redoOf(id);
    return (redo && sel.id === redo.id) || (transient && sel.id === transient.id && transient.story === id);
  }
  function newClip() {
    const c = { id: newId('c'), name: `Animation ${P().clips.filter((x) => x.story == null).length + 1}`, length: 1.5, loop: false, soft: false,
      keys: [
        { id: newId('k'), t: 0, v: H.facePose(0), ease: EASE.BEZIER, h: EASES[0].h.slice(), name: 'Neutral' },
        { id: newId('k'), t: 0.6, v: H.facePose(5), ease: EASE.BEZIER, h: EASES[0].h.slice(), name: 'Surprised' },
        { id: newId('k'), t: 1.5, v: H.facePose(0), ease: EASE.BEZIER, h: EASES[0].h.slice(), name: 'Neutral' },
      ], events: [] };
    P().clips.push(c);
    open('clip', c.id, c.keys[1].id);
    model.changed('new');
  }
  function newPose() {
    const p = { id: newId('p'), name: `Pose ${P().poses.length + 1}`, v: H.facePose(0) };
    P().poses.push(p);
    open('pose', p.id);
    model.changed('new');
  }
  function openStory(id) {
    const redo = model.redoOf(id);
    if (redo) return open('clip', redo.id, redo.keys[0]?.id);
    transient = model.storyClip(id);
    open('clip', transient.id, transient.keys[0]?.id);
  }
  function open(kind, id = null, key = null) {
    stop();
    if (!(kind === 'clip' && transient && id === transient.id)) transient = kind === 'clip' && transient && id === transient.id ? transient : null;
    Object.assign(sel, { kind, id, key, event: null });
    sel.story = kind === 'clip' ? (currentClip()?.story ?? null) : null;
    tsel.clear();
    playhead = 0;
    if (kind === 'clip') { const c = currentClip(); const k = c && c.keys.find((x) => x.id === key); if (k) playhead = k.t; }
    render();
  }

  // ---- the bar over him
  function renderBar() {
    const c = currentClip();
    const title = sel.kind === 'clip' && c ? h('input', { class: 'a-title', value: c.name, maxlength: 23, onchange: (e) => { c.name = e.target.value || c.name; commit('rename'); } })
      : sel.kind === 'pose' ? h('input', { class: 'a-title', value: P().poses.find((p) => p.id === sel.id)?.name || '', maxlength: 23, onchange: (e) => { const p = P().poses.find((x) => x.id === sel.id); if (p) { p.name = e.target.value || p.name; model.changed('rename'); } } })
      : h('p', { class: 'a-title-text' }, { face: `${FACES[+sel.id]} face`, rules: 'Reactions', idles: 'Idles', welcome: 'Animate' }[sel.kind] || '');
    const story = c && c.story != null ? model.stories.find((s) => s.id === c.story) : null;
    bar.replaceChildren(...[
      title,
      story ? h('span', { class: 'a-tag' }, transient ? 'his own · change anything to make it yours' : 'your version of his') : null,
      h('span', { class: 'a-spacer' }),
      h('button', { class: 'a-icon', title: 'Undo (⌘Z)', disabled: !model.canUndo(), onclick: () => model.undo() }, '↶'),
      h('button', { class: 'a-icon', title: 'Redo (⇧⌘Z)', disabled: !model.canRedo(), onclick: () => model.redo() }, '↷'),
      statusEl,
    ].filter(Boolean));
  }

  // ---- him, with handles: find his eyes in the picture (eye and pupil colours), put handles on them
  let eyes = null; // [{x, y, w, h, px, py}] for screen-left and screen-right, in 0..1000
  function findEyes() {
    const vals = lookValues(), ec = vals['eye.color'] ?? 0x9cf2d2, pc = vals['pupil.color'] ?? 0x1f6f5a;
    const S = H.N, img = ctx.getImageData(0, 0, S, S).data, near = (i, c) => Math.abs(img[i] - (c >> 16 & 255)) + Math.abs(img[i + 1] - (c >> 8 & 255)) + Math.abs(img[i + 2] - (c & 255)) < 60;
    const out = [0, 1].map(() => ({ x0: 1e9, y0: 1e9, x1: -1, y1: -1, px: 0, py: 0, pn: 0 }));
    for (let y = 0; y < S; y += 3) for (let x = 0; x < S; x += 3) {
      const i = (y * S + x) * 4, e = out[x < S / 2 ? 0 : 1];
      const isEye = near(i, ec), isPupil = near(i, pc);
      if (isEye || isPupil) { e.x0 = Math.min(e.x0, x); e.y0 = Math.min(e.y0, y); e.x1 = Math.max(e.x1, x); e.y1 = Math.max(e.y1, y); }
      if (isPupil) { e.px += x; e.py += y; e.pn++; }
    }
    const k = 1000 / S;
    const prev = eyes;
    eyes = out.map((e, i) => e.x1 < 0 ? { x: (i ? 650 : 350), y: 500, w: 160, h: 200, px: (i ? 650 : 350), py: 500 } : {
      x: (e.x0 + e.x1) / 2 * k, y: (e.y0 + e.y1) / 2 * k, w: Math.max(30, (e.x1 - e.x0) * k), h: Math.max(20, (e.y1 - e.y0) * k),
      px: e.pn ? e.px / e.pn * k : (e.x0 + e.x1) / 2 * k, py: e.pn ? e.py / e.pn * k : (e.y0 + e.y1) / 2 * k,
    });
    // (mid-blink his eyes are slits: keep where they were)
    if (prev && !blinkOk && eyes.every((E, i) => E.h < prev[i].h * 0.6)) { eyes = prev; return false; }
    return true;
  }
  // where a look action points, as a target over him: drag it (the ring is as far as he can look)
  function lookTarget(e) {
    const R = 380, C = 500;
    const ring = svg('circle', { cx: C, cy: C, r: R, class: 'a-look-ring' });
    const cross = svg('g', { class: 'a-look-cross' });
    cross.append(svg('line', { x1: C - 18, y1: C, x2: C + 18, y2: C }), svg('line', { x1: C, y1: C - 18, x2: C, y2: C + 18 }));
    const line = svg('line', { x1: C, y1: C, x2: C + e.a * R, y2: C - e.b * R, class: 'a-look-line' });
    const dot = svg('g', { class: 'a-look-dot', transform: `translate(${C + e.a * R} ${C - e.b * R})` });
    dot.append(svg('circle', { r: 34, class: 'a-hit' }), svg('circle', { r: 20 }), svg('circle', { r: 6, class: 'a-look-mid' }));
    const tip = svg('title'); tip.textContent = 'Where he looks: drag it'; dot.append(tip);
    const place = (ev) => {
      const r = overlay.getBoundingClientRect(), k = 1000 / r.width;
      setLook(e, ((ev.clientX - r.left) * k - C) / R, -((ev.clientY - r.top) * k - C) / R);
      dot.setAttribute('transform', `translate(${C + e.a * R} ${C - e.b * R})`);
      line.setAttribute('x2', C + e.a * R); line.setAttribute('y2', C - e.b * R);
      liveHold(); renderInsp(true);
    };
    const start = (ev) => {
      ev.preventDefault(); ev.stopPropagation();
      drag = { look: true };
      capture(overlay, ev.pointerId);
      place(ev);
      overlay.onpointermove = place;
      overlay.onpointerup = overlay.onpointercancel = () => { overlay.onpointermove = overlay.onpointerup = overlay.onpointercancel = null; drag = null; commit('look'); };
    };
    dot.addEventListener('pointerdown', start);
    ring.addEventListener('pointerdown', start); // (or just press where he should look)
    overlay.append(ring, cross, line, dot);
  }
  let blinkOk = true, measuredAt = 0;
  let drag = null;
  function renderHandles() {
    overlay.replaceChildren();
    const pose = editedPose();
    const look = !playing && lookAction();
    if (look) return lookTarget(look);
    if (!pose || !eyes || playing || (sel.kind === 'clip' && sel.seg)) return;
    const add = (el, title) => { if (title) { const t = svg('title'); t.textContent = title; el.append(t); } overlay.append(el); return el; };
    const handle = (x, y, cls, title, onDrag, r = 15) => {
      const g = add(svg('g', { class: `a-h ${cls}`, transform: `translate(${x} ${y})` }), title);
      g.append(svg('circle', { r: r + 10, class: 'a-hit' }), svg('circle', { r, class: 'a-dot' }));
      g.addEventListener('pointerdown', (e) => {
        e.preventDefault(); e.stopPropagation();
        const r0 = overlay.getBoundingClientRect(), start = [e.clientX, e.clientY], before = copy(editedPose());
        drag = { onDrag, before, start, scale: 1000 / r0.width };
        capture(g, e.pointerId);
        const move = (ev) => {
          const dx = (ev.clientX - start[0]) * drag.scale, dy = (ev.clientY - start[1]) * drag.scale;
          drag.onDrag(dx, dy, drag.before, ev);
          liveHold();
          renderInsp(true);
        };
        const up = () => { g.removeEventListener('pointermove', move); drag = null; commit('pose'); requestAnimationFrame(() => { findEyes(); renderHandles(); }); };
        g.addEventListener('pointermove', move);
        g.addEventListener('pointerup', up, { once: true });
        g.addEventListener('pointercancel', up, { once: true });
      });
      return g;
    };
    const eyesToEdit = linked ? [0, 1] : [whichEye];
    for (const e of [0, 1]) {
      const E = eyes[e], out = e === 1 ? 1 : -1, faded = !eyesToEdit.includes(e);
      const g = add(svg('g', { class: faded ? 'a-faded' : '' }));
      g.append(svg('rect', { x: E.x - E.w / 2, y: E.y - E.h / 2, width: E.w, height: E.h, rx: 18, class: 'a-box' }));
      if (faded) {
        g.addEventListener('click', () => { whichEye = e; render(); });
        continue;
      }
      const eyeArg = linked ? null : e;
      handle(E.x, E.y - E.h / 2, 'lid', 'Top lid: drag down to close, sideways to slant', (dx, dy, b) => {
        setPoseValue(CH.LID_T, b[e][CH.LID_T] + dy / (E.h * 0.9), eyeArg);
        setPoseValue(CH.LID_T_ANG, b[e][CH.LID_T_ANG] + (dx * -out) / (E.w * 0.8), eyeArg);
      });
      handle(E.x, E.y + E.h / 2, 'lid', 'Bottom lid: drag up to smile, sideways to slant', (dx, dy, b) => {
        setPoseValue(CH.LID_B, b[e][CH.LID_B] - dy / (E.h * 0.9), eyeArg);
        setPoseValue(CH.LID_B_ANG, b[e][CH.LID_B_ANG] + (dx * -out) / (E.w * 0.8), eyeArg);
      });
      handle(E.x + out * E.w / 2, E.y + E.h / 2, 'size', 'Size: drag out to grow, in to shrink (shift: only wider or taller)', (dx, dy, b, ev) => {
        const sx = b[e][CH.SCALE_X] * (1 + (dx * out) / (E.w / 2)), sy = b[e][CH.SCALE_Y] * (1 + dy / (E.h / 2));
        if (!ev.shiftKey || Math.abs(dx) > Math.abs(dy)) setPoseValue(CH.SCALE_X, sx, eyeArg);
        if (!ev.shiftKey || Math.abs(dy) >= Math.abs(dx)) setPoseValue(CH.SCALE_Y, sy, eyeArg);
      }, 12);
      const ry = E.y - E.h / 2 - 60;
      g.append(svg('line', { x1: E.x, y1: E.y - E.h / 2, x2: E.x, y2: ry, class: 'a-stem' }));
      handle(E.x, ry, 'tilt', 'Tilt: drag around', (dx, dy, b) => {
        const ang = Math.atan2(dx, E.h / 2 + 60 - dy) * 180 / Math.PI;
        setPoseValue(CH.TILT, b[e][CH.TILT] + ang * out, eyeArg);
      }, 11);
      handle(E.px, E.py, 'pupil', 'Pupil: drag to look (⌥-drag up/down or scroll: its size)', (dx, dy, b, ev) => {
        if (ev.altKey) return setPoseValue(CH.PUPIL_SZ, b[e][CH.PUPIL_SZ] * Math.exp(-dy / 160), linked ? null : e);
        setPoseValue(CH.LOOK_X, b[e][CH.LOOK_X] + dx / (E.w * 0.6), linked ? null : e);
        setPoseValue(CH.LOOK_Y, b[e][CH.LOOK_Y] - dy / (E.h * 0.6), linked ? null : e);
      }, 13).addEventListener('wheel', (ev) => {
        ev.preventDefault();
        const p = editedPose();
        setPoseValue(CH.PUPIL_SZ, p[e][CH.PUPIL_SZ] * (ev.deltaY < 0 ? 1.06 : 0.94), linked ? null : e);
        liveHold(); renderInsp(true); clearTimeout(wheelT); wheelT = setTimeout(() => commit('pose'), 400);
      });
    }
    // the head: middle of the face (shift: roll)
    handle(500, 860, 'head', 'Head: drag to turn and nod (shift: roll)', (dx, dy, b, ev) => {
      if (ev.shiftKey) setPoseValue(CH.ROLL, b[1][CH.ROLL] - dx / 8, null);
      else { setPoseValue(CH.HEAD_X, b[1][CH.HEAD_X] + dx / 300, null); setPoseValue(CH.HEAD_Y, b[1][CH.HEAD_Y] - dy / 300, null); }
    }, 14);
  }
  let wheelT = 0;

  // ---- holding the pose still (here and on him) while it's worked on
  let lastBoardHold = 0, holdT = 0;
  // a "Look at" or "Pupils to" action picked: he looks where it points while it's being placed
  const lookAction = () => {
    const c = sel.kind === 'clip' ? currentClip() : null, e = c && c.events.find((x) => x.id === sel.event);
    return e && (e.act === 7 || e.act === 8) ? e : null;
  };
  function setLook(e, x, y) {
    const l = Math.hypot(x, y);
    if (l > 1) { x /= l; y /= l; }
    if (transient) commitSilently();
    e.a = +x.toFixed(2); e.b = +y.toFixed(2);
  }
  // paused where one of his actions is happening (a look, a blink, a bounce...): he's shown just as playing shows
  // him there, by playing it quietly up to there and stopping time (pet_custom_seek), here and on the board
  const actionsAt = (c, t) => c.events.some((e) => e.t <= t + 1e-3 && t <= e.t + actionSpan(e) + 1.5);
  let seekShown = false, lastBoardSeek = '';
  function liveSeek(c) {
    const extra = transient && transient === c ? c : null;
    const bytes = model.pack(extra);
    const idx = clipIndex(c), at = +Math.min(playhead, c.length).toFixed(3);
    H.customLoad(bytes);
    H.customSeek(idx, at);
    seekShown = true;
    if (!isConnected() || boardOk === false) return;
    const go = async () => {
      lastBoardHold = performance.now();
      if (!boardSeek) return sync.hold(poseAt(c.keys, at)); // (older firmware: just the pose)
      if (extra) await sync.push(bytes, true); // (one of his, unchanged: it goes over just to be shown)
      const line = `seek ${idx} ${at}`;
      if (line !== lastBoardSeek || extra) { lastBoardSeek = line; send(line); }
    };
    clearTimeout(holdT);
    if (performance.now() - lastBoardHold > 80) go(); else holdT = setTimeout(go, 90);
  }
  function liveHold() {
    const sc = sel.kind === 'clip' && !playing ? currentClip() : null;
    if (sc && (actionsAt(sc, playhead) || cutCapped(sc.keys, playhead))) { liveSeek(sc); return 'seek'; }
    if (seekShown) { seekShown = false; lastBoardSeek = ''; }
    let pose = playing ? null : (sel.kind === 'clip' ? poseAt(currentClip()?.keys || [], playhead) : editedPose());
    const look = !playing && lookAction();
    if (pose && look) for (const ev of pose) { ev[CH.LOOK_X] = look.a; ev[CH.LOOK_Y] = look.b; }
    H.hold(pose);
    if (!isConnected() || boardOk === false) return;
    const now = performance.now();
    clearTimeout(holdT);
    if (now - lastBoardHold > 80) { lastBoardHold = now; sync.hold(pose); }
    else holdT = setTimeout(() => { lastBoardHold = performance.now(); sync.hold(pose); }, 90);
  }
  function letGo() { seekShown = false; lastBoardSeek = ''; H.hold(null); if (isConnected() && boardOk !== false) sync.hold(null); }

  // ---- the timeline
  const thumbs = new Map();
  function thumb(v) {
    const key = JSON.stringify(v.map((e) => e.map((x) => +x.toFixed(3))));
    if (thumbs.has(key)) return thumbs.get(key);
    mini.hold(v);
    for (let i = 0; i < 40; i++) mini.tick(1 / 30);
    const c = h('canvas'); c.width = c.height = mini.N;
    mini.draw(c.getContext('2d'));
    const url = c.toDataURL();
    thumbs.set(key, url);
    if (thumbs.size > 200) thumbs.delete(thumbs.keys().next().value);
    return url;
  }
  // how long an action lasts on the timeline (the ones that take time), for its bar
  function actionSpan(e) {
    const A = ACTION[e.act];
    if (!A) return 0;
    for (const key of ['a', 'b', 'c']) { const spec = A[key]; if (spec && /seconds|glide/.test(spec[0])) return Math.max(0, +e[key] || 0); }
    return 0;
  }

  // ---- the timeline: a ruler, a row of pose cards (curves between), lanes of actions. Zooms (⌘-scroll, pinch,
  // the buttons), snaps to the other things on it (shift: free), selects several (shift-click, shift-drag a box),
  // right-click menus, and keys (arrows nudge, , . jump between poses, ⌘C ⌘V ⌘D, delete).
  const GUT = 120; // the label column
  let pps = null; // zoom: pixels a second (null: fit it all in)
  let tlGeom = null; // {pps, L} as drawn
  const tsel = new Set(); // what's picked on the timeline (ids of pose cards and actions)
  let clipboard = null; // {pose} or {items}
  const tx = (t) => GUT + t * tlGeom.pps;
  const xt = (x) => (x - GUT) / tlGeom.pps;
  const scroller = h('div', { class: 'a-tl-scroll' });
  const resizer = h('div', { class: 'a-tl-resize', title: 'Drag to make the timeline taller or shorter' });
  let tlHeight = +(localStorage.getItem('hex-animate-tl') || 300);
  timeline.style.setProperty('--tl-h', `${tlHeight}px`);
  resizer.addEventListener('pointerdown', (ev) => {
    ev.preventDefault();
    const y0 = ev.clientY, h0 = tlHeight, max = Math.max(200, root.clientHeight - 260);
    capture(resizer, ev.pointerId);
    resizer.onpointermove = (e2) => { tlHeight = clamp(h0 - (e2.clientY - y0), 150, max); timeline.style.setProperty('--tl-h', `${tlHeight}px`); };
    resizer.onpointerup = () => { resizer.onpointermove = resizer.onpointerup = null; localStorage.setItem('hex-animate-tl', String(Math.round(tlHeight))); requestAnimationFrame(() => { findEyes(); renderHandles(); }); };
  });
  const sx = (ev) => ev.clientX - scroller.getBoundingClientRect().left + scroller.scrollLeft; // a pointer's x on the tracks
  function fitPps(c) { return Math.max(20, (scroller.clientWidth || 800) - GUT - 36) / Math.max(0.2, c.length); }
  function setZoom(next, aroundX = null) {
    const c = currentClip();
    if (!c || !tlGeom) return;
    const keepT = aroundX == null ? playhead : xt(aroundX + scroller.scrollLeft);
    const off = aroundX == null ? tx(playhead) - scroller.scrollLeft : aroundX;
    pps = next == null ? null : clamp(next, 20, 2400);
    renderTimeline();
    scroller.scrollLeft = Math.max(0, tx(keepT) - off);
  }
  scroller.addEventListener('wheel', (ev) => { // ⌘/ctrl-scroll or a pinch: zoom, around the pointer
    if (!(ev.ctrlKey || ev.metaKey) || !tlGeom) return;
    ev.preventDefault();
    setZoom(tlGeom.pps * Math.exp(-ev.deltaY * 0.01), ev.clientX - scroller.getBoundingClientRect().left);
  }, { passive: false });
  // where an item lands: on another item, the playhead or an end if it's close (a guide line shows it), else on
  // the 0.05 s grid; shift: just where it is
  function snapT(t, ev, moving) {
    if (ev && ev.shiftKey) { showGuide(null); return Math.max(0, t); }
    const c = currentClip(), near = 9 / tlGeom.pps;
    let best = null;
    const consider = (u) => { if (Math.abs(u - t) < near && (best == null || Math.abs(u - t) < Math.abs(best - t))) best = u; };
    for (const k of c.keys) if (!moving.has(k.id)) consider(k.t);
    for (const e of c.events) if (!moving.has(e.id)) consider(e.t);
    consider(0); consider(c.length);
    if (!playing) consider(playhead);
    showGuide(best);
    return Math.max(0, best != null ? best : Math.round(t / 0.05) * 0.05);
  }
  function showGuide(t) {
    const g = scroller.querySelector('.a-guide');
    if (!g) return;
    g.hidden = t == null;
    if (t != null) g.style.left = `${tx(t)}px`;
  }
  const picked = (id) => tsel.has(id);
  function pick(id, kind, ev) { // a click on a card or an action: just it, or (shift/⌘) added to what's picked
    if (ev && (ev.shiftKey || ev.metaKey || ev.ctrlKey)) { tsel.has(id) ? tsel.delete(id) : tsel.add(id); }
    else { tsel.clear(); tsel.add(id); }
    if (kind === 'key') { sel.key = id; sel.event = null; } else { sel.event = id; sel.key = null; }
    sel.seg = false;
  }
  function pickedItems(c) { return { keys: c.keys.filter((k) => tsel.has(k.id)), events: c.events.filter((e) => tsel.has(e.id)) }; }

  function renderTimeline() {
    const c = currentClip();
    timeline.hidden = !c;
    if (!c) return;
    const L = c.length;
    for (const id of [...tsel]) if (!c.keys.some((k) => k.id === id) && !c.events.some((e) => e.id === id)) tsel.delete(id);
    if (!scroller.isConnected) timeline.replaceChildren(resizer, h('div'), scroller);
    tlGeom = { pps: pps ?? fitPps(c), L };
    const px = tx, P_ = tlGeom.pps;
    const width = px(Math.max(L, 0.2)) + 160;
    // the ruler and grid: a tick every so often (wider apart the further out it's zoomed)
    const step = [0.05, 0.1, 0.25, 0.5, 1, 2, 5, 10].find((s2) => s2 * P_ >= 64) || 10;
    const ruler = h('div', { class: 'a-ruler', title: 'Click or drag to move through it' });
    const grid = h('div', { class: 'a-grid' });
    for (let t = 0; t <= L + 1e-6; t += step) {
      const tt = +t.toFixed(3);
      ruler.append(h('span', { style: `left:${px(tt)}px` }, `${+tt.toFixed(2)}s`));
      grid.append(h('i', { style: `left:${px(tt)}px` }));
    }
    const past = h('div', { class: 'a-past', style: `left:${px(L)}px` }); // (after the end: shaded)

    // pose cards, and between each two a curve (click: change it)
    const keysRow = h('div', { class: 'a-row a-row-keys', title: 'Double-click to add a pose here · right-click for more' }, h('label', {}, 'Poses'));
    const sorted = c.keys.slice().sort((a2, b2) => a2.t - b2.t);
    sorted.forEach((k, i) => {
      const next = sorted[i + 1];
      if (next) {
        const gap = px(next.t) - px(k.t) - 60;
        const preset = EASES.find((e) => e.ease === k.ease && (k.ease !== EASE.BEZIER || e.h.every((x, j) => Math.abs(x - k.h[j]) < 1e-3)));
        if (gap > 14) {
          const icon = svg('svg', { viewBox: '0 0 30 16', class: 'a-seg-curve' });
          let d = '';
          for (let j = 0; j <= 20; j++) { const u = j / 20; d += `${j ? 'L' : 'M'}${1 + u * 28},${14 - easeAt(k.ease, k.h, u) * 12}`; }
          icon.append(svg('path', { d }));
          const seg = h('button', {
            class: 'a-seg', 'aria-current': sel.key === k.id && sel.seg ? 'true' : null, style: `left:${px(k.t) + 30}px;width:${gap}px`,
            title: `${preset ? preset.name : 'Custom'} curve to the next pose · click to change it`,
            onclick: () => { sel.key = k.id; sel.seg = true; sel.event = null; tsel.clear(); render(); },
          }, icon, gap > 90 ? h('span', {}, preset ? preset.name : 'Custom') : null);
          keysRow.append(seg);
        }
      }
      const isCur = keyHere(c) === k && !sel.seg;
      const card = h('div', {
        class: 'a-key', 'aria-current': isCur ? 'true' : null, 'aria-selected': picked(k.id) && tsel.size > 1 ? 'true' : null, style: `left:${px(k.t)}px`,
        title: `${k.name || 'Pose'} at ${fmtT(k.t)} · drag to move (alt: copy, shift: free) · right-click for more`,
      }, h('img', { src: thumb(k.v), alt: '' }), h('small', {}, fmtT(k.t)),
        c.keys.length > 1 ? xButton(() => deleteItems(c, new Set([k.id]))) : null);
      card.addEventListener('contextmenu', (ev) => { ev.preventDefault(); if (!picked(k.id)) pick(k.id, 'key'); itemMenu(ev, c); });
      itemDrag(card, k, 'key', c);
      keysRow.append(card);
    });
    keysRow.addEventListener('dblclick', (ev) => {
      if (ev.target !== keysRow) return;
      playhead = +snapT(xt(sx(ev)), ev, new Set()).toFixed(2);
      showGuide(null);
      addKey();
    });

    // actions: in lanes, so ones close together sit one above the other instead of on top of each other
    const evs = c.events.slice().sort((a2, b2) => a2.t - b2.t);
    const laneEnd = [];
    const placed = evs.map((e) => {
      const x = px(e.t), w = Math.max(100, px(e.t + actionSpan(e)) - x);
      let lane = laneEnd.findIndex((end2) => end2 <= x - 4);
      if (lane < 0) lane = laneEnd.length, laneEnd.push(0);
      laneEnd[lane] = x + w;
      return { e, x, w, lane };
    });
    const lanes = Math.max(1, laneEnd.length);
    const evRow = h('div', { class: 'a-row a-row-ev', style: `height:${lanes * 32 + 16}px`, title: 'Right-click to add an action here' }, h('label', {}, 'Actions'));
    for (const { e, x, w, lane } of placed) {
      const A = ACTION[e.act], span = actionSpan(e);
      const chip = h('div', {
        class: 'a-ev', 'aria-current': sel.event === e.id ? 'true' : null, 'aria-selected': picked(e.id) && tsel.size > 1 ? 'true' : null,
        style: `left:${x}px;top:${8 + lane * 32}px;width:${w}px`,
        title: `${A ? A.name : 'Action'} at ${fmtT(e.t)}${span ? ` for ${fmtT(span)}` : ''} · drag to move (alt: copy, shift: free) · right-click for more`,
      }, span ? h('i', { class: 'a-ev-span', style: `width:${px(e.t + span) - x}px` }) : null, h('b', {}, A ? A.icon : '?'), h('span', {}, A ? A.name : 'Action'),
        xButton(() => deleteItems(c, new Set([e.id]))));
      chip.addEventListener('contextmenu', (ev) => { ev.preventDefault(); if (!picked(e.id)) pick(e.id, 'event'); itemMenu(ev, c); });
      itemDrag(chip, e, 'event', c);
      evRow.append(chip);
    }
    const emptyMenu = (row, kind) => row.addEventListener('contextmenu', (ev) => {
      if (ev.target !== row) return;
      ev.preventDefault();
      const t = +snapT(xt(sx(ev)), ev, new Set()).toFixed(2);
      showGuide(null);
      placeMenu(ev, c, t, kind);
    });
    emptyMenu(keysRow, 'key'); emptyMenu(evRow, 'event');

    const head = h('div', { class: 'a-playhead', style: `left:${px(playhead)}px` }, h('div', { class: 'a-playknob', title: 'Drag to move through it' }));
    const end = h('div', { class: 'a-end', style: `left:${px(L)}px`, title: `Drag to make it longer or shorter (${fmtT(L)})` }, h('span', {}, fmtT(L)));
    dragX(end, {
      move: (x, ev) => {
        if (transient) commitSilently();
        c.length = +clamp(snapT(xt(x), ev, new Set()), 0.2, 60).toFixed(2);
        end.style.left = `${px(c.length)}px`; end.firstChild.textContent = fmtT(c.length); past.style.left = `${px(c.length)}px`; renderPlayLabel();
      },
      done: () => { showGuide(null); commit('length'); },
    });
    const hoverLine = h('div', { class: 'a-hover', hidden: true }, h('span'));
    const guide = h('div', { class: 'a-guide', hidden: true });
    const tracks = h('div', { class: 'a-tracks', style: `width:${width}px` }, grid, past, ruler, keysRow, evRow, guide, hoverLine, head, end);
    // a line where the pointer is, with its time
    tracks.addEventListener('pointermove', (ev) => {
      if (ev.buttons) { hoverLine.hidden = true; return; }
      const t = xt(sx(ev));
      hoverLine.hidden = t < 0;
      hoverLine.style.left = `${px(Math.max(0, t))}px`;
      hoverLine.firstChild.textContent = fmtT(Math.max(0, t));
    });
    tracks.addEventListener('pointerleave', () => { hoverLine.hidden = true; });
    // press on the ruler, the playhead or an empty bit of a row: scrub (with shift on a row: a box to pick with)
    tracks.addEventListener('pointerdown', (ev) => {
      const t0 = ev.target;
      if (ev.button !== 0) return;
      if (!(t0 === tracks || t0 === ruler || t0.parentNode === ruler || t0 === keysRow || t0 === evRow || t0 === grid || t0.closest('.a-playhead'))) return;
      if (ev.detail > 1) return; // (a double-click adds a pose instead)
      ev.preventDefault();
      root.focus({ preventScroll: true });
      if (ev.shiftKey && (t0 === keysRow || t0 === evRow || t0 === tracks || t0 === grid)) return boxPick(ev, c, tracks);
      if (playing) { playing = false; H.customStop(); if (boardOn()) send('stop'); const b2 = timeline.querySelector('.a-play'); if (b2) b2.textContent = '▶'; } // (stopped in place: not redrawn mid-drag)
      if (tsel.size) { tsel.clear(); }
      const go = (e2) => { playhead = +clamp(xt(sx(e2)), 0, L).toFixed(3); movePlayhead(); liveHold(); };
      go(ev);
      capture(tracks, ev.pointerId);
      tracks.onpointermove = go;
      tracks.onpointerup = () => {
        tracks.onpointermove = null;
        const k = c.keys.find((x) => Math.abs(tx(x.t) - tx(playhead)) < 10);
        if (k) playhead = k.t; // (close to a card: onto it)
        selectAtPlayhead(); render();
      };
    });
    const z = (f) => () => setZoom(tlGeom.pps * f);
    const controls = h('div', { class: 'a-tl-controls' },
      h('button', { class: 'a-icon a-play', title: 'Play from the playhead (space): here and on your Hex', onclick: () => (playing ? stop() : play()) }, playing ? '■' : '▶'),
      h('button', { class: `a-icon ${c.loop ? 'a-on' : ''}`, title: 'Loop', onclick: () => { c.loop = !c.loop; commit('loop'); } }, '⟳'),
      h('span', { class: 'a-time mono', id: 'a-time' }, `${fmtT(playhead)} / ${fmtT(L)}`),
      h('button', { class: 'pill pill-line', onclick: addKey, title: 'A pose card at the playhead, as he is there (P)' }, '+ pose'),
      actionMenu(c),
      h('span', { class: 'a-spacer' }),
      h('span', { class: 'a-zoom' },
        h('button', { class: 'a-icon', title: 'Zoom out (−)', onclick: z(1 / 1.5) }, '−'),
        h('button', { class: 'a-icon a-fit', title: 'Fit it all in (0)', 'aria-pressed': String(pps == null), onclick: () => setZoom(null) }, 'fit'),
        h('button', { class: 'a-icon', title: 'Zoom in (+) · or ⌘-scroll / pinch over the timeline', onclick: z(1.5) }, '+')),
      h('button', { class: 'a-icon a-help', title: 'Timeline keys', onclick: (ev) => helpMenu(ev) }, '?'),
      h('span', { class: 'a-on-hex', title: boardOn() ? 'Play runs on him too' : 'Not on your Hex: plug him in (with up-to-date firmware) to play it on him too' }, boardOn() ? '▶ on your Hex too' : 'here only'),
    );
    timeline.children[1].replaceWith(controls);
    scroller.replaceChildren(tracks);
  }
  const xButton = (fn) => {
    const b2 = h('button', { class: 'a-x', title: 'Delete', onclick: (ev) => { ev.stopPropagation(); fn(); } }, '×');
    b2.addEventListener('pointerdown', (ev) => ev.stopPropagation());
    return b2;
  };
  // dragging a card or an action (and whatever else is picked with it)
  function itemDrag(el, item, kind, c) {
    let group = null, start = 0;
    dragX(el, {
      start: (ev) => {
        if (transient) commitSilently();
        const cc = currentClip();
        if (!picked(item.id)) pick(item.id, kind);
        if (ev.altKey) { // (alt: copies stay where they were)
          for (const k of cc.keys.filter((x) => tsel.has(x.id))) cc.keys.push({ ...copy(k), id: newId('k') });
          for (const e of cc.events.filter((x) => tsel.has(x.id))) cc.events.push({ ...copy(e), id: newId('e') });
        }
        group = [...cc.keys, ...cc.events].filter((x) => tsel.has(x.id)).map((x) => ({ x, t0: x.t }));
        start = item.t;
      },
      move: (x, ev) => {
        const cc = currentClip();
        const want = snapT(xt(x), ev, tsel);
        let dt = want - start;
        dt = Math.max(dt, -Math.min(...group.map((g) => g.t0))); // (none before 0)
        for (const g of group) g.x.t = +(g.t0 + dt).toFixed(2);
        const last = Math.max(...group.map((g) => g.x.t));
        if (last > cc.length) cc.length = +last.toFixed(2); // (past the end: it gets longer)
        for (const g of group) {
          const node = scroller.querySelector(`[data-id="${g.x.id}"]`);
          if (node) node.style.left = `${tx(g.x.t)}px`;
        }
        el.style.left = `${tx(item.t)}px`;
        const small = el.querySelector('small'); if (small) small.textContent = fmtT(item.t);
        playhead = item.t; movePlayhead();
        if (kind === 'key') liveHold();
      },
      click: (ev) => { pick(item.id, kind, ev); playhead = item.t; render(); },
      done: () => {
        showGuide(null);
        const cc = currentClip();
        if (kind === 'key') // (dropped onto another card: beside it, never hiding it)
          for (const g of group.filter((g2) => cc.keys.includes(g2.x)))
            for (let i = 0; i < 40 && cc.keys.some((o) => o !== g.x && Math.abs(o.t - g.x.t) < 0.026); i++) g.x.t = +(g.x.t >= 0.05 ? g.x.t - 0.05 : g.x.t + 0.05).toFixed(2);
        playhead = item.t;
        commit(kind === 'key' ? 'move pose' : 'move action');
      },
    });
    el.dataset.id = item.id;
  }
  // shift-drag over empty timeline: a box, and what's in it is picked
  function boxPick(ev, c, tracks) {
    const r0 = tracks.getBoundingClientRect(), x0 = ev.clientX - r0.left, y0 = ev.clientY - r0.top;
    const box = h('div', { class: 'a-box-pick' });
    tracks.append(box);
    capture(tracks, ev.pointerId);
    const before = new Set(tsel);
    const update = (e2) => {
      const x1 = e2.clientX - r0.left, y1 = e2.clientY - r0.top;
      const L2 = Math.min(x0, x1), R2 = Math.max(x0, x1), T2 = Math.min(y0, y1), B2 = Math.max(y0, y1);
      Object.assign(box.style, { left: `${L2}px`, top: `${T2}px`, width: `${R2 - L2}px`, height: `${B2 - T2}px` });
      tsel.clear(); for (const id of before) tsel.add(id);
      for (const node of tracks.querySelectorAll('[data-id]')) {
        const r = node.getBoundingClientRect(), nx = r.left - r0.left, ny = r.top - r0.top;
        if (nx + r.width > L2 && nx < R2 && ny + r.height > T2 && ny < B2) tsel.add(node.dataset.id);
      }
      for (const node of tracks.querySelectorAll('[data-id]')) node.setAttribute('aria-selected', tsel.has(node.dataset.id) ? 'true' : 'false');
    };
    tracks.onpointermove = update;
    tracks.onpointerup = () => {
      tracks.onpointermove = tracks.onpointerup = null; box.remove();
      const first = c.keys.find((k) => tsel.has(k.id)) || c.events.find((e) => tsel.has(e.id));
      if (first) { if (c.keys.includes(first)) { sel.key = first.id; sel.event = null; } else { sel.event = first.id; sel.key = null; } sel.seg = false; }
      render();
    };
  }
  function deleteItems(c, ids) {
    if (transient) commitSilently();
    const cc = currentClip();
    let keys = cc.keys.filter((k) => !ids.has(k.id));
    if (!keys.length) keys = [cc.keys.find((k) => ids.has(k.id))]; // (a clip keeps at least one pose)
    cc.keys = keys;
    cc.events = cc.events.filter((e) => !ids.has(e.id));
    for (const id of ids) tsel.delete(id);
    if (ids.has(sel.key)) sel.key = null;
    if (ids.has(sel.event)) sel.event = null;
    commit('delete');
  }
  function duplicateItems(c, ids, by = 0.25) {
    if (transient) commitSilently();
    const cc = currentClip(), made = [];
    for (const k of cc.keys.filter((x) => ids.has(x.id))) { const d = { ...copy(k), id: newId('k'), t: +(k.t + by).toFixed(2) }; cc.keys.push(d); made.push(d); }
    for (const e of cc.events.filter((x) => ids.has(x.id))) { const d = { ...copy(e), id: newId('e'), t: +(e.t + by).toFixed(2) }; cc.events.push(d); made.push(d); }
    const last = Math.max(0, ...made.map((m) => m.t));
    if (last > cc.length) cc.length = +last.toFixed(2);
    tsel.clear(); for (const m of made) tsel.add(m.id);
    const firstKey = made.find((m) => cc.keys.includes(m));
    if (firstKey) { sel.key = firstKey.id; sel.event = null; playhead = firstKey.t; } else if (made[0]) { sel.event = made[0].id; sel.key = null; }
    commit('duplicate');
  }
  function pastePose(c, t) { // the copied pose: onto the card here, or a new card here
    if (!clipboard || !clipboard.pose) return;
    if (transient) commitSilently();
    const cc = currentClip();
    let k = cc.keys.find((x) => Math.abs(x.t - t) < 0.026);
    if (k) k.v = copy(clipboard.pose);
    else { k = { id: newId('k'), t: +t.toFixed(2), v: copy(clipboard.pose), ease: EASE.BEZIER, h: EASES[0].h.slice(), name: clipboard.name || 'Pose' }; cc.keys.push(k); }
    if (k.t > cc.length) cc.length = k.t;
    sel.key = k.id; sel.event = null; sel.seg = false; tsel.clear(); tsel.add(k.id); playhead = k.t;
    commit('paste pose');
  }
  function copyPicked(c) {
    const k = c.keys.find((x) => x.id === sel.key) || keyHere(c);
    if (k) clipboard = { pose: copy(k.v), name: k.name };
  }
  // right-click menus
  let menuEl = null;
  function closeMenu() { if (menuEl) { menuEl.remove(); menuEl = null; } }
  function showMenu(ev, items) {
    closeMenu();
    menuEl = h('div', { class: 'a-menu', role: 'menu' }, ...items.filter(Boolean).map((it) => it === '-' ? h('hr') : it.head ? h('h6', {}, it.head)
      : h('button', { role: 'menuitem', disabled: it.disabled ? true : null, onclick: () => { closeMenu(); it.run(); } }, h('span', {}, it.label), it.key ? h('kbd', {}, it.key) : null)));
    document.body.append(menuEl);
    const r = menuEl.getBoundingClientRect();
    menuEl.style.left = `${Math.min(ev.clientX, innerWidth - r.width - 8)}px`;
    menuEl.style.top = `${Math.min(ev.clientY, innerHeight - r.height - 8)}px`;
    setTimeout(() => document.addEventListener('pointerdown', (e2) => { if (menuEl && !menuEl.contains(e2.target)) closeMenu(); }, { once: true, capture: true }));
  }
  function itemMenu(ev, c) {
    const n = tsel.size, many = n > 1;
    const k = c.keys.find((x) => x.id === sel.key);
    render();
    showMenu(ev, [
      many ? { head: `${n} picked` } : null,
      { label: many ? `Duplicate ${n}` : 'Duplicate', key: '⌘D', run: () => duplicateItems(c, new Set(tsel)) },
      k && !many ? { label: 'Copy pose', key: '⌘C', run: () => copyPicked(c) } : null,
      k && !many ? { label: 'Paste pose onto it', key: '⌘V', disabled: !clipboard?.pose, run: () => pastePose(c, k.t) } : null,
      k && !many ? { label: 'Save to poses', run: () => { P().poses.push({ id: newId('p'), name: `Pose ${P().poses.length + 1}`, v: copy(k.v) }); model.changed('save pose'); } } : null,
      '-',
      { label: many ? `Delete ${n}` : 'Delete', key: '⌫', run: () => deleteItems(c, new Set(tsel)) },
    ]);
  }
  function placeMenu(ev, c, t, kind) {
    const addAction = (A) => () => {
      if (transient) commitSilently();
      const e = { id: newId('e'), t, act: A.act, a: A.a ? A.a[1] : 0, b: A.b ? A.b[1] : 0, c: A.c ? A.c[1] : 0 };
      currentClip().events.push(e);
      if (t > currentClip().length) currentClip().length = t;
      sel.event = e.id; sel.key = null; sel.seg = false; tsel.clear(); tsel.add(e.id); playhead = t;
      commit('action');
    };
    showMenu(ev, kind === 'key' ? [
      { head: `At ${fmtT(t)}` },
      { label: 'Add a pose here', key: 'P', run: () => { playhead = t; addKey(); } },
      { label: 'Paste pose here', key: '⌘V', disabled: !clipboard?.pose, run: () => pastePose(c, t) },
      { label: 'Move the playhead here', run: () => { playhead = t; selectAtPlayhead(); render(); } },
    ] : [{ head: `Add an action at ${fmtT(t)}` }, ...ACTIONS.map((A) => ({ label: `${A.icon}  ${A.name}`, run: addAction(A) }))]);
  }
  function helpMenu(ev) {
    showMenu(ev, [
      { head: 'Timeline' },
      ...[['Play / stop (from the playhead)', 'space'], ['Nudge what\'s picked (or the playhead)', '← →'], ['…a bigger step', '⇧ ← →'],
        ['Previous / next pose', ', .'], ['Start / end', 'Home End'], ['Add a pose here', 'P'], ['Copy / paste a pose', '⌘C ⌘V'],
        ['Duplicate what\'s picked', '⌘D'], ['Delete what\'s picked', '⌫'], ['Pick several', '⇧-click, ⇧-drag'], ['Place freely (no snapping)', 'hold ⇧'],
        ['Copy while dragging', 'hold ⌥'], ['Zoom', '+ − 0, ⌘-scroll'], ['Undo / redo', '⌘Z ⇧⌘Z']]
        .map(([label, key]) => ({ label, key, run: () => {} })),
    ]);
  }
  function movePlayhead() {
    const ph = scroller.querySelector('.a-playhead'), c = currentClip();
    if (ph && c && tlGeom) {
      ph.style.left = `${tx(Math.min(playhead, c.length))}px`;
      if (playing) { // (keep it in view while it plays)
        const x = tx(playhead) - scroller.scrollLeft;
        if (x > scroller.clientWidth - 40 || x < GUT) scroller.scrollLeft = Math.max(0, tx(playhead) - GUT - 20);
      }
    }
    renderPlayLabel();
  }
  function renderPlayLabel() { const el = timeline.querySelector('#a-time'), c = currentClip(); if (el && c) el.textContent = `${fmtT(playhead)} / ${fmtT(c.length)}`; }
  // dragging along the timeline: the element moves where it is (never redrawn mid-drag, so the drag holds on)
  function dragX(el, { start, move, click, done }) {
    el.addEventListener('pointerdown', (ev) => {
      if (ev.button !== 0) return;
      ev.preventDefault(); ev.stopPropagation();
      root.focus({ preventScroll: true });
      const x0 = ev.clientX, grab = sx(ev) - parseFloat(el.style.left || '0');
      let moved = false;
      capture(el, ev.pointerId);
      el.classList.add('a-dragging');
      el.onpointermove = (e2) => {
        if (!moved && Math.abs(e2.clientX - x0) < 4) return;
        if (!moved) { moved = true; start && start(e2); }
        move && move(sx(e2) - grab, e2);
      };
      el.onpointerup = el.onpointercancel = (e2) => {
        el.onpointermove = el.onpointerup = el.onpointercancel = null;
        el.classList.remove('a-dragging');
        if (moved) done && done(); else click && click(e2);
      };
    });
  }
  function actionMenu(c) {
    const sel2 = h('select', { class: 'a-select', title: 'An action at the playhead', onchange: (e) => {
      const A = ACTION[+e.target.value];
      e.target.value = '';
      if (!A) return;
      const ev = { id: newId('e'), t: +playhead.toFixed(2), act: A.act, a: A.a ? A.a[1] : 0, b: A.b ? A.b[1] : 0, c: A.c ? A.c[1] : 0 };
      if (transient) commitSilently();
      currentClip().events.push(ev);
      sel.event = ev.id; sel.key = null;
      commit('action');
    } }, h('option', { value: '' }, '+ action'), ACTIONS.map((A) => h('option', { value: A.act }, `${A.icon}  ${A.name}`)));
    return sel2;
  }
  function addKey() {
    const c = currentClip();
    if (!c) return;
    if (transient) commitSilently();
    const clip = currentClip();
    const v = poseAt(clip.keys, playhead) || H.facePose(0);
    const k = { id: newId('k'), t: +playhead.toFixed(2), v, ease: EASE.BEZIER, h: EASES[0].h.slice(), name: 'Pose' };
    const there = clip.keys.find((x) => Math.abs(x.t - k.t) < 0.026);
    if (there) { sel.key = there.id; sel.seg = false; sel.event = null; tsel.clear(); tsel.add(there.id); render(); return; } // (already a card here)
    clip.keys.push(k);
    if (k.t > clip.length) clip.length = k.t; // (past the end: it gets longer)
    sel.key = k.id; sel.seg = false; sel.event = null; tsel.clear(); tsel.add(k.id);
    commit('add key');
  }
  function clipIndex(c) {
    const list = P().clips.filter((x) => x.keys.length || x.events.length);
    if (!list.includes(c)) list.push(c); // (one of his, opened: it goes in at the end, just to play)
    return list.findIndex((x) => x.id === c.id);
  }
  const boardOn = () => isConnected() && boardOk !== false;
  // Play: in the app and on him at once, the same animation through the same engine (his own, opened and not
  // changed yet, goes along just to play; it doesn't replace his).
  async function play() {
    const c = currentClip();
    if (!c) return;
    clearTimeout(pushTimer);
    const bytes = model.pack(transient ? c : null);
    const from = playhead > 0.01 && playhead < c.length - 0.05 ? +playhead.toFixed(2) : 0; // (from the playhead; at the end: from the start)
    H.customLoad(bytes);
    // (no letting go first: started from the held pose, it plays at full strength at once, here and on him; a let-go
    // in between showed a frame or two of his own face, a smile's lower lid and all)
    clearTimeout(holdT); seekShown = false; lastBoardSeek = '';
    H.customPlay(clipIndex(c), from);
    playing = true;
    playStart = performance.now() / 1000 - from;
    playhead = from;
    renderTimeline(); renderHandles();
    if (boardOn()) {
      await sync.push(bytes, true);
      if (playing) send(from ? `play ${clipIndex(c)} ${from}` : `play ${clipIndex(c)}`);
    }
  }
  function stop() {
    if (!playing) return;
    playing = false;
    H.customStop();
    selectAtPlayhead(); // (stopped somewhere: what's changed now is what's there)
    renderInsp();
    renderTimeline();
    // (on him: the pose to hold goes first, then the stop, so no frame of his own face shows in between; a seek
    // replaces the playing animation by itself)
    lastBoardHold = 0;
    const how = liveHold();
    if (boardOn() && how !== 'seek') send('stop');
    renderHandles();
  }
  // ---- the inspector
  function renderInsp(valuesOnly = false) {
    if (valuesOnly && drag) { for (const up of sliderUps) up(); return; }
    sliderUps = [];
    const c = currentClip();
    const parts = [];
    if (sel.kind === 'clip' && c) {
      const k = sel.seg ? c.keys.find((x) => x.id === sel.key) : keyHere(c), e = c.events.find((x) => x.id === sel.event);
      parts.push(group('Animation',
        row('Length', num(c.length, 0.2, 60, 0.05, (v) => { c.length = v; commit('length'); }, 's')),
        row('Loops', toggle(c.loop, (v) => { c.loop = v; commit('loop'); })),
        row('His life on top', toggle(c.life, (v) => { c.life = v; commit('life'); }), 'he keeps blinking, breathing and swaying through it'),
        row('Over his face', toggle(c.over, (v) => { c.over = v; commit('over'); }), 'its changes go on top of whatever face he has, instead of replacing it'),
        c.story != null && !transient ? h('button', { class: 'pill pill-line a-reset', onclick: () => resetStory(c) }, 'reset to his own') : null,
        c.story == null && !transient ? h('button', { class: 'pill pill-line a-reset', onclick: () => deleteClip(c) }, 'delete animation') : null,
      ));
      if (k && sel.seg) parts.push(curveEditor(c, k));
      else if (k) parts.push(group(`Pose at ${fmtT(k.t)}`,
        row('Time', num(k.t, 0, c.length, 0.05, (v) => { k.t = v; playhead = v; commit('time'); }, 's')),
        row('Start from', faceSelect((i) => { setWholePose(H.facePose(i), FACES[i] || H.faceName(i)); })),
        P().poses.length ? row('Use a pose', h('select', { class: 'a-select', onchange: (ev) => { const p = P().poses.find((x) => x.id === ev.target.value); if (p) setWholePose(copy(p.v), p.name); } },
          h('option', { value: '' }, 'choose…'), P().poses.map((p) => h('option', { value: p.id }, p.name)))) : null,
        h('div', { class: 'a-inline' },
          h('button', { class: 'pill pill-line', onclick: () => { P().poses.push({ id: newId('p'), name: `Pose ${P().poses.length + 1}`, v: copy(k.v) }); model.changed('save pose'); } }, 'save to poses'),
          c.keys.length > 1 ? h('button', { class: 'pill pill-line', onclick: () => { c.keys = c.keys.filter((x) => x !== k); sel.key = null; commit('delete key'); } }, 'delete') : null),
      ), poseControls());
      else if (e) parts.push(actionEditor(c, e));
      else parts.push(group(`No pose at ${fmtT(playhead)} yet`,
        h('p', { class: 'a-hint' }, 'He\'s between two poses here. Drag a handle on his eyes (or a slider) and a pose card appears here, as he is now.'),
        row('Start from', faceSelect((i) => { setWholePose(H.facePose(i), FACES[i] || H.faceName(i)); }))), poseControls());
    } else if (sel.kind === 'pose' || sel.kind === 'face') {
      const face = sel.kind === 'face' ? +sel.id : -1;
      parts.push(group(face >= 0 ? `${FACES[face]} face` : 'Pose',
        row('Start from', faceSelect((i) => setWholePose(H.facePose(i)))),
        face >= 0 && P().faces[face] ? row('Only my version', toggle(!!P().faces[face].onlyMine, (v) => { P().faces[face].onlyMine = v; model.changed('only mine'); }), 'he has a few takes on each face: just yours') : null,
        face >= 0 && P().faces[face] ? h('button', { class: 'pill pill-line a-reset', onclick: () => { delete P().faces[face]; model.changed('reset face'); } }, 'reset to his own') : null,
        sel.kind === 'pose' ? h('button', { class: 'pill pill-line a-reset', onclick: () => { P().poses = P().poses.filter((p) => p.id !== sel.id); open('welcome'); model.changed('delete pose'); } }, 'delete pose') : null,
      ), poseControls());
    } else if (sel.kind === 'rules') {
      parts.push(h('p', { class: 'a-hint' }, 'Reactions: when something happens, he plays one of your animations or pulls a face, instead of his own reaction or as well as it.'));
    } else if (sel.kind === 'idles') {
      parts.push(h('p', { class: 'a-hint' }, 'Idles: what he gets up to when he\'s left alone. Turn his own up, down or off, and add your animations to them.'));
    } else {
      parts.push(h('p', { class: 'a-hint' }, 'Make him your own: new animations, your take on his, reactions to being poked or shaken, and idles. Everything goes to your Hex as you work.'));
    }
    insp.replaceChildren(...parts.filter(Boolean));
  }
  let sliderUps = [];
  const group = (title, ...kids) => h('div', { class: 'a-group' }, h('h5', {}, title), ...kids.filter(Boolean));
  const row = (label, ctl, hint) => h('div', { class: 'a-row2' }, h('span', {}, label, hint ? h('small', {}, hint) : null), ctl);
  const toggle = (on, set) => h('button', { class: 'switch', role: 'switch', 'aria-checked': String(!!on), onclick: () => set(!on) });
  const num = (v, min, max, step, set, unit = '') => h('label', { class: 'a-num' }, h('input', { type: 'number', min, max, step, value: +(+v).toFixed(3), onchange: (e) => set(clamp(+e.target.value || 0, min, max)) }), unit);
  function faceSelect(pick) {
    return h('select', { class: 'a-select', onchange: (e) => { if (e.target.value !== '') pick(+e.target.value); e.target.value = ''; } },
      h('option', { value: '' }, 'one of his faces…'), FACES.map((n, i) => h('option', { value: i }, n)));
  }
  function setWholePose(v, name) {
    const pose = editedPose();
    if (!pose && sel.kind !== 'face') return;
    if (sel.kind === 'face') { P().faces[sel.id] = { ...(P().faces[sel.id] || {}), v }; }
    else {
      if (transient) commitSilently();
      const target = sel.kind === 'clip' ? ensureKey() : editedPose();
      target[0] = v[0]; target[1] = v[1];
      if (sel.kind === 'clip' && name) { const k = currentClip().keys.find((x) => x.id === sel.key); if (k) k.name = name; }
    }
    commit('pose'); liveHold();
  }
  function poseControls() {
    const pose = editedPose();
    if (!pose) return null;
    const eyeBtns = h('div', { class: 'a-seg3' },
      h('button', { 'aria-pressed': String(linked), onclick: () => { linked = true; render(); } }, 'both eyes'),
      h('button', { 'aria-pressed': String(!linked && whichEye === 0), onclick: () => { linked = false; whichEye = 0; render(); } }, 'left'),
      h('button', { 'aria-pressed': String(!linked && whichEye === 1), onclick: () => { linked = false; whichEye = 1; render(); } }, 'right'));
    const groups = {};
    CHANNELS.forEach((c, i) => (groups[c.group] ||= []).push(i));
    const det = h('details', { class: 'a-fine' }, h('summary', {}, 'Fine tune'),
      ...Object.entries(groups).map(([g, list]) => h('div', {}, h('h6', {}, g), ...list.map((ch) => slider(ch)))));
    const quick = h('div', { class: 'a-quick' }, ...[CH.PUPIL_SZ, CH.LID_T, CH.LID_B, CH.SCALE_X, CH.SCALE_Y].map((ch) => slider(ch)));
    return group('Pose', eyeBtns, quick, h('p', { class: 'a-hint' }, 'Or drag the handles on his eyes: lids, size, tilt, pupils (⌥-drag or scroll on a pupil to size it), and his head (bottom).'), det);
  }
  function slider(ch) {
    const c = CHANNELS[ch], eye = linked ? 1 : whichEye;
    const get = () => editedPose()?.[eye][ch] ?? 0;
    const input = h('input', { type: 'range', min: c.min, max: c.max, step: (c.max - c.min) / 200 });
    const out = h('output');
    // (the bottom lid's slant and curve bend a lid that has to be up first: say so while it's down)
    const needsLid = ch === CH.LID_B_ANG || ch === CH.LID_B_CRV;
    const note = needsLid ? h('em', { class: 'a-slider-note' }, 'moving it brings the bottom lid up') : null;
    let row;
    const paint = () => {
      const v = get(); if (document.activeElement !== input) input.value = v; input.style.setProperty('--fill', `${((v - c.min) / (c.max - c.min)) * 100}%`); out.textContent = `${v.toFixed(c.unit ? 0 : 2)}${c.unit || ''}`;
      if (needsLid && row) row.classList.toggle('a-slider-idle', (editedPose()?.[eye][CH.LID_B] ?? 0) < 0.05);
    };
    input.addEventListener('input', () => {
      // (a slant or curve needs a bottom lid to bend: bring one up a little if it's all the way down)
      if (needsLid && (editedPose()?.[eye][CH.LID_B] ?? 0) < 0.05) setPoseValue(CH.LID_B, 0.3);
      setPoseValue(ch, +input.value); paint(); liveHold(); sliderUps.forEach((f) => f !== paint && f());
    });
    input.addEventListener('change', () => commit('pose'));
    sliderUps.push(paint);
    row = h('div', { class: 'a-slider' }, h('span', {}, c.label, note), input, out);
    paint();
    return row;
  }
  function curveEditor(c, k) {
    const W = 220, Hh = 160, pad = 26;
    const box = svg('svg', { class: 'a-curve', viewBox: `0 0 ${W} ${Hh}` });
    const X = (x) => pad + x * (W - 2 * pad), Y = (y) => Hh - pad - y * (Hh - 2 * pad);
    const draw = () => {
      box.replaceChildren();
      box.append(svg('rect', { x: X(0), y: Y(1), width: X(1) - X(0), height: Y(0) - Y(1), class: 'a-curve-bg' }));
      let d = '';
      for (let i = 0; i <= 60; i++) { const u = i / 60; d += `${i ? 'L' : 'M'}${X(u)},${Y(easeAt(k.ease, k.h, u))}`; }
      box.append(svg('path', { d, class: 'a-curve-line' }));
      if (k.ease !== EASE.BEZIER) return;
      [[0, 0, 0, 1], [1, 1, 2, 3]].forEach(([ax, ay, hx, hy]) => {
        box.append(svg('line', { x1: X(ax), y1: Y(ay), x2: X(k.h[hx]), y2: Y(k.h[hy]), class: 'a-curve-arm' }));
        const dot = svg('circle', { cx: X(k.h[hx]), cy: Y(k.h[hy]), r: 7, class: 'a-curve-dot' });
        dot.addEventListener('pointerdown', (ev) => {
          ev.preventDefault();
          capture(dot, ev.pointerId);
          const r = box.getBoundingClientRect(), s = W / r.width;
          dot.onpointermove = (e2) => {
            if (transient) commitSilently();
            k.h[hx] = clamp(((e2.clientX - r.left) * s - pad) / (W - 2 * pad), 0, 1);
            k.h[hy] = clamp((Hh - pad - (e2.clientY - r.top) * s) / (Hh - 2 * pad), -0.8, 1.8);
            draw();
          };
          dot.onpointerup = () => { dot.onpointermove = null; commit('curve'); };
        });
        box.append(dot);
      });
    };
    draw();
    const presets = h('div', { class: 'chips' }, EASES.map((e) => h('button', {
      class: 'chip', 'aria-pressed': String(e.ease === k.ease && (e.ease !== EASE.BEZIER || e.h.every((x, j) => Math.abs(x - k.h[j]) < 1e-3))),
      onclick: () => { if (transient) commitSilently(); k.ease = e.ease; k.h = e.h.slice(); commit('curve'); },
    }, e.name)));
    return group('Curve to the next pose', presets, box, h('p', { class: 'a-hint' }, 'Drag the two dots to shape it: steep is fast, flat is slow, past the top overshoots.'));
  }
  function actionEditor(c, e) {
    const A = ACTION[e.act] || { name: 'Action' };
    const field = (spec, key) => {
      if (!spec) return null;
      const [label, , min, max, step, names] = spec;
      if (names) return row(label, h('select', { class: 'a-select', onchange: (ev) => { e[key] = +ev.target.value; commit('action'); } },
        names.map((n, i) => h('option', { value: i, selected: Math.round(e[key]) === i ? true : null }, n))));
      return row(label, num(e[key], min, max, step || (max - min) / 100, (v) => { e[key] = v; commit('action'); }));
    };
    const isLook = e.act === 7 || e.act === 8;
    return group(`${A.icon || ''} ${A.name}`,
      row('Time', num(e.t, 0, c.length, 0.05, (v) => { e.t = v; commit('action'); }, 's')),
      isLook ? lookPad(e) : null,
      isLook ? h('p', { class: 'a-hint' }, 'Drag the target on him, or here, to where he should look.') : null,
      field(A.a, 'a'), field(A.b, 'b'), field(A.c, 'c'),
      h('button', { class: 'pill pill-line a-reset', onclick: () => { c.events = c.events.filter((x) => x !== e); sel.event = null; commit('delete action'); } }, 'delete'));
  }
  function lookPad(e) {
    const S = 150, C = S / 2, R = S / 2 - 10;
    const pad = svg('svg', { class: 'a-lookpad', viewBox: `0 0 ${S} ${S}` });
    const dot = svg('circle', { r: 9, class: 'a-lookpad-dot' });
    const line = svg('line', { x1: C, y1: C, class: 'a-look-line' });
    const paint = () => { dot.setAttribute('cx', C + e.a * R); dot.setAttribute('cy', C - e.b * R); line.setAttribute('x2', C + e.a * R); line.setAttribute('y2', C - e.b * R); };
    pad.append(svg('circle', { cx: C, cy: C, r: R, class: 'a-lookpad-bg' }), svg('line', { x1: C - R, y1: C, x2: C + R, y2: C, class: 'a-lookpad-axis' }),
      svg('line', { x1: C, y1: C - R, x2: C, y2: C + R, class: 'a-lookpad-axis' }), line, dot);
    paint();
    sliderUps.push(paint);
    const place = (ev) => {
      const r = pad.getBoundingClientRect(), k = S / r.width;
      setLook(e, ((ev.clientX - r.left) * k - C) / R, -((ev.clientY - r.top) * k - C) / R);
      paint(); liveHold(); renderHandles();
    };
    pad.addEventListener('pointerdown', (ev) => {
      ev.preventDefault();
      drag = { look: true };
      capture(pad, ev.pointerId);
      place(ev);
      pad.onpointermove = place;
      pad.onpointerup = pad.onpointercancel = () => { pad.onpointermove = pad.onpointerup = pad.onpointercancel = null; drag = null; commit('look'); };
    });
    return h('div', { class: 'a-lookpad-wrap' }, pad, h('small', {}, 'up'), h('small', {}, 'down'));
  }
  function resetStory(c) {
    P().clips = P().clips.filter((x) => x !== c);
    for (const i of P().idles) if (i.clip === c.id) i.clip = null;
    P().rules = P().rules.filter((r) => r.action !== 'clip' || r.target !== c.id);
    const story = c.story;
    model.changed('reset');
    openStory(story);
  }
  function deleteClip(c) {
    P().clips = P().clips.filter((x) => x !== c);
    P().idles = P().idles.filter((i) => i.clip !== c.id);
    P().rules = P().rules.filter((r) => r.action !== 'clip' || r.target !== c.id);
    open('welcome');
    model.changed('delete');
  }

  // ---- reactions and idles (in the middle, instead of him)
  const clipOptions = (cur) => P().clips.map((c) => h('option', { value: c.id, selected: c.id === cur ? true : null }, c.story != null ? `${c.name} (your version)` : c.name));
  function renderBoard() {
    const show = sel.kind === 'rules' || sel.kind === 'idles';
    board.hidden = !show;
    stage.hidden = show || sel.kind === 'welcome';
    if (!show) return;
    if (sel.kind === 'rules') {
      const cards = P().rules.map((r) => {
        const T = TRIGGERS.find((x) => x.id === r.trigger) || TRIGGERS[0];
        const set = (k, v) => { r[k] = v; model.changed('rule'); };
        const detail = T.detail === 'voice' ? h('select', { class: 'a-select', onchange: (e) => set('detail', +e.target.value) },
          VOICE.map((n, i) => h('option', { value: i ? i : -1, selected: (r.detail ?? -1) === (i ? i : -1) ? true : null }, i ? `“${n}”` : 'any command')))
          : T.detail === 'time' ? h('input', { type: 'time', class: 'a-select', value: minToHM(r.detail ?? 480), onchange: (e) => set('detail', hmToMin(e.target.value)) }) : null;
        return h('div', { class: 'a-rule' },
          h('div', { class: 'a-sentence' },
            h('b', {}, 'When'), h('select', { class: 'a-select', onchange: (e) => { const t = TRIGGERS.find((x) => x.id === +e.target.value); r.trigger = t.id; r.detail = t.detail === 'time' ? 480 : -1; if (t.also) r.mode = 'also'; model.changed('rule'); } },
              TRIGGERS.map((t) => h('option', { value: t.id, selected: t.id === r.trigger ? true : null }, `${t.icon}  ${t.name}`))), detail,
            h('b', {}, 'he'),
            h('select', { class: 'a-select', onchange: (e) => { const [a, t] = e.target.value.split(':'); r.action = a; r.target = a === 'face' ? +t : t; model.changed('rule'); } },
              h('optgroup', { label: 'plays' }, P().clips.map((c) => h('option', { value: `clip:${c.id}`, selected: r.action === 'clip' && r.target === c.id ? true : null }, c.story != null ? `${c.name} (yours)` : c.name))),
              h('optgroup', { label: 'pulls a face' }, FACES.map((n, i) => h('option', { value: `face:${i}`, selected: r.action === 'face' && r.target === i ? true : null }, n)))),
            h('select', { class: 'a-select', disabled: T.also ? true : null, onchange: (e) => set('mode', e.target.value) },
              h('option', { value: 'instead', selected: r.mode !== 'also' ? true : null }, 'instead of his own'),
              h('option', { value: 'also', selected: r.mode === 'also' ? true : null }, 'after his own'))),
          h('div', { class: 'a-rule-more' },
            h('label', {}, 'chance ', h('input', { type: 'range', min: 5, max: 100, step: 5, value: r.chance, oninput: (e) => { e.target.nextSibling.textContent = `${e.target.value}%`; }, onchange: (e) => set('chance', +e.target.value) }), h('output', {}, `${r.chance}%`)),
            h('label', {}, 'not again for ', h('input', { type: 'number', class: 'a-select', min: 0, max: 3600, value: r.cooldown, onchange: (e) => set('cooldown', clamp(+e.target.value || 0, 0, 3600)) }), ' s'),
            h('label', {}, h('input', { type: 'checkbox', checked: r.awake ? true : null, onchange: (e) => set('awake', e.target.checked) }), ' awake'),
            h('label', {}, h('input', { type: 'checkbox', checked: r.asleep ? true : null, onchange: (e) => set('asleep', e.target.checked) }), ' asleep'),
            h('label', {}, 'only between ', h('input', { type: 'time', class: 'a-select', value: minToHM(r.from || 0), onchange: (e) => set('from', hmToMin(e.target.value)) }), ' and ',
              h('input', { type: 'time', class: 'a-select', value: minToHM(r.to || 0), onchange: (e) => set('to', hmToMin(e.target.value)) })),
            h('span', { class: 'a-spacer' }),
            h('button', { class: 'pill pill-line', onclick: () => tryRule(r) }, 'try it'),
            h('button', { class: 'a-icon', title: 'Delete', onclick: () => { P().rules = P().rules.filter((x) => x !== r); model.changed('delete rule'); } }, '✕')));
      });
      const addRule = (trigger = 0, detail = -1, face = 1) => {
        const first = P().clips[0], T = TRIGGERS.find((x) => x.id === trigger);
        P().rules.push({ id: newId('r'), trigger, detail, action: first ? 'clip' : 'face', target: first ? first.id : face, mode: T?.also ? 'also' : 'instead', chance: 100, cooldown: 0, awake: true, asleep: false, from: 0, to: 0 });
        model.changed('add rule');
      };
      const starters = [[0, -1, 1, 'When poked', 'he plays one of yours instead'], [10, -1, 2, 'When music starts', 'he joins in with yours'],
        [8, -1, 1, 'When he wakes up', 'a good-morning of your own'], [14, 480, 1, 'At 8:00 every day', 'something at a set time']];
      board.replaceChildren(h('div', { class: 'a-board-head' },
        h('p', { class: 'a-hint' }, cards.length ? `${cards.length} reaction${cards.length > 1 ? 's' : ''}` : 'When something happens to him, he does what you choose.'),
        h('button', { class: 'pill pill-mint', onclick: () => addRule() }, '+ reaction')),
      cards.length ? h('div', {}, cards) : h('div', { class: 'a-starters' }, starters.map(([t, d, f, a, b]) =>
        h('button', { class: 'a-starter', onclick: () => addRule(t, d, f) }, h('span', {}, TRIGGERS.find((x) => x.id === t).icon), h('b', {}, a), h('small', {}, b)))));
    } else {
      const bits = model.stories.filter((s) => s.id < 64);
      const word = (w) => (w === 0 ? 'off' : w < 0.75 ? 'rarely' : w <= 1.25 ? 'as he is' : w <= 2 ? 'often' : 'lots');
      const own = bits.map((s) => {
        const w = P().builtinIdle[s.id] ?? 1;
        return h('div', { class: 'a-idle' }, h('span', {}, s.name, model.redoOf(s.id) ? h('i', { class: 'a-edited' }, 'yours') : null),
          h('input', { type: 'range', min: 0, max: 3, step: 0.25, value: w, oninput: (e) => { e.target.nextSibling.textContent = word(+e.target.value); },
            onchange: (e) => { const v = +e.target.value; if (v === 1) delete P().builtinIdle[s.id]; else P().builtinIdle[s.id] = v; model.changed('idle'); } }),
          h('output', {}, word(w)),
          h('button', { class: 'a-icon', title: 'Open it to change it', onclick: () => openStory(s.id) }, '✎'));
      });
      const mine = P().idles.map((i) => h('div', { class: 'a-rule' },
        h('div', { class: 'a-sentence' }, h('b', {}, 'Sometimes he plays'),
          h('select', { class: 'a-select', onchange: (e) => { i.clip = e.target.value; model.changed('idle'); } }, h('option', { value: '' }, 'choose…'), clipOptions(i.clip)),
          h('label', {}, 'how often ', h('input', { type: 'range', min: 0.25, max: 3, step: 0.25, value: i.weight, onchange: (e) => { i.weight = +e.target.value; model.changed('idle'); } })),
          h('label', {}, h('input', { type: 'checkbox', checked: i.audience ? true : null, onchange: (e) => { i.audience = e.target.checked; model.changed('idle'); } }), ' even while you\'re there'),
          h('span', { class: 'a-spacer' }),
          h('button', { class: 'a-icon', title: 'Delete', onclick: () => { P().idles = P().idles.filter((x) => x !== i); model.changed('delete idle'); } }, '✕')),
        h('div', { class: 'chips' }, h('small', {}, 'best when he\'s: '), MOODS.map((m, k) => h('button', { class: 'chip', 'aria-pressed': String((i.moods || []).includes(k)), onclick: () => {
          i.moods = (i.moods || []).includes(k) ? i.moods.filter((x) => x !== k) : [...(i.moods || []), k]; model.changed('idle');
        } }, m)))));
      board.replaceChildren(
        h('div', { class: 'a-board-head' }, h('h3', {}, 'Your idles'), h('button', { class: 'pill pill-mint', onclick: () => { P().idles.push({ id: newId('i'), clip: P().clips[0]?.id || null, weight: 1, moods: [], audience: false }); model.changed('add idle'); } }, '+ idle')),
        mine.length ? h('div', {}, mine) : h('p', { class: 'a-empty' }, 'Add one of your animations to what he does when he\'s left alone.'),
        h('div', { class: 'a-board-head' }, h('h3', {}, 'His idles'), h('button', { class: 'pill pill-line', onclick: () => { P().builtinIdle = {}; model.changed('idles reset'); } }, 'reset all')),
        h('div', { class: 'a-idles' }, own));
    }
  }
  const minToHM = (m) => `${String(Math.floor(m / 60) % 24).padStart(2, '0')}:${String(m % 60).padStart(2, '0')}`;
  const hmToMin = (s) => { const [a, b] = (s || '0:0').split(':').map(Number); return (a * 60 + b) % 1440; };
  function tryRule(r) {
    clearTimeout(pushTimer);
    const bytes = model.pack();
    H.customLoad(bytes);
    H.trigger(r.trigger, r.detail ?? -1);
    if (isConnected() && boardOk !== false) sync.push(bytes, true).then(() => send(`trigger ${r.trigger} ${r.detail ?? -1}`));
  }

  // ---- files
  function say(text, state = 'ok') { statusEl.textContent = text; statusEl.dataset.state = state; }
  async function exportFile() {
    const text = JSON.stringify(P(), null, 1);
    const tauri = window.__TAURI__;
    if (tauri && tauri.core) { // (the app's webview can't download: the app saves it)
      try { const where = await tauri.core.invoke('save_download', { name: 'my-hex.hexpack', text }); say(`saved to ${where.split(/[\\/]/).slice(-2).join('/')}`); }
      catch (e) { say(`couldn't save: ${e}`, 'error'); }
      return;
    }
    const a = h('a', { href: URL.createObjectURL(new Blob([text], { type: 'application/json' })), download: 'my-hex.hexpack' });
    document.body.append(a); a.click(); a.remove();
  }
  function importFile() {
    const input = h('input', { type: 'file', accept: '.hexpack,.json' });
    input.onchange = async () => {
      try { const p = JSON.parse(await input.files[0].text()); if (p.version !== 1) throw new Error('not a Hex pack'); model.replace(p); open('welcome'); }
      catch (e) { say(`that file didn't open: ${e.message}`, 'error'); }
    };
    input.click();
  }

  // ---- drawing everything
  function render() {
    renderLib(); renderBar(); renderBoard(); renderInsp(); renderTimeline();
    if (sel.kind === 'clip' || sel.kind === 'pose' || sel.kind === 'face') liveHold(); else letGo();
    requestAnimationFrame(() => { findEyes(); renderHandles(); });
  }

  // keys: space plays, delete removes, ⌘Z undoes
  root.addEventListener('keydown', (e) => {
    if (e.target.matches('input, select, textarea')) return;
    if (e.key === 'Escape') { closeMenu(); if (tsel.size) { tsel.clear(); renderTimeline(); } return; }
    if ((e.metaKey || e.ctrlKey) && e.key.toLowerCase() === 'z') { e.preventDefault(); e.shiftKey ? model.redo() : model.undo(); return; }
    if (e.key === ' ') { e.preventDefault(); playing ? stop() : play(); return; }
    const c = currentClip();
    if (!c || sel.kind !== 'clip') return;
    const mod = e.metaKey || e.ctrlKey;
    const ids = tsel.size ? new Set(tsel) : new Set([sel.key || sel.event].filter(Boolean));
    if (e.key === 'Backspace' || e.key === 'Delete') { if (ids.size) { e.preventDefault(); deleteItems(c, ids); } return; }
    if (mod && e.key.toLowerCase() === 'd') { e.preventDefault(); if (ids.size) duplicateItems(c, ids); return; }
    if (mod && e.key.toLowerCase() === 'c') { copyPicked(c); return; }
    if (mod && e.key.toLowerCase() === 'v') { e.preventDefault(); pastePose(c, playhead); return; }
    if (mod) return;
    if (e.key === 'ArrowLeft' || e.key === 'ArrowRight') {
      e.preventDefault();
      const by = (e.key === 'ArrowLeft' ? -1 : 1) * (e.shiftKey ? 0.25 : 0.05);
      if (ids.size) { // nudge what's picked
        if (transient) commitSilently();
        const cc = currentClip(), items = [...cc.keys, ...cc.events].filter((x) => ids.has(x.id));
        const dt = Math.max(by, -Math.min(...items.map((x) => x.t)));
        for (const x of items) x.t = +(x.t + dt).toFixed(2);
        const last = Math.max(...items.map((x) => x.t));
        if (last > cc.length) cc.length = +last.toFixed(2);
        const k = cc.keys.find((x) => x.id === sel.key);
        if (k) playhead = k.t;
        commit('nudge');
      } else { playhead = +clamp(playhead + by, 0, c.length).toFixed(2); selectAtPlayhead(); render(); }
      return;
    }
    const jump = (t) => { stop(); playhead = t; selectAtPlayhead(); tsel.clear(); const k = keyHere(c); if (k) tsel.add(k.id); render(); };
    const times = c.keys.map((k) => k.t).sort((a, b) => a - b);
    if (e.key === ',') { const t = [...times].reverse().find((x) => x < playhead - 0.001); jump(t ?? 0); return; }
    if (e.key === '.') { const t = times.find((x) => x > playhead + 0.001); jump(t ?? c.length); return; }
    if (e.key === 'Home') { e.preventDefault(); jump(0); return; }
    if (e.key === 'End') { e.preventDefault(); jump(c.length); return; }
    if (e.key === 'p' || e.key === 'P') { addKey(); return; }
    if (e.key === '=' || e.key === '+') { setZoom(tlGeom.pps * 1.5); return; }
    if (e.key === '-') { setZoom(tlGeom.pps / 1.5); return; }
    if (e.key === '0') { setZoom(null); return; }
  });
  root.tabIndex = -1;

  let shown = false;
  everyFrame((dt) => {
    if (!shown) return;
    const c = currentClip();
    if (playing && c) {
      playhead = H.customPlaying() < 0 ? c.length : (performance.now() / 1000 - playStart) % (c.loop ? c.length : 1e9);
      if (H.customPlaying() < 0 && !c.loop) stop();
      movePlayhead();
    }
    H.look(0, 0, 0);
    H.tick(dt);
    H.draw(ctx);
    // the handles follow his eyes (a moment after a change; not while one's being dragged)
    const now = performance.now();
    if (!drag && !playing && now - measuredAt > 350 && (sel.kind === 'clip' || sel.kind === 'pose' || sel.kind === 'face')) {
      measuredAt = now;
      blinkOk = false;
      if (findEyes()) renderHandles();
      blinkOk = true;
    }
  });

  return {
    show(on) {
      shown = on;
      if (on) { syncLook(); render(); askBoard(); root.focus(); } else { stop(); letGo(); }
    },
  };
}
