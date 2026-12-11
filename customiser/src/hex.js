// One live Hex: the engine (engine/hex.wasm, built from the open-source core) running his life and drawing his
// face. Each window makes its own (the pet window's is the real one; the customiser's is a preview).
// The same shape as the website's makeHex (website/src/live.js), plus what the app needs.

import HexEngine from './engine/hex.js';

export const EXPR = { NEUTRAL: 0, HAPPY: 1, JOY: 2, SURPRISED: 5, CURIOUS: 8, WINK: 12, PROUD: 17 };
export const EVENT = { POKE: 1, SHAKE: 2, PET: 7, GIGGLE: 9 };
export const TYPE = { FLOAT: 0, BOOL: 1, ENUM: 2, COLOR: 3 };

export async function makeHex(N, seed = (Math.random() * 0xffffffff) >>> 0) {
  const M = await HexEngine();
  let ptr = M._hex_init(N, seed >>> 0);
  const str = (s, fn) => {
    const len = M.lengthBytesUTF8(s) + 1, p = M._malloc(len);
    M.stringToUTF8(s, p, len);
    try { return fn(p); } finally { M._free(p); }
  };
  const split = (p) => M.UTF8ToString(p).split('|');
  const rollInfo = ([shape, palette, pupil, tier, oneIn]) => ({ shape, palette, pupil, tier, oneIn: +oneIn });

  // the settings table: everything about him that can be changed, by key
  const params = [];
  for (let i = 0, n = M._hex_param_count(); i < n; i++) {
    // (the options are '|'-separated too, so they're everything after the default)
    const [key, label, group, type, min, max, def, ...options] = split(M._hex_param_info(i));
    params.push({ i, key, label, group, type: +type, min: +min, max: +max, def: +def, options: options.length && options[0] ? options : null });
  }
  const byKey = Object.fromEntries(params.map((p) => [p.key, p]));
  // on the desktop he keeps the engine's own sleep habits (the website glue keeps him up for visitors)
  for (const k of ['pers.daysleep', 'pers.bodyclock']) if (byKey[k]) str(k, (p) => M._hex_param(p, byKey[k].def));

  const feedTime = () => M._hex_time(Date.now() / 1000, -new Date().getTimezoneOffset());
  feedTime();
  setInterval(feedTime, 1000);

  let image = null, shapes = null, pupils = null;
  const fromRolls = (field, keep) => {
    const found = new Map();
    for (let seed = 1; seed <= 6000; seed++) {
      const name = H.peek(seed)[field];
      if (found.has(name)) continue;
      const all = H.rolled(seed), values = {};
      for (const q of params) if (keep(q)) values[q.key] = all[q.key];
      found.set(name, values);
    }
    return [...found].map(([name, values]) => ({ name, values }));
  };
  const H = {
    M, N, params, byKey,
    tick(dt) { M._hex_tick(dt); },
    draw(ctx) {
      if (!image || image.data.buffer !== M.HEAPU8.buffer) image = new ImageData(new Uint8ClampedArray(M.HEAPU8.buffer, ptr, N * N * 4), N, N);
      ctx.putImageData(image, 0, 0);
    },
    look(x, y, s) { if (Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(s)) M._hex_look(x, y, s); }, // (a NaN would break his eyes for good)
    touch(down, x, y) { M._hex_touch(down ? 1 : 0, x, y); },
    poke(x, y, s = 0.6) { M._hex_poke(x, y, s); },
    /** His window being dragged: its acceleration in g, screen axes (y up). His eyes jiggle with it. */
    carried(ax, ay) { M._hex_carried(ax, ay); },
    event(ev, intensity = 1) { M._hex_event(ev, intensity); },
    expr(e, hold) { M._hex_expr(e, hold); },
    presence(here) { M._hex_presence(here ? 1 : 0); },
    showTime() { M._hex_show_time(); },
    mute(m) { M._hex_mute(m ? 1 : 0); },
    get(key) { return str(key, (p) => M._hex_param_get(p)); },
    /** Every value, by key. */
    values() {
      const out = {};
      for (const p of params) out[p.key] = H.get(p.key);
      return out;
    },
    /** Sets values ({ key: value }); with `seconds`, as one smooth morph (shapes and switches swap in a blink). */
    set(values, seconds = 0) {
      let staged = false;
      for (const [key, value] of Object.entries(values)) {
        if (!byKey[key] || typeof value !== 'number' || !Number.isFinite(value)) continue; // (keys from a newer or older version)
        str(key, (p) => (seconds > 0 ? M._hex_stage(p, value) : M._hex_param(p, value)));
        staged = true;
      }
      if (staged && seconds > 0) M._hex_commit(seconds);
    },
    // ---- the Animate studio: Hex packs, and his own animations and faces to copy (core/src/pet_custom.h)
    customLoad(bytes) {
      const p = M._malloc(Math.max(1, bytes.length));
      M.HEAPU8.set(bytes, p);
      try { return M._hex_custom_load(p, bytes.length) === 1; } finally { M._free(p); }
    },
    customPlay(i, from = 0) { return (from > 0 ? M._hex_custom_play_from(i, from) : M._hex_custom_play(i)) === 1; },
    /** Paused `at` seconds into an animation, as playing shows it there (its actions too); still until stop/hold/play. */
    customSeek(i, at) { return M._hex_custom_seek(i, at) === 1; },
    customStop() { M._hex_custom_stop(); },
    customPlaying() { return M._hex_custom_playing(); },
    /** Holds a pose still ([left[24], right[24]]), or lets go (null). */
    hold(pose) {
      if (!pose) { M._hex_custom_hold(0); return; }
      const p = M._malloc(48 * 4);
      M.HEAPF32.set([...pose[0], ...pose[1]], p >> 2);
      M._hex_custom_hold(p);
      M._free(p);
    },
    trigger(t, d = -1) { return M._hex_custom_trigger(t, d) === 1; },
    stories() {
      const out = [];
      for (let id = 0, n = M._hex_story_count(); id < n; id++) {
        const s = M.UTF8ToString(M._hex_story_name(id));
        if (s) { const [group, name] = s.split('|'); out.push({ id, group, name }); }
      }
      return out;
    },
    storyKeys(id) {
      const p = M._malloc(7 * 4 * 128), n = Math.min(128, M._hex_story_keys(id, p, 128)), out = [];
      for (let i = 0; i < n; i++) {
        const f = M.HEAPF32.subarray((p >> 2) + 7 * i, (p >> 2) + 7 * i + 7);
        out.push({ at: f[0], face: Math.round(f[1]), speed: f[2], act: Math.round(f[3]), a: f[4], b: f[5], c: f[6] });
      }
      M._free(p);
      return out;
    },
    faceName(i) { return M.UTF8ToString(M._hex_face_name(i)); },
    facePose(i) {
      const p = M._malloc(48 * 4);
      M._hex_face_pose(i, p);
      const f = Array.from(M.HEAPF32.subarray(p >> 2, (p >> 2) + 48));
      M._free(p);
      return [f.slice(0, 24), f.slice(24)];
    },
    /** His moods, by name (as the board's "state" gives them) -> expression number. */
    exprs() {
      const out = {};
      for (let i = 0, n = M._hex_expr_count?.() ?? 0; i < n; i++) out[M.UTF8ToString(M._hex_expr_name(i)).toLowerCase()] = i;
      return out;
    },
    presets() {
      const out = [];
      for (let i = 0, n = M._hex_preset_count(); i < n; i++) out.push(M.UTF8ToString(M._hex_preset_name(i)));
      return out;
    },
    /** The values preset `i` gives him (his look only), by key. */
    presetValues(i) {
      const p = M._hex_preset_values(i) >> 2, out = {};
      for (const q of params) out[q.key] = M.HEAPF32[p + q.i];
      return out;
    },
    /** What roll(seed) would give, without doing it. */
    peek(seed) { return rollInfo(split(M._hex_roll_peek(seed >>> 0))); },
    /** The values roll(seed) would morph him into, by key. */
    rolled(seed) {
      const p = M._hex_roll_values(seed >>> 0) >> 2, out = {};
      for (const q of params) out[q.key] = M.HEAPF32[p + q.i];
      return out;
    },
    /** The engine's ready-made eye shapes (the ones a roll picks from): [{ name, values }], values being his
     *  whole outline and layout (Layout and Shape), by key. Found by peeking at rolls, so they're the engine's own. */
    shapes() { return shapes ??= fromRolls('shape', (q) => q.group === 'Layout' || q.group === 'Shape'); },
    /** The same for pupils: each pupil style with the size, width and resting place a roll gives it. */
    pupils() { return pupils ??= fromRolls('pupil', (q) => q.group === 'Pupil' && q.key !== 'pupil.color' && q.key !== 'pupil.odd' && q.key !== 'pupil.color2'); },
    /** A new screen size: the same Hex, carried over. */
    resize(n) {
      if (n === H.N) return;
      H.N = N = n; image = null;
      ptr = M._hex_resize(n, seed >>> 0);
    },
    /** New eyes, with the reveal. */
    roll(seed) { return rollInfo(split(M._hex_roll(seed >>> 0))); },
    boot(oneIn = 1) { M._hex_play_boot(oneIn); },
    wakeup() { M._hex_play_wakeup(); },
    powerOn() { M._hex_play_poweron(); },

    // his memory, as base64 text
    memoryDue() { return M._hex_memory_due() !== 0; },
    memorySave() {
      const p = M._hex_memory_save(), n = M._hex_memory_len();
      let s = '';
      for (const b of M.HEAPU8.subarray(p, p + n)) s += String.fromCharCode(b);
      return btoa(s);
    },
    memoryLoad(b64) {
      if (!b64) return false;
      try {
        const bin = atob(b64.trim());
        const p = M._hex_memory_buf();
        if (bin.length > 16384) return false;
        for (let i = 0; i < bin.length; i++) M.HEAPU8[p + i] = bin.charCodeAt(i);
        return M._hex_memory_load(bin.length) === 1;
      } catch { return false; }
    },

    /** His sounds, mono 16-bit, `frames` long. */
    audio(frames, rate) {
      const p = M._hex_audio(frames, rate) >> 1;
      return M.HEAP16.subarray(p, p + frames);
    },
  };
  return H;
}

/** A random look that's fine for everyday (no star pupils). */
export function rollSeed(H) {
  for (let i = 0; i < 64; i++) {
    const seed = (Math.random() * 0xffffffff) >>> 0;
    if (H.peek(seed).pupil !== 'Star') return seed;
  }
  return 1;
}

/** Runs `step(dt)` every frame while the page is visible. */
export function everyFrame(step) {
  let raf = 0, prev = 0;
  const frame = (t) => {
    raf = requestAnimationFrame(frame);
    const dt = prev ? Math.min(0.1, (t - prev) / 1000) : 1 / 60;
    prev = t;
    step(dt);
  };
  const run = () => { if (!raf && !document.hidden) { prev = 0; raf = requestAnimationFrame(frame); } };
  document.addEventListener('visibilitychange', () => { if (document.hidden) { cancelAnimationFrame(raf); raf = 0; } else run(); });
  run();
}

/** Plays his sounds through Web Audio: small buffers scheduled back to back, just ahead of now. */
export function makeSpeaker(H) {
  let ctx = null, until = 0;
  const RATE = 44100, CHUNK = 1024;
  const start = () => {
    if (!ctx) { ctx = new AudioContext({ sampleRate: RATE, latencyHint: 'interactive' }); until = 0; }
    if (ctx.state === 'suspended') ctx.resume();
  };
  return {
    start,
    pump() {
      if (!ctx || ctx.state !== 'running') return;
      if (until < ctx.currentTime) until = ctx.currentTime + 0.02;
      while (until < ctx.currentTime + 0.09) {
        const pcm = H.audio(CHUNK, RATE);
        const buf = ctx.createBuffer(1, CHUNK, RATE), ch = buf.getChannelData(0);
        for (let i = 0; i < CHUNK; i++) ch[i] = pcm[i] / 32768;
        const src = ctx.createBufferSource();
        src.buffer = buf; src.connect(ctx.destination); src.start(until);
        until += CHUNK / RATE;
      }
    },
  };
}
