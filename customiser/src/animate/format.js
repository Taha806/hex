// Hex packs: the bytes the engine loads (core/src/pet_custom.h has the format), and the names behind its numbers.

export const CHANNELS = [ // the engine's pose channels (PoseCh), with the range the editor offers
  { key: 'LID_T', label: 'Top lid', min: 0, max: 1, group: 'Lids' },
  { key: 'LID_T_ANG', label: 'Top lid slant', min: -1, max: 1, group: 'Lids' },
  { key: 'LID_T_CRV', label: 'Top lid curve', min: -0.6, max: 0.6, group: 'Lids' },
  { key: 'LID_B', label: 'Bottom lid (high = smile)', min: 0, max: 1, group: 'Lids' },
  { key: 'LID_B_ANG', label: 'Bottom lid slant', min: -1, max: 1, group: 'Lids' },
  { key: 'LID_B_CRV', label: 'Bottom lid curve', min: -0.8, max: 1, group: 'Lids' },
  { key: 'SCALE_X', label: 'Width', min: 0.3, max: 1.8, group: 'Shape' },
  { key: 'SCALE_Y', label: 'Height', min: 0.3, max: 1.8, group: 'Shape' },
  { key: 'PUPIL_SZ', label: 'Pupil size', min: 0, max: 2, group: 'Pupils' },
  { key: 'OFF_Y', label: 'Up / down', min: -0.5, max: 0.5, group: 'Place' },
  { key: 'LOOK_X', label: 'Look left / right', min: -1, max: 1, group: 'Pupils' },
  { key: 'LOOK_Y', label: 'Look up / down', min: -1, max: 1, group: 'Pupils' },
  { key: 'SHIVER', label: 'Shiver', min: 0, max: 1, group: 'Shape' },
  { key: 'TILT', label: 'Tilt', min: -40, max: 40, group: 'Shape', unit: '°' },
  { key: 'ROLL', label: 'Head roll', min: -30, max: 30, group: 'Head', unit: '°' },
  { key: 'HEAD_X', label: 'Head turn', min: -1, max: 1, group: 'Head' },
  { key: 'HEAD_Y', label: 'Head nod', min: -1, max: 1, group: 'Head' },
  { key: 'LEAN', label: 'Lean in / back', min: 0.7, max: 1.4, group: 'Head' },
  { key: 'FLAT_T', label: 'Flat top', min: 0, max: 1, group: 'Shape' },
  { key: 'FLAT_B', label: 'Flat bottom', min: 0, max: 1, group: 'Shape' },
  { key: 'CHEV', label: 'Squeeze shut  > <', min: 0, max: 1, group: 'Shape' },
  { key: 'FLAT_IN', label: 'Flat inner side', min: 0, max: 1, group: 'Shape' },
  { key: 'SPREAD', label: 'Further apart', min: -0.4, max: 0.4, group: 'Place' },
  { key: 'POINT', label: 'Pointed corner', min: 0, max: 1, group: 'Shape' },
];
export const CH = Object.fromEntries(CHANNELS.map((c, i) => [c.key, i]));
export const N = CHANNELS.length; // 24; a pose is [left[24], right[24]]

export const EASE = { LINEAR: 0, STEP: 1, BEZIER: 2, SPRING: 3 };
export const EASES = [ // presets for the curve between two keys
  { name: 'Smooth', ease: EASE.BEZIER, h: [0.42, 0, 0.58, 1] },
  { name: 'Ease out', ease: EASE.BEZIER, h: [0.16, 1, 0.3, 1] },
  { name: 'Ease in', ease: EASE.BEZIER, h: [0.7, 0, 0.84, 0] },
  { name: 'Snappy', ease: EASE.BEZIER, h: [0.2, 0.9, 0.1, 1] },
  { name: 'Overshoot', ease: EASE.BEZIER, h: [0.34, 1.56, 0.64, 1] },
  { name: 'Anticipate', ease: EASE.BEZIER, h: [0.36, -0.5, 0.6, 1] },
  { name: 'Spring', ease: EASE.SPRING, h: [0, 0, 1, 1] },
  { name: 'Linear', ease: EASE.LINEAR, h: [0, 0, 1, 1] },
  { name: 'Hold', ease: EASE.STEP, h: [0, 0, 1, 1] },
];

export const TRIGGERS = [ // pet_custom.h TRIG_*
  { id: 0, name: 'Poked', icon: '👆' }, { id: 1, name: 'Double-tapped', icon: '✌️' }, { id: 2, name: 'Stroked', icon: '🤚' },
  { id: 3, name: 'Shaken', icon: '〰️' }, { id: 4, name: 'Flicked', icon: '💨' }, { id: 5, name: 'A loud noise', icon: '🔊' },
  { id: 6, name: 'Gets cold', icon: '❄️' }, { id: 7, name: 'Power button', icon: '⏻' }, { id: 8, name: 'Wakes up', icon: '🌅' },
  { id: 9, name: 'Falls asleep', icon: '🌙' }, { id: 10, name: 'Music starts', icon: '🎵', also: true },
  { id: 11, name: 'A voice command', icon: '🗣️', also: true, detail: 'voice' }, { id: 12, name: 'Alarm or timer rings', icon: '⏰', also: true },
  { id: 13, name: 'Plugged in', icon: '🔌' }, { id: 14, name: 'At a time of day', icon: '🕒', detail: 'time' },
];
export const VOICE = ['', 'What time is it', 'Set a timer', 'Time left', 'Stop', 'Mute', 'Unmute', 'Go to sleep', 'Praise',
  'Good morning', 'Roll a dice', 'Flip a coin', 'Yes or no', 'Stopwatch', 'Stop the stopwatch', 'Show the stopwatch', 'Focus',
  'Take a break', 'Set an alarm', 'Alarm off', 'Show alarms', 'Snooze', 'Remind me', 'Remind me at', 'Reminder off', 'My alarms', 'Dial'];
export const MOODS = ['Cheerful', 'Playful', 'Curious', 'Content', 'Dreamy', 'Bored', 'Sleepy', 'Grumpy', 'Lonely'];
export const FACES = ['Neutral', 'Happy', 'Joy', 'Sad', 'Angry', 'Surprised', 'Scared', 'Suspicious', 'Curious', 'Sleepy', 'Asleep',
  'Dizzy', 'Wink', 'Anxious', 'Annoyed', 'Love', 'Bored', 'Proud', 'Pouty', 'Excited', 'Laughing'];
export const SOUNDS = ['Tick', 'Click', 'Beep', 'Set', 'Chime', 'Boop', 'Mm-hm', 'Huh?', 'Ting', 'Whistle', 'Bang', 'Crackle', 'Hello',
  'Giggle', 'Yawn', 'Eep', 'Hmph', 'Done'];

// one-shot actions on the action track (the story keys' ACT_* numbers), with what their values mean
export const ACTIONS = [
  { act: 1, name: 'Blink', icon: '◡', a: ['hold', 0.1, 0, 2], b: ['slowness', 1, 0.3, 4] },
  { act: 2, name: 'Bounce', icon: '⤒', a: ['kick', 1, -3, 3] },
  { act: 20, name: 'Wobble one eye', icon: '≈', a: ['kick', 1, -3, 3], b: ['eye (−1 left, 0 both, 1 right)', 0, -1, 1, 1] },
  { act: 4, name: 'Shiver', icon: '≋', a: ['seconds', 0.6, 0, 4], b: ['amount', 0.5, 0, 1] },
  { act: 3, name: 'Glance about', icon: '↔', a: ['looks', 2, 1, 6, 1] },
  { act: 7, name: 'Look at', icon: '◎', a: ['x', 0.6, -1, 1], b: ['y', 0, -1, 1], c: ['glide (s)', 0, 0, 2] },
  { act: 8, name: 'Pupils to', icon: '•', a: ['x', 0.5, -1, 1], b: ['y', 0, -1, 1], c: ['glide (s)', 0.2, 0, 2] },
  { act: 14, name: 'Let go of looks', icon: '⟲' },
  { act: 12, name: 'Head jolt', icon: '↯', a: ['turn', 2, -6, 6], b: ['nod', 0, -6, 6] },
  { act: 13, name: 'Cross-eyed', icon: '⨯', a: ['seconds', 1, 0, 4] },
  { act: 17, name: 'Buzz', icon: '⧓', a: ['strength', 0.6, 0, 1], b: ['seconds', 0.08, 0.01, 1] },
  { act: 18, name: 'Sparkles', icon: '✦', a: ['how many', 6, 1, 20, 1], b: ['size', 1, 0.3, 2] },
  { act: 21, name: 'Twinkle', icon: '✧', a: ['eye (−1 left, 0 both, 1 right)', 1, -1, 1, 1], b: ['size', 1, 0.3, 2] },
  { act: 23, name: 'Heart eyes', icon: '♥', a: ['seconds', 2, 0.3, 6] },
  { act: 19, name: 'Sound', icon: '♪', a: ['sound', 5, 0, 17, 1, SOUNDS] },
];
export const ACTION = Object.fromEntries(ACTIONS.map((a) => [a.act, a]));

// ---- writing a pack
class Writer {
  constructor() { this.b = []; }
  u8(v) { this.b.push(v & 255); }
  u16(v) { this.u8(v); this.u8(v >> 8); }
  u32(v) { this.u16(v & 0xffff); this.u16((v >>> 16) & 0xffff); }
  f32(v) { const d = new DataView(new ArrayBuffer(4)); d.setFloat32(0, +v || 0, true); for (let i = 0; i < 4; i++) this.u8(d.getUint8(i)); }
  name(s) { const t = new TextEncoder().encode(String(s || '').slice(0, 23)); this.u8(t.length); for (const c of t) this.u8(c); }
  section(tag, w) { this.u8(tag); this.u32(w.b.length); this.b.push(...w.b); }
}
const fnv1a = (bytes) => { let h = 2166136261; for (const c of bytes) h = Math.imul(h ^ c, 16777619) >>> 0; return h >>> 0; };

/** pack: { poses: [{name, v:[left[24], right[24]]}], faces: [{face, onlyMine, pose}], clips: [{name, length, loop, soft,
 *  keys:[{t, pose, ease, h:[x1,y1,x2,y2]}], events:[{t, act, a, b, c}]}], builtinIdle:[...], idles:[{clip, weight, moods, audience}],
 *  rules:[{trigger, detail, action, target, mode, chance, cooldown, awake, asleep, from, to}], redos:[{story, clip}] }, neutral: the
 *  neutral pose (values equal to it aren't written). */
export function writePack(pk, neutral) {
  const poses = new Writer();
  poses.u16(pk.poses.length);
  for (const p of pk.poses) {
    const vals = [];
    for (let c = 0; c < N; c++) {
      const l = p.v[0][c], r = p.v[1][c];
      if (Math.abs(l - r) < 1e-5) { if (Math.abs(l - neutral[0][c]) > 1e-5 || Math.abs(r - neutral[1][c]) > 1e-5) vals.push([c, 0, l]); }
      else { vals.push([c, 2, l], [c, 1, r]); } // (2 = screen-left eye = its "left" slot, 1 = screen-right)
    }
    poses.name(p.name); poses.u8(vals.length);
    for (const [c, e, v] of vals) { poses.u8(c); poses.u8(e); poses.f32(v); }
  }
  const faces = new Writer();
  faces.u8(pk.faces.length);
  for (const f of pk.faces) { faces.u8(f.face); faces.u8(f.onlyMine ? 1 : 0); faces.u16(f.pose); }
  const clips = new Writer();
  clips.u16(pk.clips.length);
  for (const c of pk.clips) {
    clips.name(c.name); clips.f32(c.length); clips.u8((c.loop ? 1 : 0) | (c.soft ? 2 : 0) | (c.life ? 4 : 0) | (c.over ? 8 : 0)); // (pet_custom.h: 4 his life on top, 8 over his face)
    clips.u16(c.keys.length);
    for (const k of c.keys) { clips.f32(k.t); clips.u16(k.pose); clips.u8(k.ease); for (const x of k.h) clips.f32(x); }
    clips.u16(c.events.length);
    for (const e of c.events) { clips.f32(e.t); clips.u8(e.act); clips.f32(e.a || 0); clips.f32(e.b || 0); clips.f32(e.c || 0); }
    clips.u16(0); // (channel tracks: not made by this version)
  }
  const idles = new Writer();
  idles.u8(pk.builtinIdle.length);
  for (const w of pk.builtinIdle) idles.f32(w);
  idles.u16(pk.idles.length);
  for (const i of pk.idles) { idles.u16(i.clip); idles.f32(i.weight); idles.u16(i.moods || 0); idles.u8(i.audience ? 1 : 0); }
  const rules = new Writer();
  rules.u16(pk.rules.length);
  for (const r of pk.rules) {
    rules.u8(r.trigger); rules.u16(r.detail ?? -1); rules.u8(r.action); rules.u16(r.target); rules.u8(r.mode);
    rules.u8(r.chance); rules.u16(r.cooldown); rules.u8((r.awake ? 1 : 0) | (r.asleep ? 2 : 0)); rules.u16(r.from || 0); rules.u16(r.to || 0);
  }
  const redos = new Writer();
  redos.u16(pk.redos.length);
  for (const r of pk.redos) { redos.u16(r.story); redos.u16(r.clip); }

  const body = new Writer();
  body.section(1, poses); body.section(2, faces); body.section(3, clips); body.section(4, idles); body.section(5, rules); body.section(6, redos);
  const out = new Writer();
  out.u8(72); out.u8(88); out.u8(80); out.u8(1); // "HXP" 1
  out.u32(body.b.length); out.u32(fnv1a(body.b));
  out.b.push(...body.b);
  return new Uint8Array(out.b);
}

// ---- evaluating a clip (as the engine does, for scrubbing the timeline)
export function ease(e, h, u) {
  u = Math.min(1, Math.max(0, u));
  if (e === EASE.STEP) return u < 1 ? 0 : 1;
  if (e === EASE.SPRING) return u >= 1 ? 1 : 1 - Math.exp(-6 * u) * (Math.cos(7.5 * u) + 0.8 * Math.sin(7.5 * u)); // (pet_custom.cpp: a spring let go from rest)
  if (e === EASE.BEZIER) {
    const bz = (a, b, s) => { const m = 1 - s; return 3 * m * m * s * a + 3 * m * s * s * b + s * s * s; };
    let lo = 0, hi = 1, s = u;
    for (let i = 0; i < 24; i++) { s = (lo + hi) / 2; if (bz(h[0], h[2], s) < u) lo = s; else hi = s; }
    return bz(h[1], h[3], s);
  }
  return u;
}
/** The pose of a clip (keys with their own poses: {t, v, ease, h}) at time t. */
export function poseAt(keys, t) {
  if (!keys.length) return null;
  keys = keys.slice().sort((a, b) => a.t - b.t); // (in time order, as the engine plays them)
  let i = 0;
  while (i + 1 < keys.length && keys[i + 1].t <= t) i++;
  const A = keys[i], B = keys[i + 1];
  if (!B || t <= A.t) return A.v.map((e) => e.slice());
  const u = ease(A.ease, A.h, (t - A.t) / Math.max(1e-4, B.t - A.t));
  return A.v.map((e, ei) => e.map((x, c) => x + (B.v[ei][c] - x) * u));
}
// The lower lid's cut, as the engine draws it (pet.cpp cheekOf): only an in-between of LID_B. The engine never
// lets a clip show more of it than the two poses it's travelling between, so a paused view there must ask him.
const sm01 = (a, b, x) => { const u = Math.min(1, Math.max(0, (x - a) / (b - a))); return u * u * (3 - 2 * u); };
const cheekOf = (l) => { l = Math.min(1, Math.max(0, l)); return Math.min(l * 1.8, 0.85) * (1 - sm01(0.45, 0.9, l)); };
/** True if, at time t between two keys, the engine caps the lower lid's cut (so a held pose would differ). */
export function cutCapped(keys, t) {
  if (keys.length < 2) return false;
  keys = keys.slice().sort((a, b) => a.t - b.t);
  let i = 0;
  while (i + 1 < keys.length && keys[i + 1].t <= t) i++;
  const A = keys[i], B = keys[i + 1];
  if (!B || t <= A.t) return false;
  const v = poseAt(keys, t);
  return [0, 1].some((e) => cheekOf(v[e][3]) > Math.max(cheekOf(A.v[e][3]), cheekOf(B.v[e][3])) + 1e-4);
}
