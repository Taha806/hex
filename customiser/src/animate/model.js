// The Animate studio's project: everything the owner made, kept on this computer (and exported to files),
// turned into a Hex pack for the board and the preview. Undo/redo keeps snapshots.

import { N, EASE, ACTION, writePack } from './format.js';

const KEY = 'hex-animate-v1';
let uid = Date.now() % 1e6;
export const newId = (p = 'x') => `${p}${(uid++).toString(36)}`;

export function emptyProject() {
  return { version: 1, poses: [], clips: [], faces: {}, builtinIdle: {}, idles: [], rules: [] };
}

export function makeModel(engine) {
  let project = load() || emptyProject();
  const history = [JSON.stringify(project)];
  let at = 0;
  const listeners = new Set();

  function load() {
    try { const p = JSON.parse(localStorage.getItem(KEY) || 'null'); return p && p.version === 1 ? { ...emptyProject(), ...p } : null; } catch { return null; }
  }
  function changed(why = 'edit', record = true) {
    localStorage.setItem(KEY, JSON.stringify(project));
    if (record) {
      const snap = JSON.stringify(project);
      if (snap !== history[at]) { history.splice(at + 1); history.push(snap); if (history.length > 120) history.shift(); at = history.length - 1; }
    }
    for (const f of listeners) f(why);
  }

  // ---- his own animations and faces, from the engine (to show, copy and redo)
  const stories = engine.stories(); // [{id, group, name}]
  function storyClip(id) {
    const s = stories.find((x) => x.id === id);
    const raw = engine.storyKeys(id);
    const keys = [], events = [];
    let len = 0.5;
    for (const k of raw) {
      len = Math.max(len, k.at);
      if (k.face >= 0) keys.push({ id: newId('k'), t: k.at, v: engine.facePose(k.face), ease: EASE.SPRING, h: [0, 0, 1, 1], name: engine.faceName(k.face) });
      if (ACTION[k.act]) events.push({ id: newId('e'), t: k.at, act: k.act, a: k.a, b: k.b, c: k.c });
    }
    if (!keys.length || keys[0].t > 0) keys.unshift({ id: newId('k'), t: 0, v: engine.facePose(0), ease: EASE.SPRING, h: [0, 0, 1, 1], name: 'Neutral' });
    // (his own: his life always carried on over them; and one that never changes his face plays over whatever face he has)
    const facesOwn = raw.some((k) => k.face >= 0);
    return { id: newId('c'), name: s ? s.name : 'Animation', length: +len.toFixed(2), loop: false, soft: false, life: true, over: !facesOwn, keys, events, story: id };
  }

  // ---- the pack
  // (extra: a clip to put in as well without it being saved, such as one of his opened to play; never a redo)
  function pack(extra = null) {
    const poses = [], seen = new Map();
    const poseIndex = (v, name) => {
      const k = JSON.stringify(v.map((e) => e.map((x) => +x.toFixed(4))));
      if (!seen.has(k)) { seen.set(k, poses.length); poses.push({ name: name || `pose ${poses.length + 1}`, v }); }
      return seen.get(k);
    };
    const clips = project.clips.filter((c) => c.keys.length || c.events.length);
    if (extra && !clips.includes(extra)) clips.push(extra);
    const clipIndex = new Map(clips.map((c, i) => [c.id, i]));
    const out = {
      poses,
      faces: Object.entries(project.faces).map(([face, f]) => ({ face: +face, onlyMine: !!f.onlyMine, pose: poseIndex(f.v, `face ${face}`) })),
      clips: clips.map((c) => ({
        name: c.name, length: c.length, loop: c.loop, soft: false, life: !!c.life, over: !!c.over, // (soft never: what you see paused is what plays)
        keys: c.keys.slice().sort((a, b) => a.t - b.t).map((k) => ({ t: k.t, pose: poseIndex(k.v, k.name), ease: k.ease, h: k.h })),
        events: c.events.slice().sort((a, b) => a.t - b.t),
      })),
      builtinIdle: (() => {
        const n = stories.filter((s) => s.id < 64).length, w = [];
        for (let i = 0; i < n; i++) w.push(project.builtinIdle[i] ?? 1);
        return w.every((x) => x === 1) ? [] : w;
      })(),
      idles: project.idles.filter((i) => clipIndex.has(i.clip)).map((i) => ({
        clip: clipIndex.get(i.clip), weight: i.weight, audience: i.audience, moods: (i.moods || []).reduce((m, k) => m | (1 << k), 0),
      })),
      rules: project.rules.filter((r) => r.action === 'face' || clipIndex.has(r.target)).map((r) => ({
        trigger: r.trigger, detail: r.detail ?? -1, action: r.action === 'face' ? 1 : 0,
        target: r.action === 'face' ? r.target : clipIndex.get(r.target), mode: r.mode === 'also' ? 1 : 0,
        chance: r.chance, cooldown: r.cooldown, awake: r.awake, asleep: r.asleep, from: r.from || 0, to: r.to || 0,
      })),
      redos: clips.filter((c) => c.story != null && c !== extra).map((c) => ({ story: c.story, clip: clipIndex.get(c.id) })),
    };
    return writePack(out, engine.facePose(0));
  }

  return {
    get project() { return project; },
    stories, storyClip, pack,
    on(f) { listeners.add(f); return () => listeners.delete(f); },
    changed,
    undo() { if (at > 0) { project = JSON.parse(history[--at]); changed('undo', false); } },
    redo() { if (at < history.length - 1) { project = JSON.parse(history[++at]); changed('redo', false); } },
    canUndo: () => at > 0, canRedo: () => at < history.length - 1,
    replace(p) { project = { ...emptyProject(), ...p, version: 1 }; changed('import'); },
    clip: (id) => project.clips.find((c) => c.id === id),
    redoOf: (story) => project.clips.find((c) => c.story === story),
    blankPose: () => engine.facePose(0),
  };
}
export { N };
