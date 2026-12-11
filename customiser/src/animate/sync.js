// Sends a Hex pack to the board over the cable (firmware/main/pack.h): "pack begin", base64 chunks of 140 bytes
// each answered "ok pack <n>", "pack end" answered "ok pack loaded". A newer pack while one is going waits its turn.

const b64 = (bytes) => { let s = ''; for (const c of bytes) s += String.fromCharCode(c); return btoa(s); };

export function makeSync({ send, listen, onStatus }) {
  let waiting = null; // { want: RegExp, resolve, reject, timer }
  let busy = false, queued = null, lastSent = null;
  listen((line) => {
    if (!waiting) return;
    if (line.startsWith('err pack')) { const w = waiting; waiting = null; clearTimeout(w.timer); w.reject(new Error(line.slice(4))); }
    else if (waiting.want.test(line)) { const w = waiting; waiting = null; clearTimeout(w.timer); w.resolve(line); }
  });
  const ask = (line, want, ms = 2500) => new Promise((resolve, reject) => {
    waiting = { want, resolve, reject, timer: setTimeout(() => { waiting = null; reject(new Error('Hex didn\'t answer')); }, ms) };
    send(line);
  });

  async function upload(bytes) {
    const n = Math.ceil(bytes.length / 140);
    onStatus({ state: 'sending', progress: 0 });
    await ask(`pack begin ${bytes.length}`, /^ok pack begin/);
    for (let i = 0; i < n; i++) {
      await ask(`pack d ${i} ${b64(bytes.subarray(i * 140, (i + 1) * 140))}`, new RegExp(`^ok pack ${i}$`));
      if (n > 4) onStatus({ state: 'sending', progress: (i + 1) / n });
    }
    await ask('pack end', /^ok pack loaded/, 4000);
  }

  return {
    /** Sends this pack (if it's new); resolves when he has it. */
    async push(bytes, connected) {
      const key = b64(bytes);
      if (!connected) { onStatus({ state: 'offline' }); return; }
      if (key === lastSent) { onStatus({ state: 'synced' }); return; }
      if (busy) { queued = bytes; return; }
      busy = true;
      try {
        await upload(bytes);
        lastSent = key;
        onStatus({ state: 'synced', bytes: bytes.length });
      } catch (e) {
        onStatus({ state: 'error', message: e.message });
      } finally {
        busy = false;
        if (queued) { const q = queued; queued = null; this.push(q, connected); }
      }
    },
    forget() { lastSent = null; },
    /** A pose held live on him (the pose editor), as 48 int16 values (x 500), base64. */
    hold(pose) {
      if (!pose) return send('hold off');
      const q = new Int16Array(48);
      [...pose[0], ...pose[1]].forEach((v, i) => { q[i] = Math.max(-32767, Math.min(32767, Math.round(v * 500))); });
      send(`hold ${b64(new Uint8Array(q.buffer))}`);
    },
  };
}
