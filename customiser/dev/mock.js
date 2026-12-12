// A stand-in for the native side (window.__TAURI__) with a pretend Hex on the cable, so the page can be worked
// on in a browser: serve customiser/ and open dev/index.html. ?offline starts with no Hex plugged in.
(() => {
  const handlers = {};
  const emit = (name, payload) => setTimeout(() => (handlers[name] || []).forEach((f) => f({ payload })), 15);
  const offline = location.search.includes('offline');
  const values = { 'eye.color': 0xffe89a, 'pupil.color': 0x7a5a12, 'pupil.size': 0.4, 'clock.24h': 0, 'sound.volume': 0.6 };
  let muted = false;
  const reply = (line) => {
    const [cmd, ...a] = line.split(' ');
    if (cmd === 'hello') emit('hex', 'hello 3 71 Hex');
    else if (cmd === 'get') { for (const [k, v] of Object.entries(values)) emit('hex', `p ${k} ${v}`); emit('hex', 'end'); }
    else if (cmd === 'set') { values[a[0]] = +a[1]; emit('hex', `ok ${a[0]} ${a[1]}`); }
    else if (cmd === 'state') emit('hex', `state mood=happy asleep=0 battery=81 plugged=1 muted=${+muted} holiday=0 days=12 nights=9 bed=1380 wake=420 id=7 friend=0 playing=0`);
    else if (cmd === 'mute') { muted = a[0] === '1'; emit('hex', `ok mute ${+muted}`); }
    else if (cmd === 'roll') { values['eye.color'] = Math.floor(Math.random() * 0xffffff); emit('hex', 'ok roll'); }
    else if (cmd === 'time') { values['clock.24h'] = a[2] === '24' ? 1 : 0; emit('log', `I (100) clock: clock set ${a[1]} (${a[2]}h)`); }
    else if (cmd === 'pack') {
      if (a[0] === 'begin') emit('hex', 'ok pack begin');
      else if (a[0] === 'd') emit('hex', `ok pack ${a[1]}`);
      else if (a[0] === 'end') emit('hex', 'ok pack loaded 123');
      else if (a[0] === 'info') emit('hex', 'pack 0 00000000');
    }
    else if (cmd === 'play') emit('hex', `ok play ${a[0]}`);
    else if (cmd === 'trigger') emit('hex', `ok trigger ${a[0]} 1`);
    else if (cmd === 'say') emit('log', `I (100) wallclock: say "${a.join(' ')}": command 3`);
  };
  window.__mockSent = [];
  window.__TAURI__ = {
    core: { invoke: async (cmd, a = {}) => {
      if (cmd === 'link_status') return offline ? { connected: false } : { connected: true, port: '/dev/cu.usbmodem1101' };
      if (cmd === 'link_send') { window.__mockSent.push(a.line); reply(a.line); return; }
      if (cmd === 'local_clock') return { tz: null, h24: null };
      if (cmd === 'log') return console.error(a.text);
      if (cmd === 'update_check') return new URLSearchParams(location.search).get('update');  // (?update=0.9.9: a newer one)
      if (cmd === 'update_install') { window.__mockInstalled = (window.__mockInstalled || 0) + 1; return; }
      if (cmd === 'save_download') { window.__mockSaved = a; return `/Users/you/Downloads/${a.name}`; }
    } },
    event: { listen: async (n, f) => { (handlers[n] ||= []).push(f); return () => {}; } },
    window: { getCurrentWindow: () => ({ show: async () => {} }) },
  };
})();
