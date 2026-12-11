// Light or dark: as the computer is set unless picked with the button in the header (kept). Loaded before the page
// draws, so it never flashes the wrong one.
(() => {
  const KEY = 'hex-theme';
  const sys = matchMedia('(prefers-color-scheme: dark)');
  const pick = () => localStorage.getItem(KEY) || 'auto';
  const apply = () => {
    const p = pick();
    document.documentElement.dataset.theme = p === 'auto' ? (sys.matches ? 'dark' : 'light') : p;
    const b = document.getElementById('theme');
    if (b) {
      const next = { auto: 'dark', dark: 'light', light: 'auto' }[p];
      b.title = `Theme: ${p === 'auto' ? 'as your computer' : p} (click for ${next === 'auto' ? 'as your computer' : next})`;
      b.innerHTML = p === 'auto'
        ? '<svg viewBox="0 0 24 24"><circle cx="12" cy="12" r="8"/><path d="M12 4a8 8 0 0 1 0 16z" fill="currentColor"/></svg>'
        : p === 'dark'
          ? '<svg viewBox="0 0 24 24"><path d="M20 14.5A8 8 0 1 1 9.5 4a6.5 6.5 0 0 0 10.5 10.5z"/></svg>'
          : '<svg viewBox="0 0 24 24"><circle cx="12" cy="12" r="4"/><path d="M12 2v2M12 20v2M2 12h2M20 12h2M4.9 4.9l1.4 1.4M17.7 17.7l1.4 1.4M4.9 19.1l1.4-1.4M17.7 6.3l1.4-1.4"/></svg>';
    }
  };
  apply();
  window.hexTheme = apply; // (app.js: once the header's there)
  sys.addEventListener('change', apply);
  addEventListener('DOMContentLoaded', apply);
  document.addEventListener('click', (e) => {
    if (!e.target.closest || !e.target.closest('#theme')) return;
    localStorage.setItem(KEY, { auto: 'dark', dark: 'light', light: 'auto' }[pick()]);
    apply();
  });
})();
