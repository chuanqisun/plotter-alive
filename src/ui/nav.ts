// Shared minimalist top navigation across all multi-page entry points.

export function mountNav(active: 'studio' | 'diagnostics' | 'calibration' | 'benchmark', statusText = ''): void {
  const nav = document.getElementById('app-nav');
  if (!nav) return;

  const items: Array<{ id: typeof active; href: string; label: string }> = [
    { id: 'studio', href: './index.html', label: '01 STUDIO' },
    { id: 'diagnostics', href: './diagnostics.html', label: '02 DIAGNOSTICS' },
    { id: 'calibration', href: './calibration.html', label: '03 CALIBRATION' },
    { id: 'benchmark', href: './benchmark.html', label: '04 BENCHMARK' },
  ];

  nav.innerHTML = `
    <div><strong>PLOTTER-ALIVE</strong> // LINE-US KINETIC ENGINE <span id="nav-status" class="muted">${statusText}</span></div>
    <div class="links">
      ${items.map((it) => `<a href="${it.href}" class="${it.id === active ? 'active' : ''}">${it.label}</a>`).join('')}
    </div>
  `;
}

export function setNavStatus(text: string): void {
  const el = document.getElementById('nav-status');
  if (el) el.textContent = text;
}
