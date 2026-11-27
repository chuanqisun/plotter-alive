// Shared minimalist top navigation across index hub, prototypes, and utilities.

export type PageId =
  | 'index'
  | 'studio'
  | 'growth'
  | 'projection'
  | 'intrinsics'
  | 'cv'
  | 'robotics';

export function mountNav(active: PageId, statusText = ''): void {
  const nav = document.getElementById('app-nav');
  if (!nav) return;

  const items: Array<{ id: PageId; href: string; label: string }> = [
    { id: 'index', href: './index.html', label: '00 INDEX' },
    { id: 'studio', href: './studio.html', label: '01 STUDIO' },
    { id: 'growth', href: './growth.html', label: '02 GROWTH' },
    { id: 'projection', href: './projection.html', label: '03 PROJECTION' },
    { id: 'intrinsics', href: './intrinsics.html', label: '04 INTRINSICS' },
    { id: 'cv', href: './cv-utility.html', label: '05 CV' },
    { id: 'robotics', href: './robotics.html', label: '06 ROBOTICS' },
  ];

  nav.innerHTML = `
    <div><strong>PLOTTER-ALIVE</strong> <span id="nav-status" class="muted">${statusText}</span></div>
    <div class="links">
      ${items.map((it) => `<a href="${it.href}" class="${it.id === active ? 'active' : ''}">${it.label}</a>`).join('')}
    </div>
  `;
}

export function setNavStatus(text: string): void {
  const el = document.getElementById('nav-status');
  if (el) el.textContent = text;
}
