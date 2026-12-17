/**
 * ui.js — само презентација: табови во страничната лента (ја прикажува/крие групата панели).
 * Не ја допира логиката на симулацијата; последниот избран таб се памти во sessionStorage.
 */
const tabs = [...document.querySelectorAll('.tab')];
const panels = [...document.querySelectorAll('.sidebar .panel')];

function show(name) {
  tabs.forEach(t => t.setAttribute('aria-selected', String(t.dataset.tab === name)));
  panels.forEach(p => { p.hidden = p.dataset.tab !== name; });
  document.querySelector('.sidebar').scrollTop = 0;
  try { sessionStorage.setItem('tab', name); } catch { /* приватен режим — без памтење */ }
}
tabs.forEach((t, i) => {
  t.addEventListener('click', () => show(t.dataset.tab));
  t.addEventListener('keydown', e => {                       // стрелки лево/десно меѓу табовите
    if (e.key !== 'ArrowRight' && e.key !== 'ArrowLeft') return;
    const n = tabs[(i + (e.key === 'ArrowRight' ? 1 : tabs.length - 1)) % tabs.length]; n.focus(); show(n.dataset.tab);
  });
});
let start = 'joints'; try { start = sessionStorage.getItem('tab') || start; } catch { /* ништо */ }
show(tabs.some(t => t.dataset.tab === start) ? start : 'joints');
