// "Yerleştir" panel: put a vehicle on the main base's pad ("Rampaya koy": no ground click,
// rockets stand only there), add components (wind...) to the ground, list them, edit the
// selected one. Editors are generated from scene/placements.js placementTypes, so a new type
// gets its sliders for free. Plain DOM; main.js owns the data and the picking.
//
// opts: {
//   addOptions: [{ value, label }]          what "Ekle" offers ('vehicle:<key>' or a type name)
//   getList(): placements, getSelected(): id | null, describe(p): { name, where }
//   onArm(value | null)                      next ground click adds `value`
//   onSelect(id), onField(id, key, value), onMove(id), onAim(id) (redraw a wind with the mouse),
//   onFocus(id), onRemove(id), onClose()
//   extra(p): html | ''                      extra block under the editor (physics flight)
//   onExtra(id, cmd, value?)                 a button[data-extra] was clicked / a select[data-extra] changed
// }

import { placementTypes } from '../scene/placements.js';

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);

export function createPlacePanel(root, opts) {
  root.innerHTML = `
    <header><strong>Yerleştir</strong><button type="button" data-act="close" aria-label="Kapat">×</button></header>
    <div class="add">
      <label>Ekle <select data-act="kind">${opts.addOptions.map((o) => `<option value="${esc(o.value)}">${esc(o.label)}</option>`).join('')}</select></label>
      <button type="button" data-act="arm">Yere koy</button>
    </div>
    <p class="hint" data-out="hint" aria-live="polite"></p>
    <ul class="list" aria-label="Yerleştirilenler"></ul>
    <div class="editor"></div>`;
  const $ = (s) => root.querySelector(s);
  const kind = $('[data-act=kind]'), armBtn = $('[data-act=arm]'), list = $('.list'), editor = $('.editor');
  let armed = null;

  $('[data-act=close]').addEventListener('click', () => opts.onClose());
  // vehicles go straight onto the base's pad; components wait for a ground click
  const armLabel = () => (kind.value.startsWith('vehicle:') ? 'Rampaya koy' : 'Yere koy');
  armBtn.textContent = armLabel();
  armBtn.addEventListener('click', () => opts.onArm(armed ? null : kind.value));
  kind.addEventListener('change', () => {
    if (!armed) armBtn.textContent = armLabel();
    else opts.onArm(kind.value.startsWith('vehicle:') ? null : kind.value);
  });
  list.addEventListener('click', (e) => {
    const b = e.target.closest('[data-id]');
    if (b) opts.onSelect(b.dataset.id);
  });
  editor.addEventListener('input', (e) => {
    const el = e.target.closest('[data-key]');
    if (!el) return;
    const id = opts.getSelected();
    opts.onField(id, el.dataset.key, Number(el.value));
    // Keep the slider and the number box of a field in step.
    for (const other of editor.querySelectorAll(`[data-key="${el.dataset.key}"]`)) if (other !== el) other.value = el.value;
    const p = opts.getList().find((x) => x.id === id);
    const item = p && list.querySelector(`[data-id="${CSS.escape(id)}"]`);
    if (item) item.textContent = opts.describe(p).name;
  });
  editor.addEventListener('change', (e) => {
    const s = e.target.closest('select[data-extra]');
    if (s) opts.onExtra(opts.getSelected(), s.dataset.extra, s.value);
  });
  editor.addEventListener('click', (e) => {
    const x = e.target.closest('button[data-extra]');
    if (x) return opts.onExtra(opts.getSelected(), x.dataset.extra);
    const b = e.target.closest('button[data-cmd]');
    if (!b) return;
    const id = opts.getSelected();
    ({ move: opts.onMove, aim: opts.onAim, focus: opts.onFocus, remove: opts.onRemove })[b.dataset.cmd](id);
  });

  function renderEditor() {
    const p = opts.getList().find((x) => x.id === opts.getSelected());
    if (!p) {
      editor.innerHTML = '';
      return;
    }
    const d = opts.describe(p);
    editor.innerHTML = `
      <h4>${esc(d.name)}</h4>
      <p class="where">${esc(d.where)}</p>
      ${placementTypes[p.type].fields.map((f) => `
        <label class="field"><span>${esc(f.label)}${f.hint ? ` <small>${esc(f.hint)}</small>` : ''}</span>
          <input type="range" min="${f.min}" max="${f.max}" step="${f.step}" value="${p[f.key]}" data-key="${f.key}" aria-label="${esc(f.label)}">
          <input type="number" min="${f.min}" max="${f.max}" step="${f.step}" value="${p[f.key]}" data-key="${f.key}" aria-label="${esc(f.label)} (${esc(f.unit)})">
          <em>${esc(f.unit)}</em></label>`).join('')}
      <div class="cmds">
        ${p.type === 'wind' ? '<button type="button" data-cmd="aim" class="primary" title="Rüzgârın üstüne bas, estiği yöne sürükle">Yönünü çiz</button>' : ''}
        ${p.type === 'vehicle' ? '' : '<button type="button" data-cmd="move" title="Sonraki tıklama taşır; nesneyi sürükleyerek de taşıyabilirsin">Taşı</button>'}
        <button type="button" data-cmd="focus">Kameraya al</button>
        ${p.type === 'vehicle' && p.vehicle === 'current' ? '' : '<button type="button" data-cmd="remove">Sil</button>'}
      </div>
      <div class="extra" data-out="extra">${opts.extra ? opts.extra(p) : ''}</div>`;
  }

  return {
    render() {
      const items = opts.getList(), sel = opts.getSelected();
      list.innerHTML = items.length
        ? items.map((p) => `<li><button type="button" data-id="${esc(p.id)}" class="${p.id === sel ? 'active' : ''}">${esc(opts.describe(p).name)}</button></li>`).join('')
        : '<li class="empty">Henüz bir şey yok. Araç için "Rampaya koy"; rüzgâr için "Yere koy", sonra Dünya\'da bir yere tıkla.</li>';
      renderEditor();
    },
    // Redraw only the extra block (live telemetry), leaving sliders being dragged alone.
    renderExtra() {
      const box = editor.querySelector('[data-out=extra]');
      const p = box && opts.getList().find((x) => x.id === opts.getSelected());
      if (p) box.innerHTML = opts.extra(p);
    },
    setHint(text) {
      $('[data-out=hint]').textContent = text;
    },
    setArmed(value) {
      armed = value;
      armBtn.classList.toggle('active', Boolean(value));
      if (value && [...kind.options].some((o) => o.value === value)) kind.value = value;
      armBtn.textContent = value ? 'Vazgeç' : armLabel();
    },
  };
}
