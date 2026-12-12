// "Yörüngede" panel: the spacecraft left in orbit by earlier launches (scene/orbiters.js). One row
// each: name, altitude, light (☀ / ☾ eclipse), battery. Click a row to follow it with the camera
// and read its telemetry in the info card; ✕ takes it off the scene. Hidden while the list is empty.
// Rows are rebuilt only when the list changes; the numbers are refreshed in place (cheap).

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
const tr = (v, d = 0) => (Number.isFinite(v) ? v.toLocaleString('tr-TR', { minimumFractionDigits: d, maximumFractionDigits: d }) : '–');
const rgb = (c) => `rgb(${c.map((v) => Math.round(v * 255)).join(',')})`;

export function createOrbiterPanel(root, { onFocus, onRemove, colorOf }) {
  let ids = '';
  root.addEventListener('click', (e) => {
    const row = e.target.closest('[data-id]');
    if (!row) return;
    if (e.target.closest('[data-act=remove]')) onRemove(row.dataset.id);
    else onFocus(row.dataset.id);
  });
  return {
    // items: [{ o (orbiter), s (orbiterSummary), focused }]
    update(items) {
      root.hidden = !items.length;
      if (!items.length) { ids = ''; return; }
      const key = items.map((x) => x.o.id + x.o.name).join('|');
      if (key !== ids) {
        ids = key;
        root.innerHTML = `<h4>Yörüngede <small>tıkla: izle</small></h4><ol>${items.map(({ o }) => `
          <li data-id="${esc(o.id)}" title="İzle: kamera ve telemetri">
            <span class="dot" style="background:${rgb(colorOf(o))}"></span>
            <span class="nm">${esc(o.name)}</span>
            <span class="v" data-out="alt"></span><span class="v" data-out="light"></span><span class="v" data-out="soc"></span>
            <button type="button" data-act="remove" aria-label="${esc(o.name)}: sahneden kaldır" title="Sahneden kaldır">✕</button>
          </li>`).join('')}</ol>`;
      }
      for (const { o, s, focused } of items) {
        const li = root.querySelector(`[data-id="${CSS.escape(o.id)}"]`);
        if (!li) continue;
        li.classList.toggle('on', Boolean(focused));
        li.querySelector('[data-out=alt]').textContent = `${tr(s.altKm)} km`;
        li.querySelector('[data-out=light]').textContent = s.lit ? '☀' : '☾';
        li.querySelector('[data-out=light]').title = s.lit ? 'Güneşte: paneller şarj ediyor' : 'Tutulmada: batarya besliyor';
        const soc = li.querySelector('[data-out=soc]');
        soc.textContent = `%${tr(s.soc * 100)}`;
        soc.classList.toggle('low', s.soc < 0.3);
      }
    },
  };
}

// Info card for a followed spacecraft.
export function orbiterInfoHtml(o, s, kindName) {
  const age = s.ageS < 3600 ? `${tr(s.ageS / 60)} dk` : s.ageS < 86400 * 2 ? `${tr(s.ageS / 3600, 1)} sa` : `${tr(s.ageS / 86400, 1)} gün`;
  const orb = o.orbit || {};
  return `<strong>${esc(o.name)}</strong> <small>${esc(kindName)} · ${tr(o.mass)} kg</small>` +
    `<br>İrtifa ${tr(s.altKm, 1)} km · hız ${tr(s.speedKms, 2)} km/s` +
    `<br>Yörünge ${tr(s.perigeeKm)} × ${tr(s.apogeeKm)} km · tur ${tr(s.periodMin, 1)} dk` +
    `<br>${s.lit ? '☀ Güneşte: paneller şarj ediyor' : '☾ Tutulmada: batarya besliyor'} · batarya %${tr(s.soc * 100)}` +
    (Number.isFinite(orb.sunlit_fraction) ? `<br><small>Güneşte geçen pay %${tr(orb.sunlit_fraction * 100)} · tur başına ${orb.eclipses ?? '–'} tutulma (fizik)</small>` : '') +
    `<br><small>Ayrılalı ${age}${o.lifetimeDays ? ` · tahmini ömür ${tr(o.lifetimeDays)} gün` : ''} · merkez: Dünya (SOI)</small>`;
}
