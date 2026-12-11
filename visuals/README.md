# Mergen · Uzay görsel katmanı (`visuals/`)

Ay merkezli, bağımlılıksız 3B uzay sahnesi: Ay (ayrıntılı krater/maria dokusu, kabartma
gölgeleme), Dünya (okyanus parlaması, bulut katmanı, atmosfer), Venüs, Mars, Phobos, Deimos,
iki uydu modeli, yıldız alanı (Samanyolu bandı) ve Güneş ışığı/halesi.

**Bu klasör yalnızca görseldir.** `physics/`, `diagnostics/` ve `ui/` koduna dokunmaz, onları
içe aktarmaz. Hareketler süs amaçlıdır (dairesel yörünge, sabit dönüş). Gerçek simülasyon
verisi yalnızca `src/bridge/simBridge.js` üzerinden sahneye girer.

## Çalıştırma

```bash
cd visuals
python3 -m http.server 8060      # sonra http://localhost:8060
```

npm paketi, CDN ya da derleme adımı yoktur. WebGL1 (GLSL ES 1.00) kullanılır; eski tümleşik
GPU'larda da çalışır. WebGL yoksa otomatik olarak **2B üstten görünüm** (canvas, CPU) açılır.

URL parametreleri:

| Parametre | Örnek | Açıklama |
|---|---|---|
| `quality` | `low` / `medium` / `high` | Doku ve küre çözünürlüğü. Verilmezse ≤4 çekirdek veya ≤4 GB bellekte `low` seçilir. |
| `view` | `moon`, `earth`, `orbiter`, … | Açılış kamera görünümü (`src/config/scene.js`). |
| `day` | `12.5` | Başlangıç zamanı (gün). |
| `renderer` | `2d` | 2B yedek görünümü zorla. |

Kısayollar: `1`–`8` görünümler, `boşluk` duraklat, `L` etiketler, `O` yörüngeler.
Fare: sürükle = döndür, tekerlek/iki parmak = yakınlaş.

Testler (Node 18+, ek paket gerekmez):

```bash
cd visuals && node --test tests/
```

## Klasör yapısı

```
visuals/
├── index.html, style.css       sayfa ve HUD stili
├── src/
│   ├── main.js                 açılış: kalite seçimi, döngü, WebGL/2B seçimi
│   ├── config/                 ← takımın düzenleyeceği yer
│   │   ├── bodies.js           gök cisimleri ve araçlar
│   │   ├── scene.js            zaman, ışık, yıldızlar, kalite, kamera görünümleri
│   │   └── models.js           kutulardan uydu modelleri
│   ├── core/                   math.js (vektör/matris/kuaterniyon), geometry.js (küre, kutu, çember)
│   ├── textures/               noise.js (tohumlu gürültü), procedural.js (doku tarifleri)
│   ├── scene/                  scene.js (sahne grafiği, yörünge/dönüş), starfield.js
│   ├── render/                 gl.js, shaders.js, renderer.js, camera.js
│   ├── bridge/simBridge.js     simülasyon → görsel tek giriş noktası
│   ├── ui/hud.js               düğmeler, zaman kaydırıcısı, etiketler
│   └── fallback2d.js           WebGL yoksa 2B canvas görünümü
└── tests/visuals.test.mjs      node:test birim testleri
```

## Birimler

1 görsel birim = **Ay yarıçapı**. Yarıçap oranları gerçektir (Dünya 3,67, Mars 1,95). Yörünge
uzaklıkları ve periyotlar ekrana sığsın diye sıkıştırılmıştır (Dünya–Ay 60 birim, gerçekte
≈221). Phobos/Deimos görünsün diye büyütülmüştür. Bu değerler fizik motoruna girmez.

## Özelleştirme

### Cisim eklemek / değiştirmek — `src/config/bodies.js`

Her kayıt bir cisimdir; alanlar dosyanın başında açıklanmıştır. Örnek, Ay etrafında yeni bir uydu:

```js
{
  id: 'relay', name: 'Röle uydusu', kind: 'craft', parent: 'moon',
  model: 'probe', size: 0.04,
  orbit: { radius: 2.2, periodDays: 0.8, inclinationDeg: 30 },
  spin: { lockedToParent: true },
}
```

- `parent` olan cisim ebeveyninin etrafında döner. Sıra önemli değildir, sahne ebeveynleri önce çözer.
- `spin.lockedToParent`: yerel +z ebeveyne bakar (Ay'ın yakın yüzü, uydunun nadir yüzü).
- `shape: [x, y, z]` küreyi elipsoide çevirir (Phobos gibi).
- `detail: 'high' | 'normal' | 'low'` mesh/doku yoğunluğunu kalite ayarına göre ölçekler.

### Dokular

- **Prosedürel** (varsayılan): `texture: { type: 'moon', seed: 3, craters: 1600, mariaAmount: 0.3 }`.
  Tarifler `src/textures/procedural.js` içindeki `recipes` nesnesindedir (`moon`, `earth`,
  `clouds`, `mars`, `venus`, `rocky`). Yeni tarif = `(w, h, params) => { data, meta }` döndüren
  bir fonksiyon. RGB = renk, A = yükseklik (kabartma için). Bulutlarda A = örtü.
  Gürültü küre yönünde örneklenir, bu yüzden dikiş ve kutup sıkışması olmaz.
- **Görüntü dosyası**: `texture: { url: 'assets/textures/moon.jpg', type: 'moon' }`.
  Eşdikdörtgen (2:1) görüntü olmalıdır; 2'nin kuvveti boyuta yeniden ölçeklenir. Yükleme
  başarısız olursa `type` verilmişse prosedürel dokuya düşer. Görüntünün alfa kanalı yoksa
  kabartma etkisi kaybolur (`material.bump: 0` verin). Lisansı uygun dokular (ör. NASA SVS
  CGI Moon Kit, kamu malı) `visuals/assets/textures/` altına konabilir. Depoya eklemeden önce
  boyutu düşünün.

### Malzeme ve ışık

- `material`: `bump` (kabartma gücü), `wrap` (gölge sınırını yumuşatır; Ay için 0 = keskin
  terminatör), `spec` / `specPower` (Dünya'da yalnızca okyanusta parlama), `tint`, `emissive`.
- `atmosphere`: `color`, `scale` (kabuk yarıçapı çarpanı), `intensity`, `power` (kenar keskinliği).
- Işık kaynağı `kind: 'star'` olan cisimdir; `light.color`, `light.intensity`. Gece tarafının
  dolgu ışığı `src/config/scene.js` → `ambient`.
- Gölgelendiriciler `src/render/shaders.js` içindedir (gövde, atmosfer, yıldız, hale, çizgi).

### Kamera

`src/config/scene.js` → `cameraViews`. `target` bir cisim kimliğidir. `distance` görsel birimdir.
`yawDeg` **Güneş yönünden** ölçülür: 0 = tam aydınlık yüz, 90 = yarım, 180 = gece tarafı.
`pitchDeg` yörünge düzleminden yükseklik. Görünümler sırayla `1`–`9` tuşlarına bağlanır.
Kamera hedefi izler, görünüm değişiminde yumuşak geçiş yapar, cisme `yarıçap × 1,15`'ten fazla
yaklaşmaz. Konumlar kameraya göre çizilir; Ay orijinden ≈1260 birim uzakta olsa da titreme olmaz.

### Kalite

`qualityPresets` (`low` / `medium` / `high`): doku yüksekliği (512/1024/2048 px) ve küre enlem
dilimleri (48/96/160). Piksel oranı `maxPixelRatio` (1,5) ile sınırlıdır.

## Simülasyona bağlamak (`simBridge`)

Görsel taraf fizik kodunu çağırmaz. Simülasyon durumu sayfadaki herhangi bir koddan köprüye itilir:

```js
const { bridge } = window.mergenVisuals;
bridge.setState('lunar-orbiter', {
  positionM: [x, y, z],          // metre, `relativeTo` cisminin merkezine göre, sahne eksenleri
  relativeTo: 'moon',
  quaternion: [qx, qy, qz, qw],  // isteğe bağlı tutum
});
bridge.clear('lunar-orbiter');   // süs yörüngesine geri dön
```

Metre → görsel birim dönüşümü `radius / realRadiusKm` ile yapılır. Böylece Ay çevresindeki
bir yörünge Ay'a göre doğru ölçekte görünür. Köprüden beslenen cisimlerin süs yörünge çizgisi gizlenir.

`ui/` sunucusundaki koşu akışına bağlamak için örnek (ui koduna dokunmadan, ayrı bir betikte):

```js
const es = new EventSource(`/api/runs/${runId}/stream`);
es.addEventListener('frame', (e) => {
  const f = JSON.parse(e.data);
  // f içindeki konum/tutum alanlarını burada eşleyin (alan adları ui/server.py'ye bağlıdır)
  bridge.setState('earth-sat', { positionM: f.position, relativeTo: 'earth', quaternion: f.quaternion });
});
```

Not: fizik çerçevesinin eksenleri (ör. ECI, z kuzey) sahneden (y yukarı) farklıdır. Eksen
dönüşümünü köprüye vermeden önce yapın (ECI `[x, y, z]` → sahne `[x, z, -y]`).

## Düşük donanım notları

- Dokular açılışta bir kez CPU'da üretilir (orta kalitede toplam ≈1 s), sonra GPU'da kalır.
- Her karede yalnızca matris güncellenir. Ek tampon yükleme yapılmaz.
- `?quality=low` ile 512 px doku ve 48 dilim kullanılır.
- WebGL yoksa veya `?renderer=2d` verilirse 2B görünüm devreye girer.
- Kamera durumunda NaN oluşursa döngü durur ve son durum konsola yazılır (CLAUDE.md kuralı).
