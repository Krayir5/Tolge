# Tölge · Uzay görsel katmanı (`visuals/`)

Bağımlılıksız 3B uzay sahnesi, **görev kurulumu** (başlangıç ekranı) ve **araç tasarım arayüzü**.
Açılışta uçacak aracın cinsi, ortam koşulları (rüzgâr, sıcaklık, yerçekimi) ve hedef yörünge seçilir,
uçuşa hazırlık denetimi yapılır (bkz. [Görev kurulumu](#görev-kurulumu)). Fırlatma yeri sahnede,
Dünya'nın üstünde seçilir. Dünya gerçek **7 kıta** ve öne çıkan yer şekilleriyle modellenir;
uçuş koşulları fırlatma yerinin iklimine göre gelir (bkz. [Kıtalar ve iklim](#kıtalar-ve-iklim)).
Araç tasarımı Girilen değerlerden bir roket
oluşturulur. Ham madde, boyut ve kütle analizi canlı olarak hesaplanır. Açılışta kamera bu aracı
Dünya yörüngesinde takip eder (bkz. [Araç tasarımı](#araç-tasarımı)). `C` ile **serbest uçuş
(birinci şahıs)** kamerasına geçilir: 360° bakış, 6 serbestlik dereceli hareket, yumuşak sönümleme. Sahnede Ay (ayrıntılı krater/maria dokusu, kabartma gölgeleme, yakında
ince yüzey ayrıntısı), Dünya (okyanus parlaması, bulut katmanı, fiziksel atmosfer saçılması), Venüs, Mars, Phobos, Deimos,
iki uydu modeli, yıldız alanı (Samanyolu bandı) ve Güneş ışığı/halesi.

**Fizik hesabı yapmaz.** Fizik motoru `server.py` üzerinden kullanılır: yerdeki bir aracı
ya da "Görevi başlat" ile tasarlanan roketi fizik motoru uçurur, sahne onu çizer
(bkz. [Fizik motoruyla uçuş](#fizik-motoruyla-uçuş)). Tasarlanan roket sunucuda
`config/visual_design.py` ile fizik tasarımına çevrilir. Geri kalan hareketler süs amaçlıdır
(dairesel yörünge, sabit dönüş). Dışarıdan konum vermek için `src/bridge/simBridge.js` de durur.

## Çalıştırma

Fizik motoruyla birlikte (depo kökünden; kurulum kök README'de):

```bash
.venv/bin/python visuals/server.py      # http://127.0.0.1:8060  (--port, --host, --cpu)
```

Yalnızca görsel (Python gerekmez, "Fırlat" düğmesi çıkmaz):

```bash
cd visuals
npm start      # = node serve.mjs 8060, sonra http://localhost:8060
```

İki sunucu da önbelleği kapatır (`Cache-Control: no-store`). `python3 -m http.server` da çalışır,
ama tarayıcı eski modülleri tutabilir. Değişiklik görünmezse sayfayı Cmd/Ctrl+Shift+R ile yenileyin.

npm paketi, CDN ya da derleme adımı yoktur. WebGL1 (GLSL ES 1.00) kullanılır; eski tümleşik
GPU'larda da çalışır. WebGL yoksa otomatik olarak **2B üstten görünüm** (canvas, CPU) açılır.

URL parametreleri:

| Parametre | Örnek | Açıklama |
|---|---|---|
| `quality` | `low` / `medium` / `high` | Doku ve küre çözünürlüğü. Verilmezse ≤4 çekirdek veya ≤4 GB bellekte `low` seçilir. |
| `view` | `vehicle`, `vehicle-earth`, `ground`, `float`, `moon`, `earth`, … | Açılış kamera görünümü (`src/config/scene.js`). Varsayılan `vehicle`. |
| `day` | `12.5` | Başlangıç zamanı (gün). |
| `renderer` | `2d` | 2B yedek görünümü zorla. |
| `start` | `0` | Başlangıç ekranını (görev kurulumu) atla. |

Genel kısayollar: `1`–`9`, `0` görünümler · `C` kamera modu (serbest uçuş ↔ yörünge) ·
`boşluk` duraklat · `L` etiketler · `O` yörüngeler · `T` tasarım panelini aç/kapat ·
`M` görev kurulumu (başlangıç ekranı; `Esc` kapatır) · `U` Üretim atölyesi · `B` yerleştir: araç ve rüzgâr (aşağıya bakın) ·
`K` atmosfer katmanları. Yerleştir paneli kapalıyken Dünya'ya tıklamak yer kartını açar (aşağıya bakın).
Bir form alanına yazarken kısayollar çalışmaz.

| Serbest uçuş | |
|---|---|
| Sürükle | 360° bakış (imleç gizlenmez) |
| `W` `S` / `↑` `↓` | İleri / geri |
| `A` `D` / `←` `→` | Sola / sağa kay |
| `R` `F` | Yukarı / aşağı |
| `Q` `E` | Yuvarlanma (roll) |
| `Shift` | ×6 hız |
| Tekerlek | Hız çarpanı (×0,02 – ×50) |

| Yörünge kamerası | |
|---|---|
| Sürükle | Hedefin çevresinde döndür |
| Tekerlek / iki parmak | Yakınlaş / uzaklaş |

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
│   ├── terrain/                yeryüzü: continents.js (7 kıta, dağlar, çöller, ormanlar, buz), earthTerrain.js (yükseklik/renk),
│   │                           surfacePatch.js (kamera altı arazi yaması),
│   │                           scatter.js (ağaç ve kayalar), pick.js (tıklanan nokta)
│   ├── scene/                  scene.js (sahne grafiği, yörünge/dönüş, yerde duruş), starfield.js (yıldız katmanları, toz),
│   │                           placements.js (yerleştirilen araç/rüzgâr verisi, alan tanımları, windAt),
│   │                           flightFx.js (fizik uçuşu efektleri: iz, oklar, alev, paraşüt, çarpma, kopma),
│   │                           birdStrike.js (oyuncunun kuşu: gelir, çarpar, savrulup düşer),
│   │                           climate.js (fırlatma yerinin iklimi → motorun hava biçimi),
│   │                           atmosphereLayers.js (atmosfer katmanları, US76 standart hava),
│   │                           damage.js (uçuş sonu hasar tahmini: parça parça hasar, yangın)
│   ├── render/                 gl.js, shaders.js, renderer.js, camera.js (yörünge), flyCamera.js (serbest uçuş),
│   │                           workshopView.js (Üretim atölyesinin 3B çalışma düzlemi)
│   ├── bridge/simBridge.js     dışarıdan konum/tutum vermek için giriş noktası
│   ├── bridge/flightLink.js    fizik motoru bağlantısı (server.py API'si, SSE akışı)
│   ├── design/                 araç tasarımı (DOM'suz, test edilebilir)
│   │   ├── materials.js        malzeme ve yakıt kütüphanesi (yoğunluk, akma, fiyat, renk)
│   │   ├── presets.js          hazır tasarımlar (yörünge uydu fırlatıcısı, iki kademeli roket, sonda roketi)
│   │   ├── analysis.js         boyut / ham madde / kütle / kademe analizi, fizik dışa aktarımı
│   │   └── rocketMesh.js       tasarımdan 3B model (dönel yüzeyler, lüle, kanatçıklar) ve enkaz modeli
│   ├── mission/                görev ön analizi (DOM'suz, test edilebilir)
│   │   ├── sites.js            fırlatma üsleri, hazır yörüngeler, varsayılan görev
│   │   └── environment.js      ISA atmosfer, WGS-84 yerçekimi, yörünge, fırlatma yönü, uygunluk denetimi
│   ├── ui/startScreen.js       başlangıç ekranı: üs, ortam, yörünge, araç, uçuşa hazırlık
│   ├── ui/hud.js               üst araç çubuğu, alt zaman çubuğu, katmanlar menüsü, etiketler
│   ├── ui/designReport.js      Üretim'in analiz raporu ve ⛔/⚠ tasarım hatası işareti (açılır bulgu kutusu)
│   ├── ui/workshop.js          "Üretim" atölyesi: Tinkercad gibi tutamaçlarla parça boyutlandırma
│   ├── ui/placePanel.js        "Yerleştir" paneli: ekle, listele, seçileni düzenle
│   ├── ui/flightLog.js         uçuş günlüğü: tek satırlık kayıtlar, tekrar birleştirme, 200 satır sınırı, ALL/WARN/CRIT
│   ├── ui/flightPanel.js       "Fizik uçuşu" paneli: fırlatma, göstergeler, pusula, olay ekleme, günlük
│   └── fallback2d.js           WebGL yoksa 2B canvas görünümü
├── server.py                   görsel + fizik motoru sunucusu (ui/server.py API'si + duruş eksenleri)
└── tests/                      visuals.test.mjs (node:test), test_server.py (pytest: eksen dönüşümü)
```

## Uçuş sonu: yörünge kilidi

Uçuş bir son duruma girince (`landed`, `impact`, `structural_breakup`, `mission_complete`,
`aborted`; `src/scene/trajectory.js` `terminalOf`) çizilen yörünge son geçerli durumda kilitlenir
(`freezePaths`): yeni iz noktası eklenmez, enkazdan ya da durdurulmuş koşudan tahmin yapılmaz,
düşüş/tepe işaretleri kalkar. Kapalı bir yörünge (görev tamam) uzayda sabit kalır ve Dünya döndükçe
doğru yerde çizilir (`frozenFuture`). Yeniden hesap yalnızca yeni fırlatmada ya da parametre
değişince (`resetFlight`) yapılır.

## Kuş çarpması (oyuncu olayı)

Kendiliğinden kuş çarpması yoktur; yalnızca oyuncu başlatır. Fizik uçuşu panelinde **Kuş →**
bölgeyi seçer (burun, gövde, kanatçık, motor bölmesi), **Kuş çarpması** düğmesine basar. Açık renkli,
birkaç üçgenlik bir kuş ekranın yanından o bölgeye uçar (`src/scene/birdStrike.js`; canlandırma
saatiyle: duraklatınca durur, 1×/2×/3× ile hızlanır). Değdiği an fizik motoruna gider
(`physics/birds.py`): çarpma itkisi, bağlantı kırılma denetimi, enerji ½ m v², önem (bağlantı kırıldıysa
ya da 25 kJ üstüyse CRIT, değilse WARN) ve teşhis satırı. Kuş gövdeden savrulup düşer. Hasar paneli
vurulan bileşeni boyar, uçuş günlüğü `WARN`/`CRIT` satırı yazar
(`Kuş çarpması: burun · 7,8 kJ (1,8 kg, 93 m/s bağıl, 365 m) · teşhis: yapı dayandı`).

## Uçuş günlüğü (`src/ui/flightLog.js`)

Fizik olayları tek satıra yazılır: `T+  85.2s  WARN  2×·troposfer·Ay  mesaj · bileşen  ×3`
(benzetim zamanı, düzey INFO/WARN/CRIT, hız·katman ya da evre·etki küresi, kısa mesaj). Yalnızca
sayıları farklı aynı mesaj 5 s (benzetim zamanı) içinde tekrar gelirse yeni satır açılmaz, eski
satır `×N` olur; 1×/2×/3× alt adımlarında günlük şişmez. Uçuş son duruma girince tek bir
`■ SON: …` özet satırı yazılır ve günlük kapanır. En fazla 200 satır tutulur (halka tampon), 60'ı
çizilir; ALL / WARN / CRIT düğmeleri süzer. Kutu yalnızca günlük değişince yeniden çizilir.

## Etki küreleri (patched conics)

Fizik tarafı (`physics/soi.py`) baskın kütle çekimini etki küresiyle seçer:
r_SOI ≈ a (m/M)^(2/5) (Dünya ≈ 925.000 km, Ay ≈ 66.000 km, Mars ≈ 577.000 km). Bir küre sınırı
geçilince `{"kind": "soi", "from", "to"}` olayı gelir; sahne olay günlüğüne yazar ve Dünya merkezli
konik tahmini çizmeyi bırakır (`soiBodyOf`), uçulan iz kalır. 250.000 km altında hesap eskisinin
aynısıdır (iki cisim + J2), düşük donanımda ek maliyet yoktur.

## Uzayın içinde: kamera ve derinlik

### Serbest uçuş kamerası (`src/render/flyCamera.js`)

- **Yönelim** bir kuaterniyondur. Bakış yerel eksenlerde uygulanır, bu yüzden kutup/gimbal
  kilidi yoktur, tam 360° döner. Fare hareketi birkaç karede yumuşatılır.
- **Hareket** hedef hıza üstel sönümle yaklaşır (`damping`, varsayılan 4 1/s). Tuş bırakılınca
  araç süzülerek durur.
- **Hız en yakın yüzeye uzaklıkla ölçeklenir** (`speedFactor` × yüzey uzaklığı / s). Ay'a
  birkaç km kala yavaş, gezegenler arasında hızlı uçulur. Tekerlek ve `Shift` bunu çarpar.
- **Çapa (anchor)**: kamera konumu en yakın cisme göre tutulur. Ay, Dünya çevresinde dönerken
  kamera onunla birlikte taşınır ve yanında asılı kalır. Başka cisim yaklaşınca çapa değişir.
- **Dünya ile dönme**: yere yakın (500 km altı tam, 3000 km üstü hiç) kamera Dünya'nın kendi
  dönüşüyle birlikte taşınır. Yoksa varsayılan zaman ölçeğinde zemin saniyede yüzlerce km kayar.
- **Çarpışma**: kamera yüzeye girmez; yarıçap + ince bir kabukta (Ay için ≈3,5 km) durdurulur.
- HUD: en yakın cisim, gerçek irtifa (km) ve hız (km/s). Birim dönüşümü `realRadiusKm` ile yapılır.
- Ayarlar `new FlyCamera(canvas, { lookSensitivity, rollSpeed, damping, speedFactor })` ile verilir.

### Yakın / uzak kırpma ve derinlik

Ölçek farkı çok büyüktür: Ay yüzeyinin metreler üstünden Mars'a kadar (≈0,002 → 3000 birim).
Bu yüzden **logaritmik derinlik tamponu** kullanılır (`shaders.js` → `logDepth`):
`z = log2(1 + C·w) / log2(1 + C·FAR)`, `C = LOG_C = 1e6`. `C` sayesinde gerçek ölçekli roket
(26 m ≈ 1,5·10⁻⁵ birim) birkaç metre uzaktan bile doğru derinlikle çizilir. Tek bir 24-bit tampon,
santimetre ölçeğinden `FAR = 100000` birime kadar z-çakışması olmadan çalışır. Yakın düzlem
değeri derinlik hassasiyetini etkilemez; ayrı yakın/uzak ayarı gerekmez.
`logDepth` derinliği `-1` yerine `-0,999`'dan başlatır ve gözün arkasında orada tutar. Böylece
GPU'nun yakın düzlem kırpması gözün yanından geçen üçgenleri keser. Bu olmadan, yerden birkaç
metre yukarıdaki kamerada arkadaki köşeler ters izdüşüp tüm ekranı kaplıyordu.
Kamera-göreli çizim (konumlar CPU'da göz konumundan çıkarılır) Float32 titremesini önler.

### Görsel hiyerarşi (çizim sırası)

1. **Gökyüzü yıldızları** (`stars`): sonsuzda, yalnızca dönerler, paralaks yoktur (skybox).
2. **Yıldız kabuğu** (`nearStars`): 6 000–30 000 birim uzakta sabit noktalar. Uzun uçuşlarda paralaks verir.
3. **Opak cisimler**: Güneş (ışıyan), gezegenler, aylar, uydular.
4. **Uzay tozu** (`dust`, yalnızca serbest uçuşta): göz çevresinde `cell` boyutunda tekrarlayan
   sönük zerreler. Hareket edince yanınızdan akarlar ve yakın mesafe derinliği hissi verirler.
5. Yörünge çizgileri → bulutlar → atmosfer kenarı / saçılma kabuğu → Güneş halesi (saydam katmanlar).

Ebeveyn hiyerarşisi `bodies.js` içinde: Güneş → Dünya → Ay → Ay yörünge aracı;
Dünya → alçak yörünge uydusu; Güneş → Venüs; Güneş → Mars → Phobos, Deimos.

### Uzay ışığı

- Tek güçlü yönlü kaynak Güneş'tir (nokta ışık, uzaklık sönümü yok).
- `ambient` çok düşüktür ([0,006, 0,006, 0,009]); gece tarafları neredeyse siyahtır.
- Ay için `wrap: 0` keskin bir gündüz/gece sınırı (terminatör) verir. Kabartma (bump)
  terminatör yakınında krater gölgelerini belirginleştirir.
- Başlangıçta Ay yeni-ay konumuna yakındır (`phaseDeg: 45`). Böylece Ay'ın arkasından bakınca
  Dünya şişkin (gibbous) ve aydınlık görünür.
- Bilinen sınır: cisimler birbirine gölge düşürmez (tutulma yok). Dünya ışığı (earthshine) yoktur.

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

- `material.detail`: yakın plan yüzey ayrıntısı. Kesintisiz 256² bir karo
  (`bakeDetailTile`) iki ölçekte tekrarlanır ve kamera yaklaştıkça belirir:
  `{ scale: 48 (v boyunca karo sayısı, tam sayı), strength: 0.35 (renk), bump: 1.2, fade: 0.6 (yarıçap cinsinden görünme mesafesi) }`.
  Ay'da açıktır; başka cisme aynı alanla eklenir.
- `material`: `bump` (kabartma gücü), `wrap` (gölge sınırını yumuşatır; Ay için 0 = keskin
  terminatör), `spec` / `specPower` (Dünya'da yalnızca okyanusta parlama), `tint`, `emissive`.
- `atmosphere`: `color`, `scale` (kabuk yarıçapı çarpanı), `intensity`, `power` (kenar keskinliği).
  Basit kenar halesidir (Venüs, Mars).
- `atmosphere.scattering` (Dünya): fiziksel **tek saçılma** (Rayleigh + Mie), `scatterFrag`.
  Her piksel için göz ışını atmosfer kabuğuna ve gezegene analitik olarak kesilir. Işın boyunca
  10 örnek alınır, her örnekten Güneş'e 4 örnekle optik derinlik hesaplanır. Gezegen gölgesi de
  hesaba katılır. Sonuç: yörüngeden ince mavi ufuk kenarı, yüzeyde mavi pus, terminatörde
  kızıllaşma, gece tarafında saçılma yok. Alanlar: `heightKm` (kabuk yüksekliği), `rayleigh`
  (deniz seviyesi katsayısı, 1/km, R-G-B), `rayleighHeightKm` (ölçek yüksekliği), `mie`,
  `mieHeightKm`, `mieG` (ileri saçılma), `sunPower` (pozlama). Pus fazlaysa `sunPower`'ı düşürün.
  Kamera kabuğun dışındayken ön yüzler, içindeyken arka yüzler çizilir.
- Işık kaynağı `kind: 'star'` olan cisimdir; `light.color`, `light.intensity`. Gece tarafının
  dolgu ışığı `src/config/scene.js` → `ambient`.
- Gölgelendiriciler `src/render/shaders.js` içindedir (gövde, atmosfer, yıldız/toz, hale, çizgi).
- Yıldız ve toz katmanları: `scene.js` → `stars` (sayı, tohum, Samanyolu eğimi, parlaklık),
  `nearStars` (`shell: [min, max]` uzaklık), `dust` (`count`, `cell` boyutu, `brightness`).
  Bir katmanı kapatmak için alanı silin.

### Kamera görünümleri

`src/config/scene.js` → `cameraViews`. Sırayla `1`–`9`, `0` tuşlarına bağlanır (en çok 10).

**Serbest uçuş görünümü** (`mode: 'fly'`): göz `anchor` cismine göre, `lookAt` cismine
yönelik bir çerçevede yerleştirilir. `f` = anchor → lookAt birim vektörü, `r` = yatay sağ, `u` = yukarı:

```
eye = anchor − f·back + r·side + u·up        (görsel birim)
```

```js
{ id: 'float', label: 'Uzayda süzül', mode: 'fly', anchor: 'moon', lookAt: 'earth',
  back: 5.5, side: 2.4, up: 0.7, aim: 0.5 }
```

- `aim` (0–1): 0 = doğrudan `lookAt`'a bakar, 1 = anchor'ın merkezine. Arası iki cismi kadraja sığdırır.
- `sideTowardSun: true`: `r`'yi Güneş'in olduğu tarafa çevirir (aydınlık kenar).
- `horizonUp: true`: kameranın yukarısı anchor'dan dışarıdır, ufuk düz durur (`moon-horizon`).

**Yörünge görünümü** (`mode` yok): `target` bir cisim kimliğidir. `distance` görsel birimdir.
Onun yerine `distanceRadii` verilirse uzaklık hedefin yarıçapının katı olur (araç boyutu tasarıma bağlıdır).
`yawDeg` **Güneş yönünden** ölçülür: 0 = tam aydınlık yüz, 90 = yarım, 180 = gece tarafı.
`pitchDeg` yörünge düzleminden yükseklik.
Kamera hedefi izler, görünüm değişiminde yumuşak geçiş yapar, cisme `yarıçap × 1,15`'ten fazla
yaklaşmaz. Arazili cisimlerde (Dünya) tekerlek **irtifayı** ölçekler: yörüngeden yere ~50 çentikte
inilir, alt sınır altındaki zeminin 150 m üstüdür. 150 km'nin altında bakış gezegenin merkezinden
ufka döner; 3000 km'nin altında kamera Dünya ile birlikte döner, zemin altından kaymaz. **Araç görünümlerinde** (`vehicle`, `vehicle-earth`) yaw/pitch aracın kendi çerçevesinde
ölçülür (+x burun, +y Dünya'dan dışarı). Böylece takip açısı yörünge boyunca korunur; `pitchDeg > 0`
araca yukarıdan, Dünya'yı arka plana alarak bakar. Konumlar kameraya göre çizilir; Ay orijinden ≈1260 birim uzakta olsa da titreme olmaz.

**Yeryüzü görünümü** (`ground`): serbest uçuş kamerasını görev üssünün `altitudeM` metre
üstüne koyar, ufka `lookDownDeg` aşağı bakar. Gezegen prosedürel olduğundan üs denize düşebilir.
Bu durumda halkalar hâlinde dışarı doğru aranır ve 400 m'den yüksek ilk kara noktası seçilir.
Zaman, üssün sabahına (`morningDeg`: şafaktan bu kadar derece sonra) ilerletilir; Güneş yandan vurur,
kabartı görünür.

```js
{ id: 'ground', label: 'Yeryüzü', mode: 'fly', ground: 'earth', altitudeM: 1800, lookDownDeg: 6, morningDeg: 45 }
```

## Yeryüzü (`src/terrain/`)

Uzaydan yere kesintisiz yakınlaşma. Yörüngeden bakınca küre ve doku çizilir. `terrain.maxAltitudeKm`
altına inince kameranın altına bir arazi yaması eklenir:

| İrtifa | Görünen |
|---|---|
| > 400 km | doku kaplı küre, bulutlar, atmosfer saçılması |
| 400 → 60 km | arazi yaması kürenin üstünde; bulut kabuğu 60 km'den 25 km'ye solar |
| < 60 km | gökyüzü maviye döner (`groundExposure`), yıldızlar söner, arazi pusu başlar |
| < 2,5 km | ağaçlar ve kayalar (1,4 km çevresinde) |
| < 2 km | dağlar, kıyılar, 1,6 m'ye kadar zemin ayrıntısı ve kabartma; uçuş kamerası zeminin 2 m üstünde durur |

- `continents.js`: gerçek coğrafya. Kıyı çizgileri elle çizilmiş ~1–3° ayrıntılı çokgenlerdir
  (7 kıta, büyük adalar; Hudson Körfezi, Karadeniz, Hazar, Büyük Göller su). Açılışta 0,25°'lik
  kara ve 0,5°'lik yer şekli ızgaralarına bir kez işlenir (~1 s), sonra çift doğrusal okunur.
  Kara oranı %29, gerçek Dünya gibi. Daha keskin kıyı gerekirse Natural Earth verisi konabilir.
- `earthTerrain.js`: yükseklik [m] ve renk. Büyük ölçek, doku ile **aynı alanlardır**
  (`procedural.js` → `earthFields`, `earthColor`): kıtalar ve yer şekilleri biçimi verir, gürültü
  kıyıyı kırar, tepeleri ve dağ masiflerini ekler. Yörüngeden görülen kıtalar yerde de aynı yerdedir.
  Ovalar çoğunlukla 600 m'nin altında; dağlar ve platolar metre cinsinden eklenir
  (Alpler ~3,5–4 km, Tibet ~5 km, Himalaya zirveleri ~9 km).
  Ek oktavlar kıyı çizgisini, sırtları ve ~30 m'ye kadar pürüzü ekler.
- `surfacePatch.js`: kameranın tam altında merkezli kutupsal ızgara (72 halka × 128 dilim; `low` kalitede 56 × 96).
  Halka aralığı geometrik büyür: ayak altında metreler, ufukta yüzlerce km. Yama en yüksek dağın
  ufkunu da kapsar. Köşeler, kameranın altındaki deniz seviyesi noktasına göre **metre** cinsinden
  tutulur. Float32'de bile santimetre hassasiyeti kalır. İlk halka ve yeniden kurma, kameranın
  zeminden yüksekliğine göre ayarlanır (500 m'lik tepede 5 m yukarıdaki göz için metrelik üçgenler).
  Bu yüksekliğin ¼'ü kadar yana kayınca ya da yükseklik %30–40 değişince yama yeniden kurulur (~8 ms).
- Gölgelendirici (`terrainFrag`): güneş ışığı, deniz parlaması, gökyüzü yansıması, mesafeyle
  artan pus. 1,6 m – 1,6 km arası değer gürültüsü zemin dokusunu verir. Her oktav titremeden önce
  mesafeyle söner. Kabartma (`bumpHeight`, 1,6–100 m): normal, küçük tümseklerin eğimiyle eğilir;
  ışık çimen, toprak ve taş pürüzünü gösterir. `low` kalitede kapalıdır (`uBump = 0`).
- `scatter.js`: kameranın ~1,4 km çevresine ağaç ve kaya (düşük çokgen, arazi programıyla çizilir).
  Yerleşim gezegene sabittir: 22 m'lik enlem/boylam hücreleri, hücre başına karma (hash) değeri.
  Yeniden kurulunca her ağaç aynı yerde çıkar. Yeşil ve nemli kara orman olur (yüksekte konik,
  aşağıda yuvarlak taçlı); yüksek ve kuru yerde kaya çoğalır; kar, buz ve suda hiçbir şey yok.
  Yakından uzağa doldurulur, en çok 7000 ağaç (`low`: 1500, 900 m). 65 bin köşelik parçalara
  bölünür. Kamera yarıçapın ¼'ü kadar kayınca yeniden kurulur (~70 ms). Yerdeki araçların
  çevresi açık bırakılır (roketin içinden ağaç geçmez).

`bodies.js` → Dünya:

```js
terrain: { maxHeightM: 6000, maxAltitudeKm: 400 },   // dağ ölçeği [m], yamanın açıldığı irtifa
atmosphere: { scattering: { …, groundExposure: 3.5 } }, // yerden bakınca gökyüzü pozlaması
```

`terrain` olmayan cisimler (Ay, Mars) eskisi gibi çizilir.

### Yerleştirme (`B` / "Yerleştir"): araçlar ve rüzgâr

Aracı ana üssün rampasına koyar (araçlar başka yere konmaz, bkz. "Ana üs"); ortam bileşenlerini
(şimdilik rüzgâr) Dünya'nın istediğin yerine koyar, ayarlarını elle verir.

1. `B` ya da alt çubuktaki "Yerleştir": sol altta panel açılır.
2. "Ekle" listesinden türü seç: "Araç · mevcut tasarım", bir hazır araç ya da "Rüzgâr".
3. Araç için **Rampaya koy**: araç hemen ana üsteki rampaya geçer (rampada bir araç durur).
   Rüzgâr için "Yere koy", sonra herhangi bir görünümde Dünya'ya tıkla (yörüngeden de olur; denize
   de konur). İmleç artı olur. Boşluğa tıklamak bir şey koymaz.
   **Rüzgâr fareyle çizilir**: rüzgârın olacağı yere bas, estiği yöne sürükle, bırak. Ok ve
   "12 m/s · B'den (270°)" yazısı imleci izler, sahnedeki rüzgâr çizgileri anında döner.
   Çekişin boyu hızdır (8 piksel = 1 m/s, en çok 60 m/s). Sürüklemeden tıklamak varsayılanı koyar
   (8 m/s, batıdan). Var olan rüzgârı yeniden çizmek için seç ve **Yönünü çiz** (`placements.js` →
   `windFromDrag`).
4. Yeni nesne seçilir ve ayarları panelde açılır. Uzaktan konduysa kamera yanına iner.

Seçili nesne:

- **Seç**: listeden ya da sahnede nesnenin üstüne tıkla (araçlarda gövdenin herhangi bir yeri).
  Seçili olanın çevresinde sarı bir halka görünür.
- **Taşı** (yalnızca rüzgâr gibi bileşenler; araçlar rampada kalır): nesneyi fareyle sürükle
  (kamera dönmez), ya da "Taşı" ve sonra yeni yere tıkla.
- **Kameraya al**: yörünge kamerası nesneyi izler. **Sil**: kaldırır. Tasarlanan araç silinince yörüngeye döner.
- Her alan kaydırıcı + sayı kutusudur; değer anında sahneye yansır.

| Tür | Alan | Aralık | Anlamı |
|---|---|---|---|
| Araç | Yön | 0–359° | kuzeyden saat yönünde; eğim bu yöne yatar |
| | Eğim | 0–90° | dikeyden sapma, taban üstünde döner |
| | Yerden yükseklik | 0–500 m | tabanı zeminden kaldırır (rampa, kule) |
| Rüzgâr | Yön (estiği yer) | 0–359° | hava durumu kuralı: 270 = batıdan eser, doğuya doğru |
| | Hız | 0–60 m/s | ortalama hız |
| | Dikey açı | −45…45° | + yukarı, − aşağı eser |
| | Hamle | 0–30 m/s | hızın üstüne gelen ani artış (görselde birkaç saniyede bir) |
| | Etki yarıçapı | 20–5000 m | bu çemberin içinde eser |
| | Etki yüksekliği | 10–3000 m | zeminden bu yüksekliğe kadar |

Rüzgâr sahnede rüzgâr yönünde akan çizgiler, flamalı bir direk ve ağaçların üstünde bir ok olarak
görünür. Renk hızla maviden kırmızıya döner. Akış hızı hız ve hamleyle değişir.

- Tasarlanan araç ('mevcut tasarım') bir kez bulunur; yeniden eklemek onu taşır. Konumu görevin
  üssü olur ("Bırakılan nokta"; başlangıç ekranı güncellenir). Hazır araçlar istendiği kadar eklenir
  ve tasarımı değiştirmez.
- Liste `localStorage` → `mergen.placements.v1` içinde saklanır. Eski tek konum (`mergen.ground.v1`)
  ilk açılışta listeye taşınır.
- Veri ve alan tanımları `scene/placements.js` → `placementTypes` içindedir. Yeni bir bileşen türü
  için oraya `label` ve `fields` ekleyin. Ekle listesi, düzenleyici ve kayıt kendiliğinden gelir.
  Sahnede özel bir çizim gerekirse `renderer.js` → `_drawPlaced` içine ekleyin.
- Her nesne yere basan bir sahne düğümüdür (`scene.js` → `groundPose`: `headingDeg`, `tiltDeg`,
  `raiseM`). Dünya ile birlikte döner. Yerdeki nesnede yörünge kamerası zeminin altına inmez.
- Tıklama noktası `pick.js` → `pickTerrain` ile bulunur. Işın önce en yüksek dağın küresine atlar
  (yörüngeden tıklama için), sonra arazi yüksekliğine karşı adımlanır ve ikiye bölmeyle metre
  hassasiyetine indirilir.

Fizik motoru için: `window.mergenVisuals.windAt(dir, aglM)` bir noktadaki toplam rüzgârı verir
(`[doğu, kuzey, yukarı]` m/s; `dir`: Dünya gövde çerçevesinde birim vektör, `aglM`: zeminden
yükseklik). Her bileşen yarıçapının ve yüksekliğinin dış %20'sinde söner; üst üste binenler
toplanır. `getPlacements()` listenin kendisini verir. Görsel taraf bu rüzgârla hiçbir şeyi hareket ettirmez.

### Arayüz

- **Üst çubuk**: Görünüm seçici (`1`–`0` tuşları da çalışır), **Görev** (`M`), **Üretim** (`U`),
  **Yerleştir** (`B`), **Serbest uçuş** (`C`).
- **Alt çubuk**: oynat/duraklat (boşluk), zaman hızı, **Katmanlar** menüsü (Etiketler `L`, Yörüngeler `O`).
- Sol üstte seçili cismin kısa bilgisi. Ayrı bir tasarım paneli yoktur: araç yalnızca **Üretim** atölyesinde kurulur.
- Yerdeki bir araç seçilince sağda **Fizik uçuşu** paneli açılır (`×` ile gizlenir). 900 px'ten
  dar ekranlarda paneller alttadır.

### Fizik motoruyla uçuş

**Zaman düğmeleri (alt çubuk).** ❚❚/▶ (boşluk tuşu) ve `1×` `2×` `3×` `⏩`:

- **Uçuş sürerken:** düğmeler fizik saatini yönetir (`flightLink.setClock`). Duraklatınca fizik,
  aracın yönelimi, Dünya'nın dönüşü, zamanla değişen hava ve bütün görsel hareket (alevler,
  rüzgâr çizgileri, efektler) durur; telemetri "❚❚ Duraklatıldı · … t = X s'de bekliyor" yazar.
  1×/2×/3× hepsini gerçek zamanın tam o katında yürütür; bir hız seçmek duraklatmayı da kaldırır.
  `⏩` eski hızlı oynatmadır (uçuş ~90 saniyede biter).
- **Uçuş yokken:** aynı düğmeler sahne saatini yönetir (`scene/trajectory.js` → `sceneDayRate`):
  ❚❚ durdurur (0×); 1×/2×/3× Dünya'nın dönüşünü, Güneş'i ve görsel hareketi gerçek zamanın o katında
  yürütür; `⏩` kaydırıcının gün hızıdır (kaydırıcıyı oynatmak `⏩`'ı seçer; 1×/2×/3×'te kaydırıcı
  soluk görünür ve yazı "2× gerçek zaman" olur). Seçilen hız bir sonraki fırlatmada da kullanılır.
- **Uçuş bitince:** sahne son fizik anında bekler (düğme ▶ gösterir, araç son konumunda kalır);
  ▶ ya da bir hız, zamanı o andan itibaren sahne saatine devreder.

Görsel hareket kendi saatiyle (`state.fxS`) ilerler: duraklatınca durur, uçuşta en çok 3× hızlanır
(hızlı oynatmada alev titremesi doğal kalır).

**Gece ve tutulmada görünürlük.** Ekran hiçbir zaman zifiri karanlık olmaz. Güneşin ulaşmadığı
her yüzey (gezegenin gece yüzü, bütün zemin, dağ sırtları; bulutlar %60) aynı taban ışığı alır
(`nightFloor`, `render/nightLight.js`): yalnızca gece tarafında, gündüz görünüş değişmez. Sabit
yönlü loş bir "ay ışığı" (`moonlight`) yamaçları gölgeler, böylece sırtlar ve tepeler gece de
seçilir; uzaktaki pus siyaha değil koyu maviye döner (`nightFog`). Önceden yalnızca rampa
görünüyordu: zemin rengi koyu olduğu için eski taban ışığı (0,11) zemini ~%3 parlaklıkta bırakıyordu. Araç Dünya'nın
gölgesine girince (`sunlit`, silindirik gölge, yumuşak kenar) daha güçlü bir dolgu ışığı ve parlak
mavi bir kenar çizgisi alır (`vehicleNight`, gölgelendiricide `uRim`). Gündüz kenar çizgisi hafif
kalır. Uçuş izleri, işaretler ve başvuru çizgileri ışıktan bağımsızdır: koyu haleli parlak
şeritler, gece de okunur. Bu yalnızca görseldir: fizikteki güneş paneli gücü ve güneşten ısınma
gerçek tutulmayı görmeye devam eder.

**Ana üs (`main_base`): tek fırlatma yeri.** Roketler artık elle yerleştirilmez: her araç ana üssün
ana rampasında durur ve oradan fırlar. Üssün yeri Görev ekranındaki fırlatma yeridir (ör. Kennedy
LC-39A); yeri değiştirmek için oradan başka bir fırlatma yeri seçilir. "Yerleştir" panelinde araç
seçip **Rampaya koy** denince (yere tıklamadan) araç rampaya geçer; rampada bir araç durur, yönü ve
eğimi ayarlanabilir, taşınamaz, sürüklenemez. Tasarlanan araç rampadan silinemez. Rüzgâr gibi
bileşenler yine "Yere koy" ile istenen yere konur. Dünya'ya tıklayınca açılan kartta "Buradan
fırlat" yerine **Ana üsse git** vardır.

Üs, gerçek büyük fırlatma üslerinin düzenine benzeyen az köşeli bir yerleşkedir
(`src/scene/mainBase.js`, toplam ~10 bin köşe, bir kez kurulur):
- **Ana rampa:** 140 m'lik beton sekizgen zemin, kuzeye uzanan alev kanalı, üç yıldırım direği
  (110 m), ses bastırma için su kulesi, oksitleyici ve yakıt küreleri ile rampaya giden boruları,
  rampa servis binası; rampa kulesi ve göbek kolu araca göre boyutlanır (`design/padMesh.js`).
- **Montaj bölgesi:** rampadan ~2 km uzaktaki 160 m yüksekliğinde araç montaj binası (yüksek kapıları
  rampaya bakar), iki şeritli çakıl yürüyüş yolu (crawlerway), fırlatma kontrol merkezi, hangarlar,
  ofis ve otopark.
- **Çevredeki küçük noktalar:** boştaki Rampa B (küçük kule ve direkle), boyalı halkalı ve artılı iniş
  alanı, iki sonda roketi rampası (ray), 2,4 km'lik pist (orta çizgi ve eşik çizgileri), apron ve
  hangarı; aralarında asfalt yollar.
- **Zemin:** üs 3,2 km yarıçapında düzleştirilir, 2 km içinde doğal araziye karışır. Yüksekliği, üssün
  çevresindeki doğal arazinin ortanca yüksekliğidir (kazı ve dolgu dengeli); yer denizse üs alçak bir
  adaya dönüşür (en az 3 m). Zemin gezegenin eğriliğini izlediği için yollar ve pist 150 m'lik
  parçalar hâlinde döşenir, havada kalmaz.
- **Dağ sıraları** (`src/terrain/ridges.js`): üssün çevresinde iki halka üzerinde ayrı dağ sıraları
  (~22 km ve ~38 km uzakta, 0,5–3,5 km yükseklikte; her halkanın ~%45'i dağ, arası vadi). Üsse
  sabittir: fırlatmada roket yükselirken yerinde kalır, kaybolmaz; zemin çizildiği sürece (400 km'ye
  kadar) görünür. Denizde ve rampanın 9 km yakınında düzleşir, 2,6 km üstü karlıdır.
- **Yeşil çevre:** üssün 9 km çevresi (dış %40'ında yumuşakça azalarak) çimen yeşili ve nemlidir, iklim
  ne olursa olsun (çöldeki bir üs de yeşil bir vahada durur; karlı yüksekler ve deniz olduğu gibi
  kalır). Gürültüyle değişen tarla ve korular dönüşümlüdür (`earthTerrain.js` → `greenUp`). Gece en
  düşük aydınlık tabanı aynen geçerlidir.
- **İşaretler:** ana rampanın çevresinde sarı güvenlik halkası (alev kanalı üstünde açık), rampa
  numarası, yürüyüş yolunun girişinde sarı kenar çizgileri; iniş alanında halka ve artı, pistte orta
  ve eşik çizgileri, otoparkta park çizgileri.
- **Zemine oturma:** tek bir yükseklik dayanağı vardır: düzleştirilmiş zemin → beton zeminin üstü
  (`PAD_DECK_M`, 0,45 m) → rampanın üstü (`padRiseM`) → roketin tabanı. Rampa hiçbir roket boyunda
  betona gömülmez; düz katmanlar (yol 0,25 m, beton 0,45 m, boya 0,6 m) en az 0,15 m aralıklıdır,
  böylece birbirleriyle ve zeminle titreşmez (z-fighting yok). Rampa da üsle aynı zemin
  yüksekliğini kullanır.
- **Ağaçlar** (`src/terrain/scatter.js`): üssün ~5 km çevresinde basit ağaç ve kayalar (en çok 4000;
  düşük kalitede 3,2 km içinde 1200). Üssün açık arazisinde de büyürler; her bina, rampa ve yol için
  açıklık bırakılır. 30 km yükseğe kadar çizilir.
Kamera ana üssün 300 km yakınındayken çevresi çizilir, başka hiçbir noktada süs nesnesi yoktur.
Yalnızca görseldir: fizik (`physics/ground.py`) bunları bilmez. Kapatmak için `ridges: false`,
`mainBase.trees: false`. Köşedeki mini harita yoktur.

**Araç hasar şeması (sağ alt köşe).** Uçuş sırasında araç, kendi parçalarından (burun konisi,
gövde / kademe, tanklar, motorlar, kanatçıklar, yük / kabin) dik bir şema olarak çizilir ve her parça
fizik motorunun canlı yüküyle boyanır: yük, parçayı kıracak değerin oranı (1 = kırılma).
`visuals/server.py` her kareye `stress` ekler:
- kanatçıklar: aerodinamik normal yük / bağlantı dayanımı, kanatçık başına
  (`physics/structure.py` `load_fractions`, kanatçığı koparan modelin aynısı);
- burun: kök eğilme momenti / taşıma sınırı (burnu kıran modelin aynısı) ve burun cidar sıcaklığı /
  malzemenin servis sıcaklığı (`diagnostics/design_check.py` sınırları). Cidar sıcaklığı ince cidar ısı
  dengesiyle kareden kareye hesaplanır: durma noktası ısı akısı havanın toparlanma sıcaklığına
  (T + V²/2cₚ) doğru ısıtır, ışınım soğutur, ısıl kütle ρ·t·c'dir; toparlanma sıcaklığını geçemez;
- gövde, tank, motor, yük: eksenel yük (g) / tasarımın `max_g` sınırı × 1,5 (kırılma katsayısı);
- yolcular: G / dayanım, yaralanma, ölümcül yük;
- `breakup` (yapısal parçalanma): bütün parçalar koptu sayılır, burun neden olarak gösterilir.
Olaylar da işlenir: kuş / enkaz çarpması, kopan kanatçık, yakıt sızıntısı; kademe ve kaplama ayrılması
hasar değildir, parça soluk gri "ayrıldı" görünür. İnişte `assessDamage` sonucu, uçuştan sonra da
teşhis bulguları (`flight_findings`) adını taşıdığı parçaya kök neden olarak eklenir.
Renkler: yeşil (sağlam, < %50) → sarı → turuncu (sınıra yaklaşıyor) → parlak kırmızı (≥ %100, yanıp
söner) → koyu kırmızı kesik çizgi (koptu / kırıldı). Gösterilen değer şimdiye kadarki tepe değerdir
(hasar kalır).

İnceleme imleçle boğuşmaz:
- Ayrıntı şemanın yanındaki **sabit bir yan panelde** görünür (boyutu ve yeri değişmez): imleci
  yazıya götürmek onu gizlemez, kaydırmaz.
- **Üstüne gelmek** parçayı hemen gösterir. Şemadan çıkarken yolda üstünden hızla geçilen parçalar
  sayılmaz: panelde imlecin en son durduğu parça (≥ 150 ms) kalır.
- **Tıklamak** parçayı panelde sabitler (📌); başka bir parçaya tıklayana, aynı parçaya yeniden
  tıklayana, 📌 ×'e ya da Esc'e basana kadar kalır. Sabitliyken başka parçanın üstüne gelmek
  "önizleme" gösterir, çıkınca sabit parçaya döner.
- **Küçük parçalar kolay seçilir:** parça, imlecin geometrik yakınlığıyla bulunur; her parçanın
  çevresinde ~12 piksellik bağışlayıcı bir hedef vardır ve bu alanda kanatçık gibi küçük parçalar
  önceliklidir. Ayrıca bütün parçalar şemanın altındaki listede düğme olarak durur (üstüne gelmek
  önizler, tıklamak sabitler).
Panel yer kaplamasın diye **küçültülebilir**: **H** tuşu ya da başlıktaki ▸/▾ düğmesi onu sağ alttaki
küçük bir hapa çevirir (seçim tarayıcıda hatırlanır; ilk açılışta küçük başlar). Hap yine bilgi
verir: sağlamlık yüzdesi ve en kötü parçanın rengindeki nokta (kritik ya da kopmuş bir parça varsa
yanıp söner). Hapın üstüne gelince panel geçici olarak açılır ("göz atma"); imleç üstündeyken açık
kalır, çıktıktan 300 ms sonra kapanır, böylece içeri girip çıkarken titremez.
Hafiftir: SVG araç başına bir kez kurulur; saniyede en çok 10 kez yalnızca renkler, sayılar ve
değiştiyse panel yazısı güncellenir, imlecin altındaki hiçbir öğe yeniden oluşturulmaz.
`src/scene/componentStress.js` (saf fonksiyonlar), `src/ui/stressHud.js`.

**Tek saat.** Uçuş sırasında sahnenin günü fiziğin zamanından gelir:
`tDays = fırlatma anındaki gün + t_sim / 86400` (`flightDays`). Her kare, aracın konumunu ve
Dünya'nın açısını aynı `t_sim`'den alır; sahnenin kendi gün hızı bekler. Böylece kare hızına ya da
zaman hızlandırmaya bağlı kayma olmaz. Dünya'nın sahnedeki dönme süresi fizikteki yıldız günüdür
(2π / `OMEGA_EARTH` = 86 164,09 s). Dünya'ya bağlı izler (geçmiş iz, yer izi) Dünya'yla döner.
Uzayda sabit olan kapalı yörünge elipsi ve Ap/Pe işaretleri, tahminden bu yana Dünya'nın döndüğü
kadar geri çevrilir (`turnWithEarth`); yeniden tahmin yapılmaz. Sunucunun zaman hızlandırma
uyarıları (`clock` olayı) olay listesinde Türkçe görünür.

Sayfa `server.py` ile açıldıysa, yerdeki bir aracı seçmek (`B` → listeden) sağdaki
**Fizik uçuşu** panelini açar (`src/ui/flightPanel.js`).

1. **Araç**: motorun roket tasarımları (`designs/presets`, `designs/custom`), Türkçe adlarla:
   sonda roketi, lise roketi, üniversite roketi (katı yakıt; APCP yakıt çubuğu modeliyle de),
   sıvı yakıtlı (LOX/RP-1) sonda roketi, 2 yolculu insanlı roket, ağır yüklü sonda roketi.
   Varsayılan, başlangıç ekranında seçilen araç cinsidir (`localStorage` → `mergen.flightDesign`).
   Uçarken sahne seçilen aracın kendi modelini çizer: model sunucunun `/api/config` cevabındaki
   `visual` alanından (`config/visual_design.py`) kurulur, yerleşimin modeli "Rampaya al" ile döner.
   Konum çizimi `enu3` (rampadan düz çizgi uzaklığı) ile yapılır: uzak menzilde de doğru.
2. **Hava**:
   - **Konuma göre** (varsayılan): rampanın bulunduğu yerin iklimi (`scene/climate.js`, bkz.
     [Kıtalar ve iklim](#kıtalar-ve-iklim)). Panel yeri, kıtayı ve koşulları yazar. Rampanın
     üstüne yerleştirdiğin rüzgârlar iklimin yer rüzgârının yerine geçer (`placements.js` →
     `windToWeather`): bölgenin içinde sabit hız ve yön, üst sınırın son %20'sinde bir kesme
     katmanıyla söner, hamle türbülans σ ≈ hamle / 2 olur. Sıcaklık, hava, jet, bulut iklimden kalır.
   - ya da motorun hazır havaları (`designs/weather`, Türkçe adlarla): yan rüzgâr, rüzgâr kesmesi,
     fırtına, buzlanma, sıcak/soğuk gün…
3. **Fırlat**: motor aracı bulunduğu enlemden uçurur. Süre tasarımın görev süresidir
   (insanlı roket inişe kadar), ekranda en az 2× hızda ve en çok ~90 s akar. Sahne zamanı durur,
   kamera araca geçer.
4. **Göstergeler**: zaman, irtifa, hız, itki, kütle, hücum açısı, rüzgâr; insanlı rokette yolcu
   yükü (G) ve paraşüt.
5. **Yön**: pusula (kuzey yukarıda) üç ok gösterir: **gidiş** (yeşil, hız vektörünün yatay yönü,
   tırmanış/iniş açısıyla), **burun** (sarı, ufka açısıyla; dik dururken nokta), **rüzgâr**
   (mavi kesikli, estiği yöne doğru). Altında rampadan uzaklık ve yönü (16 yönlü: K, KKD, KD…).
6. **Olay ekle** (uçarken): tür, hedef parça ve değerleri seçilip **Uygula** ile o anda motora eklenir:
   - Kuş çarpması: kuş kütlesi; hedef herhangi bir kanatçık (açısıyla) ya da burun/gövde.
   - Enkaz çarpması: parça kütlesi (g), bağıl hız, sıyırma açısı; hedef aynı.
   - Parça kopması: hedef yerinde duran kanatçıklar. Kopan parça listeden düşer.
   Değerler `physics/scenario.py` olay sınıflarının alanlarıdır (`/trigger` gövdesine eklenir).
7. **Olay günlüğü** (son 6) ve uçuş bitince `diagnostics/` teşhisinin kök neden satırı.
8. **Rampaya al** aracı yerine geri koyar. Taşımak ya da silmek de uçuşu sıfırlar.

#### Uçuş izleri ve yörünge (`src/scene/trajectory.js`, çizim `renderer.js` → `_drawPaths`)

Katmanlar → "Yörüngeler ve uçuş izleri" (`O`) ile açılıp kapanır. Hepsi ekrana dönük ince
şeritlerdir (WebGL çizgileri 1 piksel): altında 2 px koyu bir hale var, parlak Dünya'da da
okunur. Her çizgi tek parça, düz ve kesintisizdir (`render/ribbon.js`): komşu parçalar köşe
noktalarını paylaşır, kıvrımlarda boşluk ya da üst üste binen saydamlık yoktur; kesik çizgi deseni
kullanılmaz, böylece çizgi uzarken ya da zaman hızı değişirken desen kayıp titreşmez. Uzun yollar en
çok 1200 noktaya inceltilir; inceltme yolun başına bağlıdır, uzayan yolun eski noktaları yerinde
kalır.

| Çizgi | Renk | Ne |
|---|---|---|
| Geçmiş iz | camgöbeği, 3 px | aracın şimdiye dek izlediği yol |
| Tahmin | sarı | motor kapalı kalırsa izleyeceği yol: yerberi ~100 km'nin üstündeyse kapalı yörünge elipsi, değilse dönen Dünya üzerinde düşüş noktasına kadar yay (daha soluk) |
| Yer izi | yeşil | altından geçtiği yer ve geçeceği yer (daha soluk) |
| Ayrılan parçalar | turuncu | atılan kademe ve burun kaplaması yarıları, her biri kendi iziyle |
| Yükseklik çizgisi | beyaz, ince | araçtan dosdoğru altındaki zemine |
| İşaretler | elmas + etiket | Ap / Pe (yörünge), Tepe (alt yörünge), Düşüş ~t+… s |

**Yörünge baştan hesaplanır, her karede değil.** Sunucu uçuştan önce nominal uçuşu zaten koşar;
onun yolunu (≤ 600 nokta, rampanın doğu/kuzey/yukarı eksenlerinde) `nominal` mesajıyla bir kez
gönderir. Motor yanarken sarı çizgi bu **planlı yoldur**: sahneye bir kez çevrilir, her karede
yalnızca "şu andan sonrası" kesilir. Motor durunca serbest düşüş tahmini (iki cisim Kepler
çözümü, evrensel değişken; sürtünme ve J2 yok) **bir kez** hesaplanır ve yalnızca büyük bir
değişiklikte yenilenir:

- yol değiştiren bir uçuş olayı (kademe ayrılması, ayrılma, uydu bırakma, motor kesme, yörünge,
  ateşleme…; egzoz, hava, gaz kısma gibi olaylar sayılmaz);
- araç tahminden 2 km'den (ya da tahmin üzerinde gidilen yolun %1'inden) fazla saparsa
  (atmosfer sürtünmesi, nominalde olmayan bir yanma); bu kontrol tek bir ara değerlemedir;
- tahminin ufku dolarsa.

Saniyede en çok bir tahmin yapılır. Sunucu her kareye `kep` ekler: Dünya merkezli konum ve
eylemsiz hız, rampanın doğu/kuzey/yukarı eksenlerinde. Telemetri satırı anlık yörüngeyi (Ap, Pe,
eğim, periyot) ya da serbest düşüş tahminini (tepe, düşüş anı) yazar.

**Standart yükseklik.** Fırlatmada sahne yalnızca rampanın deniz seviyesinden yüksekliğini
(`elevation_m`) gönderir; arazi ızgarası örneklenmez. Fizik motorunda zemin rampa yüksekliğindeki
küredir, hava ise irtifa + rampa yüksekliğinde okunur (yüksek bir rampada hava daha incedir).
Telemetri **deniz seviyesinden** (`msl`) ve **yerden** (`agl`) yüksekliği yazar.

#### 3B efektler (`src/scene/flightFx.js`, çizim `renderer.js` → `_drawFx`)

| Efekt | Ne zaman | Görünüş |
|---|---|---|
| Uçuş izi | her zaman | motor yanarken beyaz duman çizgisi, sonra soluk gri |
| Nominal yol | her zaman | mavi kesikli çizgi: bozulmasız uçuşun yolu (`enu_nom`); sapma gözle görülür |
| Hız oku | hız > 0,5 m/s | kütle merkezinden yeşil ok, gidiş yönü |
| Rüzgâr oku | havada rüzgâr varsa | aracın yanında mavi ok, estiği yöne; boyu hızla büyür |
| Pusula | her zaman | rampada K/D/G/B kolları, kuzey kırmızı okla |
| Egzoz alevi | itki > 0 | iki iç içe koni, itkiyle uzar, titrer |
| Paraşüt | `crew.chute` > 0 | turuncu/beyaz dilimli kubbe, ipler burna; hareketin tersinde |
| Çarpma | kuş / enkaz | çarpan noktada parlama yıldızı, gelen yönde kırmızı ok (kuş önden, enkaz levhaya ~10° sıyırarak); kuşta tüyler, enkazda kıvılcım |
| Parça kopması | kopma / aşırı yük | kanatçık modelden silinir, levha olarak takla atıp düşer, kırıntılar saçılır |
| Buzlanma | buzlanma olayı | burunda buz kırıntıları |
| Paraşüt açılışı | kurtarma olayı | burunda beyaz bulut |
| Rampadan çıkış, iniş | olay | yerde genişleyen halka; inişte toz |

Fizik kanatçıkları (`fin_py`, `fin_pz`…: gövdenin ±y/±z yönünde) çizilen modelin en yakın
açıdaki kanatçığına eşlenir (`finNear`). Kopan kanatçık yalnız o aracın modelinden silinir
(`buildRocketMesh(…, { skipFins })`, ayrı mesh anahtarı); aynı hazır tasarımın diğer kopyaları bütün kalır.

Nasıl bağlanır:

- `server.py`, `ui/server.py` API'sini aynen sunar (`/api/config`, `/api/designs`, `/api/weather`,
  `/api/runs`, SSE akışı, `/trigger`, `/stop`; `/api/station/*` de açıktır). Her fırlatma
  karesine yalnızca `axes_enu` eklenir: aracın burun (+x) ve sancak (+y) eksenleri, rampa merkezli
  doğu/kuzey/yukarı çerçevesinde. Konum zaten karede (`enu`, `physics.telemetry.enu_from_pad`).
- İstek: `{design, params: {launch_lat_deg}, t_end, speed, weather, low_power}`. `weather` ya
  hazır havanın adı ya da `windToWeather` çıktısı (satır içi `mergen.weather/1` değerleri).
- Tarayıcı tarafı: `src/bridge/flightLink.js` (istek ve akış), `src/ui/flightPanel.js` (panel,
  kareler, olaylar). Her animasyon karesinde son iki fizik karesi arasında yumuşatılmış duruş
  `ground.flight = {enuM, nose, side, fx}` olarak düğüme yazılır; `scene.js` → `groundPose`
  bunu aracın Dünya'daki yerel doğu/kuzey/yukarı eksenlerine çevirir. Araç Dünya ile birlikte döner.

Sınırlar:

- Ekranda görünen model senin tasarımındır, uçan ise seçilen fizik tasarımıdır (boy ve görünüş
  farklı olabilir). Sahnedeki tasarımın değerleri motora gitmez (`analysis.js` → `toPhysicsParts` hazır).
- Motorun rüzgârı yatay ve rampanın çevresinde her yerde aynıdır: rüzgârın **dikey açısı** ve
  bölgenin yarıçapı motora gitmez. Rüzgârlar farklı yüksekliklere kadar çıkıyorsa en yükseği alınır.
- Paraşütsüz tasarımlarda motorda zemin teması yoktur. Araç yere inince sahne uçuşu durdurur
  ve "Yere düştü" yazar. İnsanlı roket inişi motor kendisi bildirir ("Yere indi").
- Efektler görseldir: parçacık ve kopan parçanın düşüşü fizikten gelmez (basit yerçekimi ve
  sönüm). Paraşüt boyu motorun paraşüt alanından, yönü hızın tersinden gelir. Enkazın geliş yönü
  varsayılan 10°'lik sıyırma açısıyla çizilir.
- Rampa yüksekliği motorda deniz seviyesidir. Sahnede araç rampanın rakımından kalkar.
- Uzay istasyonu (`/station`) ve uydu kampanyası sahneye bağlı değildir; istasyon sayfası
  `server.py` üzerinden de açılmaz (yalnız `python -m ui`).

### Kalite

`qualityPresets` (`low` / `medium` / `high`): doku yüksekliği (512/1024/2048 px) ve küre enlem
dilimleri (48/96/160). Piksel oranı `maxPixelRatio` (1,5) ile sınırlıdır. Kamera altındaki yer
yaması 36×72 / 56×96 / 72×128 halka×dilimdir (`low` ≈ 2,6 bin köşe). `low` piksel başına kabartma
(bump) yapmaz ve yer gürültüsünün 6 katmanından yalnızca 2'sini hesaplar (`uOctaves`). Eş yükselti
çizgileri ve yükseklik tonu kaldırıldı: yükseklik telemetride sayı olarak gösterilir.

## Kıtalar ve iklim

Dünya'nın büyük ölçeği `src/terrain/continents.js`'ten gelir. Gürültü yalnızca ayrıntıyı ekler.

| Kıta | Modellenen öne çıkanlar |
|---|---|
| Asya | Himalayalar, Karakurum, Tanrı Dağları, Tibet Platosu, Arap, Gobi, Taklamakan, Karakum, Thar çölleri, Sibirya taygası, muson kuşağı, Japonya, Endonezya adaları |
| Afrika | Sahra, Kalahari/Namib, Kongo yağmur ormanı, Atlas, Etiyopya Yaylası, Kilimanjaro, Drakensberg, Madagaskar |
| Kuzey Amerika | Kayalık Dağlar, Sierra Nevada/Kaskadlar, Sierra Madre, Appalaşlar, Mojave/Sonora, Grönland buz örtüsü, Hudson Körfezi, Büyük Göller |
| Güney Amerika | And Dağları, Altiplano, Amazon, Atacama, Patagonya |
| Avrupa | Alpler, Pireneler, Karpatlar, Kafkaslar, İskandinav Dağları, Urallar, Britanya, İzlanda |
| Okyanusya | Avustralya çölü, Uluru, Büyük Set Dağları, Yeni Gine, Yeni Zelanda Güney Alpleri, Tazmanya |
| Antarktika | ~3–4 km buz örtüsü, Transantarktik Dağlar |

Çöller kum rengi ve kuru, yağmur ormanları koyu yeşil, buz örtüleri beyazdır. Sınırlar gürültüyle
bozulur, düz elips görünmez. `continentAt(lat, lon)` ve `featuresAt(lat, lon)` bir noktanın
kıtasını ve yer şekillerini verir.

**İklim** (`src/scene/climate.js` → `climateAt(lat, lon, yükseklik)`): fırlatma yerinden motorun
hava biçimi (`mergen.weather/1`) çıkar. Kaba kurallar, tahmin değil:

| Etken | Kural |
|---|---|
| Sıcaklık | ekvatorda ~28 °C, kutuplara doğru düşer; çölde +8, buz örtüsünde −12…−22, yükseklikle −6,5 °C/km → `delta_T` |
| İnce hava | motorun rampası deniz seviyesindedir: yüksek yerde `pressure_scale × density_scale = exp(−h / 8,4 km)` (motor sınırları 0,8–1,2 ve 0,5–1,5) |
| Yer rüzgârı | 25°'nin altında alize (doğudan), 35–62° arası batı rüzgârları, Güney Okyanusu/Patagonya'da 13 m/s, kutup doğu rüzgârları, Antarktika'da katabatik; dağda güçlü, ormanda sakin |
| Hamle | dağda ve çölde (tozlu, ısıl) daha çok |
| Jet akımı | orta enlemlerde ~11 km'de 45 m/s'ye kadar |
| Bulut, yağış | yağmur ormanında sağanak (0,6–9 km), nemli orta enlemlerde kapalı hava ve çisenti; bulut tabanı donma altındaysa buzlanma |

Örnek: Sahra 24 °C, kuru, hamleli; Amazon 26 °C, sağanak; Vostok −61 °C; Atacama 2,4 km'de
hava yoğunluğu %75. Testler motorun sınırları içinde kaldığını denetler.

## Dünya'ya tıkla: yer kartı

Yerleştir paneli kapalıyken Dünya'nın herhangi bir yerine tıkla (uzaydan da olur): küçük bir kart
açılır. Kartta yer şekli ya da kıta, enlem/boylam, yükseklik ve iklimin ilk satırları yazar.
Roketler yalnızca ana üsten fırladığı için kartta fırlatma düğmesi yoktur; **Ana üsse git** kamerayı
rampadaki araca götürür. Üssün yeri Görev ekranındaki fırlatma yeridir.

## Atmosfer katmanları

`src/scene/atmosphereLayers.js`. Katmanlar menüsünde "Atmosfer katmanları" (`K`) açık gelir.

| Katman | Yükseklik | Öne çıkan |
|---|---|---|
| Troposfer | 0 → tropopoz (ekvatorda ~17 km, kutupta ~8 km) | hava olayları, bulutlar, 6,5 °C/km soğuma |
| Stratosfer | → 50 km | ozon tabakası (15–35 km, ~25 km'de işaretli), sıcaklık yeniden artar |
| Mezosfer | → 85 km | en soğuk hava (~−90 °C), meteorlar yanar |
| Termosfer | → ~600 km | Kármán hattı (100 km, uzayın sınırı, işaretli), ~1000 °C seyrek hava, ISS |
| Ekzosfer | → ~10 000 km | atomlar uzaya kaçar |

- **Sahnede**: her katmanın üst sınırı, ozon ve Kármán hattı Dünya'nın kenarında gerçek
  yükseklikte birer halka olarak çizilir (`renderer.js` → `_drawAtmoLayers`). Uzaydan bakınca
  alt katmanlar birkaç piksellik incelikte kalır: bu doğru ölçektir. Etiketler sağ üst kenarda
  üst üste binmeden dizilir, ince çizgiyle yüksekliklerine bağlanır. Dünya ekranda küçükken
  etiketler gizlenir.
- **Kamera satırı** (sol alt): kameranın bulunduğu katman, yükseklik, sıcaklık, basınç.
- **Fizik uçuşu**: göstergelerde aracın içinde bulunduğu **katman** ve **dış hava** sıcaklığı.
- Standart hava: 86 km'ye kadar US Standard Atmosphere 1976 (geopotansiyel yükseklikle), üstünde
  ortalama güneş etkinliği için tipik sıcaklık ve yoğunluk tablosu. Yalnızca gösterim içindir;
  fizik motoru kendi atmosfer modelini kullanır.

## Görev kurulumu

Sayfa açılınca **Görev kurulumu** ekranı gelir (`M` ya da HUD'daki **Görev** düğmesi yeniden açar).
Seçimler `localStorage` (`mergen.mission.v1`) altında saklanır. Hesaplar `src/mission/environment.js`
içindedir. Saf fonksiyonlardır ve birim testleri vardır.

Ekran üç bölümdür. Az kullanılan ayarlar **Gelişmiş ayarlar** altında kapalı durur.

| Bölüm | Girdiler |
|---|---|
| 1 · Araç cinsi | fizik motorunun roketleri (lise, üniversite, sonda, ağır yüklü sonda, 2 yolculu insanlı), kısa açıklamayla. Seçim "Fizik uçuşu" panelinin varsayılanı olur. Sunucu yoksa aynı liste yerleşik gelir |
| 2 · Hava ve yörünge | sıcaklık, rüzgâr, rüzgâr yönü, hedef yörünge (LEO, ISS, SSO, GTO, alt yörünge ya da özel), irtifa, eğim. Gelişmiş: rüzgâr hamlesi, üst rüzgâr (~12 km), yağış, yeröte, pitch kick, yerçekimi modeli, Dünya'nın dönüşü |
| 3 · Araç ve hazırlık | araç özeti, gerekli ve mevcut Δv çubukları, yalnızca sorunlu denetimler |

Arka planda üssün yerel g'si (WGS-84), ISA+ΔT hava yoğunluğu, fırlatma yönü
`sin β = cos i / cos φ` (kuzey/güney kolu) ve rüzgâr bileşenleri hesaplanır. "İrtifa" daire
yörüngeyi daire tutar (yeröte de aynı değere çekilir).

**Δv bütçesi:** gerekli = yerberi hızı + yükseliş kayıpları − Dünya dönüşünün katkısı. Kayıplar
tipik küçük fırlatıcı değerleridir: yerçekimi 1300, sürükleme 150 × (ρ/1,225), yönlendirme
100 m/s (`ASCENT_LOSSES`).

**Denetim eşikleri** (`assessMission`):

| Konu | DİKKAT | UYGUN DEĞİL |
|---|---|---|
| Kalkış T/W | 1,0–1,2 | ≤ 1,0 |
| Yer rüzgârı (hamle) | > 10 m/s | > 15 m/s |
| Üst rüzgâr | > 50 m/s | > 70 m/s |
| Yer sıcaklığı | < 2 °C ya da > 37 °C | < −10 °C ya da > 45 °C |
| Yerberi | < 250 km | < 160 km |
| Δv payı | 0–300 m/s | < 0 |
| Fırlatma yönü | — | eğim < enlem ya da üssün koridoru dışında |
| Yağış / yıldırım | — | var |

Güvenli koridor yalnızca iyi bilinen üslerde tanımlıdır: Kennedy 35°–120°, Vandenberg 140°–210°.
Sinop konumu yaklaşıktır.

**Sahneye etkisi:** "Görevi başlat" deyince araç, sahnede yerberi irtifasında ve seçilen eğimde
(Dünya'nın ekvatoruna göre) daire yörüngeye geçer. Bu yörünge yalnızca gösterimdir.

**Dışa aktarım:** "Görev dosyasını indir" düğmesi `tolge-gorev.json` dosyasını indirir. İçinde görev, üs,
ön analiz sonucu ve tasarım vardır. `physics` alanı fizik motorunun anahtarlarını kullanır:
`launch_lat_deg`, `pitch_kick_deg` (`scenario.DesignParams`), `gravity` (`vehicle.Dynamics`)
ve araç parça listesi. Rüzgâr ve sıcaklık fizik motorunda henüz yoktur. Şimdilik yalnızca ön
analizde kullanılır.

## Araç tasarımı

Araç tek bir yerde, **Üretim** atölyesinde (üst çubukta **Üretim** ya da `U`) bileşen bileşen kurulur:
parça ekleme/yerleştirme/boyutlandırma, analiz raporu, fırlatma öncesi ⛔/⚠ hata işareti ve açılır
bulgu kutusu (`src/ui/designReport.js`) ve **Fırlat 🚀** ile ana üsse devir hep buradadır. Kritik hata
varken fırlatma düğmesi kilitlidir. Ayrı "Tasarım" sekmesi kaldırıldı.
Bileşenler burundan kuyruğa sıralanır. Kademe 1 en alttaki, ilk yanan kademedir. Her
değişiklikte analiz yeniden hesaplanır ve 3B model yeniden kurulur. Tasarım tarayıcıda
`localStorage` (`mergen.design.v1`) altında saklanır.

| Bileşen | Girdiler |
|---|---|
| Burun konisi | uzunluk, taban çapı, et kalınlığı, malzeme (teğet ogive şekli) |
| Faydalı yük | uzunluk, çap, kütle (ham maddeye sayılmaz) |
| Tank / gövde | uzunluk, çap, et kalınlığı, malzeme, yakıt, doluluk %, tank basıncı |
| Gövde / ara kademe | uzunluk, çap, et kalınlığı, malzeme, bindirme (üstteki motoru sarar) |
| Motor | uzunluk, lüle çıkış çapı, kütle, malzeme, itki (kN), Isp (s) |
| Kanatçıklar | adet, kök/uç veter, açıklık, kalınlık, malzeme (üstteki tank/gövdenin tabanına takılır) |

**Analiz** sekmesi (`src/design/analysis.js`, ince cidar yaklaşımı):

- **Boyut:** toplam uzunluk, en büyük çap, kanat uçları arası, incelik oranı L/D, ıslak yüzey
  alanı, tank hacmi.
- **Ham madde:** malzeme başına kütle, hacim, kuru kütle içindeki pay ve yaklaşık ham madde
  maliyeti. Yakıt türüne göre kütle ve hacim de verilir.
- **Kütle özellikleri:** kuru kütle, faydalı yük, yakıt, kalkış kütlesi, yapısal oran,
  ağırlık merkezi, Ixx/Iyy (paralel eksen teoremi). Yakıt tankın dibine çökmüş kabul edilir.
- **Kademeler:** m₀, m_f, T/W, yanma süresi ve ideal Δv (Tsiolkovsky, kayıpsız tahmin).
- **Uyarılar:** çember gerilmesi `σ = p·r/t` için güvenlik katsayısı < 1,5; kalkış T/W < 1,2;
  L/D > 25 ya da < 6.

Malzeme değerleri (`materials.js`) tipik el kitabı değerleridir. Fiyatlar yalnızca örnektir;
kendi değerlerinizle değiştirin.

**Dışa aktar** sekmesi iki JSON indirir:

- tasarımın kendisi;
- fizik motoruna hazır parça listesi. Bu liste `physics/` içindeki `Part`
  (`name, mass, cm, inertia_cm, propellant`) ve `Engine` (`thrust` N, `isp`, `nozzle`,
  `direction`) alanlarıyla aynı biçimdedir. Gövde ekseni +x buruna doğrudur, orijin tabandır.
  Tanklar yapı ve yakıt olarak ayrı parçalara bölünür.

Fizik motoru henüz bağlı değildir. Araç şimdilik ~400 km'lik dairesel bir **gösterim**
yörüngesinde burnu önde uçar (`bodies.js` → `vehicle`, `spin: { prograde: true }`). Simülasyon
bağlandığında konum ve tutum `bridge.setState('vehicle', …)` ile verilir (aşağıya bakın).

## Uçuş sonu hasar görseli

`src/scene/damage.js`, `design/rocketMesh.js` → `buildWreckMesh`, `scene/flightFx.js` → `setWreck`.
Fizik motoru uçuşu araç yere değince bitirir (`physics/ground.py`: hız, sonuç `landing` /
`hard landing` / `crash`, çarpma enerjisi). Uçuşlar bu ana kadar sürer; ekrandaki hız alt çubuğun
1×/2×/3×/⏩ düğmeleriyle seçilir. Yere temas gelince (`main.js` → `makeWreck`, son telemetri karesinden):

- **Hasar tahmini** (yalnızca gösterim, fizik hesabı değil): çarpma şiddeti sonuçtan ve hızdan
  bulunur, yere ilk değen uçtan (burun, kuyruk ya da yan; temas anındaki burun yönünden) uzaklaştıkça
  azalarak parçalara dağıtılır. Kanatçıklar ve kuyruk temasında motor daha çok hasar alır. Uçuşta
  kuş/enkaz çarpması ve kopan parçalar da eklenir. Yakıt kalmışken çakılma yangındır (tanklarda %2'den
  fazla yakıt, ya da motor hâlâ yanıyorsa).
- **Sahnede enkaz**: araç son gidiş yönünde yere yatar; çarpan uç ezilir, gövdeler hasara göre
  göçer, kanatçıklar bükülür, parçalar kararır, çakılmada "Parçalandı" durumundaki parçalar gövdenin
  yanına savrulur. Çevresinde yanık izi, krater kenarı, yükselen duman ve yangında titreşen alevler
  görünür; duman ve alevler de duraklatınca durur. Kamera enkaza yaklaşır. "Rampaya al" sağlam aracı geri getirir.
- **Hasar raporu** ("Fizik uçuşu" panelinde): sonuç (Güvenli iniş / Sert iniş / Kaza), çarpma hızı,
  enerji, temas yeri, sağlamlık yüzdesi; aracın yan görünüşü her parça hasar rengiyle (yeşil → sarı →
  kırmızı, parçalananlar kesik çizgili ve ayrık, ✶ çarpma yeri) ve parça listesi (durum, çubuk, neden).

## Paraşütle kurtarma: Lise Model Roket (Paraşütlü)

- **Başlatma:** Görev kurulumunda **Lise Model Roket (Paraşütlü)** kartını seçip **Görevi başlat**
  deyince bu ön ayar (`high_school_model_rocket`) uçar. Diğer kartlarda **Görevi başlat** eskisi gibi
  Üretim tasarımını uçurur. Üretim'de de **Lise Model Roket (Paraşütlü)** hazır tasarımı var:
  **Paraşüt bölmesi** parçaları turuncu çizilir.
- **Uçuşta:** "Fizik uçuşu" panelinde katlı paraşüt kaldıkça **Paraşütü aç: …** düğmesi görünür.
  Telemetride paraşütlerin durumu yazar (Katlı / Açık / Aşırı yüklendi / Yırtıldı). Kanopi çizimi
  mürettebatsız roketlerde de görünür (`flightFx.js`, karedeki `chute`).
- **Hasar kartı:** her paraşüt bölmesi kendi kademesine bağlanır (adla, yoksa sırayla). Gösterilen yük,
  açılma q'sunun sınıra oranıdır: aşırı yükte "Ağır yük", yırtılınca "Koptu / kırıldı"
  (`scene/componentStress.js` → `chuteLoad`). Yere temas hasarı her zamanki gibi gövde ve
  kanatçıklara yazılır.
- **Günlük:** açılma satırında irtifa, hız ve q / sınır yazar. Açılma tepe noktasından önceyse ya da
  paraşüt aşırı yüklendiyse WARN, yırtıldıysa CRIT olur. Temas satırında çarpma hızı (iniş + rüzgârla
  sürüklenme), güvenli sınır, enerji ve `[landed]` / `[hard_impact]` yazar.
- **Uçuş sonu:** `terminalOf` şunlardan birini verir: `landed`, `hard_impact` (sert iniş, WARN) ya da
  `impact` (çarpma, enkaz). Üçünde de iz kilitlenir.

## Üretim atölyesi (Tinkercad gibi boyutlandırma)

`src/ui/workshop.js`, `src/render/workshopView.js`. Üst çubukta **Üretim** (`U`) tam ekran bir atölye
açar; tasarımın bir kopyası üzerinde çalışılır, **Bitti** sahneye aktarır, **Vazgeç** atar.

- **Çalışma düzlemi**: araç ızgaralı düzlemde dik durur (açık renkli, CAD benzeri ışık). Boşlukta
  sürükle ya da sağ tık: döndür · Shift+sürükle ya da orta tık: kaydır · tekerlek: yakınlaş ·
  **Sığdır** (`F`) seçili parçaya, **Ev** bütün araca bakar. Solda toplam boy cetveli durur.
- **Seçim ve tutamaçlar**: bir parçaya tıkla, kesik çizgili sınır kutusu ve beyaz tutamaçlar çıkar.
  Üst tutamaç **boyu**, alt köşeler **çapı** değiştirir (Shift ile ikisi orantılı). Kanatçıklarda
  kök veter, açıklık ve uç veter tutamaçları vardır. Tutulan tutamaç kırmızıya döner.
- **Ölçüler (mm)**: seçili parçanın boyutları kutunun yanında ölçü çizgileriyle yazar (gövdede boy ve
  çap, kanatçıkta kök, açıklık, uç, kalınlık). Sayıya tıklayıp yeni değeri yaz, Enter.
- **Izgara adımı** (sağ alt): Kapalı, 1 mm … 50 cm. Sürüklenen boyutlar bu adıma oturur.
- **Hazır roketler** (sağ üst): her hazır tasarım için bir düğme (ad, kademe sayısı, boy, yük). Tek
  tıkla yüklenir, `Ctrl+Z` geri alır. Jüri gösterimi için **Orbital Satellite Launcher (LEO Demo)**
  (`orbital_satellite_launcher`): yükle, **Fırlat 🚀**. Ana üsten kalkar, Max-Q'yu geçer, 1. kademe
  ~87 km'de ayrılır, kaporta 110 km'de atılır, 70 kN vakum üst kademesi 400 km LEO hedefinde ~397 ×
  408 km yörüngeye girer ve 300 kg uydu bırakılır. Kanatçıklar basınç merkezini kalkışta ağırlık
  merkezinin 1 çaptan fazla arkasına koyar (pasif kararlı, ön kontrolde hiç bulgu yok). Aynı belge
  `visuals/src/design/orbital_satellite_launcher.json` içinde de durur; Python uçuş testi
  (`tests/test_orbital_launcher_preset.py`) onu uçurur, `visuals.test.mjs` ikisinin aynı kaldığını denetler.
  **Space Station Module Launcher (LEO Demo)** (`space_station_launcher`) ağır sürümdür: 43,1 m,
  187 t, 2 kademe LOX/RP-1. 2700 kN 1. kademe (kalkışta itki/ağırlık 1,47), büyük kanatçıklar,
  4,6 m kaporta ve 240 kN / 348 s vakum üst kademesi 2 t'luk uzay istasyonu çekirdek modülünü taşır.
  1. kademe ~89 km'de ayrılır, kaporta 110 km'de atılır, üst kademe ~398 × 403 km'de kesilir ve
  modül bırakılır. Ön kontrolde bulgu yoktur. Belgesi `visuals/src/design/space_station_launcher.json`,
  Python uçuş testi `tests/test_station_launcher_preset.py`.
- **Şekiller** (sağ): burun konisi, tank, gövde, faydalı yük, motor, kanatçık. Tıklayınca seçilinin
  altına eklenir; araca sürükleyip bırakınca bırakılan yükseklikteki yere girer. Yeni parçanın çapı
  komşusuna uyar. Parçalar burundan kuyruğa bir yığındır (analiz ve fizik dönüşümü bunu ister):
  sıra **▲ ▼** (ya da ok tuşları) ile değişir.
- **Şekil paneli**: ad, kademe, malzeme, yakıt, et kalınlığı, doluluk, basınç, itki, Isp, kütle…
- **Geri al / Yinele** (`Ctrl+Z`, `Ctrl+Shift+Z` / `Ctrl+Y`), **Çoğalt** (`Ctrl+D`), **Sil** (`Delete`),
  `Esc` seçimi bırakır, bir daha basınca atölyeyi kapatır.
- **Alt çubuk**: boy, en büyük çap, kanat açıklığı, kalkış kütlesi, ağırlık merkezi, itki/ağırlık,
  Δv, uyarılar; hata varken "Bitti" kapalıdır ve hata yazılır.

### Yörüngede kalan araçlar (`src/scene/orbiters.js`, `src/ui/orbiterPanel.js`)

Uydu ya da uzay istasyonu modülü bırakıldıktan sonra fizik koşusu birkaç saniye içinde biter
(canlı koşu 30 s duvar saati bütçesinde kalsın diye). Bırakılan araç ise sahneden kalkmaz:

- **Devir**: koşunun `done` mesajı bırakılan aracı taşır (`visuals/server.py` → `physics/orbiter.py`).
  İçinde bırakılma anındaki konum ve hız (rampanın Doğu/Kuzey/Yukarı eksenlerinde), cinsi
  (uydu / istasyon), güç modeli ve fiziğin bir tur boyunca izlediği yörünge bulunur (güneşte geçen
  pay, tutulma, batarya). Sahnede roketin kendi gövdesi ve yörünge halkası bu araca devredilir.
- **Uçmaya devam**: araç sahne saatiyle Kepler yörüngesinde ilerler (`trajectory.js propagate`,
  kare başına ~10 Newton adımı). Halkası uzayda sabit kalır, Dünya altında döner. ❚❚ ve 1×/2×/3×/⏩
  ona da uyar. Ağ yok: bir eşkenar dörtgen işaret, bir etiket ve bir halka (düşük donanım dostu).
- **Işık ve güç**: Dünya'nın gölgesi sahnenin Güneşi'nden hesaplanır. Güneşte paneller bataryayı
  doldurur, tutulmada batarya yükü taşır. Hızlı sarmada fiziğin tur ortalaması kullanılır.
- **Yörüngede paneli** (sağ üst): her araç için ad, irtifa, ☀/☾ ve batarya yüzdesi. Satıra tıklayınca
  kamera araca geçer ve bilgi kartında canlı telemetri görünür: irtifa, hız, yerberi × yeröte, tur
  süresi, ışık ve batarya, bırakılalı geçen süre, tahmini ömür, SOI merkezi. ✕ aracı sahneden kaldırır.
  Konsol günlüğüne "… yörüngede kalıyor" satırı düşer.
- **Kalıcılık**: liste `localStorage`'da (`mergen.orbiters`) saklanır; sayfa yenilense de araçlar
  yörüngede kalır. En çok 8 araç tutulur. Fiziğin tahmini ömrü dolunca araç atmosfere girmiş sayılır
  ve listeden düşer.
- Ardışık iki fırlatma (önce uydu, sonra istasyon modülü ya da tersi) iki aracı birlikte yörüngede
  gösterir; harcanmış kademelerin izleri uçuş bitince kilitlenir.

### İHA / drone (`src/scene/uav.js`, `src/ui/uavPanel.js`, `src/ui/uavBuilder.js`)

- **Tesis:** ana üssün içinde İHA pisti ve hangarı (`mainBase.js` `UAV_PAD`, `UAV_HANGAR`, `BASE_SPOTS`
  içinde `uav`). Ayrı harita yok.
- **Üretim → İHA / Drone:** hazır üç İHA (`src/design/uav_presets.js`: dört rotorlu Gözcü, altı rotorlu
  Taşıyıcı, kanatlı V4) ve alanlar: rotor sayısı, kol, pervane, motor itkisi ve kütlesi, gövde,
  batarya (Wh, kg), kamera / sensör (kütle, görüş açısı), su geçirmezlik, kanat alanı, en büyük eğim ve
  hız. Özet (kütle, itki/ağırlık, askıda güç, havada kalma) Python'daki sayılarla aynıdır; çakışan
  pervane ya da yetersiz itki uyarılır ve uçuş düğmesi kapanır. Tasarım `localStorage`'da kalır.
- **Uçuş:** "İHA'yı uçur 🚁" ya da üst çubuktaki **İHA** düğmesi. Sol altta kumanda: telemetri,
  mod, Kalkış / İniş / Kuş ve iki ekran çubuğu (dokunmatik de olur). Klavye: `W/S` gaz, `A/D` dönüş,
  oklar ileri / yana, `T` kalkış, `G` iniş, `V` mod, `Shift` tam çubuk. Kamera İHA'yı izler.
- **Saat:** ❚❚ ve 1× / 2× / 3× İHA'nın fizik saatine gider (⏩ = 3×); sahnenin günü bu saatle ilerler,
  yörüngedeki uydu ve istasyon da onunla akar.
- **Hasar kartı:** F1 tarzı kart İHA'yı üstten gösterir (gövde, kollar, her rotor, motorlar, aviyonik +
  kamera, batarya, kanat); yan panelde neden ve sağlık. Kopan rotor 3B modelde de kaybolur.
- **Dönen pervaneler ve korumalar:** her pervane iki kanatlı tek çubuk ve göbek (en çok 24 üçgen),
  çevresinde 10 parçalı ince koruma halkası. Çizici pervaneyi kendi ekseninde bir küçük matrisle
  döndürür (`part.pivot`, `fx.spin`); yeni geometri yok. Açı fiziğin tur sayısından gelir (`rotorSpin`):
  ❚❚'de kareler arası ileri kestirme tutulur, pervaneler olduğu yerde durur; 2× / 3×'te aynı oranda
  hızlanır. Ekranda devir ×1/15 gösterilir (5 500 rpm ≈ saniyede 6 tur), gazla orantılı.
- **Düşük donanım:** model birkaç yüz üçgen, kareler arası poz hızla ileri kestirilir (20 Hz kare,
  akıcı görüntü), panel en çok 10 kez/sn yenilenir.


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
- Logaritmik derinlik yalnızca köşe gölgelendiricisinde hesaplanır (`EXT_frag_depth` gerekmez).
  Çok büyük üçgenlerde küçük derinlik hataları olabilir; küreler yeterince ince bölündüğü için görünmez.
- Yakın plan ayrıntısı tek bir 256² karodur; kamera uzaktayken GPU'da örneklenmez.
- Kamera durumunda NaN oluşursa döngü durur ve son durum konsola yazılır (CLAUDE.md kuralı).
