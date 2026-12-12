# Tölge
TU hackathon takımı — düşük donanımlı bilgisayarlar için hafif bir Uydu ve Uzay Görevi simülasyonu.

Düşük donanımlı bilgisayarlara uygundur (saf NumPy, varsayılan olarak tek iş
parçacığı, isteğe bağlı CuPy ile GPU toplu çalıştırma ve GPU yoksa otomatik CPU
geçişi). Matematiksel tutarlılığa öncelik verir: RK4, iki cisim + J2, değişken
kütle, itki/kırılma, kopma anında paralel eksen teoremiyle kütle özelliklerinin
güncellenmesi, aerodinamik yuvarlanma/sapma asimetrisi ve artık (residual)
tabanlı tasarım hatası teşhisi.

## Hızlı başlangıç

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements-dev.txt
.venv/bin/python -m pytest -q -m "not slow"   # hızlı birim testleri (~60 sn)
.venv/bin/python -m pytest -q                # tümü, uçtan uca teşhisler dahil (~6 dk)
.venv/bin/python -m pytest -q tests/test_integration_edges.py   # uç durum / regresyon geçişi (~1 dk)
.venv/bin/python -m ui                 # arayüz: http://127.0.0.1:8050 (fırlatma)
                                       #         http://127.0.0.1:8050/station (istasyon)
```

İstasyonu tarayıcı olmadan çalıştırmak (telemetri CSV + teşhis metni):

```bash
.venv/bin/python -m ui.station_cli --orbits 1 --set radiator_area=45 \
    --event '{"type": "reboost", "t": 600, "duration": 900}' \
    --event '{"type": "mmod", "t": 2700, "part": "array_p2"}' --csv telemetri.csv
```

`python -m ui` seçenekleri: `--port 8050`, `--host 127.0.0.1`, `--cpu` (GPU
taramasını tamamen atla). Arayüz yalnızca Python standart kütüphanesi ve düz
JavaScript/canvas kullanır — ek paket, CDN veya WebGL gerekmez.

## Dizin yapısı

```
physics/            çekirdek fizik motoru
  constants.py      WGS-84 / EGM-96 sabitleri
  integrators.py    RK4 adımı + sabit adımlı integratör (NumPy/CuPy bağımsız)
  gravity.py        iki cisim + J2 ivmesi, yörünge sürüklemesi (balistik katsayı, dönen atmosfer),
                    J2 seküler RAAN/perije kayması, dairesel yörünge bozunum hızı
  soi.py            etki küreleri (patched conics): Dünya, Ay, Venüs, Mars; baskın cisim ve geçiş günlüğü
  atmosphere.py     beş katmanlı atmosfer (troposfer → ekzosfer): 0–86 km ISA/US76, üstü US76
                    termosfer sıcaklığı + düzgün yoğunluk; güneş etkinliği (F10.7, Ap), ekzosfer tabanı,
                    serbest yol, Knudsen sayısı; standart dışı gün (ΔT_ISA), yoğunluk dağılımı (1+δρ)
  frames.py         kuaterniyonlar, yön kosinüs matrisleri, yönelim yardımcıları
  mass_properties.py parçalar, montaj, paralel eksen teoremi, Δm / Δr_cm / ΔI
  impact.py         kuş çarpması / enkaz sıyırması itkisi, tepe yük, kırılma kontrolü
  birds.py          oyuncunun kuş çarpması: bölge (burun/gövde/kanatçık/motor), enerji, WARN/CRIT, teşhis
  aero.py           sirkülasyonlu taşıyıcı yüzeyler (Kutta–Joukowski), gövde aerodinamiği, asimetri
  vehicle.py        6 serbestlik dereceli değişken kütleli dinamik; her denklem terimi ayrı raporlanır
  simulator.py      adım adım ilerleyen olay güdümlü RK4: çarpma → kırılma → kopma, canlı olay ekleme
  scenario.py       tasarım parametreleri, referans roket, rampa fırlatışı, senaryo olayları
  propulsion.py     yakıt / itki: yakıt türleri (katı, sıvı çift bileşen, kriyojenik, tek bileşen),
                    tank tank kütle, CM ve eylemsizlik, yükseklikle değişen itki/Isp, gaz kısma,
                    çalkantı, sızıntı, yakıt bitmesi, egzoz efekt durumları
  crew.py           mürettebat: hissedilen G, G dozu, darbe atımı, yakınlık / çarpışma / iniş, paraşüt
  environment.py    dış ortam: rüzgâr / kesme / hamle / türbülans, standart dışı atmosfer, yağmur,
                    buzlanma, fırlatma rayı, aerodinamik aşırı yük; uzay havası (F10.7, Ap, akı)
  telemetry.py      türetilmiş telemetri (irtifa, hücum açısı, ENU konumu, nominal sapma)
  guard.py          acil durdurma: 30 sn hesaplama süresi, bellek sınırı, NaN/ıraksama → logs/
  backend.py        varsa CuPy, yoksa NumPy (CPU'yu zorlamak için MERGEN_FORCE_CPU=1)
  vec.py            hızlı 3B vektör çarpımı (RK4 döngüsünün sıcak yolu)
  satellite/        uydu test ve doğrulama evresi (HST benzeri)
    model.py        HST benzeri yapı (~11 t), tasarım parametreleri, ±3σ toleranslar, test limitleri
    environment.py  β açısına göre Güneş yönü, yumuşatılmış silindirik gölge, analitik tutulma oranı
    thermal.py      4 düğümlü ısıl ağ (güneş/tutulma, albedo, Dünya IR, ışınım, iletim, termostat),
                    metroloji kafesinin genleşmesi (despace) ve eğilmesi (tilt)
    power.py        güneş paneli üretimi, batarya şarj/deşarj verimleri, karşılanamayan yük
    pointing.py     reaksiyon tekerleği PID (sınırlı tork, anti-windup), yerçekimi gradyanı,
                    güneş basıncı, terminatör "thermal snap", tekerlek dengesizliği titreşimi
    optics.py       Ritchey–Chrétien odak kayması, odak derinliği, Maréchal/titreşim Strehl oranı
    campaign.py     doğrulama kampanyası (4 yörünge ısıl/güç + yönelme + optik + limit kontrolleri),
                    yörüngede enkaz çarpması/kopma ve sonuç kütle özelliklerinin aktarımı
  station/          uzay istasyonu simülasyonu (~120 t, LVLH'de tutulan)
    config.py       tasarım parametreleri, modüller/kafes/paneller/radyatörler, kenetlenme portları, limitler
    state.py        durum vektörü: r, v, q, ω, h (CMG momentumu), m, batarya, karşılanamayan yük, 3 sıcaklık
    orbit.py        kalan yüzeylere göre sürükleme ve aerodinamik tork, yörünge yükseltme itkisi
    attitude.py     LVLH hedef çerçevesi, CMG/tekerlek kontrolü (tork ve momentum doyumu),
                    yerçekimi gradyanı torku
    power_thermal.py tutulma, hasarlı/kopan panellere göre güç, batarya, 3 düğümlü ısıl ağ
    events.py       mikrometeoroid/enkaz çarpması ve sıyırma, kopma, kenetlenme/ayrılma, yörünge yükseltme
    sim.py          bağlı RK4 modeli, adım adım simülasyon, telemetri, yörünge sapması
diagnostics/        artık tabanlı tasarım hatası teşhisi
  residuals.py      nominal ve gerçek uçuş arasındaki kanal artıkları, eşik aşımı (başlangıç anı)
  attribution.py    denklem terimi, tasarım parametresi ve olay bazlı kök neden atfı
  report.py         uçuş evreleri ve kısa nicel kök neden raporu
  soi.py            etki küresi geçişlerinin özeti (Dünya küresinden çıkan uçuşlar)
  subsystems.py     uydu testi artıkları, alt sistem kök nedeni, fırlatma/uçuş ↔ uydu alanı ayrımı
  station.py        istasyon artıkları, belirtiler, olay / denklem terimi / parametre atfı
  crew.py           mürettebat hayatta kalma teşhisi: karşı-olgusal olay / parametre atfı
  weather.py        hava etkisi: dış hava şiddeti ↔ tasarım marjı ayrımı (sakin hava karşı-olgusu)
  propulsion.py     yakıt kök nedeni: erken yakıt bitmesi, sızıntı, çalkantı / CG kayması, Isp marjı
  fitting.py        ortak doğrusal olmayan tek parametre oturtma (uydu ve istasyon)
ui/                 hafif web arayüzü + canlı telemetri (SSE)
  server.py         REST + SSE sunucusu (fırlatma ve istasyon modları)
  station.py        istasyon oturumu: arka plan RK4 döngüsü, kareler, olay özetleri
  station_cli.py    tarayıcısız istasyon çalıştırma (CSV + teşhis)
  static/           index.html / app.js (fırlatma), station.html / station.js, plot.js (ortak grafik)
config/             tasarım dosyası şeması, doğrulayıcı ve yükleyici
  schema.py         mergen.design/1 şeması + açık hata mesajları
  loader.py         ön ayar / özel dosya arama, extends birleştirme, önbellek
  miniyaml.py       bağımlılıksız YAML alt kümesi okuyucu (PyYAML varsa o kullanılır)
designs/
  presets/          yerleşik tasarımlar (JSON): sounding_rocket, high_school_rocket, high_school_model_rocket,
                    university_rocket, crewed_hop, hst_satellite, space_station,
                    liquid_sounding_rocket (LOX/RP-1 tanklı), university_rocket_apcp (katı yakıt tanesi)
  custom/           kendi tasarımlarınız (JSON/YAML); iki örnek dosya
  weather/          hava ve uzay havası ön ayarları (mergen.weather/1)
    custom/         örnek özel havalar + _template.yaml (kopyalayıp düzenleyin)
tests/              pytest birim testleri
```

## Tasarım dosyaları (ön ayarlar ve özel tasarımlar)

Araçlar, uydular ve istasyonlar artık kodda değil, taşınabilir JSON/YAML
dosyalarında tanımlanır. Fizik kodu dosyayı okur ve hata enjeksiyonu ile
parametre oturtma aynen çalışır. Her tasarım sınıfı (`DesignParams`,
`SatDesign`, `StationDesign`) dosyanın adını `preset` alanında taşır.

```bash
.venv/bin/python -m ui.station_cli --design station_third_radiator --orbits 1
.venv/bin/python -m ui.station_cli --design yol/benim_istasyonum.yaml
```

```python
from config import load_design, list_designs
from physics.scenario import DesignParams, Scenario
from physics.station import StationDesign, run_station

p = DesignParams.from_preset("university_rocket")       # adıyla
s = StationDesign.from_preset("designs/custom/station_third_radiator.yaml")   # yoluyla
sonuc = Scenario(p.with_(fin_cant_deg=0.5), t_end=40).run()
```

Eski kullanım değişmedi: `DesignParams()`, `SatDesign()`, `StationDesign()`
yerleşik ön ayarlara eşittir. `FINS`, `ARRAYS`, `PORTS`, `XT` gibi sabitler de
çalışır. Üç eski tasarım dosyadan bit düzeyinde aynı kütle özelliklerini ve
uçuşu verir (testlerde sabitlenmiştir).

**Ön ayarlar** (`designs/presets/`):

| ad | tür | not |
|---|---|---|
| `sounding_rocket` | roket | 2,9 t, 60 kN, Isp 250 s, RCS sönümleyici (varsayılan) |
| `high_school_rocket` | roket | 3,2 kg, 150 N I sınıfı motor, kontrolsüz; tepe ≈ 1,2 km |
| `high_school_model_rocket` | roket | "Lise Model Roket (Paraşütlü)": aynı gövde + çift paraşüt (tepe noktasında sürüklenme, 250 m'de ana); tepe ≈ 1,2 km, ≈ 4 m/s iniş |
| `university_rocket` | roket | 24 kg, 2 kN M sınıfı motor, kontrolsüz; tepe ≈ 4,9 km |
| `crewed_hop` | roket | 2,1 t, 2 yolcu, 55 kN; tepe ≈ 7,8 km, sürüklenme + ana paraşüt, 6,9 m/s iniş |
| `hst_satellite` | uydu | HST benzeri gözlemevi (≈ 10 t) |
| `space_station` | istasyon | ≈ 120 t, 4 panel kanadı, 2 radyatör, 3 kenetlenme portu |

Lise ve üniversite roketleri temsili değerlerdir (yarışma sınıfı). Kendi
ölçülerinizle güncelleyin.

**Şema** (`mergen.design/1`, SI birimleri):
- **Üst düzey:** `schema`, `kind` (rocket/satellite/station), `name`, `label`,
  `description`, `extends`, `params` (tasarım parametreleri; bilinmeyen ad
  hatadır), `ui_ranges` (`[min, max, adım]`), `components`.
- **Bileşen:**
  - zorunlu: `name`, `mass`, `position` (yerel koordinat, m), `inertia`;
  - `inertia` biçimleri: `{shape: cylinder, radius, length}`, `box`, `sphere`,
    `point` veya `{tensor: 3×3}`;
  - isteğe bağlı: `type`, `joint_strength` (kopma eşiği, N; yoksa kaynaklı).
- **Türe özgü alanlar:**
  - roket: `engine {thrust, isp, nozzle, direction}`, `aero {ref_area, cd, cp}`,
    `geometry {nose_x, length}`, kanatçıkta `fin {normal, chord, span,
    cn_alpha, cant_sign}`;
  - uydu: `sun_area`, `reflectivity`;
  - istasyon: `drag_area`, `ports`, `thruster {x}`.
- **Parametre bağı:** bir sayı yerine parametre adı yazılabilir
  (`joint_strength: fin_strength` veya `{param: array_area, scale: 0.6366}`).
  Böylece değer hata enjeksiyonunu ve oturtmayı izler.

**Özel tasarım:** bir ön ayardan başlayıp yalnızca farkı yazın:

```yaml
schema: mergen.design/1
name: benim_istasyonum
extends: space_station
params: {radiator_area: 45.0}
components:
  - name: radiator_z            # yeni ad → eklenir
    type: radiator
    mass: 800.0
    position: [-5.43, 0.0, -5.5]
    inertia: {shape: box, size: [0.2, 12.0, 4.0]}
    joint_strength: radiator_joint_strength
    drag_area: 8.0
  - name: truss                 # var olan ad → yazılan alanlar değişir
    mass: 30500.0
  - name: radiator_s            # remove: true → çıkarılır
    remove: true
```

Dosyayı `designs/custom/` içine koyun (ya da `MERGEN_DESIGN_PATH` ile başka
klasörler ekleyin). Arayüzde "Design" listesinde görünür. "load JSON/YAML
file…" ile tarayıcıdan da yüklenebilir; yüklenen tasarım yalnızca bellekte
tutulur ve dosya yoluna `extends` veremez. Özel tasarım bir ön ayarın adını
kullanamaz.

**Doğrulama** yükleme anında yapılır. Tüm sorunlar tek seferde, yol bilgisiyle
listelenir:
- zorunlu alanlar;
- pozitif fiziksel değerler (kütle, itki, Isp, alanlar, dayanım);
- 0–1 aralığındaki oranlar;
- NaN/sonsuz sayılar;
- 3 elemanlı vektörler ve fiziksel atalet tensörü (simetrik, pozitif yarı
  tanımlı, üçgen eşitsizliği);
- yinelenen adlar, türe uygun bileşen tipleri, roket için tek `core` ve en az
  bir yakıt, istasyon için panel/radyatör/yakıt;
- yazım hatalarında "did you mean …?" önerisi.

Örnek:

```
benim.yaml: invalid design (2 problems)
  - params.radiator_aera: unknown design parameter for a station — did you mean radiator_area, …?
  - components[1] (lab).mass: must be finite (got nan)
```

Ayrıştırma yalnızca standart kütüphaneyle yapılır (json + YAML alt kümesi);
1 MiB üstü dosyalar reddedilir. YAML alt kümesi şunları destekler:
- girintili eşlemler ve listeler;
- satır içi `[..]` / `{..}`;
- tırnaklı ve düz metin;
- sayılar ve yorumlar.

Çapa, etiket ve çok satırlı metin desteklenmez; bunlar için satır numaralı
hata verilir.

## Mürettebatlı roketler (yolcu, G yükü, yakınlık)

Bir roket tasarımına `crew` bölümü eklenince yolcular gövdeye birer parça olarak
eklenir. Toplam kütle m, kütle merkezi r_cm ve atalet tensörü I paralel eksen
teoremiyle güncellenir. Her yolcu varsayılan olarak 0,5 × 0,45 × 0,9 m'lik
oturan insan kutusudur.

```yaml
crew:
  crew_mode: crewed              # uncrewed → yolcular tamamen yok sayılır
  impact_injury_mps: 9.0         # iniş / çarpışma hızı eşikleri
  impact_fatal_mps: 15.0
  passengers:
    - {name: commander, mass_kg: 85, pos_m: [3.0, 0.25, 0.0], g_tol_max: 15, g_dose_limit: 150}
recovery:
  stages:
    - {name: drogue, cd_area_m2: 15, deploy: apogee, inflation_s: 1.5}
    - {name: main, cd_area_m2: 700, deploy: {altitude_m: 1500}, inflation_s: 6}
mission:
  dt: 0.05
  hazards:
    - {name: tethered_aerostat, center_enu: [700, 10, 1830], radius_m: 40, near_miss_m: 150}
```

Yolcu alanları: `g_injury` ve `dose_injury` (varsayılan: ölümcül eşiğin %70'i),
`g_pulse_max` (darbe atımı, varsayılan 40 g) ve `inertia`.

**Her RK4 adımında ek sağ taraf hesabı yapılmaz.** Adımın kendi sonucu
kullanılır ve izleyicinin maliyeti adım başına yaklaşık %19'dur.

- **Hissedilen yük** (koltuk ivmeölçeri):
  - formül: `a = Cᵀ(Δv/Δt − ḡ) + ω̇×ρ + ω×(ω×ρ)`, `ρ = r_koltuk − r_cm`;
  - büyüklük `n_G = |a|/g₀`, eksenel `n_x` (+ göğüsten sırta), yanal `n_⊥`;
  - adım ortalaması kullanılır.
- **Doz:** `D = ∫ max(0, n_G − 1) dt` (g·s).
- **Eşik geçişleri:** sınır aşılınca yaralanma, ardından ölüm kaydedilir. Kayıtta
  adım içine enterpolasyonla bulunan tam an ve neden (`g_peak`, `g_dose`)
  bulunur.
- **Darbe atımı:** çarpma itkisi adımlar arasında uygulanır. Koltuğun hız
  değişimi `Δv + Δω×ρ` temas süresine bölünür (`impact_pulse`).
- **Yakınlık:** engeller rampa ENU çerçevesinde küre olarak tanımlanır; sabit
  hızla hareket edebilirler. İki adım arasındaki doğru parçasına en yakın mesafe
  tam olarak hesaplandığı için hızlı bir geçiş kaçırılmaz.
  - `near_miss` < `near_miss_m`;
  - kürenin içine girilirse `collision`: uçuş durur ve çarpışma hızı mürettebat
    eşikleriyle karşılaştırılır.
- **Yer:** iniş hızı ≤ 9 m/s ise iniş, ≤ 15 m/s ise sert iniş (yaralanma),
  üstü kaza sayılır. Uçuş temas anında durur.
- **Paraşüt:** C_D·A hava hızına karşı CM'den uygulanır ve açılma süresince
  doğrusal artar; açılma şoku buradan gelir. Bir sonraki kademe öncekinin yerini
  alır. Açılma tepe noktasında ya da tepe noktasından sonra verilen irtifada
  olur.
- **Tasarım parametreleri:**
  - `crew_mass_kg`: kişi başı ek kütle;
  - `chute_area_scale`, `chute_inflation_scale`: paraşüt alanı ve açılma süresi
    çarpanları.
  - Bunlar yalnızca mürettebatlı ya da paraşütlü tasarımlarda kaydırıcı olarak
    görünür.

**Mürettebat teşhisi** (`diagnostics/crew.py`, `diagnose()` raporuna otomatik
eklenir):
1. **Bulgu:** en ağır ve en erken kayıt alınır (ölüm > yaralanma > çarpışma >
   yakın geçiş).
2. **Mekanizma:** tepe anındaki yük denklem terimlerine ayrılır: itki,
   aerodinamik, paraşüt, dönme. Örnek: "11,1 g = paraşüt +11,1 g; ana paraşüt
   1500 m'de 51 m/s ile açıldı".
3. **Kök neden:** uçuş, şüphelilerden biri olmadan yeniden simüle edilir:
   - her enjekte edilmiş olay kaldırılır;
   - tasarım dosyasından farklı olan her parametre nominale döndürülür.
   Sonucu hafifleten şüpheli nedendir. Böylece zincirleme durumlar ayrılır;
   örneğin itki sapması → yörünge kaybı → paraşütün yüksek hızda açılması →
   43 g. Bu durumda neden itki sapmasıdır, kanatçık açısı değildir.
4. **Tasarım sınırı:** hiçbir şüpheli açıklamıyorsa nominal tasarım sınırı
   aşıyordur. Yöneten parametrede (itki, açılma süresi, paraşüt alanı, eğim
   tekmesi) ≤ 6 koşuluk ikiye bölme ile gereken değer önerilir. Sert inişte
   gereken C_D·A ayrıca `√(2mg/ρC_DA)` ile hesaplanır.

```
CREW FATAL (passenger): felt G-load above the tolerance at t=169.01s (13.1 g vs limit 12 g, mostly axial).
ROOT CAUSE: design parameter 'Parachute inflation time scale' = 0.05 (nominal 1): resetting it makes the flight safe (margin -9% → +235%).
```

Arayüzde mürettebatlı tasarım seçilince üst çubukta canlı "crew g · g·s" göstergesi
çıkar. Olay günlüğünde paraşüt, yakın geçiş, çarpışma, iniş ve mürettebat
kayıtları görünür; teşhis panelinde mürettebat bölümü yer alır.

Mevcut roketler mürettebatsız kalır: izleyici takılmaz ve sonuçları bit düzeyinde
aynıdır.

## Yakıt ve itki fiziği

Tasarım dosyasında `propulsion` bölümü varsa yakıt artık tek bir toplu kütle
değil, ayrı tanklardır. Bölüm yoksa eski davranış bit düzeyinde aynen korunur
(durum vektörü 14 elemanlı kalır).

```json
"propulsion": {
  "propellant": "lox_rp1",                   // apcp, kno3_sorbitol, lox_rp1, nto_mmh,
                                             // lox_lh2, lox_ch4, hydrazine, htp veya {"base": ..., ...}
  "isp_sl": 265, "isp_vac": 300, "exit_pressure_kpa": 60,
  "throttle": {"min": 0.5, "max_q_kpa": 40, "max_g": 6},
  "slosh": true, "slosh_damping": 0.02,
  "tanks": [{"component": "lox", "role": "oxidizer"},
            {"component": "rp1", "role": "fuel"},
            {"component": "rcs_n2h4", "role": "rcs"}],
  "rcs": {"propellant": "hydrazine", "isp": 220, "arm_m": 0.6}
}
```

- **Kütle akışı:** her RK4 adımında ṁ = −F/(Isp g0). Çift bileşenli yakıtta akış
  karışım oranına göre oksitleyici ve yakıt tanklarına bölünür. Karışım oranı
  optimumdan saparsa verim düşer ve bir tank önce biter (öteki tankta yakıt kalır).
  Katı yakıtta itki, tane şekline göre (`neutral`, `progressive`, `regressive`,
  `boost_sustain`) yanan kesirle değişir; katı motor kısılamaz ve durdurulamaz.
- **CM ve eylemsizlik:** sıvı, tankın arka tarafında bir sütun olarak durur.
  Tank boşaldıkça CM kayar; eylemsizlik tensörü kuru gövde ile tankların toplamından
  paralel eksen teoremiyle yeniden hesaplanır. Katı tanede iç delik büyür.
- **Yüksekliğe bağlı itki:** F = ṁ g0 Isp_vac η − p_a A_e. Deniz seviyesinden
  vakuma itki ve Isp yükselir. Max-Q ve G sınırında gaz otomatik kısılır.
- **Çalkantı:** sıvı tanklarda yay-kütle modeli (ilk yanal mod). Yan rüzgâr,
  hamle veya ani dönüş hızı çalkantıyı uyarır; çalkantı gövdeye bozucu tork verir.
- **Arızalar:** yakıt bitmesi ve teklemeli sönme (yakıt çökelmezse gaz yutma),
  sızıntı (itki üretmeden kütle kaybı ve deliğin bulunduğu yerde küçük tahliye itkisi),
  komutla motor kesme, LOX/LH2 buharlaşması. RCS tankı boşalınca kontrol torku biter.
- **Olaylar:** `{"type": "leak", "t": 20, "tank": "lox", "rate": 15}` ve
  `{"type": "cutoff", "t": 60}`. Arayüzde "+ Fuel leak" ve "+ Engine cutoff"
  düğmeleri de var.

**Egzoz efekt durumları (düşük donanım dostu):** her telemetri karesinde
`propulsion` alanı gelir: `regime` (`nominal`, `overexpanded`, `underexpanded`,
`underexpanded_vacuum`, `sputtering_flameout`, `fuel_leak_vent`, `cutoff_meco`,
`off`), `intensity` (0–1), `expansion`, gaz konumu, Isp ve tank doluluk oranları.
Arayüz alevi birkaç düz şekille çizer: uzunluk yoğunluğa, genişlik genleşme
oranına bağlıdır. Teklemede alev titrer, sızıntıda yanda gri bir bulut çıkar.
Parçacık veya shader kullanılmaz.

**Teşhis:** `diagnostics/propulsion.py` gerçek uçuşu nominal uçuşla karşılaştırır.
Erken yakıt bitmesinde kaybolan yakıtı kalemlere ayırır (sızıntı, eksik dolum,
karışım oranı yüzünden diğer tankta kalan yakıt) ve en büyük kalemi kaldıran
karşı-olgusal uçuşla doğrular. Ayrıca sızıntıyı, çalkantıyı (10 kat sönümle
"bölmeli tank" karşı-olgusu), yanal CG kaymasını ve deniz seviyesi↔vakum Isp
marjını (karşı basınç kaybı, en iyi çıkış basıncı, akış ayrılması riski) raporlar.

```
PROPULSION ROOT CAUSE [leak]: premature fuel depletion: burn ended at 57.5 s instead
of 90.6 s (-37 %): 570 kg leaked overboard.
  counterfactual 'without the leak': burn 90.6 s (nominal 90.6 s)
```

## Yer teması, kademe ayırma ve yörüngeye giriş

**Yapısal sınırlar (`physics/structure.py`):** her roket uçuşunda iki kırılma denetlenir.
Kanatçık aşırı yükünde her kanatçığın yerel hava hızından (gövde dönüşü dahil) normal kuvveti
bağlantı dayanımıyla karşılaştırılır. Aşan kanatçık kopar; bu artık sakin havada da olur, önceden
yalnızca hava etkinken denetleniyordu. Burun kırılmasında burun konisi narin cisim normal
kuvvetini taşır: N = q·A·2·|sin α|, kök momenti M = N·0,534·L_burun. M, tasarımın
`geometry.nose_moment_max` değerini (et kalınlığı ve malzemeden: min(σ_y, 0,3·E·t/r)·πr²t,
güvenlik katsayısı yok) aşarsa araç parçalanır. `breakup` olayı yazılır ve uçuş biter. Bu değerler
3B tasarımdan otomatik gelir. Örnek: 5 m motor üstünde 100 m burun kalkıştan önce "kritik" (statik
pay −55 kalibre, burun eğilmesi) işaretlenir; yan rüzgârda devrilir ve burnu 20 s civarında kırılır.

**Kalkışta duruş tutma:** `gravity_turn` güdümü, yönlendirme hızına (`steer_after_mps`) kadar
rampadaki duruşu Dünya'ya sabit tutar. Önceden yalnızca dönüş hızını sönümlüyordu. Bu yüzden
6 m/s yan rüzgâr, statik kararsız Tölge-1'i eğiyor, eğim yerçekimi dönüşüyle büyüyordu: araç
24 km'de 7°'ye yatıp 156 kPa'da kırılıyordu. Şimdi aynı rüzgârda yörüngeye (≈ 300 km) çıkıyor.
TVC yetkisi de düzeltildi: %5 itki × lüle–ağırlık merkezi kolu. Önceden boyun yarısı alınıyordu;
uzun burunlu bir tasarımda bu yaklaşık 7 kat fazlaydı.

**Girdi denetimi:** `DesignParams` her parametrenin sonlu ve fiziksel aralığında olmasını
ister. NaN, sonsuz, negatif ölçek veya ±90° dışı enlem, alan adını söyleyen bir `DesignError`
verir; HTTP'de 400 döner. 3B tasarımda sonlu olmayan uzunluk, çap, itki, %0–100 dışı doluluk ya da
yarıçaptan kalın et kritik "girdi hatası" bulgusu olur. Uydu doğrulamasında "hiç oturmadı" artık
∞ değil, gözlem penceresi süresi ve `settled=False`; raporlar katı JSON'dur (NaN/∞ yok).

**Yer teması (`physics/ground.py`):** araç artık yüzeyin içinden geçmez. Temas tek bir
noktada değil, gövdenin tamamında aranır. Gövde, burun ekseni boyunca bir silindirdir: boyu
tasarımın `geometry.length` değeridir, yarıçapı aerodinamik referans alanından gelir. Taban
r noktasındadır (sahne de roketi böyle çizer). En alçak gövde noktası, u = burun · yukarı ile
h = |r| − R_E + min(0, L·u) − ρ·√(1 − u²) olur. Burun üstü ya da yan düşen roket burnu veya
yanı yere değdiği anda durur; motor ucunun gelmesi beklenmez. Kademe ayrıldıktan sonra kalan
yığın kullanılır. Bir adımda h sıfırın altına inerse geçiş anı doğrusal olarak bulunur. Araç en
alçak noktası yüzeyde, duruşu korunarak konur (Dünya ile birlikte döner, ω = 0) ve simülasyon
durur. Rampada devrilen, hiç 2 m yükselmeyen roket de 2 m'den fazla gömülemez. Bağıl hıza göre sonuç `landing` (≤ 9 m/s),
`hard landing` veya `crash` (> 15 m/s) olur. Çarpma enerjisi (kJ) `touchdown` olayına ve
`SimResult.ground` alanına yazılır. İnsanlı tasarımlarda aynı işi yolcu izleyicisi yapar.

**Gerçek arazi (`physics/terrain.py`):** yüzey artık rampa yüksekliğinde düz bir küre olmak
zorunda değil. Senaryoya `terrain` verilirse (görsel sahne her fırlatmada kendi arazisini
gönderir) yer teması o zeminle yapılır: aşağı menzildeki bir tepeye daha erken, rampadan alçak bir
vadiye ya da denize daha geç çarpılır, araç da o zeminin üstüne konur. Arazi, rampa çevresinde üç
enlem/boylam ızgarasıdır (~250 m hücre ~7 km'ye, ~2,7 km ~70 km'ye, ~27 km ~700 km'ye kadar);
yükseklikler deniz seviyesine göredir, deniz yüzeyi zemin sayılır, ızgaraların dışı deniz
seviyesidir. Arama, gövde zeminin en yüksek noktasından 500 m'den fazla yukarıdayken hiç yapılmaz;
uzaydaki uçuş bedel ödemez. `terrain` verilmezse sonuç eskisiyle bit bit aynıdır. Görsel sahne
artık bu ızgaraları göndermez (düşük donanım için); arazi ızgarası koddan ya da API'den verilen
özel senaryolar için kalır.

**Standart yükseklik (`Scenario(elevation_m=…)`):** fırlatma yerinin deniz seviyesinden
yüksekliği (−500…9000 m). Zemin rampa yüksekliğindeki küre olarak kalır; atmosfer (sıcaklık,
basınç, yoğunluk, ses hızı) irtifa + `elevation_m` yüksekliğinde okunur. 2 500 m'lik bir rampada
hava ~%25 daha incedir ve roket daha az sürüklenir. `elevation_m = 0` sonucu bit bit değiştirmez.
Sunucu karelere `msl` (deniz seviyesinden) ve `agl` (yerden) yüksekliği ekler.

**Kademeler:** bileşenlere `stage: k` verilir; `propulsion.stages` her üst kademenin motorunu
tanımlar (`thrust`, `isp_vac`, `isp_sl`, `nozzle`, isteğe bağlı gaz sınırları). Yalnızca etkin
kademenin tankları motoru besler. Alt kademe yakıtı bitince (flameout) `stage_delay_s` sonra
ayrılma olur: tanklar ve kuru parçalar kütleden çıkar, KM ve eylemsizlik paralel eksen
teoremiyle yeniden hesaplanır, aerodinamik yüzeyler (kanatçıklar) kalkar, üst kademe ateşlenir.
`staging` olayı atılan kütleyi ve KM sıçramasını kaydeder.

**Yönlendirme:** `control.mode: gravity_turn` hücum açısını sıfırda tutar. Hız
`steer_after_mps` değerini aşınca burun havaya göre hız vektörüne çevrilir
(M = I·(ωn² e − 2ζωn ω)). 60–90 km arasında hedef yavaşça yerel ufka döner. Fırlatma yönü
`launch_azimuth_deg` ile verilir (kuzeyden saat yönünde, 90 = doğu, eski davranış).

**Yörüngeye giriş (`physics/guidance.py`):** `target_perigee_km` ve `target_apogee_km`
verilirse son kademe, yörünge enerjisi hedefe ulaşınca (vis-viva, yarı büyük eksen) kesilir.
Elde edilen yerberi, yeröte, dışmerkezlik ve eğim `orbit` olayında ve `SimResult.orbit` alanında
raporlanır. Yerberi 100 km'nin üstündeyse uçuş 30 s süzülmeden sonra biter.

**Hazır yörünge fırlatıcısı (`visuals/src/design/orbital_satellite_launcher.json`):** Üretim'in
"Orbital Satellite Launcher (LEO Demo)" şablonu (`visuals/src/design/presets.js` ile aynı belge).
2 kademe LOX/RP-1, 29,5 m, 53,4 t: dengeleyici kanatçıklı 760 kN 1. kademe, 110 km'de atılan kaporta,
70 kN / 345 s vakum üst kademesi, 300 kg uydu. Ana üsten 400 km LEO hedefinde ~397 × 408 km'ye girer,
uyduyu ~180 gün ömürlü yörüngeye bırakır; ön kontrolde bulgu yoktur. `tests/test_orbital_launcher_preset.py`
sakin havada ve yan rüzgârda uçurur (NaN/Inf yok, kırılma yok, kademe → kaporta → uydu sırası).

**Uzay istasyonu modülü fırlatıcısı (`visuals/src/design/space_station_launcher.json`):** Üretim'in
"Space Station Module Launcher (LEO Demo)" şablonu. 2 kademe LOX/RP-1, 43,1 m, 187 t: 2700 kN 1. kademe
(kalkışta T/W 1,47, kanatçıklarla basınç merkezi ağırlık merkezinin 1 çaptan fazla arkasında), 110 km'de
atılan 4,6 m kaporta, 240 kN / 348 s vakum üst kademesi, 2 t uzay istasyonu çekirdek modülü. Ana üsten
400 km LEO hedefinde ~398 × 403 km'ye girer, modülü ~475 gün ömürlü yörüngeye bırakır. Max-Q'da burun
eğilmesi sınırın %0,3'ü; ön kontrolde bulgu yoktur. `tests/test_station_launcher_preset.py` sakin havada
ve yan rüzgârda uçurur.

**Yörüngede kalan araçlar (`physics/orbiter.py`):** bırakılan uydu ya da istasyon modülü fırlatma koşusu
bittikten sonra da izlenir: yama konik / SOI yerçekimi (`physics/soi.py`, LEO'da Dünya iki cisim + J2),
termosfer sürüklemesi, Güneş yönünden silindirik Dünya gölgesi ve güç dengesi (güneşte panel, tutulmada
batarya; istasyon 9 kW / 4,2 kW yük / 24 kWh, uydu 600 W / 320 W / 1,2 kWh). RK4, 10 s adım, tur başına
~550 adım. Tasarımda faydalı yükün cinsi `separation.payload.kind` (`satellite` | `station`) ile yazılır;
3B tasarımdan çeviri bunu yükün adından seçer. Sunucunun `done` mesajı aracı `orbiter` alanında taşır;
sahne onu oradan devralıp uçurmaya devam eder. Test: iki araç da üç tur boyunca yörüngede kalır
(irtifa 400 ± 30 km, turun ~%63'ü güneşte, tur başına bir tutulma, batarya %50'nin altına inmez,
NaN/Inf yok).

**3B tasarımdan fizik tasarımına (`config/visual_design.py`):** 3B sahnede tasarlanan roket
(burun, faydalı yük, tank, motor, gövde, kanatçık, kademe numaraları) `mergen.design/1`
belgesine çevrilir. Kütleler sahnedeki ince cidar analiziyle aynıdır. Çift bileşenli tanklar,
karışım oranı ve yoğunluklara göre yakıt (alt) ve oksitleyici (üst) tanklarına bölünür.
Kanatçık eğimi Barrowman/Diederich ile, gövde basınç merkezi burun konisinden hesaplanır.
Sunucu ucu: `POST /api/designs/visual {design}`.

```
Tölge-1 (2 kademe, LOX/RP-1, 47,6 t): 1. kademe 163,7 s'de söner, 165,7 s'de ayrılır;
2. kademe hedef yerberi irtifasına tırmanıp 200 × 400 km hedefe karşı 200 × 405 km'de kesilir.
```

## Ayrılmalar: kademe, burun kaplaması ve uydu bırakma

`physics/separation.py`, tasarımın `separation` bölümüyle çalışır. Bölüm yoksa kademe ayırma eski,
itkisiz davranışıyla aynen sürer.

```json
"separation": {
  "stage_dv_mps": 1.0, "ignition_delay_s": 2.0,
  "fairing": {"parts": ["burun_konisi"], "alt_km": 110, "q_max_kpa": 0.1, "dv_mps": 2.0, "pieces": 2},
  "payload": {"parts": ["faydalı_yük"], "delay_s": 10, "dv_mps": 0.6, "observe_s": 20}
}
```

**Her ayrılmada:** parçalar montajdan çıkar, tank içerikleri sıfırlanır. m, KM ve eylemsizlik
tensörü yeniden hesaplanır (yeni KM etrafında, paralel eksen teoremiyle). Katı cisim
kinematiği korunur: kalan aracın KM'si Δr_cm kadar kayar ve v' = v + ω × Δr_cm olur; ayrılan
parça kendi KM'sinden v + ω × ρ hızıyla başlar. Yaylar eşit ve zıt bir itki verir:
J = μ·Δv_bağıl, μ = m₁m₂/(m₁+m₂). İtki hattı KM'den kaçıksa araca Δω = I⁻¹(ρ × J) dönme
hızı (tip-off) kalır. Doğrusal momentum tam korunur.

- **Kademe ayırma:** alt kademenin yakıtı bitince yaylarla ayrılır. Üst kademe
  `ignition_delay_s` sonra ateşlenir (`ignition` olayı). Ayrılan kademe ile ateşleme arasında
  açılan mesafe kaydedilir.
- **Burun kaplaması:** `alt_km` üstünde ve Max-Q geçtikten sonra q ≤ `q_max_kpa` olunca iki
  (veya `pieces`) yarım yana itilir.
- **Uydu bırakma:** yörüngeye girişten `delay_s` sonra yük dışındaki her şey (boş üst kademe)
  ayrılır. 6 serbestlik dereceli durum artık **uydunun kendisidir**: motor yok, fırlatıcı
  kontrolü yok, yalnızca tip-off dönmesi kalır. `SimResult.separation["handoff"]` uydunun
  konum, hız, yönelim, ω, kütle, KM, eylemsizlik ve yörünge bilgilerini taşır.
  - `physics.separation.handoff_orbital_event(handoff)` uyduyu HST tarzı yörünge olay
    motorunda bu durumdan sürdürür.
  - `handoff_verification(handoff)` ısıl, güç, yönelim ve optik doğrulamasını ulaşılan
    yörüngede (ortalama irtifa, eğim) ve tip-off hızlarıyla çalıştırır.

**Hafif parça takibi:** ayrılan kademeler, kaplama yarımları ve boş üst kademe nokta kütle
olarak izlenir: parça başına [r, v], kütle ve C_D·A. Hepsi birlikte vektörel RK4 ile ilerler
(J2 yerçekimi ve üstel atmosfer sürüklemesi). İlk 20 s araçla aynı adımda adımlanır ve açılan
mesafe ölçülür; sonra `entity_dt_s` adımıyla. Hafif parçaların alçakta adımı sürükleme zaman
sabitiyle sınırlanır. Uçuş bitince atmosfere düşen parçalar çarpma noktasına (enlem, boylam,
hız) kadar yürütülür; diğerleri `orbiting` veya `reentering` olarak sınıflanır. 3B sahnede
küçük işaretler olarak görünürler.

**Yörüngeye giriş güdümü:** son kademede atmosfer üstünde tırmanış, hedef yerberi irtifasına
yatay olarak varacak şekilde biçimlenir. Kalan süre t_go roket denkleminden hesaplanır: kademe
boşaldıkça ivme büyür (Δv = v_e ln(m₀/m₁)), max-g gaz kısma sınırına gelince sabit kalır. Dikey
ivme açık bir uç yasasıyla seçilir: a_r = 6(h_p − h)/t_go² − 4 v_r/t_go, yani tırmanış yerberi
irtifasına sıfır dikey hızla varır. Eski yasa (t_go = (v_p − v_h)/a, v_r'yi 15 s gecikmeyle izleyen)
süreyi fazla buluyor, ivme büyüdükçe hedefi aşıp basık yörünge bırakıyordu. Enerji hedefe ulaşınca
motor kesilir. Tölge-1: 200 × 400 km hedefe 200 × 405, 300 × 400 km hedefe 298 × 407 km (yan
rüzgârda 297 × 406). 80 kN üst kademesi 400 km dairesel hedef için zayıf kalır (~250 × 555 km).

**Hata enjeksiyonu (DesignParams):**

| Parametre | Etkisi |
|---|---|
| `sep_impulse_scale` | zayıf yaylar |
| `sep_offset_m` | asimetrik itki ve tip-off |
| `fairing_asymmetry` | kaplama yarımlarından biri zayıf itilir |
| `stage_sep_extra_delay_s` | geç ayrılma |
| `stage_sep_timer_s` | zamanlayıcıyla erken ayrılma |
| `fairing_alt_km` | kaplama erken veya geç atılır |

**Teşhis (`diagnostics/separation.py`):**

- **Erken ayrılma:** atılan kademede kalan yakıt, motor çalışırken ayrılma, kaybedilen Δv.
- **Geç ayrılma:** g·sinγ·Δt yerçekimi kaybı.
- **Yetersiz ayrılma itkisi:** açılma hızı ve ateşlemeye kadar kazanılan mesafe; çarpışma ve
  alev çarpması riski.
- **Asimetrik ayrılma:** tip-off ve yanal KM sıçraması.
- **Burun kaplaması:** erken (q, irtifa), geç (ölü kütle), hiç atılmamış veya yarımlar araca
  yaklaşıyor.
- **Uydu:** bırakılmamış, zayıf itilmiş veya yüksek tip-off.
- **Yörünge:** kaçırılmış, ulaşılmamış veya kısa ömürlü.

Bir hata parametresi ayarlıysa kök neden, o parametre olmadan yapılan karşı-olgusal uçuşla
doğrulanır:

```
SEPARATION ROOT CAUSE [insufficient_separation]: opening speed 0.10 m/s (≥ 0.50), only 0.27 m
gained before stage-2 ignition (≥ 1.5 m): recontact / plume impingement on the spent stage
  counterfactual 'sep_impulse_scale = 1 (was 0.1)': finding gone; insertion 198 × 405 km
```

3B tasarımcıdan çevrilen roketlerde üst kademenin yükü örten burun konisi kaplama olur. Yük
uydu olarak bırakılır ve kademeler yaylarla ayrılır.

## Atmosferin beş katmanı

`physics/atmosphere.py` yerden uzaya tek, sürekli bir model kullanır. Katman sınırları sıcaklık
eğiminin işaret değiştirdiği yerlerdir; en üstteki sınır ekzosfer tabanıdır:

| Katman | Yükseklik | Sıcaklık | Burada etkili olan |
|---|---|---|---|
| troposfer | 0–11 km | 6,5 K/km düşer | hava: rüzgâr, kesme, hamle, yağmur, buzlanma |
| stratosfer | 11–51 km | sabit, sonra ısınır (ozon) | Max-Q yükleri, jet akımı, ses üstü aerodinamik |
| mezosfer | 51–86 km | 187 K'e düşer | aerodinamik ısınma tepesi, kayan akış |
| termosfer | 86 km – taban | T∞'a çıkar (güneş UV) | seyrek akış sürüklemesi ve ısınma; yörünge sürüklemesi güneşe bağlı |
| ekzosfer | taban üstü | T∞ | çarpışmasız: sürükleme ≈ 0 |

**0–86 km:** ISA/US76.

**86 km üstü:** US76 sıcaklığı:
- 86–91 km sabit (mezopoz);
- 91–110 km elips yayı;
- 110–120 km 12 K/km;
- 120 km üstü Bates profili `T = T∞ − (T∞ − 360) e^(−λξ)`.

Referans yoğunluk Vallado tablosunun düğümlerinden ln ρ'da monoton kübik Hermite ile geçer. 86
km'de ISA değerine ve eğimine bağlanır. Böylece ρ her yerde süreklidir, 86 km üstünde türevi de
süreklidir; RK4'ü bozacak basamak yoktur. Ortalama molar kütle 29 g/mol'den (N₂/O₂) O'ya (16) ve
He'ye (4) iner: `p = ρ R* T / M`, γ 1,4'ten 5/3'e geçer.

**Güneş etkinliği:** `T∞ = 1000 K + 3,24 (F10.7 − 150) + 1,3 (Ap − 15)`. Ölçek yüksekliği
T ile değişir:

```
ln ρ = ln ρ_ref + 0,6 (ln ρ_ref − ln ρ₁₂₀)(T_ref/T − 1)
```

- 120 km'nin altında etkisi yoktur.
- 400 km'de güneş maksimumunda ×3,5, minimumunda ×0,14 (MSIS düzeyi).
- Helyumun baskın olduğu ~600 km üstünde düzleşir.

Roketlerde `solar_f107` ve `geomag_ap` parametreleriyle (veya tasarımın
`environment.space_weather` ön ayarıyla) seçilir. Uydu ve istasyon aynı modeli kullanır.

**Ekzosfer tabanı:** serbest yolun ölçek yüksekliğine eşit olduğu yerdir:
`λ = M/(√2 σ N_A ρ) = H = R* T/(M g)`. Referansta ≈ 490 km, güneş minimumunda ≈ 350 km,
maksimumunda ≈ 810 km.

**Katmanlara özgü fizik:**
- **Seyrek akış:** gövde çapına göre Knudsen sayısıyla sürekli → serbest moleküler köprü,
  `b = sin²(π/8 (3 + log₁₀ Kn))` (10⁻³ < Kn < 10). Kuvvet
  `(1−b) F_sürekli + b · (−½ ρ 2,2 A |v| v)`; momentler (1−b) ile azalır.
- **Isınma:** durma noktası ısı akısı `(1−b) Sutton–Graves 1,74·10⁻⁴ √(ρ/R_n) V³ + b · ½ ρ V³`.
- **Hava:** rüzgâr, kesme ve hamleler stratopozdan (50 km) mezopoza (86 km) kadar yumuşakça
  söner. Buzlanma ve yağmur yalnızca alt katmanlarda oluşur.
- **Yörünge sürüklemesi:** ayrılan parçalar artık termosferde de sürüklenir. Yörüngede kalan
  parçalara ve bırakılan uyduya güneş etkinliğine bağlı yörünge ömrü (`lifetime_days`) eklenir
  (King-Hele tarzı, yörünge ortalamalı yoğunluk).

**Telemetri:**
- Canlı karede (`atm`): katman, T, p, ρ, Knudsen sayısı, akış rejimi, ısı akısı.
- Telemetri serilerinde: `layer`, `rho`, `T_air`, `kn`, `heat_flux`, `drag_accel`.
- 3B sahnede "katman" satırı, klasik arayüzde "air" göstergesi.

**Teşhis (`diagnostics/atmosphere.py`):**
- Her katman için kalış süresi, en yüksek q, ısı akısı, ısı yükü, sürükleme Δv kaybı ve akış
  rejimleri.
- Sapmanın başladığı katman ve orada etkili olabilecek mekanizmalar. Örneğin sakin havada
  troposfer için "hava dışlandı"; ekzosferde aerodinamik neden dışlanır.
- Güneş etkinliği referanstan farklıysa uçuş referans güneşle yeniden yapılır ve termosfer
  sürüklemesi, yerberi ve uydu ömrü karşılaştırılır:

```
solar activity: T∞ 1434 K (reference 1000 K) → … satellite orbit lifetime 9 d vs 14 d.
```

Hız: `properties` çağrısı birkaç µs sürer. Ekzosfer tabanı T∞ başına önbelleğe alınır.

## Dış ortam: hava ve uzay havası

`physics/environment.py` kapalı formlu, ızgarasız modellerden oluşur. RK4'ün her
aşamasında çağrılabilecek kadar ucuz ve sürekli olduğundan integratörün
mertebesi korunur. Fırtınada adım başına ek maliyet yaklaşık %12'dir.

**Hava (`Weather`)**, yerel Doğu/Kuzey/Yukarı çerçevesinde; yönler meteorolojik
"geldiği yön" olarak verilir:
- **Ortalama rüzgâr:** sınır tabakasında üs yasası `U(h) = U₁₀ (h/10)^α`, üstünde
  sabit.
- **Jet akımı:** Gauss biçimli, `U_j exp(−((h−h_j)/w)²)`.
- **Kesme katmanları:** `ΔU · ½(1 + tanh(2(h−h_k)/δ))`.
- **Ayrık hamleler:** yükseklikte `1−cos` biçimli.
- **Türbülans:** von Kármán spektrumlu altı sinüs; yükseklikte donmuş
  (Taylor), RMS = σ, düşey bileşen 0,6σ.
- **Atmosfer:** beş katmanlı model + ΔT, basınç × `pressure_scale`, yoğunluk × `density_scale`.
- **Sönme:** hava rüzgârları 50–86 km arasında söner.
- **Bulut ve yağmur:**
  - yağmur suyu Marshall–Palmer ile `W = 0,072 R^0,88` g/m³;
  - araç damlaların momentumunu süpürür: `F = −W A |v| v`;
  - ıslak yüzey sürüklemesi `ΔC_D = k R`.
- **Buzlanma:** aşırı soğumuş su (233 K < T < 273 K) ön yüzeylerde
  `ṁ = E W |v| A` ile birikir:
  - burun ve kanatçık hücum kenarına `ice_*` parçaları eklenir, böylece kütle,
    CM ve atalet paralel eksen teoremiyle güncellenir;
  - damla momentumu esnek olmayan çarpışma olarak aktarılır (Δv, Δω);
  - kanatçık taşıma eğimi buz kalınlığıyla en fazla %40 düşer.
- **Aerodinamik aşırı yük:** her adımda kanatçık normal kuvveti bağlantı
  dayanımıyla karşılaştırılır. Hamle kanatçığı koparırsa çarpma kırılmasındaki
  gibi parça ayrılır.
- **Fırlatma rayı:** hava sakin değilse ilk `geometry.rail_m` metrede dönme ve
  yanal hareket yoktur. Raydan çıkış hızı ve hücum açısı kaydedilir; statik
  kararlı roket rüzgâra döner (weathercocking). Sakin havada eski serbest
  fırlatma modeli korunur ve sonuçlar bit düzeyinde aynıdır.
- **Mürettebat:** hissedilen G, Δv/Δt'den hesaplandığı için rüzgâr, hamle ve
  paraşüt yükleri otomatik olarak doza girer. Paraşütle inişte rüzgâr
  sürüklenmesi temas hızına eklenir.

Ön ayarlar (`designs/weather/`): `calm`, `moderate_crosswind`, `crosswind`,
`wind_shear`, `storm_gusts`, `icing`, `hot_day`, `cold_dense_day`.

**Uzay havası (`SpaceWeather`)**:
- **Ekzosfer sıcaklığı:** `T∞ = 379 + 3,24 F10.7 + 1,3 Ap`.
- **Yoğunluk:** 120 km üstünde ölçek yüksekliği T∞ ile orantılıdır, bu yüzden
  `ρ/ρ_ref = exp((h − 120 km)(1/H_ref − 1/H))`.
- **Diğer girdiler:** güneş akısı (TSI ve Güneş uzaklığı), albedo, Dünya IR,
  panel bozulması (parçacık olayı).
- **Uydu** (`run_verification(..., space_weather=...)`): ısıl ağ, güç ve yeni
  "orbit decay rate" kontrolü (sürüklemeden `ȧ = −ρ√(μa) C_D A/m`).
- **İstasyon** (`run_station(..., space_weather=...)`, CLI
  `--space-weather`): yoğunluk ve akı ölçekleri.

Ön ayarlar: `quiet`, `solar_max`, `geomagnetic_storm`, `solar_particle_event`.

**Seçim:** öncelik sırası senaryo, ardından tasarım dosyası, en son sakin
havadır.

```python
Scenario.for_design(DesignParams.from_preset("crewed_hop"), weather="storm_gusts")
run_verification(space_weather="geomagnetic_storm")
```

```yaml
environment:                        # tasarım dosyası (her tür)
  weather: crosswind                # ad, dosya yolu ya da satır içi eşlem
  weather_limits: {max_wind_mps: 15, max_gust_mps: 8, icing: false}
  space_weather_limits: {max_density_scale: 4, max_ap: 150}
```

### Kendi havanızı tanımlama

Üç yol vardır:

1. **Arayüzden.** Weather (istasyonda Space wx) listesinden bir hava seçin ve
   **customize…** düğmesine tıklayın. Rüzgâr, jet ve kesme, hamleler,
   atmosfer, bulut, yağmur ve buzlanma (uzay havasında F10.7, Ap, Güneş
   uzaklığı, albedo, panel bozulması) için kaydırıcılar açılır. Üstteki satır
   değişikliğin etkisini hemen gösterir: birkaç yükseklikteki ortalama rüzgâr
   ya da istasyon yüksekliğindeki sürükleme yoğunluğu çarpanı. Yalnızca
   değiştirdiğiniz alanlar `{"extends": <seçili hava>, ...}` olarak koşuya
   gönderilir. **save as file…** bunu bir JSON dosyası olarak indirir,
   **load file…** bir JSON/YAML hava dosyasını yükler (sunucu doğrular).
2. **Dosyayla.** `designs/weather/custom/_template.yaml` dosyasını kopyalayın.
   Bütün anahtarlar açıklamalarıyla oradadır. `extends` ile bir ön ayarı temel
   alıp yalnızca değişen anahtarları yazın; listeler (kesme katmanları,
   hamleler) bütünüyle değiştirilir. Dosya listede ★ ile görünür.
3. **Koddan ya da tasarım dosyasından:**
   `weather={"extends": "storm_gusts", "surface_wind_mps": 20}` veya
   `environment: {weather: {extends: crosswind, surface_wind_mps: 9}}`.

Örnek özel havalar (`designs/weather/custom/`):

| Dosya | Ne sınar |
|---|---|
| `sea_breeze_afternoon` | sıradan sahil öğleden sonrası; zarf içinde, sağlamlık kontrolü |
| `gust_front_downburst` | fırtına çıkış akımı: 200 m'de 35 m/s hamle, şiddetli yağmur |
| `freezing_drizzle` | alçak stratus, aşırı soğumuş çisenti; kalkıştan hemen sonra buzlanma |
| `desert_dust_wind` | yüksek çöl: ISA +30 K, %86 basınç (ince hava), derin türbülans |
| `winter_jet_core` | 10 km'de 90 m/s jet, tırmanışta iki keskin kesme katmanı |
| `carrington_class_storm` | uzay havası: Ap 400, F10.7 300; yoğunluk ×20, panel hasarı |
| `solar_minimum_aphelion` | uzay havası: Güneş minimumu, Temmuz; az sürükleme, %3 az ışık |

### Zamanla değişen hava (`timeline`)

Hava, uçuş sırasında değişebilir. Bir hava ya da uzay havası dosyasına `timeline` listesi
eklenir; her anahtar `t_s` anında başlar ve önceki durumdan yeni duruma `ramp_s` saniyede
(varsayılan 30) yumuşak geçer (smoothstep: sıçrama yok, RK4 mertebesini korur):

```json
"timeline": [
  {"t_s": 20, "ramp_s": 15, "label": "Fırtına hattı geliyor", "surface_wind_mps": 14, "rain_rate_mmh": 25, "delta_T": -3},
  {"t_s": 90, "ramp_s": 60, "preset": "calm", "label": "Açılıyor"}
]
```

- Anahtar, önceki durumun yalnızca yazılan alanlarını değiştirir; `preset` verilirse o ön ayardan
  başlar. Her ara durum bir dosya gibi doğrulanır. Anahtarlar zaman sırasındadır; bir geçiş
  bitmeden sonraki başlayamaz. En çok 12 anahtar olabilir.
- Fizik `Weather.at(t)` ile o anki havayı alır: rüzgâr, kesme, hamleler, yağmur, bulut, buzlanma
  ve atmosfer (ΔT, yoğunluk, basınç). Geçiş sırasında iki durumun kapalı formülü karıştırılır;
  ızgara ya da tablo yoktur. `timeline` olmayan hava kendisini döndürür, sonuç değişmez.
- Ortam izleyicisi her değişikliği başladığı anda `{"kind": "weather", ...}` olayı olarak
  kaydeder; maruziyete `weather_changes` ve geçilen en uç ΔT / yoğunluk yazılır. Teşhis raporu
  değişiklikleri listeler ve fırlatma penceresinin tahminin en kötü durumuna göre seçilmesini
  önerir.
- Uzay havası: `SpaceWeather.at(t)`. İstasyonda yoğunluk çarpanı görev boyunca dakikada bir
  önceden hesaplanır (`schedule`) ve adımlarda ara değerlenir. Uydu doğrulamasında güneş akısı ve
  panel bozulması ısıl/güç koşusu boyunca zamanla değişir; yörünge bozunumu görevin ortalama
  yoğunluğunu kullanır. Teşhisin zarf kararı, zaman çizelgesinin en kötü durumuna bakar.

Ön ayarlar: `squall_line` (sakin kalkış, 20. saniyede fırtına hattı, 90. saniyede açılma) ve
`storm_onset` (uzay havası: 1. saatte CME çarpması, Ap 15 → 240; 4. saatte toparlanma).

Hava dosyaları da tasarım dosyaları gibi doğrulanır. `extends` zinciri birleştirildikten sonra kontrol edilir; döngü olursa raporlanır. Aralık dışı, NaN,
bilinmeyen anahtar ("did you mean …?"), bulutsuz sıvı su ve ters bulut
katmanı satır yoluyla raporlanır.

**Teşhis: dış hava şiddeti mi, tasarım marjı mı?** (`diagnostics/weather.py`)
1. Aynı senaryo aynı olaylar, parametreler ve rayla sakin havada (uzayda
   referans ortamda) yeniden koşulur. Kaybolan etkiler havadan kaynaklıdır:
   tepe noktası kaybı, kopan kanatçık, mürettebat durumu, iniş hızı, buz.
2. Karşılaşılan hava tasarımın zarfıyla (`weather_limits`) karşılaştırılır:
   - zarf dışıysa → **dış hava şiddeti** (tasarım hatası değil; fırlatma
     kriteri önerilir);
   - zarf içindeyse → **tasarım marjı** (örnek: "rayın çıkışında 25° hücum
     açısı: rüzgâr ağırlıklandırması, daha uzun ray ya da aktif yönelim
     kontrolü gerekli").
3. Mürettebat teşhisinde hava da bir şüphelidir. Örnek: orta yan rüzgârda
   mürettebatlı roket rüzgâra döner, sürüklenme paraşütü 362 m/s'de açılır ve
   mürettebat ölür. Bu zarf içinde olduğu için tasarım marjı sorunudur.
4. Uydu ve istasyonda ortam alanları nominalden farklıysa referans ortamla
   yeniden koşulur ve aynı zarf kararı verilir. Örnek: fırtınada HST benzeri
   uydunun yörünge bozunumu 17 → 193 m/gün olur; yoğunluk ×11,4 > zarf ×3,
   yani dış uzay havası.

## Kütle çekimi: etki küreleri (patched conics, `physics/soi.py`)

Tam N-cisim toplamı düşük donanımda her RK4 adımında pahalıdır. Bunun yerine bir anda tek bir
cisim baskındır: aracı içine alan en küçük etki küresinin sahibi,

    r_SOI = a (m / M)^(2/5)      (Dünya ≈ 925.000 km, Ay ≈ 66.000 km, Venüs ≈ 616.000 km, Mars ≈ 577.000 km)

Araç o cismin çevresinde iki cisim koniği izler; küre sınırını geçince merkez ve yörüngenin
referansı değişir (`SoiMonitor`, günlüğe `{"kind": "soi", "from", "to", "r_rel_km", "v_rel_kms"}`).
Durum Dünya merkezli (ECI) kalır; çerçeve ivmesi eklenerek cisme göre hareket tam konik olur.
Gök cisimleri dairesel yörüngelidir (J2000 ortalama boylamları), birkaç trigonometri çağrısı.
250.000 km altında efemeris hiç hesaplanmaz: her fırlatma, yörünge ve dönüş eski iki cisim + J2
modeliyle aynı sonucu aynı maliyetle verir. İsteğe bağlı `third_body` Dünya küresi içinde Ay ve
Güneş'in gelgit etkisini ekler.

Tasarım dosyasında (varsayılan `patched_conics`):

```yaml
environment:
  gravity: {model: patched_conics, third_body: false, epoch_days: 0}   # ya da j2 / two_body
```

Teşhis raporu (`diagnostics/soi.py`) Dünya küresinden çıkan uçuşlarda geçişleri listeler.

## Tasarım hatası teşhisi nasıl çalışır?

1. **Artıklar:** nominal ve bozulmuş uçuş ortak bir zaman ızgarasına örneklenir.
   Konum sapması (radyal / yörünge boyunca / yanal), hız, yönelim hatası,
   yuvarlanma açısı, gövde açısal hızları ve kütle kanalları, her biri kendi
   algılama eşiğine bölünerek karşılaştırılır. İlk eşik aşımı anomalinin
   başlangıcıdır.
2. **Denklem terimi atfı:** gerçek ve nominal model *aynı* (gerçek) durumda
   değerlendirilir. Durum aynı olduğu için her terimdeki fark (yerçekimi,
   aerodinamik, itki, kontrol, jiroskopik) yörünge sapmasından değil, yalnızca
   tasarım/konfigürasyon değişikliğinden kaynaklanır.
3. **Parametre atfı:** her tasarım parametresi için sonlu farklarla duyarlılık
   ∂r/∂p hesaplanır; artığı en iyi açıklayan parametre (R²) seçilir, ardından
   doğrusal olmayan sekant iterasyonuyla kestirim iyileştirilir.
4. **Dağılım (±3σ) anlamlılığı:** Monte Carlo yerine doğrusal kovaryans
   kullanılır: zaten hesaplanan duyarlılıklarla σ_r² = Σ (S_j σ_j)². Her
   parametrenin sapması toleransına göre z-skoru alır; böylece gerçek tasarım
   hatası, imalat toleransı içindeki saçılma ve çevresel sapma (hava yoğunluğu)
   birbirinden ayrılır. Ek simülasyon maliyeti yoktur.
5. **Olay atfı:** çarpma itkisi, kırılma payı, gereken bağlantı dayanımı ve
   kopma anındaki Δm / Δr_cm / ΔI raporlanır.

```python
from physics.scenario import Scenario, DesignParams
from diagnostics import diagnose

base = Scenario(t_end=30.0)
rapor = diagnose(base.run(), Scenario(DesignParams(fin_cant_deg=0.5), t_end=30.0).run(), base)
print(rapor.text())   # → 'Fin cant misalignment' +0.5 deg (R²=1.00), aero moment (roll)
```

## Uydu test ve doğrulama evresi (HST benzeri)

Hubble'ın termal vakum / yönelme / optik / güç testlerinden esinlenen, indirgenmiş
mertebeden ama matematiksel olarak tutarlı bir doğrulama kampanyası. Tek çalıştırma
düşük donanımda ~0,5 sn sürer.

1. **Isıl döngü ve yapısal genleşme:** yörünge (iki cisim + J2, RK4) ile 4 düğümlü
   ısıl ağ ve batarya enerjisi tek durum vektöründe birlikte entegre edilir:
   `C_i dT_i/dt = α S A ν + albedo + Dünya IR − εσA T⁴ − Σ G_ij (T_i − T_j) + Q_iç + P_ısıtıcı`.
   Döngüsel başlangıç durumu Newton (geri izlemeli) ile bulunur. Kafes genleşmesi
   `Δd = α_L L (T̄ − T_ref)` ve eğilmesi `θ = α_L L ΔT / D` hesaplanır.
2. **Yönelme kararlılığı:** denetleyici *nominal* atalet `I₀` için tasarlanır; tesis
   ise uçuş/yörünge olaylarından gelen *gerçek* `m, r_cm, I` ile çalışır
   (`orbital_event` → `inherit_from`). Oturma süresi, terminatör darbesinden toparlanma,
   RMS/tepe titreşim ve tekerlek dengesizliği frekans yanıtı raporlanır.
3. **Optik hizalama:** `Δz = m_s² Δd`, odak derinliği `2λN²`, Maréchal Strehl
   `exp(−(2πσ/λ)²)` ve titreşim Strehl'i birleştirilir.
4. **Güç ve test penceresi:** tutulma boyunca ve ek yüklü test penceresinde batarya
   SOC'si, deşarj derinliği, yörünge başına enerji dengesi, karşılanamayan yük.
5. **Teşhis:** artıklar (sıcaklıklar, ısıtıcı gücü, despace/tilt, SOC, yönelme hatası,
   oturma süreleri) eşiklerine bölünür. Önce gerçek yapı/başlangıç açısal hızıyla
   nominal tasarım yeniden çalıştırılır: açıklanan pay **önceki olaya** atanır. Kalan
   artık, ilgili alt sistem parametrelerine çift yönlü sonlu farkla ve sınırlı 1B
   sekant/Gauss–Newton (gerektiğinde `u = 1/x` koordinatında) ile oturtulur. Sonuç
   alanı: `satellite <alt sistem> design`, `environment` (β açısı),
   `within tolerance` (≤3σ), `flight/orbit event (inherited)` veya bunların birleşimi.
   `classify_mission` fırlatma/uçuş hatalarını uydu alt sistem hatalarından ayırır.

```python
from physics.satellite import SatDesign, run_verification, orbital_event, inherit_from
from physics.satellite.campaign import debris_strike
from diagnostics import diagnose_verification, classify_mission

nominal = run_verification()
asm, w = inherit_from(orbital_event(events=[debris_strike(5.0)], t_end=20.0))
gercek = run_verification(SatDesign(heater_max_w=60.0), assembly=asm, initial_rates=w)
print(gercek.summary())
print(classify_mission(None, diagnose_verification(nominal, gercek)).text())
# → kopan +y güneş paneli (olay) + 'Bench heater capacity' −90 W (ısıl tasarım)
```

## Uzay istasyonu simülasyonu

Yörünge (iki cisim + J2 + irtifaya bağlı yoğunlukla sürükleme + yörünge yükseltme),
6 serbestlik dereceli yönelim (CMG/tekerlek kontrolü ve momentum doyumu), olaylar
ve güç/ısıl denge tek bir durum vektöründe RK4 ile birlikte entegre edilir.
Tek yörünge (~92 dk, dt = 2 s) düşük donanımda yaklaşık 1 sn sürer.

- **Yönelim:** gövde `I ω̇ = τ_gg + τ_aero + τ_itki + u − ω × (I ω + h)`, `ḣ = −u`.
  Toplam açısal momentum `I ω + h` yalnızca dış torklarla değişir (testte doğrulanır).
  Kontrolcü *nominal* atalete göre tasarlanır; `|u| ≤ τ_max`, `|h| ≤ h_max`
  (son %10'da yumuşak doyum). Doyumdan sonra yönelim kaybedilir.
- **Kopma:** kalan gövde ω'yı korur; `r' = r + C Δr_cm`, `v' = v + C (ω × Δr_cm)`.
  İsteğe bağlı ayrılma itkisi etkin kütleyle tam olarak `Δv_sep` verir.
- **Kenetlenme:** tam plastik çarpışma. Doğrusal ve açısal momentum korunur,
  `ω' = I'⁻¹ H`; port yükü, yutulan enerji ve port aşırı yükü raporlanır.
- **Çarpma:** itki `resolve_impact` ile hesaplanır. Bağlantı yükü
  `(π/2)|J|/τ_s` (esnek eklentinin ilk mod yarım periyodu). Kırılırsa parça kopar;
  kırılmazsa panelden/radyatörden bir dizi (1/80) kaybedilir.
- **Doğrulanan değerler:** bir yörüngede sürükleme bozunumu analitik hıza göre %4 içinde;
  yörünge yükseltmede Δa, roket denklemine göre %3 içinde; tutulma oranı analitik
  değere 0,01 içinde; kopma ve kenetlenmede momentum makine hassasiyetinde korunur.

```python
from physics.station import StationDesign, run_station, Impact, Reboost, Dock, Detach

sonuc = run_station(StationDesign(), t_end=11200.0, events=[
    Impact(600.0, "array_p2", mass=0.005, speed=10e3),   # MMOD: bir dizi kaybı
    Reboost(1500.0, 900.0),                              # 600 N, 15 dk
    Dock(3000.0, mass=7000.0, port="fwd"),
    Detach(4000.0, "radiator_s"),
])
tel = sonuc.telemetry()   # irtifa, yönelim hatası, CMG doluluğu, SOC, sıcaklıklar, güç
```

## İstasyon tasarım hatası teşhisi

`diagnose_station(nominal, gercek)` irtifa kaybının, yönelim/işaretleme kaybının,
güç açığının veya ısıl limit ihlalinin nedenini bulur:

1. **Artıklar:** LVLH konum sapması (radyal/yörünge boyunca/yanal), kütle, yönelim
   hatası, CMG momentumu, SOC, karşılanamayan enerji ve 3 sıcaklık; her biri
   algılama eşiğine bölünür.
2. **Belirtiler:** minimum irtifa, yönelim hatası, CMG doluluğu, deşarj derinliği,
   karşılanamayan yük, kabin/radyatör/kabuk sıcaklık limitleri.
3. **Olaylar:** nominal çalıştırmada olmayan olaylar, nominal tasarım üzerinde yeniden
   çalıştırılır; açıklanan pay olaya atanır (çarpma, kopma, kenetlenme).
4. **Denklem terimi:** gerçek ve nominal model *aynı* gerçek durumda değerlendirilir.
   Değişen terim (sürükleme, aerodinamik tork, itki kuvveti/torku, yakıt debisi,
   kontrol yasası, CMG doyumu, panel gücü, elektrik yükü, radyatör ışınımı, soğutma
   döngüsü, ısıtıcı) hangi denklemin bozulduğunu söyler ve aday parametreleri seçer.
5. **Parametre:** kalan artık tek parametreyle oturtulur (`diagnostics/fitting.py`):
   - çift yönlü sonda;
   - kapasite türü parametrelerde (CMG) log tarama ve telemetriden tohum
     (doyum platosu = kapasite);
   - sınırlı sekant/Gauss–Newton.

   Güç/ısıl parametreleri kayıtlı yörünge üzerinde yeniden oynatılır (yörünge ve
   yönelime geri besleme yoktur, ~30× hızlı). Yönelim kaybından sonra hareket kaotik
   olduğundan, oturtma CMG doyumundan / 0,2° hatadan önceki pencerede yapılır.

Sonuç alanları:
- `station <alt sistem> design`
- `environment` (yoğunluk, β açısı)
- `within tolerance` (≤3σ)
- `station design margin`: tolerans içinde olduğu hâlde belirtiye yol açıyorsa
  (ör. 1 cm itki hattı kayması CMG'leri doyuruyor)
- `orbital event`, `orbital event + …`
- `ambiguous`: ör. C_d ve yoğunluk denklemlere yalnızca çarpım olarak girer; ikisi de
  z değerleriyle birlikte raporlanır

```python
from physics.station import StationDesign, run_station, Reboost
from diagnostics import diagnose_station

nominal = run_station(events=[Reboost(600.0, 900.0)])
gercek = run_station(StationDesign(thruster_offset_z=0.1), events=[Reboost(600.0, 900.0)])
print(diagnose_station(nominal, gercek).text())
# → propulsion design fault: 'Thrust-line offset from CM' +0.1 m (15σ); equation: thrust torque
```

## Tek saat: zaman hızlandırma (`physics/clock.py`)

Bir koşudaki her şey aynı benzetim zamanını (`t_sim`) izler: aracın konumu ve yönelimi (tek RK4
durumu), Dünya'nın dönme açısı (`OMEGA_EARTH · t`, rampa çerçevesi ve altındaki zemin), Güneş
geometrisi ve hava (`Weather.at(t)`). Zaman hızlandırma (`speed`, duvar saniyesi başına benzetim
saniyesi) fiziğe dokunmaz: integratör her hızda senaryonun sabit `dt` adımını (100 km üstünde
`space_dt`) atar. 1×, 50× ya da işlemcinin yetişebildiği kadar hızlı bir koşu aynı `t_sim`'de bit
bit aynı duruma varır. Hız yalnızca sunucunun ne zaman bekleyeceğini ve ne sıklıkla kare
göndereceğini belirler.

`SimClock` bu tempoyu düşük donanım için bir bütçeyle yürütür:

- **Hız sınırı:** 5000×'in üstündeki (ya da sayı olmayan, negatif) hız sınırlanır ve `clock`
  olayıyla bildirilir.
- **Kare sıklığı:** kareler duvar saniyesinde en çok 30 kez (düşük güç kipinde 12) ve en az her
  0,25 s'de (0,5 s) bir gider. Tarayıcı her hızda düzenli bir akış alır.
- **İşlemci yetişemezse:** geride kalan zaman kovalanmaz (bu makineyi ve sayfayı kilitlerdi).
  0,5 s'den fazla geride kalınca tempo ulaşılan hıza göre yeniden kurulur. Bu bir kez, ulaşılan
  hızla bildirilir: "Zaman hızlandırma sınırlandı: işlemci 0,4× yetişiyor (istenen 1000×); fizik
  adımı aynı".
- **Uzun hesaplama:** 50 ms'den uzun kesintisiz hesaplamadan sonra kısa bir mola verilir; sayfa
  yanıt vermeye devam eder.
- **Anomaliler:** her adım denetlenir; geriye giden zaman, sabit adımdan uzun bir adım ve birim
  olmayan yönelim kuaterniyonu bildirilir (her türden ilk üçü olay olarak, hepsi sayılır). Sonlu
  olmayan (NaN/Inf) bir durum koşuyu `RunGuard` ile temiz biçimde durdurur.

**Duraklat ve 1× / 2× / 3× (Sims tarzı).** `POST /api/runs/<id>/clock {paused?, speed?}` koşunun
saatini canlı değiştirir; roket ve istasyon koşularında aynıdır. Duraklatıldığında `drive` hiç
adım atmaz: konum, yönelim, Dünya açısı ve hava aynı `t_sim`'de bekler. Devam edince ya da hız
değişince tempo o anki `t_sim`'den yeniden kurulur; kaçırılan zaman telafi edilmez, sıçrama olmaz.
Hız düğmeleri tam çarpandır (1× gerçek zaman). Fizik adımı her hızda aynıdır; duraklatıp devam
etmek ya da hız değiştirmek, aynı uçuşu bit bit aynı sonuca götürür (`tests/test_clock.py`).
Saat oluşmadan (nominal uçuş hesaplanırken) gelen istek bekletilir ve başlangıçta uygulanır.
Duraklatma süresi 30 s duvar saati korumasına sayılmaz.

Her kare `clock` alanını taşır: `t_sim`, hız, duraklatma durumu, kare aralığı, Dünya açısı (`earth_deg`) ve sınırlama
nedeni. `done` iletisi ulaşılan hızı ve anomalileri özetler. Roket ve istasyon koşuları aynı
`drive` döngüsünü kullanır.

## Lise model roketi: paraşütle kurtarma (`physics/crew.py`)

`designs/presets/high_school_model_rocket.json` ("Lise Model Roket (Paraşütlü)"): 1,6 m × 100 mm,
~3,2 kg, 150 N katı motor, dört kanatçık, 85° rampa. `recovery` bölümünde iki kademe var:

| Kademe | C_D·A | Açılma | q sınırı |
|---|---|---|---|
| `drogue` (Sürüklenme paraşütü) | 0,24 m² | tepe noktası (aviyonik: yanma bitti ve dikey hız < 0) | 1,5 kPa |
| `main` (Ana paraşüt) | 2,4 m² | inişte 250 m | 0,6 kPa |

- **Otomatik açılma:** sürüklenme paraşütü tepe noktasında (sakin havada ~1,2 km, ~16 s), ana paraşüt
  250 m'de açılır. Sürükleme havaya göre hızla hesaplanır, rüzgâr da hesaba girer: paraşüt rüzgârla
  sürüklenir.
- **Elle açılma:** canlı uçuşta **Paraşütü aç** düğmesi (ya da `POST /api/runs/<id>/trigger`
  `{type: "chute"}`) sıradaki katlı paraşütü hemen açar. Hepsi açıksa günlüğe "açılacak paraşüt
  kalmadı" yazar.
- **q denetimi:** açılma anındaki dinamik basınç kanopinin sınırını aşarsa paraşüt **aşırı yüklenir**
  (WARN). Sınırın 2 katını aşarsa **yırtılır** (CRIT) ve sürükleme alanının ¼'ü kalır
  (`TEAR_Q_FACTOR`, `TORN_AREA_FRACTION`). Örnek: yanma sırasında t = 2 s'de elle açılan sürüklenme
  paraşütü 3,3 kPa'da yırtılır; roket ancak ~360 m'ye çıkar, ana paraşüt yine de güvenli indirir.
- **Yere temas:** paraşütlü ve mürettebatsız bir araçta çarpma hızı iniş hızıyla rüzgârla sürüklenmenin
  yarısından hesaplanır: `hypot(v_iniş, 0,5·v_sürüklenme)`. `recovery.safe_touchdown_mps` (6,5 m/s)
  altı `terminal: "landed"`, üstü `"hard_impact"`, `hard_impact_mps` (12 m/s) üstü çarpma (enkaz).
  Koşu temas anında biter; sahnedeki iz de orada kilitlenir. Paraşütsüz araçlar da
  (`physics/ground.py`) aynı `terminal` alanını taşır.
- **Kareler ve olaylar:** her karede `recovery` bloğu var: kademe başına `stowed | open | overload |
  torn`, açılma q'su ve sınırı. `recovery` olayı şunları taşır: `stage`, `label`, `alt`, `speed`,
  `q_kpa`, `max_q_kpa`, `state`, `manual`, `before_apogee`. Temas olayı şunları taşır: `terminal`,
  `impact_mps`, `safe_mps`, `impact_energy_kJ`.
- **Üretim:** yeni parça türü **Paraşüt bölmesi** (`recovery`). Uzunluk, çap, et kalınlığı ve malzemesi
  gövde gibidir; ayrıca paraşüt çapı, C_D, paraşüt kütlesi, açılma irtifası (0: tepe noktası), q sınırı
  ve şişme süresi alanları vardır. `config/visual_design.py` bunlardan `recovery` bölümünü kurar.
  Paraşütlü, tek kademeli katı yakıtlı tasarımlar model roket gibi uçar: yönlendirme yok, kanatçıkla
  kararlı, kısa rampadan 85°. Hazır tasarım **Lise Model Roket (Paraşütlü)**
  (`visuals/src/design/lise_model_roketi.json`): 2,8 s yanma, ~1,5 km tepe, ~2 m/s iniş.
- **Testler:** `tests/test_model_rocket_recovery.py`: tırmanış, tepe noktasında ve 250 m'de açılma,
  paraşüt altında yavaşlama, `landed` ve iz kilidi, paraşütsüz `hard_impact`, elle açılmada yırtılma ve
  aşırı yük, sırayla elle açılma, yan rüzgârda sürüklenme, Üretim tasarımının uçuşu, sunucu kare ve
  olay alanları.

## İHA / drone (`physics/uav.py`, `ui/uav_run.py`)

Ana üssün içinde, ana rampanın kuzeybatısında (~920 m) ayrı bir **İHA pisti ve hangarı** var (30 m beton
pist, sarı halka ve H işareti, küçük hangar, rüzgâr çorabı, ana yola bağlanan yol). Yeni bir harita yok:
tesis aynı `main_base` ağının parçası, başka hiçbir yapının ve yolun üstüne binmez.

- **Fizik:** çok rotorlu (4 / 6 / 8, X düzeni) 6 serbestlik dereceli gövde, sabit adımlı RK4 (10 ms),
  birinci dereceden motor gecikmesi, istenirse kaldırma kanadı (dikey kalkışlı melez). Yoğunluk,
  sıcaklık ve rüzgâr `physics/environment.py`'den gelir; `timeline` ile değişen hava uçuş sürerken
  İHA'ya ulaşır (rüzgâr, yağmur, bulutta buzlanma). Askıda güç ideal disk kuramıyla
  (`F^1.5 / sqrt(2ρA) / η`), batarya soğukta kapasite kaybeder (15 °C altında ~%1/K).
- **Kumanda:** `throttle / pitch / roll / yaw` çubukları (−1..1) ve üç mod: *Elle (dengeli)* (çubuk =
  eğim açısı, gaz = kolektif), *İrtifa tutma* (gaz = tırmanma hızı) ve *Konum tutma* (çubuk = hız,
  bırakınca olduğu yerde durur). `takeoff` 15 m'ye tırmanıp konum tutar, `land` olduğu yere iner ve
  motorları durdurur. Karıştırıcı arızaya duyarlıdır (ESC devir bilgisi): zayıflayan rotoru hesaba
  katar, itki yetmezse önce sapmadan (yaw) vazgeçer; altı rotorlu araç bir rotor kaybında inebilir,
  dört rotorlu düşer.
- **Rüzgâr:** etkin rüzgâr ve hamle alanı (zamanla değişebilir) doğrudan bağıl hava hızına girer:
  `v_rel = v_İHA − v_rüzgâr`. Gövde sürüklemesinin yanında rotor sürüklemesi (H kuvveti, itkiyle
  orantılı, rotor diskine yandan gelen havaya karşı) İHA'yı rüzgârla sürükler. İrtifa tutmada araç
  rüzgârla kayar; konum tutmada rüzgâra doğru eğilir (14 m/s'de ~22°) ve yerinde kalır. Yandan gelen
  hava pervane yükünü artırır, hamlelerde itki dalgalanır, sert rüzgârda güç artar. Günlükte:
  10 m'deki rüzgâr 3 m/s'den fazla değişince "Rüzgâr değişti" (tırmanırken irtifa farkı sayılmaz),
  5 m/s üstü hamlede "Sert hamle"; ikisi de 10 sn'de bir kez. Kare `air` (`v_rel`, hava hızı, yandan
  hava, eğim) ve `env.mean_wind / gust_mps / wind_from_deg` taşır.
- **Pervaneler:** devir itkinin kareköküyle (uç hızı tam itkide 200 m/s); fizik her rotorun döndüğü
  tur sayısını benzetim saatiyle sayar (`rpm`, `revs`). Kopan pervane durur.
- **Hasar:** gövde (yük çarpanı), her rotor (itki, yandan hava), motorlar / ESC (sıcaklık), aviyonik + kamera (yağmur
  sızdırmazlığı), batarya (deşarj hızı, kalan şarj), kanat (dinamik basınç). Her parçanın anlık yükü,
  tepe değeri, sağlığı ve nedeni var; sağlık yalnızca düşer. Kuş çarpması 150 m altında rastgele (uçulan
  yol ve irtifayla) ya da oyuncu tetikler; enerji `½ m v²` ve bölgenin kırılma enerjisiyle hasar verir.
  4 m/s üstü dikey hızla (ya da 45° eğimle) yere değmek düşmedir.
- **Günlük:** her olay `INFO / WARN / CRIT` düzeyinde, aynı anahtar 5 sn (yağmur, rüzgâr: 15 sn) içinde
  tekrar yazılmaz.
- **Sunucu:** `POST /api/uav` canlı bir oturum açar (tek koşu kuralı: bir roket uçuşu İHA'yı bitirir, tersi
  de). `POST /api/runs/<id>/control` çubuk / mod / komut, `/trigger` kuş, `/clock` ❚❚ ve 1× / 2× / 3×
  (en çok 3×), `/stop`. Kareler 20 Hz (düşük güç: 10 Hz); bir saatlik oturumda belleği sınırlamak
  için eski kareler boşaltılır. 30 sn duvar saati kuralı toplu uçuşlar içindir: oturumu pilot bitirir
  (en çok 1 saat benzetim, ya da düşünce).
- **Testler:** `tests/test_uav_wind.py` (bağıl hava, rüzgârla kayma ve rüzgâra eğilme, rotor sürüklemesi,
  hamlede pervane yükü, rüzgâr günlüğü, devir, duraklatınca duran ve 2×'te iki kat dönen pervaneler),
  `tests/test_uav.py` (kalkış, çubuk girdileri, modlar, rüzgâr / yağmur / buzlanma / zamanla
  değişen hava, kuş çarpması ve rotor kaybı, batarya, düşme, günlük kısıtlama, sunucu oturumu, tesisin
  üs içindeki yeri).

## Arayüz

- **Tasarım parametreleri:** itki, Isp, kanatçık eğim hatası, yanal ağırlık
  merkezi kayması, itki eksen hatası, sürükleme, kanatçık kaldırma eğimi,
  kanatçık bağlantı dayanımı, RCS tork kapasitesi, ilk eğim açısı.
- **Zamanlanmış olaylar:** kuş çarpması, enkaz sıyırması, parça kopması.
- **Canlı tetikleyiciler:** uçuş sırasında "Bird now / Debris now / Detach now".
- **Görseller:** yandan ve arkadan basit roket geometrisi (bükülme, kopan
  kanatçık animasyonu, ağırlık merkezi işareti), sürüklenerek döndürülen 3B
  yörünge (sapma büyütme ×1–×1000), irtifa / sapma / yuvarlanma / açısal hız /
  dinamik basınç / hücum açısı grafikleri ve kök neden raporu.
- **Düşük güç modu:** daha seyrek telemetri (4 Hz), 1× piksel yoğunluğu,
  10 fps çizim. Hesaplama tek iş parçacığında çalışır; GPU yoksa otomatik CPU.

### İstasyon sayfası (`/station`)

- **Çalıştırma:** 0,25–4 yörünge, hız 60× / 300× / 1000× / en hızlı. Fizik
  sunucuda arka planda (RK4, dt = 2 s) koşar; tarayıcı her 20 s'lik (düşük güç
  modunda 60 s) simülasyon karesini yalnızca çizer. Çizim hızı fizik adımından
  bağımsızdır.
- **Zamanlanmış olaylar:** reboost, kenetlenme (port: fwd/aft/nadir),
  ayrılma, MMOD, enkaz çarpması, parça kopması. Reboost/kenetlenme/ayrılma
  *planlı* işlemlerdir; nominal referans da bunları uçar. Çarpma ve kopma ise
  teşhisin açıklaması gereken anomalilerdir.
- **Canlı tetikleyiciler:** "MMOD now / Debris now / Detach now / Reboost 5 min"
  bir sonraki adım sınırında uygulanır ve teşhiste olay olarak sayılır.
- **Tasarım parametreleri:** alt sisteme göre gruplanmış 16 parametre
  (aero, itki, ADCS, güç, ısıl, çevre).
- **Görseller:**
  - üstten istasyon görünümü (sapmaya göre döner; hasarlı panel şeridi,
    kopan parça ve ayrılan araç animasyonu, ziyaretçi araçlar, reboost alevi,
    ×100 büyütülmüş ağırlık merkezi kayması);
  - yunuslama yan görünümü ve CMG momentum çubukları (%90 limit işaretli);
  - sürüklenerek döndürülen ECI yörünge görünümü (Güneş yönü, gölge
    bölümleri) veya yer izi;
  - irtifa, LVLH sapması, yönelim (hata/yuvarlanma/yunuslama/sapma), CMG
    doluluğu, güç + SOC ve sıcaklık grafikleri (limit çizgileriyle);
  - olay günlüğü ve limit tablosu, denklem terimleri ve parametre uyumunu
    gösteren kök neden raporu.

## Uzay sahnesi (görsel katman)

3B uzay sahnesi, görev kurulumu (araç cinsi, rüzgâr/sıcaklık/yerçekimi, hedef yörünge, uçuşa
hazırlık denetimi) ve araç tasarım arayüzü `visuals/` klasöründedir. Roket bileşenleri girilir;
ham madde, boyut, kütle/ağırlık merkezi ve kademe Δv analizi canlı hesaplanır. Kamera aracı
Dünya yörüngesinde takip eder. Dünya yörüngeden yeryüzüne kesintisiz yakınlaşır (dağlar, kıyılar, ormanlar, mavi gökyüzü). "Yerleştir" ile araçlar ve rüzgâr (yön, hız, dikey açı, hamle) Dünya'nın istenen yerine elle konur. Sahnede serbest uçuş kamerası; Dünya, Ay, Mars ve uyduları, yıldız alanı da var. Fizik motoruna
bağlıdır: `.venv/bin/python visuals/server.py` ile açılınca yere konan araç "Fırlat (fizik)" ile bu
motorla uçar. Başlangıç ekranındaki **"Görevi başlat"** tasarlanan roketi görevin üssüne
koyar ve fizik motoruyla uçurur. Hava, görevin sıcaklık, rüzgâr, hamle, üst rüzgâr ve yağış
ayarlarından kurulur. Fırlatma yönü hedef yörünge eğiminden, giriş noktası hedef yörüngeden
gelir. Fizik aracı ("tasarımım" ya da `designs/` roket tasarımları) ve hava (sahneye konan
rüzgâr ya da `designs/weather` dosyaları) panelden de seçilebilir. Sahnede şunlar görünür:
egzoz alevi (rejime göre renk ve boy, vakumda geniş, teklemede titreme, Max-Q'da şok
elmasları), sızıntı bulutu, paraşüt, yörünge izi ve ayrılan kademenin kaybolması. Canlı
telemetride irtifa, menzil, Mach, q, hücum açısı, yanal yük, KM kayması, kademe, gaz sınırı,
çalkantı, tanklar ve yörünge görünür. Kuş çarpması, enkaz, kanatçık kopması, yakıt sızıntısı
ve motor kesme olayları canlı tetiklenir. Tam teşhis raporu açılır bir kutuda görünür. Sahne fizik hesabı yapmaz; tüm fizik `physics/` içindedir. Bağımlılık yoktur; WebGL yoksa 2B görünüme düşer.
Çalıştırma ve özelleştirme: [visuals/README.md](visuals/README.md).

**Tasarım hatası işareti.** **Üretim** atölyesindeki işaret (tek araç kurucusu; ayrı "Tasarım" sekmesi yoktur) (⛔ kritik, ⚠ uyarı,
yanında bulgu sayısı) `diagnostics/design_check.py` denetimlerinden beslenir. Tasarım her
değiştiğinde `POST /api/designs/visual/check` ile yeniden denetlenir (ilk sefer ~25 ms, sonra ~1 ms).
Denetimler şunlardır:

- statik pay (basınç merkezi ağırlık merkezinin önünde mi; TVC Max-Q hamlesini tutabiliyor mu),
- burun konisinde eğilme ve burkulma (gereken et kalınlığıyla birlikte),
- itki/ağırlık oranı,
- tank çeper basıncı,
- altındaki gövdeden geniş burun,
- narinlik (L/D).

Uçuştan sonra mürettebat G sınırı, yapısal kopma, burun ucu ısıl sınırı (atmosfer raporundaki
tepe ısı akısından), ayrılma bulguları ve uydu güç/ısıl doğrulaması da eklenir. Üzerine
gelince kısa özet görünür. Tıklayınca açılır/kapanır bir panel her bulgunun tam mesajını,
etkilenen bileşenleri, değerleri ve çözüm önerisini gösterir. Kritik bulgu varken fırlatma
engellenir ve nedeni yazılır; başlangıç ekranının hazırlık listesi de aynı bulguları gösterir.

**Tek aktif araç.** Sahnede yalnızca fiziksel ortam (gök cisimleri, hava) ve aktif fizik aracı
çizilir: uçurulan yerleşim ya da üssünde duran tasarım. Ayrılan kademeler, bırakılan uydu ve
istasyon fizik köprüsünden geldiği sürece görünür. Süs uydular, ağaç/kaya dekorları, diğer
yerleştirilmiş roketler ve tasarım hatalıyken eski model çizilmez (`visuals/src/render/visibility.js`).
Panelde başka bir fizik aracı seçilirse (ör. üniversite ya da lise roketi) sahne o aracın
kendi modelini çizer. Model, fizik tasarımından `config/visual_design.py` içindeki
`to_visual_design` ile kurulur: aynı boy, çap, yakıt bölümü, lüle ve kanatçıklar. Bilgi kutusu
da o aracın gerçek boyunu ve kalkış kütlesini gösterir. "Rampaya al" ile yerleşimin kendi modeli
geri gelir.

**Hasar görseli ve Üretim.** Uçuş araç yere değene kadar sürer. Sonra sahnede enkaz (ezilen uç,
savrulan parçalar, yanık izi, duman, yakıt kaldıysa yangın) ve panelde parça parça hasar raporu
görünür; hasar, fizik motorunun yere temas sonucundan (hız, sonuç, enerji) tahmin edilir. **Üretim**
(`U`) atölyesinde araç Tinkercad'deki gibi kurulur: parçayı seç, tutamaçlarla boyunu/çapını çek ya da
ölçüyü mm olarak yaz, şekilleri araca sürükle, ızgara adımına oturt.

## Modelleme notları / mevcut sınırlar

- Referans araç tek kademeli bir sonda roketidir (2,9 t, 60 kN, Isp 250 s);
  kademe ayrımı ve yörüngeye yerleştirme güdümü henüz yok.
- Euler katı cisim denklemleri jet sönümlemesini ve yakıt akışından gelen İω
  terimini ihmal eder.
- Dış basınç düzeltmesi yalnızca `propulsion` bölümü olan tasarımlarda var. Mach sayısı artık hesaplanıyor
  (telemetride `mach`), ancak Mach'a bağlı sürükleme tablosu henüz yok.
- `caganmakale` notlarından alınanlar: ISA atmosferi, standart dışı gün ve
  yoğunluk dağılımı, J2 perije kayması, yörünge sürüklemesi ve bozunum ölçeklemesi,
  Euler denklemlerinin analitik doğrulaması, ±3σ dağılım tablosu. Türbülans,
  rüzgâr kesmesi ve aerodinamik ısınma kapsam dışında bırakıldı.
- Çarpmadan sonra çarpan cismin kütlesi araca eklenmez.
- Yakıt: tanklar gövde ekseni boyunca silindirdir. Çalkantı yalnızca ilk yanal
  moddur ve itki yokken (serbest süzülmede) anlamlı değildir. Tank basınçlandırma,
  besleme hattı dinamiği ve yanma kararsızlığı modellenmez. Tekleme deterministik
  7 Hz salınımdır.
- Hava: rüzgâr yalnızca yüksekliğe bağlıdır (yatay değişim, cephe ve mikro
  patlama yok). Türbülans yükseklikte donmuş bir alandır. Rüzgâr ağırlıklandırması
  ve itki vektörü kontrolü yok, bu yüzden pasif kararlı roketler rüzgâra güçlü
  döner. Buz yalnızca burun ve kanatçık hücum kenarında birikir, süblimleşmez.
  Uzay havası tek bir ekzosfer sıcaklığı ölçeklemesidir (NRLMSISE yerine).
- Mürettebat: G toleransı tek bir büyüklük eşiğidir. Yöne bağlı (göğüs-sırt ve
  baş-ayak) tolerans eğrileri ve süre-büyüklük (Eiband) diyagramı yerine basit
  doz ölçüsü kullanılır. Paraşüt kuvveti CM'den geçer (askı momenti yok).
  Kapsül ayrılmaz; tüm araç paraşütle iner. Rüzgâr yoktur.
- İstasyon: momentum boşaltma (RCS ile desatürasyon) ve tork denge yönelimi (TEA)
  henüz yok, bu yüzden CMG doyumu yönelim kaybıyla sonuçlanır. Güneş yönü simülasyon
  boyunca sabittir. Sürükleme alanları LVLH tutuşuna göre sabittir (paneller
  ortalama izdüşümle alınır).
- Uydu ısıl modeli düğüm sayısı düşük (4) bir yaklaşımdır; görüş faktörleri sabit,
  Güneş yönü test süresince ataletsel olarak sabit, panel sıcaklığı ve verim
  bağımlılığı ihmal edilmiştir. Tekerlek titreşimi yalnızca katı cisim kapalı çevrim
  yanıtıyla (yapısal modlar olmadan) hesaplanır.
- Bellek kontrolü `resource` modülünü kullanır (macOS/Linux); Windows'ta yalnızca
  süre ve NaN/ıraksama sınırları uygulanır. Arayüzdeki gerçek zamanlı bekleme
  süresi 30 sn hesaplama bütçesine sayılmaz.
