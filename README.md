# Mergen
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
.venv/bin/python -m pytest -q          # birim testleri (~45 sn)
.venv/bin/python -m ui                 # arayüz: http://127.0.0.1:8050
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
  atmosphere.py     ISA/US76 katmanlı atmosfer (0–86 km: T, p, ρ, ses hızı, viskozite), üstü üstel;
                    standart dışı gün (ΔT_ISA) ve yoğunluk dağılımı (1+δρ), dinamik basınç q
  frames.py         kuaterniyonlar, yön kosinüs matrisleri, yönelim yardımcıları
  mass_properties.py parçalar, montaj, paralel eksen teoremi, Δm / Δr_cm / ΔI
  impact.py         kuş çarpması / enkaz sıyırması itkisi, tepe yük, kırılma kontrolü
  aero.py           sirkülasyonlu taşıyıcı yüzeyler (Kutta–Joukowski), gövde aerodinamiği, asimetri
  vehicle.py        6 serbestlik dereceli değişken kütleli dinamik; her denklem terimi ayrı raporlanır
  simulator.py      adım adım ilerleyen olay güdümlü RK4: çarpma → kırılma → kopma, canlı olay ekleme
  scenario.py       tasarım parametreleri, referans roket, rampa fırlatışı, senaryo olayları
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
diagnostics/        artık tabanlı tasarım hatası teşhisi
  residuals.py      nominal ve gerçek uçuş arasındaki kanal artıkları, eşik aşımı (başlangıç anı)
  attribution.py    denklem terimi, tasarım parametresi ve olay bazlı kök neden atfı
  report.py         uçuş evreleri ve kısa nicel kök neden raporu
  subsystems.py     uydu testi artıkları, alt sistem kök nedeni, fırlatma/uçuş ↔ uydu alanı ayrımı
ui/                 hafif web arayüzü + canlı telemetri (SSE)
tests/              pytest birim testleri
```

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

## Uzay sahnesi (görsel katman)

3B uzay sahnesi, görev kurulumu (fırlatma üssü, rüzgâr/sıcaklık/yerçekimi, hedef yörünge, uçuşa
hazırlık denetimi) ve araç tasarım arayüzü `visuals/` klasöründedir. Roket bileşenleri girilir;
ham madde, boyut, kütle/ağırlık merkezi ve kademe Δv analizi canlı hesaplanır. Kamera aracı
Dünya yörüngesinde takip eder. Dünya yörüngeden yeryüzüne kesintisiz yakınlaşır (dağlar, kıyılar, ormanlar, mavi gökyüzü). "Yerleştir" ile araçlar ve rüzgâr (yön, hız, dikey açı, hamle) Dünya'nın istenen yerine elle konur. Sahnede serbest uçuş kamerası; Dünya, Ay, Mars ve uyduları, yıldız alanı da var. Fizik motoruna
bağlıdır: `.venv/bin/python visuals/server.py` ile açılınca yere konan araç "Fırlat (fizik)" ile bu
motorla uçar. Canlı telemetri, kuş çarpması, enkaz ve kanatçık kopması olayları ile teşhis raporu
sahnede görünür. `physics/`, `diagnostics/` ve `ui/` değiştirilmez. Bağımlılık yoktur; WebGL yoksa 2B görünüme düşer.
Çalıştırma ve özelleştirme: [visuals/README.md](visuals/README.md).

## Modelleme notları / mevcut sınırlar

- Referans araç tek kademeli bir sonda roketidir (2,9 t, 60 kN, Isp 250 s);
  kademe ayrımı ve yörüngeye yerleştirme güdümü henüz yok.
- Euler katı cisim denklemleri jet sönümlemesini ve yakıt akışından gelen İω
  terimini ihmal eder.
- İtkide henüz dış basınç düzeltmesi yok. Mach sayısı artık hesaplanıyor
  (telemetride `mach`), ancak Mach'a bağlı sürükleme tablosu henüz yok.
- `caganmakale` notlarından alınanlar: ISA atmosferi, standart dışı gün ve
  yoğunluk dağılımı, J2 perije kayması, yörünge sürüklemesi ve bozunum ölçeklemesi,
  Euler denklemlerinin analitik doğrulaması, ±3σ dağılım tablosu. Türbülans,
  rüzgâr kesmesi ve aerodinamik ısınma kapsam dışında bırakıldı.
- Çarpmadan sonra çarpan cismin kütlesi araca eklenmez.
- Uydu ısıl modeli düğüm sayısı düşük (4) bir yaklaşımdır; görüş faktörleri sabit,
  Güneş yönü test süresince ataletsel olarak sabit, panel sıcaklığı ve verim
  bağımlılığı ihmal edilmiştir. Tekerlek titreşimi yalnızca katı cisim kapalı çevrim
  yanıtıyla (yapısal modlar olmadan) hesaplanır.
- Bellek kontrolü `resource` modülünü kullanır (macOS/Linux); Windows'ta yalnızca
  süre ve NaN/ıraksama sınırları uygulanır. Arayüzdeki gerçek zamanlı bekleme
  süresi 30 sn hesaplama bütçesine sayılmaz.
