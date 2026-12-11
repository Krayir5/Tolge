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
.venv/bin/python -m pytest -q          # birim testleri (~10 sn)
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
  gravity.py        iki cisim + J2 ivmesi, yörünge yardımcıları
  atmosphere.py     parçalı üstel US76 yoğunluğu, dinamik basınç q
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
diagnostics/        artık tabanlı tasarım hatası teşhisi
  residuals.py      nominal ve gerçek uçuş arasındaki kanal artıkları, eşik aşımı (başlangıç anı)
  attribution.py    denklem terimi, tasarım parametresi ve olay bazlı kök neden atfı
  report.py         uçuş evreleri ve kısa nicel kök neden raporu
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
4. **Olay atfı:** çarpma itkisi, kırılma payı, gereken bağlantı dayanımı ve
   kopma anındaki Δm / Δr_cm / ΔI raporlanır.

```python
from physics.scenario import Scenario, DesignParams
from diagnostics import diagnose

base = Scenario(t_end=30.0)
rapor = diagnose(base.run(), Scenario(DesignParams(fin_cant_deg=0.5), t_end=30.0).run(), base)
print(rapor.text())   # → 'Fin cant misalignment' +0.5 deg (R²=1.00), aero moment (roll)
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
Dünya yörüngesinde takip eder. Dünya yörüngeden yeryüzüne kesintisiz yakınlaşır (dağlar, kıyılar, ormanlar, mavi gökyüzü). "Yerleştir" ile araçlar ve rüzgâr (yön, hız, dikey açı, hamle) Dünya'nın istenen yerine elle konur. Sahnede serbest uçuş kamerası; Dünya, Ay, Mars ve uyduları, yıldız alanı da var. Yalnızca görseldir: fizik koduna ve
`ui/` arayüzüne dokunmaz. Bağımlılık yoktur; WebGL yoksa 2B görünüme düşer.
Çalıştırma ve özelleştirme: [visuals/README.md](visuals/README.md).

## Modelleme notları / mevcut sınırlar

- Referans araç tek kademeli bir sonda roketidir (2,9 t, 60 kN, Isp 250 s);
  kademe ayrımı ve yörüngeye yerleştirme güdümü henüz yok.
- Euler katı cisim denklemleri jet sönümlemesini ve yakıt akışından gelen İω
  terimini ihmal eder.
- İtkide henüz dış basınç düzeltmesi yok; Mach sayısına bağlı sürükleme henüz yok.
- Çarpmadan sonra çarpan cismin kütlesi araca eklenmez.
- Bellek kontrolü `resource` modülünü kullanır (macOS/Linux); Windows'ta yalnızca
  süre ve NaN/ıraksama sınırları uygulanır. Arayüzdeki gerçek zamanlı bekleme
  süresi 30 sn hesaplama bütçesine sayılmaz.
