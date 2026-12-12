# Sensör entegrasyonu (SonModel.slx)

Bu klasör, uçuş benzetim modeline (`SonModel.slx`) sensör modellerini (ADIS16470 IMU,
RM3100 manyetometre, BMP581 barometre, MAX-M10N-10B GNSS) ve bir INS/GNSS kestiricisini
eklemek için hazırlanıyor. Amaç, kontrolcünün kullandığı θ, q, α, γ, h gibi büyüklükleri
gerçek değer yerine sensörlerden ve kestiriciden almak.

> **Çalışılan model PI sürümü** (SonModel deposunun `PID-controller-optimized-Model` dalındaki `fa00c63`
> commit'i, 2026-12-07: `Attitude Rate Control` içindeki iki denetleyici P → PI). `sensor_entegrasyon`
> P modelinden hiç değiştirilmeden kopyalandı. Bütün fazlar burada yeniden koşuldu: `results/`
> altındaki özetler PI'ya ait. Aşağıdaki Faz 0–5 bölümlerindeki sayılar P modelinden; PI sonuçları ve
> karşılaştırma için "PI modeline taşıma" bölümüne bakın.
>
> **Adım 3 (2026-12-08):** kestirici artık tablo ve servo hatalarını durum olarak kestiriyor
> (`aeroParState = true`, varsayılan). Faz 4–5 sayıları bu değişiklikten önceki kestiriciye ait;
> onları yeniden üretmek için `gkEst.aeroParState = false`. Bkz. "Adım 3" bölümü.

**Modelin kendisi değiştirilmiyor.** Buradaki betikler modeli açıp kayıt veya entegrasyon
bloklarını yalnızca bellekte ekliyor, modeli kaydetmiyor. Simulink önbelleği geçici
klasöre yönlendirildiği için `slprj/` ve `SonModel.slxc` de değişmiyor.

Blokların eklenmiş hâlini görmek isteyenler için bu klasörde ayrıca `SonModel_sensorlu.slx`
var. Bu dosya `gk_sensorluModelKaydet.m` ile `SonModel.slx`'ten üretilir, yalnızca açıp
incelemek ve elle koşmak içindir. Asıl kaynak betiklerdir: `SonModel.slx` güncellenince
dosya yeniden üretilmeli, elle düzenlenmemeli.

## Kararlar

| Konu | Karar |
|---|---|
| Model kapsamı | Pitch düzlemi korunuyor (bilinçli tercih, dokunulmuyor) |
| Motor ve kütle | Modeldeki değerler (AeroTech L1256WS, 17.594 kg) |
| Çözücü adımı | 0.5 ms (sensör taban hızı 2 kHz). Orijinal 5 ms ile fark ihmal edilebilir (aşağıda) |
| Rüzgâr | Faz 3'te sıfır varsayıldı. Faz 4'ten itibaren α ivmeölçerden (aerodinamik model) ölçülüyor, yatay rüzgâr kestiriliyor (ekip kararı, "2. yol") |
| GNSS | u-blox MAX-M10N-10B |

## Çalıştırma

MATLAB R2025b (Simulink ve Aerospace Blockset gerekli). Klasör tek başına çalışır:
sensör modelleri `RoketSensorModelleri/` alt klasöründe (kopya, bkz. oradaki README), yola
`gk_ortam.m` ekler. `sensor_entegrasyon` klasörü `SonModel.slx`'in yanında durmalı.

Sensörlü modeli açmak (Simulink'te incelemek, Run ile koşmak):

```matlab
cd sensor_entegrasyon
gk_sensorluModelAc       % kontrolcü kestirimle; gk_sensorluModelAc(0): gerçek değerle
gk_sensorluModelKaydet   % SonModel.slx değişince SonModel_sensorlu.slx'i yeniden üretir (~1 dk)
```

Fazları yeniden koşmak. `results/faz0_referans.mat` depoda var (Faz 1, 2, 4, 5 bunu okur).
Büyük ara sonuçlar (`faz2_sensorler.mat`, `faz3_kestirici.mat`, `faz4_kapaliCevrim.mat`)
depoya yüklenmedi (`.gitignore`); `faz3_kestirici` için önce `faz2_sensorler` çalıştırılmalı.

```matlab
cd sensor_entegrasyon
faz0_referans      % sensörsüz referans koşusu (5 ms ve 0.5 ms), ~1 dk
faz1_m10n_ucus     % MAX-M10N-10B'yi referans uçuşa uygular (açık çevrim)
faz2_sensorler     % dört sensör modele bağlı, kontrol hâlâ gerçek değerle (~1.5 dk)
faz3_kestirici     % INS/GNSS kestiricisi Faz 2 verisiyle çevrimdışı + varyantlar (~30 s)
faz4_kapaliCevrim  % kestirici modelde, kontrolcü kestirimle + tanı koşuları (6 koşu, ~10 dk)
faz5_monteCarlo(20) % 20 çekiliş x (kestirim, gerçek), ~25 dk; results/faz5/ altına koşu koşu yazar
faz5_tani([17 4 19]) % bozulan çekilişlerin tanısı, ~12 dk
% adım 3: aynı 20 dünya, yalnız kestirimle (g koşuları results/faz5/'ten), ~11 dk
faz5_monteCarlo(20, struct('etiket', 'adim3', 'modlar', 'k'))
% şekil hatalı tablolarla (k ve g), ~22 dk; eski kestiriciyle aynı dünyalar ~11 dk
faz5_monteCarlo(20, struct('etiket', 'sekil', 'sekil', true))
faz5_monteCarlo(20, struct('etiket', 'sekil_k0', 'sekil', true, 'modlar', 'k', 'gEtiket', 'faz5_sekil', ...
    'kestAyar', struct('aeroParState', false)))
```

Kendi koşunuzda anahtarı elle kullanmak için (`gk_sensorluModelAc` ya da `gk_calismaAlani`
hazırlığından sonra) base workspace'te `gkKaynak = 0` gerçek değer, `gkKaynak = 1` kestirim.
19 elemanlı vektör verilirse her kontrolcü girişi ayrı seçilir (sıra `gk_kontrolEkle.m` içinde).

| Dosya | Görevi |
|---|---|
| `gk_ortam.m` | Ortamı hazırlar: önbellek yönlendirme, `Workspace Kod.txt` ve RASAero LUT betikleri, sensör modelleri yolu |
| `gk_sensorYolu.m` | `RoketSensorModelleri/` kopyasının klasörlerini yola ekler |
| `RoketSensorModelleri/` | Sensör modelleri (sınıflar, `RocketSensorLib.slx`, parametreler, yardımcılar); entegrasyon için kopya |
| `gk_calismaAlani.m` | Sensörlü model için base workspace değişkenleri: `gkCfg`, `gkEst` (rampa hizalaması dahil), `gkKaynak` |
| `gk_sensorluModelKaydet.m` | Faz 4 bloklarını ekleyip modeli `SonModel_sensorlu.slx` olarak kaydeder (`SonModel.slx`'e dokunmaz) |
| `gk_sensorluModelAc.m` | Ortamı ve çalışma alanını hazırlayıp `SonModel_sensorlu.slx`'i açar |
| `SonModel_sensorlu.slx` | Blokları eklenmiş model (üretilmiş dosya; incelemek ve elle koşmak için) |
| `gk_logla.m`, `gk_logOku.m` | Modele bellekte kayıt blokları ekler ve kayıtları okur |
| `faz0_referans.m` | Faz 0: referans koşu, adım karşılaştırması |
| `faz1_m10n_ucus.m` | Faz 1: GNSS modelinin bu uçuştaki davranışı |
| `gk_sensorCfg.m` | Bu rokete özgü sensör parametreleri (atış irtifası 970 m, kol kuvvetleri, bölme sıcaklığı) |
| `gk_sensorEkle.m` | Modele bellekte gerçek-değer adaptörü + dört sensör bloğu ekler |
| `faz2_sensorler.m` | Faz 2: sensörler modelde, hatalar ve kestirici için veri (`results/faz2_sensorler.mat`) |
| `GKInsGnss.m` | Kestirici (MATLAB System nesnesi; MATLAB'da ve Simulink MATLAB System bloğunda aynı) |
| `gk_kestiriciCfg.m` | Kestirici parametreleri (yalnızca uçuştan önce bilinebilecek bilgiler) |
| `gk_padHizalama.m` | Rampa hizalaması: aynı sensör modelleri durgun rampada, ivme + mag ile TRIAD |
| `gk_kestiriciKos.m` | Kestiriciyi kayıtlı sensör verisiyle 2 kHz akışta çalıştırır |
| `faz3_kestirici.m` | Faz 3: kestirici değerlendirmesi ve varyant karşılaştırması |
| `gk_kontrolEkle.m` | Modele bellekte kestirici bloğu, kontrol tarafı kopyaları ve 19 "gerçek / kestirim" anahtarı ekler |
| `faz4_kapaliCevrim.m` | Faz 4: kapalı çevrim koşuları ve tanı varyantları |
| `gk_aeroTablo.m` | Kestiricinin aerodinamik ölçüm modeli için modelin CN/ΔCN tablolarını toplar |
| `gk_mcBelirsizlik.m` | Monte Carlo için gerçek dünya parametrelerini (rüzgâr, tablolar, kütle, itki, servo, rampa) değişkene bağlar |
| `faz5_monteCarlo.m` | Faz 5: Monte Carlo (her koşu ayrı dosyaya, yarıda kalırsa kaldığı yerden devam). İkinci argümanla kestirici varyantı: `etiket`, `kestAyar`, `modlar` |
| `gk_mcAlan.m` | Monte Carlo tablo hatasını çarpan alanına çevirir: saf ölçek veya Mach/α/δ'ya bağlı şekil hatası |
| `faz5_tani.m` | Faz 5: kestirimle bozulan çekilişlerde tek değişkenli tanı koşuları |
| `results/` | Özet metinleri, şekiller, `.mat` sonuçları |

## Durum

| Faz | İş | Durum |
|---|---|---|
| 0 | Referans koşu (truth girişli kontrol) | Tamam |
| 1 | MAX-M10N-10B sensör modeli (datasheet testi 19/19 geçti) | Tamam |
| 2 | 6DOF çıkışları → sensör girdileri, dört sensör modelde | Tamam |
| 3 | INS/GNSS kestirici (çevrimdışı, Faz 2 verisiyle) | Tamam |
| 4 | Modele entegrasyon ("gerçek / kestirim" anahtarıyla); α ivmeölçerden + rüzgâr kestirimi | Tamam |
| 5 | Monte Carlo (20 çekiliş, ÖRNEK aralıklar) | P ve PI ile tamam |
| 5 / adım 3 | Kestiricinin tablo/servo hatasına dayanıklılığı | Tamam: 150 m'den fazla sapan koşu 5 → 0. Şekil hatalı tablolarla da α hatası düşük kalıyor. Kalan büyük hatalar kontrolcünün Cm0'ındaki tablo hatası (karar bekliyor) |

## Faz 0 sonuçları (`results/faz0_ozet.txt`)

- Uçuş: apogee 672.3 m (11.9 s), maks. Mach 0.616, yer teması 23.01 s, X ≈ 3008 m.
  Kontrol 3.06–23.01 s arasında aktif.
- Maks. kinematik ivme 8.23 g. |a| > 4 g süresi 2.77 s (yanma). GNSS datasheet limiti 4 g.
- 5 ms → 0.5 ms farkı:
  - apogee 3.5 cm
  - θ en çok 0.0034°, q en çok 0.0051°/s, α en çok 0.0047°
  - kanat sapması en çok 4×10⁻⁵ (tepe değeri 0.078)
  - Kontrolcü kazançlarının yeniden ayarlanması gerekmiyor.
- Kontrol: 6DOF ivme çıkışından hesaplanan özgül kuvvet ile `(F_applied − Fg)/m` farkı
  1.5×10⁻¹⁴ m/s². Sensör girdisi doğru tanımlanıyor.

## Faz 1 sonuçları (`results/faz1_ozet.txt`)

Açık çevrim. Fix kaybı modeli muhafazakâr: 4 g'yi aşan her an kilit kaybı, koşullar
düzeldikten 2 s sonra yeniden fix varsayılıyor.

- Fix 0.10 s epokunda kayboluyor, 4.90 s epokunda geri geliyor. Yaklaşık 4.8 s GNSS yok,
  bu sürede kestirici yalnız IMU ile ilerleyecek.
- Fix'li epoklarda hata:
  - yatay konum RMS 1.6 m
  - düşey konum RMS 4.9 m (tek bir rastgele gerçekleşme; korelasyonlu hata uçuş boyunca neredeyse sabit)
  - hız RMS 0.06 m/s
- 50 ms çözüm gecikmesi yok sayılırsa (ölçüm yayın anına atanırsa) konum hatası RMS 9 m'ye
  çıkıyor. Kestirici `tEpoch` ile zaman hizalaması yapmalı.

## Faz 2 sonuçları (`results/faz2_ozet.txt`)

Sensörler `GK_TruthAdapter` üzerinden 6DOF'a bağlı ve yalnızca dinliyor. Kontrolcü gerçek
değerle çalışmaya devam ediyor.

**Sensör girdilerinin kaynağı:**

| Girdi | Kaynak |
|---|---|
| f_b | `Abb + wb×Vb − Fg/m` (kuvvetlerden hesaplananla farkı 1.5×10⁻¹⁴) |
| w_ib_b | wb (dönmeyen düz Dünya; modelle aynı) |
| p_static | Modelin ISA basıncı |
| mach | Modelin Mach'ı (havaya göre) |
| B_ned | Atış alanında WMM |
| q_nb | DCMbe'den kuaterniyon |
| konum/hız | Xe / Ve |

**Sonuçlar:**

- **Uçuş Faz 0 ile birebir aynı** (h, θ, kanat sapması farkı 0).
- **ADIS16470 (1 kHz, rampada CBE açık):**
  - Süzülmede gyro hatası ortalaması 0.04°/s'ye kadar, gürültü 0.16°/s (1σ).
  - Yanmada z ekseninde 0.18°/s (g-duyarlılık).
  - İvme hatası süzülmede 3 mg'ye kadar, yanmada 27 mg'ye kadar (ölçek, hizalama, doğrusalsızlık).
  - Ateşleme ve yanma sonunda filtre gecikmesinden kaynaklanan kısa tepeler var.
  - Doyma yok: 19°/s ve 8.8 g ölçüldü.
- **BMP581 (121 Hz):** eşdeğer irtifa hatası RMS 8.6 m, en çok 15 m. Kaynakları:
  - statik port Cp(M) (ÖRNEK tablo; yanma sonunda en büyük)
  - havalandırma gecikmesi (0.05 s ÖRNEK; inişte büyüyor)
  - ofset
- **RM3100 (147 Hz):** ham alan yönü hatası en çok 5.1° (ÖRNEK sert/yumuşak demir).
  Demir etkileri çıkarılınca RMS 1.1° kalıyor (kazanç ve yerleşim hatası).
- **MAX-M10N-10B:** Faz 1 ile aynı. Fix 0.10–4.90 s arasında yok, yatay RMS 1.6 m.

## Faz 3 sonuçları (`results/faz3_ozet.txt`)

### Kestirici (`GKInsGnss`)

20 durumlu hata-durumlu EKF. Durumlar:
- yönelim, hız, konum
- gyro ve ivme biasları
- GNSS korelasyonlu konum hatası (Gauss-Markov, 100 s)
- baro biası
- baro statik port katsayısı c_p (p_ölçülen = p + c_p·q̄)

Dünya modeli SonModel ile aynı: dönmeyen düz Dünya, NED, g = 9.81. Kestirici 2 kHz'de, sensörlerin
valid bayraklarıyla çalışıyor; çağrı başına ~40 µs (Simulink'e taşınabilir).

| Ölçüm | Nasıl kullanılıyor |
|---|---|
| ADIS16470 | dTheta/dVel ile 1 kHz INS yayılımı |
| MAX-M10N-10B | Konum + hız. 50 ms gecikme `tEpoch` ve durum geçmişiyle hizalanıyor, NIS kapısı var. Rampadaki ilk epok GNSS'in korelasyonlu hatasını kalkıştan önce kestiriyor |
| BMP581 | Rampa basıncına göre ISA yüksekliği, havalandırma gecikmesi telafili, port hatası durum olarak |
| RM3100 | Yalnız yön (yaw), 10 Hz. Pitch/roll bilgisine karışmıyor |
| Rampa | 60 s durgun hizalama (ivme + mag, TRIAD), ivme ortalaması başlangıçta ölçüm olarak; kalkışa kadar sıfır hız |

Kestiricinin bildiği her şey `gk_kestiriciCfg.m` içinde. Gerçek değerlerden hiçbir şey okunmuyor.
Uçuştan önce bilinebilecek bilgiler:
- rampa konumu
- rampadaki hava sıcaklığı
- manyetometre yer kalibrasyonu
- WMM alanı
- datasheet gürültü değerleri

Kontrolcünün kullandığı büyüklüklerin tanımı modeldekiyle aynı:
- θ: Euler 3-2-1 pitch
- q: son 10 gyro örneğinin ortalaması
- γ: atan2(−v_D, v_N)
- h: −p_D
- x: p_N
- α: atan2(w, u)
- ρ: ölçülen basınç / (R·T_ISA)
- Mach ve q̄: sıfır rüzgârla hesaplanıyor

### Hatalar (kontrol aktifken, 3.06–23 s)

KST kestirici hatası (yer hızına göre gerçekle), TOP kontrolcünün göreceği toplam fark (sıfır rüzgâr dahil).

| Büyüklük | KST RMS / maks | TOP RMS / maks |
|---|---|---|
| θ | 0.28° / 0.38° | aynı |
| q | 0.07°/s / 0.56°/s | aynı |
| γ | 0.06° / 0.19° | aynı |
| α | 0.25° / 0.37° | 1.02° / 1.76° |
| h | 0.5 m / 2.0 m | aynı |
| x | 0.2 m / 0.8 m | aynı |
| Va | 0.06 m/s / 0.19 m/s | 5.4 m/s / 6.0 m/s |
| Mach | 0.0002 / 0.0006 | 0.016 / 0.018 |
| ρ | %0.11 / %0.18 | aynı |
| q̄ | %0.10 / %0.18 | %7.0 / %8.2 |

- **α, Va, Mach ve q̄'da baskın hata sıfır rüzgâr varsayımından geliyor**, kestiriciden değil.
  6 m/s rüzgârda α'daki toplam hata kestiricinin kendi hatasının 4-5 katı.
- GNSS kesintisinde (0.1–4.9 s) θ en çok 0.39°, h en çok 2.0 m.
- Hatalar uçuş boyunca her an ±3σ içinde (θ, hız, konum için %100).

### Bulunan ve düzeltilen iki etki

1. **Baro statik port hatası.** Dinamik basınçla sistematik olarak büyüyor (bu uçuşta +14 m'ye kadar).
   - Port hatası yalnızca ölçüm gürültüsü büyütülerek ele alındığında, filtre hatayı 121 Hz'de
     beyaz gürültü gibi ortalıyor ve hatanın tamamı h'ye sızıyor. Kesintide h hatası 12 m'ye,
     θ hatası 1.2°'ye çıkıyor.
   - c_p durum olarak eklenince bu etki kalkıyor ve kestirilen c_p tablodaki değeri izliyor.
2. **Gyro g-duyarlılığı.**
   - Rampadaki CBE, gyro çıkışını 1 g altında sıfırlıyor. Serbest uçuşta bu pay Gs·(f − f_rampa)
     olarak geri dönüyor; bu uçuşta y ekseninde ≈0.03°/s.
   - Süzülmede özgül kuvvet küçük olduğu için pitch zayıf gözleniyor ve bu bias yavaş öğreniliyor.
   - Kestiricinin süreç modeli bu adımı içerecek şekilde düzeltildi.
   - **Süzülmedeki ~0.3° pitch hatasının kaynağı bu.**

### Varyantlar (`faz3_ozet.txt` sonundaki tablo)

- **Baro'yu çıkarmak** veya **manyetometreyi çıkarmak** bu uçuşta pitch düzlemi büyüklüklerini neredeyse
  değiştirmiyor. Baro kesinti sırasında h'ye az katkı veriyor. Mag yalnızca yaw'ı tutuyor; yaw bu
  modelde kontrol girişlerini etkilemiyor.
- **Rampa açısını ölçmek** (eğim 0.1°, azimut 0.5°) kesintideki θ hatasını 0.39° → 0.05°'ye
  indiriyor. Süzülmede ise g-duyarlılık nedeniyle yine ~0.4–0.5° oluyor.
- Tek gerçekleşme; dağılımlar Faz 5'te (Monte Carlo).

## Faz 4 sonuçları (`results/faz4_ozet.txt`, `results/faz4_kapaliCevrim.png`)

### Modele ne eklendi (`gk_kontrolEkle.m`, yalnızca bellekte)

- `GK_INS`: `GKInsGnss` MATLAB System bloğu, 2 kHz, dört sensör bloğundan beslenir.
- Kontrolcünün 19 girişine birer Switch. Anahtar 0 ise SonModel'in orijinal bağlantısı aynen çalışır.
  Aerodinamik ve fizik tarafı her zaman gerçek değerde kalır.

  | Blok | Anahtarlanan girişler |
  |---|---|
  | Attitude Rate Control (100 Hz ZOH'lar üzerinden) | γ, θ, α, q; u_air, W_air (aktivasyon Va > 5) |
  | Path Guidance | h, γ |
  | Reference_Trajectory | itki (yanma sonu), x, h, γ |
  | Moment_Allocation_DI | Cm0, u_air, W_air, ρ |
  | DeltaCm_Curve_DI | α, MachLut (→ lut_valid → active_total) |
  | AND | valid_motion (→ active_total) |

- Kontrolcünün kendi hesapladığı ara büyüklükler (x/h/γ/valid_motion, α, MachLut, **Cm0**) için SonModel'deki
  bloklar `add_block` ile kopyalanıp kestirimle besleniyor. Kod, tablo ve parametreler birebir aynı.
  Cm0 = CN(α, M)·(cg − cp(α, M))/Lref; orijinalde gerçek α ve Mach'tan hesaplanıyordu.
- **Yanma sonu:** kestirici ivmeölçerden algılıyor. Kalkıştan ≥ 0.5 s sonra eksenel özgül kuvvet 10 ms
  boyunca < 0 (itki < sürükleme). Reference_Trajectory'ye "itki" yerine bu bayrak gidiyor.
  - Algılanan an 3.017 s; gerçek itki 3.060 s'de sıfırlanıyor (43 ms erken).
  - Yakalanan nokta 5 m geride, 3 m alçakta; uçuşa etkisi yok (koşu 3).

### Hücum açısı ivmeölçerden (önerilen yapı, ekip kararı "2. yol")

İlk kapalı çevrim denemesi (sıfır rüzgâr, aşağıda koşu 3) kontrolcünün Cm0 ileri beslemesi yüzünden
çalışmadı. Bu yüzden kestiriciye bir aerodinamik ölçüm ve iki rüzgâr durumu eklendi
(`GKInsGnss`, `gk_aeroTablo.m`):

- **Ölçüm:** raydan çıktıktan sonra, 100 Hz'de gövde-z özgül kuvveti (son 5 ivme örneğinin ortalaması).
  Beklenen değer:

  f_z = −q̄·S·(CN₀(α, M) + ΔCN_kanat(α, δ, M)) / m

  - CN₀: RASAero tablosu (`2-D Lookup Table1`)
  - ΔCN_kanat: KTS tablosu (`n-D Lookup Table1`). Kontrol aktifken toplam CN'nin 0.12'ye kadarı
    kanatlardan geliyor (≈1° α), bu yüzden kanat açısı modelde olmalı.
  - Hava hızı = v − rüzgâr. Ölçüm α'yı havaya göre veriyor ve rüzgârı gözlenebilir kılıyor.
  - Duyarlılık ≈1.4 m/s² / derece; ivmeölçer gürültüsü bunun yanında ≈0.01°.
- **Yeni durumlar:** yatay rüzgâr K/D, rastgele yürüyüş. Başlangıçta 0 ± 6 m/s, yani rüzgâr bilinmiyor.
  - Doğu bileşeni bu pitch-düzlemi modelinde gözlenemez (yan kuvvet yok), çıkışları etkilemez.
- **Girdiler:**
  - kütle: modelin kütle tablosu (`m_roket`)
  - kanat açısı: uçuş bilgisayarının servo komutu, SonModel'deki servo modelinin (Rate Limiter +
    Transfer Fcn) kopyasından geçirilerek. Servo konum ölçümü olmadığı varsayılıyor.
- Jacobian sayısal türevle alınıyor; NIS kapısı 5σ.

### Koşular

| Koşu | Kontrolcünün girişleri |
|---|---|
| 1 gerçek | Hepsi gerçek. Kestirici (önerilen) modelde açık çevrim çalışır |
| 2 kestirim | **Önerilen:** hepsi kestirimden; α ivmeölçerden, rüzgâr kestiriliyor |
| 3 sıfır rüzgâr | Hepsi kestirimden, aerodinamik ölçüm yok, rüzgâr sıfır (ilk Faz 4 denemesi) |
| 4 yalnız seyrüsefer | 3 ama α, u/W_air, ρ, Mach, Cm0 gerçek (tanı) |
| 5 Cm0 gerçek | 3 + yalnız Cm0 gerçek (tanı) |
| 6 yer rüzgârı | 3 + kestiriciye rampada ölçülen rüzgâr (tanı) |

| | Faz 0 | 1 | **2** | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|---|
| apogee [m] | 672.3 | 672.3 | **672.9** | 518.7 | 673.5 | 669.0 | 694.3 |
| yer temasında x [m] (hedef 3000) | 3008.4 | 3008.4 | **3006.6** | 3288.6 | 3007.2 | 2983.8 | 3008.8 |
| h − h_ref RMS / maks [m] | 15.6 / 22.7 | aynı | **13.9 / 20.7** | 118 / 287 | 14.3 / 21.5 | 8.5 / 17.3 | 26.3 / 39.5 |
| γ − γ_cmd RMS [deg] | 1.99 | aynı | **1.79** | 15.6 | 1.83 | 1.49 | 3.27 |
| kanat sapması maks [deg] | 4.5 | aynı | **4.5** | 15 (doyma) | 4.6 | 4.9 | 7.7 |
| Cm0 hatası RMS / maks | — | 0.001 / 0.007 | **0.001 / 0.007** | 0.15 / 0.29 | (gerçek) | (gerçek) | 0.04 / 0.06 |

Kestirim − gerçek, koşu 2, kontrol aktifken (RMS / maks). Gerçek değer, kontrolcünün gerçek modda
gördüğü havaya göre büyüklük:

| θ | q | γ | h | x | α | Va | Mach | ρ |
|---|---|---|---|---|---|---|---|---|
| 0.14° / 0.39° | 0.07 / 0.63 °/s | 0.04° / 0.14° | 0.49 / 1.92 m | 0.13 / 0.51 m | **0.007° / 0.037°** | 0.64 / 1.41 m/s | 0.002 / 0.004 | %0.11 / %0.18 |

- **Koşu 1:** uçuş Faz 0 ile birebir aynı (fark 0); entegrasyon doğru.
- **Koşu 2:** kontrolcü yalnız sensörler ve kestiriciyle uçuyor; sonuç Faz 0 ile aynı düzeyde.
  - Yer teması 3006.6 m (Faz 0: 3008.4 m).
  - h ve γ izleme hatası Faz 0'dan biraz küçük.
  - Kanat hareketi aynı.
  - Kontrolcünün Cm0'ı gerçekle çakışıyor.
- **Diğer kestirim sonuçları (koşu 2):**
  - Aerodinamik ölçüm θ'yı da iyileştiriyor: RMS 0.28° → 0.14°.
  - Kestirilen kuzey rüzgârı uçuş sonunda −5.88 ± 0.51 m/s (gerçek −6).
  - Hatalar ±3σ içinde.
  - 2216 aerodinamik ölçüm kabul, 0 ret; GNSS 182/0.
- **Koşu 3–6 (ilk denemenin tanısı):**
  - Seyrüsefer kestirimleri ve ivmeölçerle yanma sonu sorun değil (koşu 4).
  - Sıfır rüzgârdan gelen α hatası (en çok 1.5–1.8°) Attitude Rate Control'de ve DeltaCm eğrisinde de
    zarar vermiyor (koşu 5).
  - **Bozan tek şey Moment_Allocation_DI'nin Cm0 ileri beslemesi.** Cm0 α'ya çok duyarlı (≈0.2 / deg).
    1.5°'lik α hatası ≈0.3'lük Cm0 hatası demek; bu da kanat otoritesinin büyük kısmını tüketiyor ve kanat
    doyuyor (koşu 3).
  - Doğru yer rüzgârı verilince (koşu 6) uçuş hedefe iniyor, ama 0.06'lık Cm0 hatası bile h izlemeyi
    ~1.7 kat kötüleştiriyor.
- **Kontrolcü tasarımı için not:** kontrolcünün Cm0 ileri beslemesi α'ya çok duyarlı. Aerodinamik tablo
  hatası da aynı yoldan etki edecek (Faz 5).

`alpha KST` / `Va KST` satırları (özet dosyası) yer hızına göre (sıfır rüzgâr) değerle karşılaştırma.
Koşu 2'de kestirici artık rüzgârı kestirdiği için bu satırlar rüzgârın kendisini (≈6 m/s, ≈1°)
gösteriyor; kontrolcü açısından anlamlı olan `TOP` satırları.

## Faz 5 sonuçları (`results/faz5_ozet.txt`, `results/faz5_monteCarlo.png`, `results/faz5_tani.txt`)

### Kurulum (`gk_mcBelirsizlik.m`, yalnızca bellekte; `faz5_monteCarlo.m`)

Değişen yalnız "gerçek dünya" (SonModel'in blokları). Kontrolcü ve kestirici nominal değerleri kullanmaya
devam ediyor.

- **Rüzgâr:** `MATLAB Function11` irtifaya bağlı oldu: U(h) = U10·(max(h, 1 m)/10 m)^p, yön değişken.
  `[6 0 0 1]` SonModel'in sabit rüzgârının aynısı.
- **Tablolar:** CN0 tablosu × kCN, kanat ΔCN ve ΔCm tabloları × kFin, CP tablosu + dCP.
- **Kütle ve itki:** kuru kütle + dm, yakıt × kP, itki ve toplam itki × kT (yanma süresi aynı).
- **Servo:** zaman sabiti × kTau; `Transfer Fcn` çıkışına ofset (Bias bloğu).
- **Rampa açısı:** `eul_0`. Ray kısıtı gövde eksenini kullandığı için ray da aynı açıya döner.
- **Kestiricinin kütle girişi:** artık modelin gerçek kütlesi değil, nominal kütle tablosu.
- **Nominal kalanlar:** kontrolcü tarafındaki kopyalar (CN/CP tabloları, `dCm_curve`'ün kendi sabiti, servo
  kopyası).
- **Kontrolcünün Iyy girişi gerçek kaldı.** Bu modelde kuru kütle Iyy'yi zaten değiştirmiyor.

ÖRNEK aralıklar (ekip onayı 2026-12-07):

| Parametre | Dağılım |
|---|---|
| Rüzgâr (10 m'de) | hız U(0, 10) m/s, yön U(0, 360)°, p U(0, 0.2) |
| CN0 ve kanat ölçeği | 1σ %5, ±%10 kırpık |
| CP | 1σ 1 cm, ±2 cm |
| Kuru kütle | 1σ 0.1 kg, ±0.2 kg |
| Yakıt | 1σ %1, ±%2 |
| İtki | 1σ %1.5, ±%3 |
| Servo τ | ±%20, düzgün |
| Servo ofseti | ±0.5°, düzgün |
| Rampa açısı | ±0.5°, düzgün |
| Sensör tohumları | her çekilişte yeni |

Her çekiliş iki kez uçuruldu: **k** (kontrolcü kestirimle) ve **g** (aynı dünyada kontrolcü gerçek
değerle). g koşularında kontrolcünün Cm0'ı bozuk tablolarla hesaplanmış gerçek değer. Yani g kontrolcüsü
tablo hatasını "biliyor"; g bir üst sınır, gerçekçi bir karşılaştırma değil.

**Koşu 0 (her şey nominal):** g uçuşu Faz 0 ile birebir aynı (fark 0), k uçuşu Faz 4 koşu 2'nin aynısı.
Nominal kütle tablosu ile modelin kütlesi arasındaki fark 4e-15 kg.

### Sonuçlar (20 çekiliş)

| | k (kestirimle) | g (gerçek değerle) |
|---|---|---|
| yer teması x − 3000 [m], ort / std | −85.5 / 211.6 | 9.7 / 5.1 |
| aralık [m] | −586 … +92 | −2 … +19 |
| \|x − 3000\| > 50 m | **7 / 20** | 0 / 20 |
| h − h_ref RMS [m], ort (maks) | 91 (231) | 27 (73) |
| kanat doymada [s], ort (maks) | 2.9 (14.3) | 0.01 (0.25) |
| α kestirim hatası RMS [deg], ort (maks) | 0.17 (0.58) | 0.10 (0.29) |
| Cm0 hatası RMS, ort (maks) | 0.028 (0.089) | 0.017 (0.044) |
| θ hatası ±3σ içinde | %68 ort. (en kötü %12) | %66 |

Bozulan çekilişler:

| Çekiliş | k: x − 3000 [m] |
|---|---|
| 4 | −576 |
| 16 | −499 |
| 17 | −586 |
| 19 | −185 |
| 3 | −149 |
| 7 | +92 |
| 15 | +80 |

Bu koşularda α kestirim hatası birkaç saniyede −0.3…−0.65°'ye kayıp orada kalıyor. Cm0 hatası
0.05–0.1'e çıkıyor ve kanat uzun süre doyuyor.

Sağlam olanlar:

- Konum ve irtifa: h ve x hatası her koşuda ±3σ içinde.
- GNSS: ret neredeyse yok.
- Yanma sonu: her koşuda 43 ± 1 ms erken algılanıyor.
- Kestirimde bozulmayan 12 çekiliş g ile aynı düzeyde.

### Tanı (`faz5_tani.m`, bozulan 17, 4, 19 numaralı çekilişler)

| Varyant | 17 | 4 | 19 |
|---|---|---|---|
| k (MC tekrarı) | −586 | −576 | −185 |
| k, yalnız Cm0 gerçek | 2 | 6 | −522 |
| g, yalnız Cm0 kestirimden | −576 | −564 | +78 |
| k, kFin = 1 | **0** | −565 | **9** |
| k, servo nominal (τ, ofset) | **13** | **14** | −495 |
| k, CN0 ve CP nominal | −586 | **0** | +104 |
| **k, tablolar kestiriciye ve kontrolcüye doğru verilmiş** | **0.5** | **0.8** | **8.9** |

(yer teması x − 3000 [m])

**Sonuç:** sensörler ve kestirici sorun değil. Tablolar doğru bilindiğinde 3 çekiliş de hedefe 9 m içinde
iniyor. Bozan şey, aerodinamik ölçümün tablo ve servo hatasını α hatasına çevirmesi:

1. Kestirici, ölçülen normal kuvvetle nominal tablonun beklediği kuvvet arasındaki farkı α'ya ve rüzgâra
   yüklüyor. Kaynak kanat etkinliği, servo ofseti/τ, CN0 ölçeği veya CP olabilir; tek bir parametre
   değil, hangisi büyükse o bozuyor.
2. Cm0 α'ya ≈0.2/deg duyarlı. 0.3–0.6°'lik α hatası 0.06–0.1'lik Cm0 hatası yapıyor.
3. Kontrolcü kanadı daha çok açıyor. Daha büyük kanat açısında kanat tablosu hatası daha çok kuvvet
   hatası demek, bu da α hatasını büyütüyor. Döngü kanat doyana kadar sürüyor.

Ayrıca θ hatası, aerodinamik ölçüm θ'yı da düzelttiği için aynı yoldan bozuluyor. ±3σ dışına çıkması,
kestiricinin bu model hatasını gürültü bütçesinde taşımadığını gösteriyor.

### Sıradaki (öneri, karar bekliyor)

- **Kestirici:**
  - Aerodinamik ölçüm gürültü bütçesine tablo belirsizliğini ekle (CN için %5–10, kanat kuvveti için
    |ΔCN|'ye orantılı terim, servo ofseti).
  - Rüzgâr rastgele yürüyüşünü yavaşlat.
  - Ya da kanat kuvveti büyükken ölçümü kullanma.
- **Kontrolcü tarafı:** Cm0 ileri beslemesini sınırla veya filtrele. Ya da hata tablo kaynaklı
  olduğu için ileri beslemeyi integral etkisiyle destekle.
- **Donanım:** servo konum geri beslemesi varsa kanat açısı ölçümle verilsin. Servo ofseti ve τ hatası
  bu çekilişlerin yarısında tek başına belirleyici.

## PI modeline taşıma (2026-12-08, `results/faz5_P_PI_karsilastirma.txt`)

**Yeni modelde ne değişti:** blok blok karşılaştırmaya göre yalnız `Attitude Rate Control` içindeki iki
denetleyici.

- **Uçuş yolu:** PI (`Ki_gamma`), clamping anti-windup ve dış çıkış sınırı alphabase +7° / −5°.
- **Tutum:** PI (`Ki_theta`).
- İkisi de kontrol aktif değilken sıfırlanıyor.

Değişmeyenler: MATLAB Function kodları, 6DOF, tablolar, servo ve çözücü ayarları. Entegrasyon betiklerinin
bağlandığı bütün bloklar yerinde. Model açılırken "Cannot initialize workspace" uyarısı çıkıyor; model
çalışma alanı boş, sonucu etkilemiyor.

**Taşıma:** `sensor_entegrasyon` hiç değişmeden kopyalandı. Faz 0–5 sırayla yeniden koşuldu, toplam
~28 dk. SonModel deposundaki 261 dosya koşulardan sonra değişmemiş (hash ile doğrulandı).

**Nominal uçuş:**

| | P | PI |
|---|---|---|
| yer teması x − 3000, gerçek değerle [m] | +8.4 | **−0.4** |
| h − h_ref RMS, gerçek değerle [m] | 15.6 | **3.3** |
| yer teması x − 3000, kestirimle [m] | +6.6 | **−0.8** |
| h − h_ref RMS, kestirimle [m] | 13.9 | **3.1** |
| kanat maks [deg] | 4.5 | 7.2 |
| apogee [m] | 672.3 | 657.9 |

**Monte Carlo** (aynı 20 dünya; k: kestirimle, g: gerçek değerle):

| | P k | PI k | P g | PI g |
|---|---|---|---|---|
| \|x − 3000\| medyan [m] | 14.6 | 39.0 | 9.2 | **5.9** |
| \|x − 3000\| > 20 m | 7 | 12 | 0 | 3 |
| \|x − 3000\| > 50 m | 7 | 6 | 0 | 0 |
| \|x − 3000\| > 150 m | 4 | 5 | 0 | 0 |
| h − h_ref RMS medyan [m] | 52.7 | 34.8 | 22.5 | **7.9** |
| kanat 1 s'den uzun doymada (koşu) | 8 | 14 | 0 | 9 |

- **PI, ölçüm doğruyken izlemeyi belirgin iyileştiriyor.** h − h_ref medyanı 22.5 → 7.9 m, iniş medyanı
  9.2 → 5.9 m.
- **Belirsizlik altında kanadı daha çok kullanıyor.** Gerçek değerle uçarken bile 20 dünyanın 9'unda kanat
  1 s'den uzun doyuyor (P'de 0). En kötü iniş hatası 19 → 40 m. Kazançlar nominal modele göre
  optimize edilmiş; kontrolcü tasarımı için not.
- **Kestirimle bozulan dünyalar PI ile düzelmiyor.** 4, 16, 17, 19 ve 3 numaralı çekilişler P'deki kadar
  kötü. Orta düzeyde sapan koşular arttı: 12 koşu 20 m'den fazla sapıyor.
  - Muhtemel neden: kanat daha çok açıldıkça kanat tablosu hatasından gelen kuvvet hatası büyüyor ve
    kestiricinin α hatası artıyor. Bu Faz 5 tanısındaki mekanizmayla aynı.
- **Sonuç:** sorun kestiricinin aerodinamik ölçümünde. Kontrolcü değişikliği bunu çözmüyor. Sıradaki adım
  kestiriciyi tablo ve servo hatasına dayanıklı hale getirmek (README Faz 5, "Sıradaki").

## Adım 3: kestiricinin tablo ve servo hatasına dayanıklılığı (2026-12-08, `results/adim3_karsilastirma.txt`, `results/faz5_adim3_ozet.txt`)

**Sorunun boyutu:** gövde CNα = 0.123/deg, kanat CNδ = 0.028/deg. 15° kanat açısı ≈ 0.42 CN, yani
**≈ 3.4° hücum açısı eşdeğeri** kuvvet. Kanat tablosundaki %5 hata, kanat doymadayken tek başına ≈ 0.17°
α hatası demek; ±0.5° servo ofseti ≈ 0.11°. Eski kestirici bu belirsizliği bilmiyordu.

**Yapılan (`GKInsGnss.m`, `gk_kestiriciCfg.m`):** ölçüm modeli

f_z = −q̄·S·[(1 + eCN)·CN0(α, M) + (1 + eFin)·ΔCN(α, δ + d0, M)] / m

Üç yeni durum eklendi (25 durum):

- eCN: CN0 tablosu ölçek hatası, Gauss-Markov, 1σ %5, 60 s.
- eFin: kanat ΔCN ölçek hatası, Gauss-Markov, 1σ %5, 60 s.
- d0: servo ofseti, sabit, 1σ 0.3°.

Servo zaman sabiti belirsizliği (±%20) ölçüm gürültüsüne kanat açısı hızıyla orantılı bir terim olarak
eklendi. `aeroParState = false` eski davranışı birebir verir. `nav` 1x26 (sona eCN eFin d0), `sig` 1x15.

**Seçim: çevrimdışı karşılaştırma.**

- **Kurulum:** 21 dünyanın (koşu 0 + 20 çekiliş) kestirici girişleri, kontrolcü gerçek değerle uçarken
  2 kHz kaydedildi. Her varyant aynı girişlerle tekrar oynatıldı. Tekrar oynatma çevrimiçi kestiriciyle
  1e-12° içinde aynı.
- **Ölçülen:** kontrol aktifken α hatası.

| Varyant | α RMS ort. [deg] | en kötü koşu RMS | bozulan 7 dünya RMS | θ ±3σ içinde (ort / en kötü) |
|---|---|---|---|---|
| eski kestirici | 0.117 | 0.40 | 0.196 | %62 / %16 |
| tablo/servo belirsizliği yalnız ölçüm gürültüsünde | 0.123 | 0.43 | 0.209 | %65 / %18 |
| + yavaş rüzgâr (0.1 m/s/√s) | 0.104 | 0.32 | 0.166 | %53 / %12 |
| kanat kapısı (\|ΔCN\| > 0.1 ise ölçüm yok) | 0.139 | 0.53 | 0.239 | %79 / %26 |
| durumlar, 20 s korelasyon | 0.069 | 0.24 | 0.107 | %98 / %86 |
| **durumlar, 60 s korelasyon (seçilen)** | **0.058** | **0.17** | **0.086** | **%98 / %86** |

- **Gürültüyü büyütmek işe yaramıyor.** Hata beyaz gürültü değil, saniyelerce süren bir sapma. Gürültü
  yalnız yakınsamayı yavaşlatıyor.
- **Yavaş rüzgâr θ tutarlılığını bozuyor.** Üstel profilde rüzgâr irtifayla hızlı değişiyor.
- **Kanat kapısı kötüleştiriyor.** Ölçümün en bilgilendirici kısmını atıyor.
- **Durum olarak kestirmek sapmayı yarıya indiriyor** ve kovaryansı tutarlı yapıyor. eCN ve eFin
  çoğu dünyada gerçek değere 0.01–0.03 içinde yakınsıyor; d0 zayıf gözlenebilir (önselden ancak biraz
  iyileşiyor).
- **Etkisi ihmal edilebilir olanlar:** servo τ terimi ve genel model payını (%3 → %2) değiştirmek.

**Kapalı çevrim (aynı 20 dünya, PI modeli, kontrolcü kestirimle):**

| | eski kestirici | adım 3 | gerçek değerle (g) |
|---|---|---|---|
| \|x − 3000\| medyan [m] | 39.0 | **12.8** | 5.9 |
| \|x − 3000\| maks [m] | 587 | **84** | 40 |
| \|x − 3000\| > 20 m | 12 | 7 | 3 |
| \|x − 3000\| > 50 m | 6 | **2** | 0 |
| \|x − 3000\| > 150 m | 5 | **0** | 0 |
| h − h_ref RMS medyan [m] | 34.8 | **12.7** | 7.9 |
| kanat 1 s'den uzun doymada (koşu) | 14 | 11 | 9 |
| α kestirim hatası RMS ort. [deg] | 0.187 | **0.058** | – |
| Cm0 hatası RMS ort. | 0.030 | 0.021 | – |
| θ ±3σ içinde ort. | – | %98 | – |

- **Çöken dünyaların hepsi düzeldi.** Çekiliş 4, 16, 17, 19 ve 3: −576, −495, −587, −174, −202 m →
  +9, −9, −34, −2, −31 m.
- **Nominal uçuş:** x − 3000 = +1.8 m (önce −0.8), h − h_ref RMS 4.2 m (önce 3.1).
- **Hâlâ 50 m'yi aşan iki dünya: 9 (+84 m) ve 11 (−76 m).** İkisinde de α kestirimi iyi (RMS 0.06° ve
  0.04°). 11 eski kestiricide −8 m idi. PI kontrolcü kanadı doyurduğu için sonuç küçük farklara çok
  duyarlı.
- **Kalan farkın kaynağı kontrolcünün kendi Cm0 hesabı.** Kontrolcü Cm0'ı nominal CN/CP
  tablolarıyla hesaplıyor. α doğru kestirilse bile gerçek tablo %5–10 farklıysa Cm0 yanlış. Kestirimle
  Cm0 hatası RMS 0.021 ve en büyüğü 11. dünyada (0.040). g koşularında kontrolcü bozuk tabloyu
  "biliyor"; aradaki fark bu.

**Sınırlar:**

- Kestiricinin belirsizlik sigmaları Monte Carlo'nun ÖRNEK aralıklarıyla aynı. Analiz ekibinin tabloları
  gelince onların belirsizlik bantlarından alınmalı.
- Monte Carlo'da tablo hatası saf ölçek (bütün tablo × k). Bu, kestiricinin modeliyle birebir aynı
  biçim, dolayısıyla sonuç iyimser. Gerçek tablo hatası Mach'a, α'ya ve δ'ya göre şekil değiştirebilir.
  Gauss-Markov modeli bunu kısmen karşılar. Bir sonraki Monte Carlo'da şekil hatası (ör. Mach'a bağlı
  ölçek) da denenmeli.

### Şekil hatalı tablolarla Monte Carlo (`results/adim3_sekil_karsilastirma.txt`)

**Amaç:** adım 3 sonucunun iyimser olup olmadığını görmek. Saf ölçek hatası kestiricinin modeliyle aynı
biçimde olduğu için sonucu kolaylaştırıyor olabilirdi.

**Kurulum:**

- Aynı 20 dünya. Tablolara ek olarak şekil hatası eklendi (`gk_mcAlan.m`).
- Şekil katsayıları ayrı tohumdan (2000+i) çekildi. Her terim ÖRNEK olarak 1σ %3, ±%6 kırpık:
  - CN0: Mach eğimi, α'ya göre doğrusalsızlık.
  - Kanat ΔCN ve ΔCm: Mach eğimi, |δ| ile etkinlik değişimi, + / − kanat asimetrisi, α·δ etkileşimi.
- Kanat çarpanı tablo üzerinde 0.81–1.23 arasında değişiyor (saf ölçekte 0.90–1.10 sabit).
- Koşu 0 gerçek değer uçuşu Faz 0 ile birebir aynı (saf ölçekte değişiklik etkisiz).

| | saf ölçek, adım 3 | şekil, eski kestirici | şekil, adım 3 | şekil, gerçek değerle |
|---|---|---|---|---|
| \|x − 3000\| medyan [m] | 12.8 | 27.3 | **16.4** | 6.9 |
| \|x − 3000\| > 20 m | 7 | 11 | 8 | 5 |
| \|x − 3000\| > 50 m | 2 | 6 | 5 | 1 |
| \|x − 3000\| > 150 m | 0 | 3 | **1** | 0 |
| \|x − 3000\| maks [m] | 84 | 538 | 637 | 56 |
| h − h_ref RMS medyan [m] | 12.7 | 60.5 | **16.9** | 8.6 |
| α kestirim hatası RMS ort. [deg] | 0.058 | 0.177 | **0.071** | – |
| θ ±3σ içinde (ort / en kötü) | %98 / %85 | – | %96 / %60 | – |

**Kestirici şekil hatasında da sağlam.** α hatası 0.058° → 0.071° (eski kestiricide 0.177°). θ hatası
16 dünyada hep ±3σ içinde. Üçünde %81–89, çekiliş 15'te %60 (kanat çarpanı 1.23'e kadar, asimetri +%5.5):
şekil hatası, ölçek durumunun karşılayamadığı bir kalıntı bırakıyor.
Saf ölçek sonucu biraz iyimserdi ama sonuç değişmiyor.

**Kalan iniş hataları kontrolcünün Cm0'ından geliyor.**

- **Örnek, çekiliş 9 (−637 m; eski kestiricide +97 m):** α kestirim hatası yalnız ≈ −0.04°. Kontrolcünün
  Cm0'ı nominal tablolardan hesaplandığı için kalıcı olarak +0.05 hatalı (gerçek CN0 %5.4 düşük + şekil
  hatası). Kanat 5. saniyede −15°'de doyuyor ve çıkamıyor. Eski kestiricinin +0.03°'lik α hatası bu Cm0
  hatasını tesadüfen kısmen dengelemiş.
- **Çekiliş 6 (−111 m):** aynı mekanizma.
- Kestirici α'yı ne kadar doğru verirse, kontrolcünün tablo hatası o kadar açık kalıyor.

**Sıradaki seçenekler (karar bekliyor):**

1. **Kestirilen eCN ve eFin'i kontrolcünün Cm0 ve ΔCm hesabına vermek.** Şekil testi bunun gerekli
   olduğunu gösteriyor: kalan büyük hataların kaynağı bu. CN × (1 + eCN) ve
   ΔCm × (1 + eFin). Bu kontrolcü girişlerinin anlamını değiştirir; kontrolcü tasarımıyla birlikte değerlendirilmeli. CP
   hatası mevcut ivme ölçümüyle bulunamıyor, düzeltilmeden kalır.
2. ~~Tablo hatası Monte Carlo'sunu şekil hatasıyla tekrarlamak~~ (yapıldı, yukarıda).
3. **PI kazançlarını belirsizlik altında gözden geçirmek** (kontrolcü tasarımı): kanat doyması hâlâ 20 dünyanın
   11'inde.

## Bilinmeyen / ÖRNEK kabul edilenler (tüm fazlar)

- IMU ve anten yerleşimi (kol kuvvetleri 0)
- Manyetometre sert/yumuşak demir değerleri
- Baro port Cp(M) tablosu
- Bölme sıcaklık ofseti
- Atış alanı enlem/boylamı
- Yapısal titreşim yok
- Rampa bekleme verisi: SonModel t=0'da ateşlemeyle başlıyor. Rampa hizalaması aynı sensör
  modelleriyle ayrıca 60 s taklit ediliyor (`gk_padHizalama.m`)
- Manyetometre yer kalibrasyonu kusursuz varsayıldı (sert/yumuşak demir değerleri biliniyor);
  kalan kazanç ve yerleşim hatası modelde var
- Yanma sonu algılaması: Faz 4'te kestirim modunda ivmeölçerden yapılıyor (eşik 0, 10 ms, ≥ 0.5 s);
  gerçek motorun söndürme (tail-off) profili farklıysa eşik yeniden seçilmeli
- Kestirici kütle/atalet/cg tablolarını modelden alıyor (ekip kararı)
- Faz 4: aerodinamik ölçüm modeli kontrolcü ve 6DOF ile aynı RASAero/KTS tablolarını kullanıyor (kusursuz tablo); servo modeli de birebir aynı. Faz 5 bu varsayımı kaldırdı ve kestirimin buna duyarlı olduğunu gösterdi
- Faz 5 belirsizlik aralıkları ÖRNEK; gerçek tablo/servo/motor toleransları bilinmiyor
- Faz 3 çevrimdışı sonuçları ilk (sıfır rüzgâr) kestiriciye ait; `faz3_kestirici.m` o ayarla çalışmaya devam ediyor
