# Sensör modelleri (RoketSensorModelleri, entegrasyon için kopya)

Bu klasör, sensör modelleri projesi RoketSensorModelleri'nin entegrasyonun ihtiyaç duyduğu
kısmının kopyasıdır (2026-12-12). `sensor_entegrasyon` klasörünün başka bir projeye ihtiyaç
duymadan çalışması için buraya alındı. Yola `gk_sensorYolu.m` ekler (`gk_ortam.m` ve
`faz3_kestirici.m` bunu çağırır).

| Klasör | İçerik |
|---|---|
| `sensors/` | Sensör modelleri (MATLAB System nesneleri): `ADIS16470` IMU, `BMP581` barometre, `RM3100` manyetometre, `MAXM10N` GNSS (MAX-M10N-10B, seçilen alıcı), `ZEDF9P` GNSS (önceki aday; kütüphanede bloğu var, entegrasyonda kullanılmıyor) |
| `simulink/RocketSensorLib.slx` | Sensör blokları kütüphanesi; `gk_sensorEkle.m` blokları buradan ekler |
| `config/rocketSensorConfig.m` | Datasheet tabanlı sensör parametreleri; rokete özgü değerler `gk_sensorCfg.m` içinde bunun üstüne yazılır |
| `utils/rsm_*.m` | Çerçeve dönüşümleri, ISA atmosferi, yer manyetik alanı vb. yardımcı fonksiyonlar |
| `rsm_setup.m` | Yukarıdaki dört klasörü yola ekler (kısaltılmış sürüm). Kütüphane yüklenirken PreLoadFcn'i bunu çağırır |

Projenin geri kalanı (demo betikleri, yörünge üreteci, doğrulama ve gözlenebilirlik
analizleri) buraya alınmadı. Kod yorumlarında geçen `demo_*` ve `runSensorSuite` adları bu
dosyalara aittir; entegrasyon onlara ihtiyaç duymaz.

Sensör modelleri ana projede güncellenirse bu kopya da güncellenmeli; iki yerde ayrı ayrı
değişiklik yapılmamalı.
