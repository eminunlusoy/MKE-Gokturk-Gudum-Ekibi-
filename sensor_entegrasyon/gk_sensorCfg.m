function c = gk_sensorCfg()
%GK_SENSORCFG SonModel entegrasyonu için sensör parametreleri.
%
%   c = gk_sensorCfg()
%   Temel: RoketSensorModelleri/config/rocketSensorConfig.m (datasheet değerleri).
%   Burada yalnızca bu rokete/modele özgü farklar yazılır:
%     - Atış irtifası 970 m: modelin ISA bloğu rampada 90.2 kPa / 281.8 K veriyor
%       (OpenRocket .ork dosyasındaki atış irtifası). Enlem/boylam hâlâ ÖRNEK.
%     - IMU ve GNSS anten kol kuvveti: bu roketteki yerleşim henüz bilinmiyor -> 0.
%     - Rampada gyro bias sıfırlama (CBE) açık: model t=0'da rayda durgun başlıyor;
%       sensör ilk örneği rampa ölçümü olarak kullanır.
%     - Dünya dönüşü yok: SonModel'in 6DOF'u dönmeyen düz Dünya kullanıyor; sensörler
%       aynı dünyayı ölçer (gyroya yer dönüş hızı, ivmeölçere Coriolis eklenmez).
%     - Yapısal titreşim yok (bu roket için veri yok).
%     - Manyetometre sert/yumuşak demiri ham haliyle (ÖRNEK değerler) duruyor;
%       kalibrasyon kestiricinin işi.

c = rocketSensorConfig();

c.site.hMsl = 970;                          % [m] atış irtifası (.ork; model ISA ile tutarlı)
refLLA = [c.site.lat c.site.lon c.site.hMsl + c.site.geoidN];

c.imu.LeverArm    = [0 0 0];                % [m] IMU - CG (BİLİNMİYOR)
c.imu.PadBiasNull = true;

c.gnss.ReferenceLLA    = refLLA;
c.gnss.AntennaLeverArm = [0 0 0];           % [m] anten - CG (BİLİNMİYOR)
c.gps.ReferenceLLA     = refLLA;

c.B_ned      = rsm_earthField(c.site.lat, c.site.lon, c.site.hMsl, c.site.date);  % [µT], sabit
c.bayOffsetK = c.traj.bay.offset;           % [K] aviyonik bölme ortamdan sıcak (ÖRNEK)
% Sensör (bölme) sıcaklığı uçuş boyunca sabit: bölme ısıl zaman sabiti ~10 dk >> 23 s uçuş.
% Rampadaki hava sıcaklığı modelin ISA bloğuyla aynı formülden (970 m -> 281.85 K).
c.T_sensorC = (288.15 - 0.0065*c.site.hMsl) - 273.15 + c.bayOffsetK;   % [°C]
end
