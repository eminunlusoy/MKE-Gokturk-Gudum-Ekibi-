function k = gk_kestiriciCfg(gkCfg, hiz, aero)
%GK_KESTIRICICFG GKInsGnss kestiricisinin parametreleri.
%
%   k = gk_kestiriciCfg(gkCfg)              % gkCfg = gk_sensorCfg()
%   k = gk_kestiriciCfg(gkCfg, hiz)         % hiz = gk_padHizalama(...) çıktısı (başlangıç yönelimi)
%   k = gk_kestiriciCfg(gkCfg, hiz, aero)   % aero = gk_aeroTablo(): ivmeölçerden hücum açısı
%                                           % ve rüzgâr kestirimi açılır (yoksa sıfır rüzgâr)
%
%   Kestiricinin bildiği her şey burada. Gerçek değerlerden (truth) hiçbir şey okunmaz;
%   yalnızca uçuştan önce bilinebilecek bilgiler kullanılır:
%     - rampa konumu (rampa NED orijininde) ve rampa hizalaması (gk_padHizalama)
%     - rampadaki hava sıcaklığı (yer meteoroloji ölçümü; burada modelin ISA değeri)
%     - manyetometre yer kalibrasyonu (sert/yumuşak demir) ve atış alanındaki yer manyetik alanı
%     - sensör datasheet gürültü/bias düzeyleri
%   Gerçek uçuşta farklı olabilecekler "VARSAYIM" ile işaretli.

d2r = pi/180;
g0 = 9.80665;

%% Dünya modeli (SonModel ile aynı: dönmeyen düz Dünya, NED)
k.g        = 9.81;                 % [m/s^2] SonModel'in 6DOF yerçekimi (Fg/m = 9.81, Faz 3'te doğrulandı)
k.g0       = g0;                   % [m/s^2] ISA ve g-birimleri için standart yerçekimi
k.padNed   = [0 0 0];              % [m] rampa konumu (model Xe(0))
k.zGround  = 0;                    % [m] h = zGround - p_D (model Flight_Signals ile aynı)
k.x0       = 0;                    % [m] x = p_N - x0
k.TpadK    = 288.15 - 0.0065*gkCfg.site.hMsl;   % [K] rampadaki hava sıcaklığı (yer ölçümü; burada ISA)
k.lapse    = 0.0065;               % [K/m] sıcaklık düşüş oranı (ISA)
k.Rair     = 287.05287;            % [J/kg/K]
k.kappa    = 1.4;

%% Başlangıç (rampa)
if nargin >= 2 && ~isempty(hiz)
    k.C0 = hiz.C_nb;               % gövde -> NED, rampa hizalamasından
    k.padAcc = hiz.fMean(:);       % [m/s^2] rampa ivme ortalaması (başlangıçta ölçüm olarak işlenir)
else
    th = 45*d2r;                   % kaba: rampa açısı
    k.C0 = [cos(th) 0 sin(th); 0 1 0; -sin(th) 0 cos(th)];
    k.padAcc = [];
end
k.padAccSig = 1.5e-3*g0;           % [m/s^2] rampa ortalamasının belirsizliği (1 g'de ölçek/eksen kayması)
k.P0att = [0.3 0.3 2.0]*d2r;       % [rad] N/E/D (eğim: 4 mg ivme biası ~0.23 deg; yön: mag kalıntısı)
k.P0vel = [0.02 0.02 0.02];        % [m/s] rampada durgun
k.P0pos = [0.05 0.05 0.05];        % [m] rampa konumu biliniyor
k.P0bg  = 0.02*d2r*[1 1 1];        % [rad/s] CBE sonrası kalan gyro biası
k.P0ba  = 4e-3*g0*[1 1 1];         % [m/s^2] ivme açılış biası (ADIS16470 1 sigma 4 mg)
k.P0bh  = 0.5;                     % [m] baro biası (rampa basıncı referans alındığı için küçük)

%% Süreç gürültüsü
k.gyroND = 0.010*d2r;              % [rad/s/sqrt(Hz)] (datasheet 0.008, pay bırakıldı)
k.accND  = 200e-6*g0;              % [m/s^2/sqrt(Hz)] (datasheet 100 ug/sqrt(Hz), pay bırakıldı)
k.gyroGs = 0.015*d2r;              % [rad/s/g] gyro g-duyarlılığı -> |f| ile büyüyen gyro belirsizliği
k.accSf  = 0.003;                  % [-] ivme ölçek+doğrusalsızlık payı -> |f| ile büyüyen ivme belirsizliği
k.errTau = 1.0;                    % [s] bu iki terimin korelasyon süresi (Q ölçeği)
k.bgRW   = (0.005*d2r)^2/20;       % [rad^2/s^3] gyro biası rastgele yürüyüşü (20 s'de 0.005 deg/s)
k.baRW   = (0.2e-3*g0)^2/20;       % [m^2/s^5] ivme biası rastgele yürüyüşü (20 s'de 0.2 mg)
k.bhRW   = 0.5;                    % [m^2/s] baro biası rastgele yürüyüşü (sıcaklık, port hatasının yavaş kısmı)

%% GNSS (MAX-M10N-10B)
sh = 1.5/1.1774;                   % CEP 1.5 m -> eksen sigması
k.bpSig  = [sh sh 2*sh];           % [m] korelasyonlu konum hatası (bias durumu), düşey x2 (VARSAYIM)
k.bpTau  = 100;                    % [s] korelasyon süresi (VARSAYIM, sensör modeliyle aynı)
k.P0bp   = k.bpSig;                % ilk GNSS epokunda (rampa) kestirilir
k.gnssPosSig = [0.3 0.3 0.5];      % [m] epoktan epoka (beyaz) konum gürültüsü + pay
k.gnssVelSig = [0.08 0.08 0.12];   % [m/s] hız gürültüsü + pay (datasheet 0.05 m/s)
k.gnssGate   = 30;                 % NIS kapısı (6 serbestlik, ~%99.99)
k.gnssMaxRej = 5;                  % art arda bu kadar ret -> kabul (sıfırlama)

%% Barometre (BMP581)
k.useBaro    = true;
k.baroSig    = 0.5;                % [m] gürültü + pay
k.baroPortState = true;            % statik port hatası p = p_gerçek + cp*qbar -> cp durum olarak kestirilir
k.P0cp       = 0.01;               % [-] port katsayısı başlangıç belirsizliği (port karakterize edilmedi)
k.cpRW       = 0.005^2;            % [1/s] cp rastgele yürüyüşü (Mach ile değişim; 1 s'de 0.005)
k.baroCpUnc  = 0.002;              % [-] cp durumunun karşılamadığı kalıntı: sigma_h += 0.002*qbar/(rho*g)
k.baroLag    = gkCfg.baro.VentTimeConstant;  % [s] bölme havalandırma gecikmesi (tasarımdan bilinir)
k.baroGate   = 5;                  % [sigma]

%% Manyetometre (RM3100) - yalnız yön (yaw) güncellemesi
k.useMag     = true;
k.magHard    = gkCfg.mag.HardIron(:);        % [uT] yer kalibrasyonu sonucu (burada model değeri)
k.magSoftInv = inv(gkCfg.mag.SoftIron);
k.Bned       = gkCfg.B_ned(:);               % [uT] atış alanında yer alanı (WMM)
k.magYawSig  = 2.0*d2r;            % [rad]
k.magRate    = 10;                 % [Hz]
k.magMaxPitch = 75*d2r;            % bu eğimin üstünde yaw güncellemesi yapılmaz
k.magNormTol = 0.3;                % |B| bu oranda sapınca ölçüm atılır

%% Kalkış algılama ve rampa
k.launchAcc  = 2*g0;               % [m/s^2] |f| eşiği
k.launchN    = 5;                  % art arda örnek
k.zuptTol    = 0.05*g0;            % ||f| - g| bu değerin altındaysa durgun (rampa ZUPT)
k.zuptEvery  = 10;                 % rampada her 10 IMU örneğinde bir ZUPT
k.zuptSig    = 0.01;               % [m/s], [m]

%% Yanma sonu algılama (SonModel Reference_Trajectory'nin gerçek itki girişi yerine)
k.burnAcc    = 0;                  % [m/s^2] eksenel özgül kuvvet bu değerin altında -> itki < sürükleme
k.burnN      = 10;                 % art arda IMU örneği (10 ms)
k.burnMinT   = 0.5;                % [s] kalkıştan sonra en erken (rampa/ateşleme geçişini dışlar)

%% Çıkışlar
k.imuDt      = 1e-3;               % [s] beklenen IMU aralığı (1 kHz)
k.qAvgN      = 10;                 % q çıkışı: son 10 gyro örneğinin ortalaması (100 Hz kontrol için)
k.alphaVmin  = 1.0;                % [m/s] bu hızın altında alpha = 0 (model ile aynı)
k.windNed    = [0 0 0];            % [m/s] rüzgârın başlangıç değeri (NED, esen yöne doğru). useAero
                                   % kapalıysa sabit kalır. Rampada ölçülen yer rüzgârı buraya
                                   % verilebilir; SonModel'in rüzgârı 6 m/s kuzeyden -> [-6 0 0]

%% Aerodinamik ölçüm: ivmeölçerden hücum açısı + yatay rüzgâr durumu (ekip kararı, 2. yol)
k.useAero    = nargin >= 3 && ~isempty(aero);
if k.useAero
    k.aero = aero;
else
    k.aero = struct();
end
k.P0wind     = [6 6];              % [m/s] başlangıç rüzgâr belirsizliği (rüzgâr bilinmiyor)
k.windRW     = 0.3^2;              % [m^2/s^3] rüzgâr rastgele yürüyüşü (1 s'de 0.3 m/s; irtifayla değişim payı)
k.aeroN      = 5;                  % ölçüm: son 5 ivme örneğinin ortalaması (5 ms)
k.aeroEvery  = 10;                 % her 10 IMU örneğinde bir (100 Hz)
k.aeroRailDist = 6.5;              % [m] raydan tam çıkış 5.9 m (RailConstraint) + pay
k.aeroQbarMin  = 2000;             % [Pa] bu dinamik basıncın altında ölçüm kullanılmaz
k.aeroAlphaMax = 10*pi/180;        % [rad] KTS tablo sınırı
k.aeroSig    = 0.02;               % [m/s^2] ivme gürültüsü (5 örnek ort.) + pay
k.aeroRel    = 0.03;               % [-] model/ölçek payı: sigma += %3 |f_z| (VARSAYIM; tablo kusursuz)
k.aeroCross  = 0.002;              % [-] eksenel ivmenin z'ye sızması (eksen kayması ~2 mrad)
k.aeroGate   = 5;                  % [sigma]
k.aeroEpsPhi = 1e-5;               % [rad] sayısal Jacobian adımları
k.aeroEpsV   = 0.01;               % [m/s]
k.aeroEpsD   = 1e-3;               % [rad] kanat açısı adımı (servo ofseti Jacobian'ı)

% Tablo ve servo belirsizliği (adım 3). Ölçüm modeli:
%   f_z = -qbar*S*((1 + eCN)*CN0(alpha, M) + (1 + eFin)*dCN(alpha, delta + d0, M))/m
% eCN, eFin, d0 kestiricinin bilmediği tablo/servo hataları. Sigmalar Faz 5 ÖRNEK aralıklarıyla
% aynı (VARSAYIM): analiz ekibinin tabloları gelince onların belirsizlik bantlarından alınmalı.
k.aeroParSig = [0.05 0.05 0.3*d2r];% [-, -, rad] eCN, eFin (1σ %5), d0 (±0.5 deg düzgün ~ 0.29 deg)
k.aeroParTau = [60 60];            % [s] eCN, eFin Gauss-Markov korelasyon süresi (tablo hatası Mach,
                                   % alpha, delta ile değişebilir; çevrimdışı denemede 20 s'den iyi)
k.aeroParState = true;             % true: eCN, eFin, d0 durum olarak kestirilir (adım 3 önerisi);
                                   % false: adım 3 öncesi davranış (Faz 4-5 sonuçları)
k.aeroParNoise = false;            % true: bu üç belirsizlik ölçüm gürültüsüne eklenir (durum yoksa;
                                   % denendi, sapmayı gidermiyor)
k.aeroTauRel = 0.2;                % [-] servo zaman sabiti belirsizliği: kanat açısı hatası
                                   % ~ tauRel*tau*|delta_dot| ölçüm gürültüsüne eklenir
k.aeroServoTau = 0;                % [s] servo modelinin zaman sabiti (aero.servoTau)
if k.useAero && isfield(aero, 'servoTau'), k.aeroServoTau = aero.servoTau; end
k.aeroFinMax = inf;                % [-] |dCN_kanat| bu değeri aşınca ölçüm kullanılmaz (kanat kapısı)
k.histLen   = 400;                % durum geçmişi uzunluğu (0.4 s, GNSS/baro gecikmesi için)
end
