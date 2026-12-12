function cfg = rocketSensorConfig()
%ROCKETSENSORCONFIG Tüm sensör, montaj ve senaryo parametreleri (tek kaynak).
%
%   cfg = rocketSensorConfig();
%
%   cfg.imu / cfg.baro / cfg.mag / cfg.gps / cfg.gnss alan adları ilgili System object
%   özellik adlarıyla birebir aynıdır. Böylece:
%     - MATLAB'da:   args = namedargs2cell(cfg.imu); imu = ADIS16470(args{:});
%     - Simulink'te: blok parametreleri 'cfg.imu.DecRate' gibi ifadelere bağlanır
%   Burada belirtilmeyen özellikler sınıflardaki datasheet varsayılanlarını kullanır.
%
%   "ÖRNEK" / "VARSAYIM" etiketli değerler datasheet'ten gelmez; kendi
%   roketinizin ölçüm/tasarım verileriyle değiştirin.

cfg.baseRate = 2000;            % [Hz] simülasyon taban hızı = ADIS16470 iç işleme hızı

%% Atış alanı (ÖRNEK konum: Tuz Gölü civarı, yaklaşık) -> kendi alanınızı girin
cfg.site.lat    = 38.90;        % [deg]
cfg.site.lon    = 33.40;        % [deg]
cfg.site.hMsl   = 905;          % [m] rampa yüksekliği (MSL)
cfg.site.geoidN = 0;            % [m] geoid yüksekliği N = h_elipsoid - h_MSL (EGM96, bölgede ~35 m)
cfg.site.date   = [2026 10 13]; % manyetik alan modeli tarihi

%% ADIS16470 IMU (datasheet Rev. C)
imu.SampleRate  = cfg.baseRate;
imu.DecRate     = 1;            % DEC_RATE: 2000/(1+1) = 1000 Hz çıkış
imu.FiltCtrl    = 0;            % FILT_CTRL: Bartlett FIR kapalı
imu.OutputBits  = 32;           % 32: OUT+LOW tam çözünürlük | 16: burst read (yalnız OUT)
imu.PadBiasNull = true;         % rampada GLOB_CMD bit0 ile gyro bias sıfırlama (CBE, ~33 s)
imu.CbeTimeBase = 10;           % NULL_CNFG TBC -> tA = 64*2^10/2000 = 32.8 s
imu.LeverArm    = [0.35 0.02 -0.01];  % [m] ivmeölçer ref. noktası - CG, gövde FRD (ÖRNEK)
imu.MountingDCM = eye(3);       % C_sb gövde->sensör (IMU eksenleri gövdeyle hizalı varsayıldı)
imu.Seed        = 101;
cfg.imu = imu;

%% BMP581 barometre (datasheet BST-BMP581-DS004-13)
baro.SampleRate       = cfg.baseRate;
baro.PowerMode        = 'normal';
baro.OsrP             = 8;      % x8 -> 0.30 Pa RMS
baro.OsrT             = 1;
baro.Odr              = 120;    % [Hz] (OSR_P x8 / OSR_T x1 için maks 140 Hz, Tablo 7)
baro.IirCoeffP        = 0;      % IIR kapalı (filtrelemeyi uçuş bilgisayarı yapsın)
baro.IirCoeffT        = 0;
baro.VentTimeConstant = 0.05;   % [s] aviyonik bölme havalandırma gecikmesi (VARSAYIM)
baro.EnableMachError  = true;   % statik port basınç hatası (transonik) - aşağıdaki tablo ÖRNEK
baro.PortCpMach       = [0  0.5    0.8    0.9   0.95   1.0    1.05   1.1  1.2   1.5   2.0];
baro.PortCpValue      = [0 -0.005 -0.015 -0.03 -0.05  -0.07  -0.03   0.0  0.01  0.01  0.0];
baro.Seed             = 102;
cfg.baro = baro;

%% RM3100 manyetometre (PNI User Manual r06)
mag.SampleRate  = cfg.baseRate;
mag.CycleCount  = 200;          % CC=200: 75 LSB/µT, 15 nT gürültü, tek eksen maks 440 Hz
mag.Tmrc        = 148;          % 0x94 -> ~150 Hz istenir; CC=200'de ~147 Hz ile sınırlanır
mag.HardIron    = [4.0 -2.5 6.0];           % [µT] gövde ekseni, araç kaynaklı (ÖRNEK)
mag.SoftIron    = [1.04  0.03 -0.02; ...
                   0.03  0.97  0.01; ...
                  -0.02  0.01  1.02];       % (ÖRNEK)
mag.MountingDCM = eye(3);
mag.Seed        = 103;
cfg.mag = mag;

%% u-blox ZED-F9P-02B GNSS (datasheet UBX-21023276 R04)
gps.SampleRate      = cfg.baseRate;
gps.ReferenceLLA    = [cfg.site.lat cfg.site.lon cfg.site.hMsl + cfg.site.geoidN];
gps.Constellations  = 'GPS+GLO+GAL+BDS';
gps.NavRate         = 10;       % [Hz] dört takımyıldızla PVT için maksimum
gps.Mode            = 'PVT';    % 'PVT' | 'SBAS' | 'RTK'
gps.Latency         = 0.05;     % [s] çözüm gecikmesi (VARSAYIM; datasheet vermiyor)
gps.AntennaLeverArm = [0.80 0 -0.07];       % [m] anten - CG (ÖRNEK: burun konisi)
gps.Seed            = 104;
cfg.gps = gps;   % (eski seçim; demo_01-04 bunu kullanır. Uçuş bilgisayarı GNSS'i: cfg.gnss)

%% u-blox MAX-M10N-10B GNSS (datasheet UBXDOC-304424225-18248 R05) - seçilen alıcı
gnss.SampleRate      = cfg.baseRate;
gnss.ReferenceLLA    = [cfg.site.lat cfg.site.lon cfg.site.hMsl + cfg.site.geoidN];
gnss.Constellations  = 'GPS+GAL+BDS_B1I';  % varsayılan yapılandırma (Tablo 3)
gnss.NavRate         = 10;       % [Hz] bu takımyıldızlarla maksimum (GPS+GAL: 20 Hz)
gnss.Latency         = 0.05;     % [s] çözüm gecikmesi (VARSAYIM; datasheet vermiyor)
gnss.AntennaLeverArm = [0.80 0 -0.07];       % [m] anten - CG (ÖRNEK: burun konisi)
gnss.ReacqTime       = 2;        % [s] limit sonrası yeniden fix (VARSAYIM: sıcak başlangıç TTFF)
gnss.EpochDropProb   = 0;        % 0.02: maks. hızda %98 fix oranı alt sınırı (dipnot 6)
gnss.Seed            = 105;
cfg.gnss = gnss;

%% Uçuş senaryosu (rocketTrajectory) - ÖRNEK roket
tr.fs           = cfg.baseRate;
tr.tPad         = 2.0;          % [s] ateşleme öncesi rampada bekleme
tr.tMax         = 600;          % [s] güvenlik sınırı
tr.tAfterApogee = 30;           % [s] apojeden sonra simülasyon süresi
tr.rail.length  = 6;            % [m]
tr.rail.elev    = 85;           % [deg]
tr.rail.azim    = 0;            % [deg] kuzeyden saat yönünde
tr.mass.liftoff = 30;           % [kg]
tr.mass.prop    = 6.4;          % [kg]
tr.motor.Isp        = 200;      % [s]
tr.motor.burnTime   = 4.0;      % [s]
tr.motor.riseTime   = 0.08;     % [s]
tr.motor.tailTime   = 0.3;      % [s]
tr.motor.regressive = 0.25;     % yanma sonunda itki düşüşü (0..1)
tr.aero.diam    = 0.15;         % [m]
tr.aero.cdMach  = [0    0.6  0.8  0.9  1.0  1.1  1.2  1.5  2.0  3.0];
tr.aero.cdValue = [0.45 0.45 0.47 0.55 0.70 0.68 0.62 0.52 0.45 0.40];
tr.atmo.dT      = 10;           % [K] ISA'dan sapma (sıcak gün) -> baro ölçek hatası gösterimi
tr.atmo.p0      = 101325;       % [Pa] deniz seviyesi basıncı
tr.wind         = [0 0 0];      % [m/s] NED sabit rüzgar
tr.roll.ratePerSpeed = 2*pi*0.8/370;  % [rad/s per m/s] eğik kanatçık: ~0.8 tur/s @ 370 m/s
tr.osc.amp      = 2;            % [deg] ray çıkışı hücum açısı salınımı genliği
tr.osc.freq     = 3;            % [Hz]
tr.osc.tau      = 0.5;          % [s] sönüm
tr.osc.burnoutFactor = 0.5;     % yanma sonu salınımı (ray çıkışına göre oran)
tr.vib.rms      = 1.5;          % [g rms] yanma sırasında yapısal titreşim
tr.vib.band     = [30 800];     % [Hz]
tr.vib.axisWeights = [1 0.6 0.6];
tr.recovery.drogueDelay  = 1.0; % [s] apojeden sonra
tr.recovery.drogueCdA    = 0.6; % [m^2]
tr.recovery.openTime     = 0.5; % [s]
tr.recovery.mainAlt      = 500; % [m AGL]
tr.recovery.mainCdA      = 6;   % [m^2]
tr.recovery.mainOpenTime = 1.0; % [s]
tr.recovery.transTime    = 1.5; % [s] asılı duruşa geçiş
tr.recovery.hangPitch    = -70; % [deg]
tr.recovery.swingAmp     = 10;  % [deg]
tr.recovery.swingFreq    = 0.4; % [Hz]
tr.recovery.swingTau     = 8;   % [s]
tr.recovery.rollRate     = 60;  % [deg/s] paraşüt altında dönme
tr.bay.offset   = 8;            % [K] aviyonik bölme ortamdan sıcak (elektronik ısınması)
tr.bay.tau      = 600;          % [s] bölme ısıl zaman sabiti
tr.includeEarthRotation = true; % gyroya yer dönüş hızı, ivmeölçere Coriolis eklenir
tr.seed         = 5;            % titreşim tohumu
cfg.traj = tr;
end
