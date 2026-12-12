%FAZ2_SENSORLER Dört sensörü SonModel'e bağlar (kontrolcü hâlâ gerçek değerle çalışır).
%
%   6DOF çıkışları -> GK_TruthAdapter -> ADIS16470, BMP581, RM3100, MAX-M10N-10B.
%   Sensörler bu fazda yalnızca dinler; uçuş Faz 0 ile birebir aynı olmalı (kontrol edilir).
%   Parametreler: gk_sensorCfg.m. Adım 0.5 ms (sensör taban hızı 2 kHz).
%
%   Çıktılar (results/):
%     faz2_ozet.txt, faz2_sensorler.png
%     faz2_sensorler.mat - sensör örnekleri (kendi hızlarında) + IMU anlarında gerçek değerler
%                          (Faz 3 kestirici geliştirmesi için)

E = gk_ortam();
mdl = E.mdl;
gkCfg = gk_sensorCfg();
assignin('base', 'gkCfg', gkCfg);
load_system(fullfile(E.modelDir, [mdl '.slx']));
kapat = onCleanup(@() close_system(mdl, 0));
names = gk_logla(mdl);
info = gk_sensorEkle(mdl, 'gkCfg');
set_param(mdl, 'FixedStep', '0.0005');
t0 = tic;
out = sim(mdl);
sure = toc(t0);

%% Okuma
R = gk_logOku(out, names, 0.005);                 % model sinyalleri (Faz 0 ızgarası)
T = struct();
for i = 1:numel(info.truthNames)
    [tt, T.(erase(info.truthNames{i}, 'gkt_'))] = okuTs(out, info.truthNames{i});
end
T.t = tt;
Sx = struct();
for i = 1:numel(info.sensorLogs)
    [ts, x] = okuTs(out, info.sensorLogs{i});
    Sx.(erase(info.sensorLogs{i}, 'gks_')) = x;
end
Sx.t = ts;
tNear = @(tq) interp1(T.t, (1:numel(T.t)).', tq, 'nearest', 'extrap');

%% 1) Uçuş değişmedi mi? (Faz 0 ile)
F0 = load(fullfile(E.resDir, 'faz0_referans.mat'), 'ref');
n = min(numel(R.t), numel(F0.ref.t));
dH  = max(abs(R.h(1:n) - F0.ref.h(1:n)));
dTh = max(abs(R.Theta(1:n) - F0.ref.Theta(1:n)))*180/pi;
dDf = max(abs(R.Deflection_actual(1:n) - F0.ref.Deflection_actual(1:n)));

%% 2) IMU (1 kHz geçerli örnekler)
vI = Sx.imu_valid > 0.5;
tI = Sx.t(vI);
kI = tNear(tI);
eG = (Sx.imu_gyro(vI,:) - T.w_ib_b(kI,:))*180/pi;        % [deg/s]
eA = (Sx.imu_accel(vI,:) - T.f_b(kI,:))/9.80665*1e3;     % [mg]
coast = tI > 3.5;
boost = tI > 0.1 & tI < 2.9;
gyroMax = max(abs(Sx.imu_gyro(vI,:)), [], 'all')*180/pi;
accMax  = max(abs(Sx.imu_accel(vI,:)), [], 'all')/9.80665;

%% 3) Barometre
vB = Sx.baro_valid > 0.5;
tB = Sx.t(vB);
kB = tNear(tB);
eP = Sx.baro_press(vB) - T.p_static(kB);                % [Pa]
rhoB = interp1(R.t, R.rho, tB, 'linear', 'extrap');
VaB = interp1(R.t, R.V_air_mag, tB, 'linear', 'extrap');
eHb = -eP./(rhoB*9.81);                                 % eşdeğer irtifa hatası [m]
cpB = interp1(gkCfg.baro.PortCpMach, gkCfg.baro.PortCpValue, T.mach(kB), 'linear', 'extrap');
eHport = -(cpB.*0.5.*rhoB.*VaB.^2)./(rhoB*9.81);        % statik port Cp(M) payı [m]

%% 4) Manyetometre
vM = Sx.mag_valid > 0.5;
tM = Sx.t(vM);
kM = tNear(tM);
Bb = rsm_nav2body(T.q_nb(kM,:), repmat(gkCfg.B_ned, numel(kM), 1));
Bm = Sx.mag_B(vM,:);
Bcal = (Bm - gkCfg.mag.HardIron)/gkCfg.mag.SoftIron.';  % bilinen demir etkileri çıkarılmış
angRaw = acosd(min(1, sum(Bm.*Bb, 2)./(vecnorm(Bm, 2, 2).*vecnorm(Bb, 2, 2))));
angCal = acosd(min(1, sum(Bcal.*Bb, 2)./(vecnorm(Bcal, 2, 2).*vecnorm(Bb, 2, 2))));

%% 5) GNSS
vN = Sx.gnss_valid > 0.5;
tN = Sx.t(vN);
fxN = Sx.gnss_fixOk(vN) > 0.5;
teN = Sx.gnss_tEpoch(vN);
kN = tNear(teN);
ePn = Sx.gnss_posNed(vN,:) - T.pos_ned(kN,:);
eVn = Sx.gnss_velNed(vN,:) - T.vel_ned(kN,:);
iL = find(~fxN, 1, 'first');
iR = find(fxN & (1:numel(fxN)).' > iL, 1, 'first');
okN = fxN & teN > 0;

%% Özet
L = {};
L{end+1} = 'FAZ 2 - Sensörler SonModel''e bağlı (dinleme modu; kontrol gerçek değerle)';
L{end+1} = sprintf('Adım 0.5 ms, simülasyon süresi %.1f s (yorumlanan mod), uçuş %.2f s', sure, R.t(end));
L{end+1} = '';
L{end+1} = 'Uçuş değişmedi mi (Faz 0 ile maks. fark):';
L{end+1} = sprintf('  h %.3g m, theta %.3g deg, kanat sapması %.3g', dH, dTh, dDf);
L{end+1} = '';
L{end+1} = sprintf('ADIS16470 (%d örnek, %.0f Hz; CBE rampada açık):', nnz(vI), nnz(vI)/R.t(end));
L{end+1} = sprintf('  gyro hatası, süzülme ortalaması [deg/s] : [%.4f %.4f %.4f]  (1 sigma gürültü %.3f)', mean(eG(coast,:)), mean(std(eG(coast,:))));
L{end+1} = sprintf('  gyro hatası, yanma ortalaması   [deg/s] : [%.4f %.4f %.4f]  (g-duyarlılık dahil)', mean(eG(boost,:)));
L{end+1} = sprintf('  ivme hatası, süzülme ortalaması [mg]    : [%.2f %.2f %.2f]  (1 sigma gürültü %.2f)', mean(eA(coast,:)), mean(std(eA(coast,:))));
L{end+1} = sprintf('  ivme hatası, yanma ortalaması   [mg]    : [%.2f %.2f %.2f]  (ölçek/doğrusalsızlık dahil)', mean(eA(boost,:)));
L{end+1} = sprintf('  tepe ölçüm: |gyro| %.1f deg/s (doyma 2000), |ivme| %.2f g (doyma 40)', gyroMax, accMax);
L{end+1} = '';
L{end+1} = sprintf('BMP581 (%d örnek, %.0f Hz):', nnz(vB), nnz(vB)/R.t(end));
L{end+1} = sprintf('  basınç hatası RMS %.1f Pa, maks %.1f Pa  -> eşdeğer irtifa RMS %.1f m, maks %.1f m', rms(eP), max(abs(eP)), rms(eHb), max(abs(eHb)));
L{end+1} = sprintf('  bunun statik port Cp(M) payı (ÖRNEK tablo): maks %.1f m', max(abs(eHport)));
L{end+1} = '';
L{end+1} = sprintf('RM3100 (%d örnek, %.0f Hz):', nnz(vM), nnz(vM)/R.t(end));
L{end+1} = sprintf('  ham ölçüm ile gerçek alan arası açı     : RMS %.2f deg, maks %.2f deg (sert/yumuşak demir ÖRNEK)', rms(angRaw), max(angRaw));
L{end+1} = sprintf('  demir etkileri çıkarıldıktan sonra açı  : RMS %.2f deg, maks %.2f deg (gürültü, kazanç/yerleşim hatası)', rms(angCal), max(angCal));
L{end+1} = '';
L{end+1} = sprintf('MAX-M10N-10B (%d mesaj, %d fix''li):', numel(fxN), nnz(okN));
if ~isempty(iL) && ~isempty(iR)
    L{end+1} = sprintf('  fix kaybı epok %.2f s -> yeniden fix epok %.2f s (Faz 1 açık çevrim: 0.10 -> 4.90 s)', teN(iL), teN(iR));
end
L{end+1} = sprintf('  fix''li epoklarda yatay konum RMS %.2f m, düşey RMS %.2f m, hız RMS %.3f m/s', ...
    rms(hypot(ePn(okN,1), ePn(okN,2))), rms(ePn(okN,3)), rms(vecnorm(eVn(okN,:), 2, 2)));
fprintf('%s\n', strjoin(L, newline));
fid = fopen(fullfile(E.resDir, 'faz2_ozet.txt'), 'w', 'n', 'UTF-8');
fprintf(fid, '%s\n', strjoin(L, newline));
fclose(fid);

%% Şekil
f = figure('Visible', 'off', 'Position', [100 100 1250 900]);
tl = tiledlayout(f, 3, 2, 'TileSpacing', 'compact');
title(tl, 'Faz 2 - Sensör hataları (ölçüm - gerçek), SonModel uçuşu');
nexttile; plot(tI, eG); grid on; ylabel('[deg/s]'); title('ADIS16470 gyro hatası'); legend('x', 'y', 'z');
nexttile; plot(tI, eA); grid on; ylabel('[mg]'); title('ADIS16470 ivme hatası'); legend('x', 'y', 'z');
nexttile; plot(tB, eHb, tB, eHport); grid on; ylabel('[m]');
title('BMP581 eşdeğer irtifa hatası'); legend('toplam', 'statik port Cp(M) payı (ÖRNEK)', 'Location', 'best');
nexttile; plot(tM, angRaw, tM, angCal); grid on; ylabel('[deg]');
title('RM3100 alan yönü hatası'); legend('ham', 'demir etkileri çıkarılmış', 'Location', 'best');
nexttile; stairs(tN, double(fxN)); grid on; ylim([-0.1 1.1]); ylabel('fixOk'); title('MAX-M10N-10B fix durumu');
nexttile; plot(teN(okN), ePn(okN,:), '.'); grid on; ylabel('[m]');
title('MAX-M10N-10B konum hatası'); legend('K', 'D', 'A', 'Location', 'best');
for ax = findall(f, 'Type', 'axes')', xlabel(ax, 't [s]'); xlim(ax, [0 R.t(end)]); end
exportgraphics(f, fullfile(E.resDir, 'faz2_sensorler.png'), 'Resolution', 130);
close(f);

%% Kestirici geliştirmesi için veri
sens.imu  = struct('t', tI, 'gyro', Sx.imu_gyro(vI,:), 'accel', Sx.imu_accel(vI,:), ...
                   'dTheta', Sx.imu_dTheta(vI,:), 'dVel', Sx.imu_dVel(vI,:));
sens.baro = struct('t', tB, 'press', Sx.baro_press(vB), 'temp', Sx.baro_temp(vB), 'inRange', Sx.baro_inRange(vB));
sens.mag  = struct('t', tM, 'B', Bm);
sens.gnss = struct('t', tN, 'tEpoch', teN, 'posNed', Sx.gnss_posNed(vN,:), 'velNed', Sx.gnss_velNed(vN,:), ...
                   'fixOk', fxN, 'accEst', Sx.gnss_accEst(vN,:), 'lla', Sx.gnss_lla(vN,:));
truthImu = struct('t', tI, 'q_nb', T.q_nb(kI,:), 'pos_ned', T.pos_ned(kI,:), 'vel_ned', T.vel_ned(kI,:), ...
                  'f_b', T.f_b(kI,:), 'w_ib_b', T.w_ib_b(kI,:), 'p_static', T.p_static(kI), 'mach', T.mach(kI));
model = R;   % kontrolcü sinyalleri vb. (5 ms ızgarası)
cfgKullanilan = gkCfg;
save(fullfile(E.resDir, 'faz2_sensorler.mat'), 'sens', 'truthImu', 'model', 'cfgKullanilan');
fprintf('Kaydedildi: %s\n', E.resDir);
clear kapat

%% ------------------------------------------------------------------------
function [t, x] = okuTs(out, name)
% To Workspace (Timeseries) kaydını [t, N×k] olarak okur
ts = out.get(name);
t = ts.Time(:);
x = squeeze(ts.Data);
if isvector(x)
    x = x(:);
elseif size(x, 1) ~= numel(t)
    x = x.';
end
x = double(x);
end
