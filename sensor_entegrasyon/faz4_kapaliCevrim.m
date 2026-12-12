function faz4_kapaliCevrim()
%FAZ4_KAPALICEVRIM Kestirici SonModel içinde; kontrolcü kestirimle uçar.
%
%   Fonksiyon olarak yazıldı: ara değişkenler base workspace'e düşmez (model base
%   workspace'ten okuyor; yalnızca gkCfg, gkEst, gkKaynak oraya yazılır).
%
%   Sensörler (Faz 2) + GKInsGnss (Faz 3) modele eklenir, kontrolcünün 19 girişine
%   gerçek/kestirim anahtarı konur (gk_kontrolEkle.m). Koşular:
%     1 gerçek         : kontrolcü gerçek değerle (uçuş Faz 0 ile birebir aynı olmalı);
%                        kestirici (önerilen ayar) modelin içinde açık çevrimde çalışır
%     2 kestirim       : 19 girişin hepsi kestirimden; hücum açısı ivmeölçerden, rüzgâr
%                        durum olarak kestiriliyor (ÖNERİLEN, ekip kararı "2. yol")
%     3 sıfır rüzgâr   : 19 giriş kestirimden, aerodinamik ölçüm yok, rüzgâr sıfır (ilk Faz 4)
%   İlk Faz 4'teki tanı koşuları (sıfır rüzgârla):
%     4 yalnız seyrüs. : theta, q, gamma, h, x, yanma sonu, valid_motion kestirimden;
%                        hava verisi (alpha, u/W_air, rho, Mach, Cm0) gerçekten
%     5 Cm0 gerçek     : 3 ile aynı, yalnız Moment_Allocation'ın Cm0 girişi gerçek
%     6 yer rüzgârı    : 3 ile aynı, kestiriciye rampada ölçülen rüzgâr verilir
%                        (SonModel rüzgârı sabit 6 m/s kuzeyden -> windNed = [-6 0 0])
%   Yanma sonu: kestirim kullanan koşularda Reference_Trajectory gerçek itki yerine
%   kestiricinin ivmeölçer algılamasını kullanır.
%
%   Çıktılar (results/): faz4_ozet.txt, faz4_kapaliCevrim.png, faz4_kapaliCevrim.mat

E = gk_ortam();
mdl = E.mdl;
gkCfg = gk_sensorCfg();
assignin('base', 'gkCfg', gkCfg);
load_system(fullfile(E.modelDir, [mdl '.slx']));
kapat = onCleanup(@() close_system(mdl, 0));

%% Rampa hizalaması (60 s durgun bekleme taklidi) ve kestirici ayarı
dof = [mdl '/6DOF (Quaternion)'];
eul0 = evalin('base', get_param(dof, 'eul_0'));            % [roll pitch yaw] [rad]
q0 = angle2quat(eul0(3), eul0(2), eul0(1));                % NED -> gövde [w x y z]
if q0(1) < 0, q0 = -q0; end
hiz = gk_padHizalama(gkCfg, q0, 60, 9.81);
gkEst = gk_kestiriciCfg(gkCfg, hiz, gk_aeroTablo());          % önerilen: ivmeölçerden alpha
gkEst0 = gk_kestiriciCfg(gkCfg, hiz);                         % sıfır rüzgâr (ilk Faz 4)
assignin('base', 'gkEst', gkEst);
assignin('base', 'gkKaynak', 0);

%% Model (bellekte)
names = gk_logla(mdl);
gk_sensorEkle(mdl, 'gkCfg');
kinfo = gk_kontrolEkle(mdl, 'gkEst', 'gkKaynak');
set_param(mdl, 'FixedStep', '0.0005');

%% Koşular
nav = zeros(1, 19); nav([1 2 4 7 8 9 10 11 12 19]) = 1;    % sıra: gk_kontrolEkle spec
cm0g = ones(1, 19); cm0g(13) = 0;
gr = gkEst0; gr.windNed = [-6 0 0];
V = struct('ad', {'gerçek', 'kestirim', 'sıfır rüzgâr', 'yalnız seyrüs.', 'Cm0 gerçek', 'yer rüzgârı'}, ...
           'mod', {0, 1, 1, nav, cm0g, 1}, ...
           'est', {gkEst, gkEst, gkEst0, gkEst0, gkEst0, gr});
nV = numel(V);
R = cell(1, nV); K = cell(1, nV); sure = zeros(1, nV);
for k = 1:nV
    assignin('base', 'gkKaynak', V(k).mod);
    assignin('base', 'gkEst', V(k).est);
    t0 = tic;
    out = sim(mdl);
    sure(k) = toc(t0);
    R{k} = gk_logOku(out, names, 0.005);
    K{k} = okuKayit(out, kinfo.logs, R{k}.t);
    fprintf('koşu %d (%s): %.1f s, uçuş %.2f s\n', k, V(k).ad, sure(k), R{k}.t(end));
end
assignin('base', 'gkEst', gkEst);
F0 = load(fullfile(E.resDir, 'faz0_referans.mat'), 'ref');
ref = F0.ref;

%% 1) Gerçek modda uçuş Faz 0 ile aynı mı?
G = R{1};
n = min(numel(G.t), numel(ref.t));
fark0 = [max(abs(G.h(1:n) - ref.h(1:n))), max(abs(G.Theta(1:n) - ref.Theta(1:n)))*180/pi, ...
         max(abs(G.Deflection_actual(1:n) - ref.Deflection_actual(1:n)))];

%% 2) Kestirim hataları ve uçuş özetleri
H = cell(1, nV); U = cell(1, nV + 1);
U{1} = ucus(ref, []);
for k = 1:nV
    H{k} = hatalar(R{k}, K{k});
    U{k + 1} = ucus(R{k}, K{k});
end

%% Özet
L = {};
L{end+1} = 'FAZ 4 - Kestirici SonModel içinde, kontrolcü kestirimle (kapalı çevrim)';
L{end+1} = sprintf('Adım 0.5 ms, yorumlanan mod. Koşu süreleri [s]: %s (ilki derleme içerir)', mat2str(round(sure)));
L{end+1} = sprintf('Rampa hizalama hatası [roll pitch yaw]: [%.3f %.3f %.3f] deg', hiz.errDeg);
L{end+1} = '';
L{end+1} = 'Gerçek modda (anahtar 0) uçuş Faz 0 ile aynı mı (maks. fark):';
L{end+1} = sprintf('  h %.3g m, theta %.3g deg, kanat sapması %.3g', fark0);
L{end+1} = '';
L{end+1} = 'Koşular:';
L{end+1} = '  1 gerçek        : kontrolcü gerçek değerle; kestirici (önerilen) açık çevrimde';
L{end+1} = '  2 kestirim      : ÖNERİLEN - her şey kestirimden; alpha ivmeölçerden, rüzgâr durum olarak kestiriliyor';
L{end+1} = '  3 sıfır rüzgâr  : her şey kestirimden, aerodinamik ölçüm yok, rüzgâr sıfır (ilk Faz 4)';
L{end+1} = '  4 yalnız seyrüs.: 3 ama alpha,u/W_air,rho,Mach,Cm0 gerçek (tanı)';
L{end+1} = '  5 Cm0 gerçek    : 3 + kontrolcünün Cm0 girişi gerçek (tanı)';
L{end+1} = '  6 yer rüzgârı   : 3 + kestiriciye rampada ölçülen rüzgâr (6 m/s kuzeyden; modelde rüzgâr sabit) (tanı)';
L{end+1} = '';
hdr = sprintf('  %-36s %9s', '', 'Faz 0');
for k = 1:nV, hdr = [hdr sprintf(' %14s', sprintf('%d %s', k, V(k).ad))]; end %#ok<AGROW>
L{end+1} = hdr;
sat = {'yer teması [s]', 'tStop', '%.2f'; 'apogee [m]', 'apogee', '%.1f'; ...
       'yer temasında x [m] (hedef 3000)', 'xSon', '%.1f'; 'kontrol aktif başlangıç [s]', 'kBas', '%.3f'; ...
       'yanma sonu yakalandı [s]', 'tb', '%.3f'; '  o anda x [m]', 'xb', '%.1f'; ...
       '  o anda h [m]', 'hb', '%.1f'; '  o anda gamma [deg]', 'gb', '%.2f'; ...
       'h - h_ref RMS (aktif) [m]', 'ehRms', '%.2f'; 'h - h_ref maks (aktif) [m]', 'ehMax', '%.2f'; ...
       'gamma - gamma_cmd RMS (aktif) [deg]', 'egRms', '%.3f'; ...
       'kanat sapması maks |.| [rad]', 'dMax', '%.3f'; 'kanat sapma hızı RMS [rad/s]', 'dRateRms', '%.3f'};
for i = 1:size(sat, 1)
    s = sprintf(['  %-36s %9' sat{i,3}(2:end)], sat{i,1}, U{1}.(sat{i,2}));
    for k = 1:nV, s = [s sprintf([' %14' sat{i,3}(2:end)], U{k+1}.(sat{i,2}))]; end %#ok<AGROW>
    L{end+1} = s; %#ok<AGROW>
end
L{end+1} = sprintf('  gerçek yanma sonu (itki = 0): %.3f s; kestiricinin ivmeölçerden algıladığı: %.3f s', ...
    U{1}.tbItki, U{3}.tbKest);
L{end+1} = '';
L{end+1} = 'Kestirim - gerçek, kontrol aktifken, RMS/maks (KST: kestirici; TOP: kontrolcünün gördüğü fark, rüzgâr dahil):';
hdr = sprintf('  %-18s', '');
for k = 1:nV, hdr = [hdr sprintf(' %15s', sprintf('%d %s', k, V(k).ad))]; end %#ok<AGROW>
L{end+1} = hdr;
for i = 1:size(H{1}.ad, 1)
    s = sprintf('  %-18s', H{1}.ad{i});
    for k = 1:nV, s = [s sprintf(' %15s', sprintf('%.3f/%.3f', H{k}.v(i,:)))]; end %#ok<AGROW>
    L{end+1} = s; %#ok<AGROW>
end
s = sprintf('  %-18s', 'GNSS kabul/ret');
for k = 1:nV, s = [s sprintf(' %15s', sprintf('%d/%d', K{k}.flags(end,4:5)))]; end %#ok<AGROW>
L{end+1} = s;
s = sprintf('  %-18s', 'aero kabul/ret');
for k = 1:nV, s = [s sprintf(' %15s', sprintf('%d/%d', K{k}.flags(end,8:9)))]; end %#ok<AGROW>
L{end+1} = s;
s = sprintf('  %-18s', 'rüzgâr K son [m/s]');
for k = 1:nV, s = [s sprintf(' %15s', sprintf('%.2f±%.2f', K{k}.nav(end,22), K{k}.sig(end,11)))]; end %#ok<AGROW>
L{end+1} = s;
L{end+1} = '  (gerçek rüzgâr K = -6 m/s; Doğu bileşeni bu pitch-düzlemi modelinde gözlenemez)';
fprintf('%s\n', strjoin(L, newline));
fid = fopen(fullfile(E.resDir, 'faz4_ozet.txt'), 'w', 'n', 'UTF-8');
fprintf(fid, '%s\n', strjoin(L, newline));
fclose(fid);

%% Şekil
r2d = 180/pi;
renk = lines(nV);
f = figure('Visible', 'off', 'Position', [100 100 1500 1000]);
tl = tiledlayout(f, 3, 3, 'TileSpacing', 'compact');
title(tl, 'Faz 4 - Kestirici SonModel içinde: kontrolcü gerçek değerle / kestirimle');
leg = arrayfun(@(k) sprintf('%d %s', k, V(k).ad), 1:nV, 'UniformOutput', false);
nexttile; hold on;
for k = 1:nV, plot(R{k}.Xe(:,1), R{k}.h, 'Color', renk(k,:)); end
plot(3000, 0, 'kx', 'MarkerSize', 10, 'LineWidth', 2); grid on; xlabel('x [m]'); ylabel('h [m]');
legend([leg, {'hedef'}], 'Location', 'best'); title('Yörünge (gerçek)');
nexttile; hold on;
for k = 1:nV, plot(R{k}.t, R{k}.h - R{k}.href, 'Color', renk(k,:)); end
grid on; ylabel('[m]'); title('h - h_{ref} (gerçek h, kontrolcünün referansı)');
nexttile; hold on;
for k = 1:nV, plot(R{k}.t, R{k}.Deflection_actual*r2d, 'Color', renk(k,:)); end
grid on; ylabel('[deg]'); title('Kanat sapması');
nexttile; hold on;
for k = 1:nV, plot(R{k}.t, R{k}.Theta*r2d, 'Color', renk(k,:)); end
grid on; ylabel('[deg]'); title('\theta (gerçek)');
C = R{2}; Kc = K{2}; a = C.active_total > 0.5;
nexttile; plot(C.t(a), C.AoA_signed(a)*r2d, C.t(a), Kc.ctrl(a,3)*r2d, '--', C.t(a), atan2(C.Vb(a,3), C.Vb(a,1))*r2d, ':');
grid on; ylabel('[deg]'); title('\alpha, koşu 2'); legend('gerçek (hava)', 'kestirim (ivmeölçer + rüzgâr)', 'gerçek yer hızından (sıfır rüzgâr)', 'Location', 'best');
nexttile; plot(C.t(a), Kc.Cm0(a), C.t(a), Kc.gkt_Cm0(a)); grid on; title('Kontrolcünün Cm0''ı, koşu 2');
legend('kestirimden', 'gerçek \alpha, Mach ile', 'Location', 'best');
nexttile; plot(C.t(a), (Kc.ctrl(a,1) - C.Theta(a))*r2d, '.', C.t(a), (Kc.ctrl(a,4) - C.gamma(a))*r2d, '.', ...
               C.t(a), 3*Kc.sig(a,1)*r2d, 'k:', C.t(a), -3*Kc.sig(a,1)*r2d, 'k:');
grid on; ylabel('[deg]'); title('Kestirim hatası, koşu 2'); legend('\theta', '\gamma', '\pm3\sigma_\theta', 'Location', 'best');
nexttile; plot(C.t(a), Kc.ctrl(a,5) - C.h(a), '.', C.t(a), Kc.ctrl(a,6) - C.Xe(a,1), '.'); grid on; ylabel('[m]');
title('Kestirim hatası, koşu 2'); legend('h', 'x', 'Location', 'best');
nexttile; hold on;
for k = [3 6 2]
    ak = R{k}.active_total > 0.5;
    plot(R{k}.t(ak), (K{k}.ctrl(ak,3) - R{k}.AoA_signed(ak))*r2d, 'Color', renk(k,:));
end
grid on; ylabel('[deg]'); title('\alpha kestirim - gerçek (hava)'); legend(leg([3 6 2]), 'Location', 'best');
for ax = findall(f, 'Type', 'axes')'
    if ~strcmp(ax.XLabel.String, 'x [m]'), xlabel(ax, 't [s]'); end
end
exportgraphics(f, fullfile(E.resDir, 'faz4_kapaliCevrim.png'), 'Resolution', 130);
close(f);

save(fullfile(E.resDir, 'faz4_kapaliCevrim.mat'), 'V', 'R', 'K', 'U', 'H', 'hiz', 'gkEst', 'fark0', 'sure');
fprintf('Kaydedildi: %s\n', E.resDir);
clear kapat
end

%% ------------------------------------------------------------------------
function K = okuKayit(out, logs, tq)
% gk_kontrolEkle kayıtlarını tq ızgarasına taşır
K = struct();
for i = 1:numel(logs)
    ts = out.get(logs{i});
    x = squeeze(ts.Data); ti = ts.Time(:);
    if isvector(x), x = x(:); elseif size(x, 1) ~= numel(ti), x = x.'; end
    [tu, iu] = unique(ti, 'last');
    nm = erase(logs{i}, 'gke_');
    K.(nm) = interp1(tu, double(x(iu, :)), tq + 1e-9, 'previous', 'extrap');
end
end

function H = hatalar(R, K)
% Kontrol aktifken kestirim - gerçek (RMS, maks)
r2d = 180/pi;
a = R.active_total > 0.5;
c = K.ctrl;
aKst = atan2(R.Vb(:,3), R.Vb(:,1));                       % yer hızından alpha (sıfır rüzgâr tanımı)
vKst = hypot(R.Vb(:,1), R.Vb(:,3));
e = {'theta [deg]',        (c(:,1) - R.Theta)*r2d
     'q [deg/s]',          (c(:,2) - R.q)*r2d
     'gamma [deg]',        (c(:,4) - R.gamma)*r2d
     'h [m]',              c(:,5) - R.h
     'x [m]',              c(:,6) - R.Xe(:,1)
     'alpha KST [deg]',    (c(:,3) - aKst)*r2d
     'alpha TOP [deg]',    (c(:,3) - R.AoA_signed)*r2d
     'Va KST [m/s]',       c(:,9) - vKst
     'Va TOP [m/s]',       c(:,9) - R.V_air_mag
     'rho [%]',            (c(:,11)./R.rho - 1)*100
     'Mach TOP [-]',       c(:,10) - R.Mach
     'Cm0 [-]',            K.Cm0 - K.gkt_Cm0};
H.ad = e(:,1);
H.v = zeros(size(e, 1), 2);
for i = 1:size(e, 1)
    x = e{i,2}(a);
    H.v(i,:) = [rms(x), max(abs(x))];
end
end

function U = ucus(R, K)
r2d = 180/pi;
a = R.active_total > 0.5;
U.tStop = R.t(end);
U.apogee = max(R.h);
U.xSon = R.Xe(end,1) - R.Xe(1,1);
U.kBas = R.t(find(a, 1, 'first'));
U.kSon = R.t(find(a, 1, 'last'));
% Reference_Trajectory'nin yanma sonunu yakaladığı örnek: blend > 0 olan ilk örnekten bir önceki
ib = find(R.blend > 0, 1, 'first') - 1;
U.tb = R.t(ib); U.xb = R.Xe(ib,1) - R.Xe(1,1); U.hb = R.h(ib); U.gb = R.gamma(ib)*r2d;
it = find(R.itki > 1e-6, 1, 'last');
U.tbItki = R.t(min(it + 1, numel(R.t)));
if isempty(K)
    U.tbKest = NaN;
else
    U.tbKest = K.flags(end, 7);
end
eh = R.h - R.href; eg = (R.gamma - R.gamma_cmd)*r2d;
U.ehRms = rms(eh(a)); U.ehMax = max(abs(eh(a)));
U.egRms = rms(eg(a));
U.dMax = max(abs(R.Deflection_actual));
dd = diff(R.Deflection_actual)./diff(R.t);
U.dRateRms = rms(dd(a(2:end)));
end
