%FAZ1_M10N_UCUS MAX-M10N-10B modelini Faz 0 referans uçuşuna (SonModel) uygular.
%
%   Model kapalı çevrimde değil: Faz 0'da kaydedilen gerçek yörünge (0.5 ms koşu, 5 ms
%   ızgarası) GNSS modeline verilir; bu uçuşta fix'in ne zaman kaybolup geri geldiği
%   ve fix varken hataların büyüklüğü görülür.
%   Parametreler: RoketSensorModelleri/config/rocketSensorConfig.m -> cfg.gnss
%   (anten kol kuvveti bu roket için henüz bilinmediğinden sıfır alındı).
%
%   Çıktılar (results/): faz1_m10n_ucus.png, faz1_ozet.txt

E = gk_ortam();
S = load(fullfile(E.resDir, 'faz0_referans.mat'), 'ref');
ref = S.ref;
cfg = rocketSensorConfig();
N = numel(ref.t);
dt = ref.t(2) - ref.t(1);
fs = round(1/dt);

%% Gerçek değerler -> GNSS girdileri (NED, düz Dünya: +X kuzey, +Z aşağı)
a_b = ref.Abb + cross(ref.wb, ref.Vb, 2);              % eylemsiz ivme, gövde eks.
q_nb = rsm_dcm2quat(ref.DCMbe);                         % DCMbe: NED -> gövde
a_ned = rsm_body2nav(q_nb, a_b);
% Çerçeve kontrolü: rsm_body2nav(q, x) == DCMbe.' * x olmalı
k = round(N/2);
chk = norm(a_ned(k,:).' - ref.DCMbe(:,:,k).' * a_b(k,:).');
assert(chk < 1e-9, 'Kuaterniyon/DCM çerçeve uyuşmazlığı (%.3g)', chk);

args = namedargs2cell(cfg.gnss);
gnss = MAXM10N(args{:}, 'SampleRate', fs, 'AntennaLeverArm', [0 0 0]);
[~, pM, vM, fixM, valM, accM, tEp] = gnss(ref.Xe, ref.Ve, a_ned, q_nb, ref.wb);

%% Değerlendirme (yayınlanan mesajlar, kendi epok zamanındaki gerçek değerle)
iv = find(valM);
tv = ref.t(iv);
te = tEp(iv);
fx = fixM(iv);
pT = interp1(ref.t, ref.Xe, te);
vT = interp1(ref.t, ref.Ve, te);
eP = pM(iv,:) - pT;
eV = vM(iv,:) - vT;
aMag = sqrt(sum(a_ned.^2, 2))/9.80665;

iLoss = find(~fx, 1, 'first');
iBack = find(fx & (1:numel(fx)).' > iLoss, 1, 'first');
nLost = sum(~fx);
tAboveStart = ref.t(find(aMag > 4, 1, 'first'));
tAboveEnd   = ref.t(find(aMag > 4, 1, 'last'));
ok = fx & te > 0;   % fix'li mesajlar

lines = {};
lines{end+1} = 'FAZ 1 - MAX-M10N-10B modeli, SonModel referans uçuşu (açık çevrim)';
lines{end+1} = sprintf('Ayarlar: %s, %g Hz, gecikme %.0f ms, ReacqTime %g s, dinamik limit %g g, anten kolu 0', ...
    cfg.gnss.Constellations, cfg.gnss.NavRate, 1e3*cfg.gnss.Latency, cfg.gnss.ReacqTime, gnss.DynamicsLimit);
lines{end+1} = '';
lines{end+1} = sprintf('|a| > 4 g aralığı (kinematik)        : %.3f - %.3f s', tAboveStart, tAboveEnd);
if ~isempty(iLoss)
    lines{end+1} = sprintf('ilk "fix yok" mesajı                 : %.3f s (epok %.2f s)', tv(iLoss), te(iLoss));
end
if ~isempty(iBack)
    lines{end+1} = sprintf('yeniden fix mesajı                   : %.3f s (epok %.2f s)', tv(iBack), te(iBack));
    lines{end+1} = sprintf('GNSS''siz süre (mesaj bazında)        : %.2f s, %d epok', tv(iBack) - tv(iLoss), nLost);
end
lines{end+1} = sprintf('uçuştaki toplam mesaj / fix''li        : %d / %d', numel(fx), sum(ok));
lines{end+1} = '';
lines{end+1} = 'Fix''li mesajlarda hata (gecikme hariç, kendi epok zamanındaki gerçeğe göre):';
lines{end+1} = sprintf('  yatay konum  RMS %.2f m, maks %.2f m', rms(hypot(eP(ok,1), eP(ok,2))), max(hypot(eP(ok,1), eP(ok,2))));
lines{end+1} = sprintf('  düşey konum  RMS %.2f m, maks %.2f m', rms(eP(ok,3)), max(abs(eP(ok,3))));
lines{end+1} = sprintf('  hız (3B)     RMS %.3f m/s, maks %.3f m/s', rms(vecnorm(eV(ok,:), 2, 2)), max(vecnorm(eV(ok,:), 2, 2)));
% Gecikmenin etkisi: yayın anındaki gerçeğe göre
pTpub = interp1(ref.t, ref.Xe, tv);
ePub = pM(iv,:) - pTpub;
lines{end+1} = sprintf('Yayın anındaki gerçeğe göre 3B konum hatası (50 ms gecikme dahil): RMS %.2f m, maks %.2f m', ...
    rms(vecnorm(ePub(ok,:), 2, 2)), max(vecnorm(ePub(ok,:), 2, 2)));
lines{end+1} = '  (kestirici ölçümü kendi epok zamanına (tEpoch) göre kullanmalı; aksi halde bu hata eklenir)';
fprintf('%s\n', strjoin(lines, newline));
fid = fopen(fullfile(E.resDir, 'faz1_ozet.txt'), 'w', 'n', 'UTF-8');
fprintf(fid, '%s\n', strjoin(lines, newline));
fclose(fid);

%% Şekil
f = figure('Visible', 'off', 'Position', [100 100 1150 800]);
tl = tiledlayout(f, 3, 1, 'TileSpacing', 'compact');
title(tl, 'Faz 1 - MAX-M10N-10B, SonModel referans uçuşu (açık çevrim)');
nexttile;
yyaxis left; plot(ref.t, aMag); ylabel('|a| [g]'); yline(4, '--', '4 g');
yyaxis right; stairs(tv, double(fx), '.-'); ylabel('fixOk'); ylim([-0.1 1.1]);
grid on; title('Kinematik ivme ve fix durumu (yayınlanan mesajlar)');
nexttile;
plot(te(ok), eP(ok,1), '.', te(ok), eP(ok,2), '.', te(ok), eP(ok,3), '.'); grid on;
ylabel('[m]'); legend('Kuzey', 'Doğu', 'Aşağı', 'Location', 'best'); title('Konum hatası (fix''li epoklar)');
nexttile;
plot(te(ok), eV(ok,1), '.', te(ok), eV(ok,2), '.', te(ok), eV(ok,3), '.'); grid on;
ylabel('[m/s]'); xlabel('t [s]'); legend('Kuzey', 'Doğu', 'Aşağı', 'Location', 'best'); title('Hız hatası (fix''li epoklar)');
for ax = findall(f, 'Type', 'axes')', xlim(ax, [0 ref.t(end)]); end
exportgraphics(f, fullfile(E.resDir, 'faz1_m10n_ucus.png'), 'Resolution', 130);
close(f);
