%FAZ0_REFERANS Uçuş benzetim modelinin (SonModel.slx) sensörsüz referans koşusu.
%
%   Model değiştirilmeden (yalnızca bellekte kayıt blokları eklenerek) iki sabit adımla
%   çalıştırılır:
%     - 5 ms   : SonModel'in orijinal ayarı
%     - 0.5 ms : sensör entegrasyonunda kullanılacak adım (sensör taban hızı 2 kHz)
%   Kontrolcü bu koşuda gerçek (truth) değerlerle çalışır; sonraki fazlardaki
%   sensörlü/kestirimli koşular bu referansla karşılaştırılacak.
%
%   Çıktılar (results/):
%     faz0_referans.mat  - ref (0.5 ms koşu, 5 ms ızgarasına seyreltilmiş), ref5, ozet
%     faz0_ozet.txt      - özet tablo
%     faz0_referans.png  - zaman geçmişleri

E = gk_ortam();
mdl = E.mdl;
load_system(fullfile(E.modelDir, [mdl '.slx']));
kapat = onCleanup(@() close_system(mdl, 0));
names = gk_logla(mdl);

steps = [0.005 0.0005];
R = cell(1, 2);
sure = zeros(1, 2);
for k = 1:2
    set_param(mdl, 'FixedStep', num2str(steps(k)));
    t0 = tic;
    out = sim(mdl);
    sure(k) = toc(t0);
    R{k} = gk_logOku(out, names, 0.005);
end
ref5 = R{1};
ref  = R{2};

%% Türetilmiş büyüklükler (0.5 ms koşusu)
g0 = 9.80665;
N = numel(ref.t);
a_b = ref.Abb + cross(ref.wb, ref.Vb, 2);        % eylemsiz ivme, gövde eks. [m/s^2]
g_b = ref.Fg ./ ref.m_roket;                      % yerçekimi ivmesi, gövde eks.
f_b = a_b - g_b;                                  % özgül kuvvet (ivmeölçerin ölçtüğü)
f_chk = (ref.F_applied - ref.Fg) ./ ref.m_roket;  % kuvvetlerden özgül kuvvet (çapraz kontrol)
a_ned = zeros(N, 3);
for i = 1:N
    a_ned(i, :) = (ref.DCMbe(:, :, i).' * a_b(i, :).').';
end
aMag = sqrt(sum(a_ned.^2, 2)) / g0;
fMag = sqrt(sum(f_b.^2, 2)) / g0;
act = ref.active_total > 0.5;
dt = ref.t(2) - ref.t(1);

ozet = struct();
ozet.tStop = ref.t(end);
[ozet.apogee_m, ia] = max(ref.h);
ozet.tApogee = ref.t(ia);
ozet.machMax = max(ref.Mach);
ozet.VairMax = max(ref.V_air_mag);
ozet.menzil_m = ref.Xe(end, 1) - ref.Xe(1, 1);
ozet.kontrolBas = ref.t(find(act, 1, 'first'));
ozet.kontrolSon = ref.t(find(act, 1, 'last'));
ozet.aMax_g = max(aMag);
ozet.fMax_g = max(fMag);
ozet.t_a_gt4g = sum(aMag > 4)*dt;
ozet.gMag_ort = mean(sqrt(sum(g_b.^2, 2)));
ozet.fChkMax = max(sqrt(sum((f_b - f_chk).^2, 2)));
ozet.sure_s = sure;

%% 5 ms ile 0.5 ms farkı
cmp = {'h', 1, 'm'; 'Theta', 180/pi, 'deg'; 'q', 180/pi, 'deg/s'; 'AoA_signed', 180/pi, 'deg'; ...
       'gamma', 180/pi, 'deg'; 'Deflection_actual', 1, '-'; 'Mach', 1, '-'};
fark = zeros(size(cmp, 1), 2);
for i = 1:size(cmp, 1)
    n = min(numel(ref.t), numel(ref5.t));
    d = (ref5.(cmp{i,1})(1:n) - ref.(cmp{i,1})(1:n))*cmp{i,2};
    fark(i, :) = [max(abs(d)), max(abs(ref.(cmp{i,1})))*cmp{i,2}];
end
ozet.fark = fark;

%% Özet dosyası
fid = fopen(fullfile(E.resDir, 'faz0_ozet.txt'), 'w', 'n', 'UTF-8');
yaz = @(varargin) yazIkisine(fid, varargin{:});
yaz('FAZ 0 - SonModel referans koşusu (truth girişli kontrolcü)\n');
yaz('Model: %s (değiştirilmedi), tarih: %s\n\n', [mdl '.slx'], char(datetime('now')));
yaz('Uçuş (0.5 ms adım):\n');
yaz('  bitiş (yer teması)      : %.3f s\n', ozet.tStop);
yaz('  apogee                  : %.1f m @ %.2f s\n', ozet.apogee_m, ozet.tApogee);
yaz('  maks. Mach / hava hızı  : %.3f / %.1f m/s\n', ozet.machMax, ozet.VairMax);
yaz('  menzil (X)              : %.1f m\n', ozet.menzil_m);
yaz('  kontrol aktif           : %.2f - %.2f s\n', ozet.kontrolBas, ozet.kontrolSon);
yaz('  maks. kinematik ivme    : %.2f g  (4 g üstünde toplam %.2f s)\n', ozet.aMax_g, ozet.t_a_gt4g);
yaz('  maks. özgül kuvvet      : %.2f g\n', ozet.fMax_g);
yaz('  kontrol: ort |g_b|      : %.4f m/s^2\n', ozet.gMag_ort);
yaz('  kontrol: maks |f_b - (F_applied-Fg)/m| : %.3g m/s^2\n\n', ozet.fChkMax);
yaz('5 ms ile 0.5 ms adım farkı (5 ms ızgarasında):\n');
for i = 1:size(cmp, 1)
    yaz('  %-18s maks |fark| = %10.4g %-6s (sinyal tepe değeri %.4g)\n', cmp{i,1}, fark(i,1), cmp{i,3}, fark(i,2));
end
yaz('  apogee: %.3f m (5 ms)  %.3f m (0.5 ms)\n', max(ref5.h), max(ref.h));
n = min(numel(ref.t), numel(ref5.t));
yaz('  X konumu (ortak son zaman t = %.3f s): %.2f m (5 ms)  %.2f m (0.5 ms)\n', ref.t(n), ...
    ref5.Xe(n,1) - ref5.Xe(1,1), ref.Xe(n,1) - ref.Xe(1,1));
yaz('  çalışma süresi: %.1f s (5 ms)  %.1f s (0.5 ms)  [ilk koşu derleme içerir]\n', sure);
fclose(fid);

%% Şekil
f = figure('Visible', 'off', 'Position', [100 100 1200 850]);
tl = tiledlayout(f, 3, 2, 'TileSpacing', 'compact');
title(tl, 'Faz 0 - SonModel referans koşusu (0.5 ms, truth girişli kontrol)');
nexttile; plot(ref.t, ref.h); grid on; ylabel('h [m]'); title('İrtifa (hedef zemine göre)');
nexttile; plot(ref.t, [ref.Theta, ref.gamma, ref.AoA_signed]*180/pi); grid on; ylabel('[deg]');
legend('\theta', '\gamma', '\alpha', 'Location', 'best'); title('Açılar');
nexttile; plot(ref.t, ref.q*180/pi); grid on; ylabel('q [deg/s]'); title('Yunuslama hızı');
nexttile; plot(ref.t, ref.Deflection_actual); grid on; ylabel('sapma'); title('Kanat sapması (Deflection\_actual)');
nexttile; yyaxis left; plot(ref.t, ref.Mach); ylabel('Mach'); yyaxis right; plot(ref.t, ref.V_air_mag); ylabel('V_a [m/s]');
grid on; title('Mach ve hava hızı');
nexttile; plot(ref.t, aMag, ref.t, fMag); yline(4, '--', '4 g (GNSS dinamik limiti)'); grid on;
ylabel('[g]'); legend('|a| kinematik', '|f| özgül kuvvet', 'Location', 'best'); title('İvme');
for ax = findall(f, 'Type', 'axes')'
    xlabel(ax, 't [s]');
    xline(ax, [ozet.kontrolBas ozet.kontrolSon], ':', 'HandleVisibility', 'off');   % kontrolün aktif olduğu aralık
end
exportgraphics(f, fullfile(E.resDir, 'faz0_referans.png'), 'Resolution', 130);
close(f);

save(fullfile(E.resDir, 'faz0_referans.mat'), 'ref', 'ref5', 'ozet');
fprintf('\nKaydedildi: %s\n', E.resDir);
clear kapat   % modeli değişiklikleri kaydetmeden kapatır

function yazIkisine(fid, varargin)
% Metni hem komut penceresine hem özet dosyasına yazar
fprintf(1, varargin{:});
fprintf(fid, varargin{:});
end
