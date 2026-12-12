%FAZ3_KESTIRICI INS/GNSS kestiricisini (GKInsGnss) Faz 2 sensör verisiyle çevrimdışı çalıştırır.
%
%   Girdi: results/faz2_sensorler.mat (SonModel uçuşunda dört sensörün çıkışları + gerçek değerler)
%   Kestirici Simulink'teki gibi 2 kHz taban hızda, sensör valid bayraklarıyla beslenir.
%   Kontrolcünün kullandığı büyüklükler (Theta, q, AoA, gamma, h, x, u_air, W_air, Va, Mach,
%   rho, qbar) gerçek değerlerle karşılaştırılır. Hata iki parçaya ayrılır:
%     KST (kestirici hatası) : kestirim - (yer hızına dayalı gerçek)   -> sensör + filtre
%     TOP (toplam)           : kestirim - (havaya göre gerçek)         -> + sıfır rüzgâr varsayımı
%   TOP, kontrolcü kestirimle çalıştırıldığında göreceği farktır.
%   Ayrıca birkaç varyant karşılaştırılır (port durumu, baro, mag, rampa açısı ölçümü).
%
%   Çıktılar (results/): faz3_ozet.txt, faz3_kestirici.png, faz3_kestirici.mat (~10 s)

intDir = fileparts(mfilename('fullpath'));
resDir = fullfile(intDir, 'results');
addpath(intDir);
gk_sensorYolu(intDir);

F2 = load(fullfile(resDir, 'faz2_sensorler.mat'));
S = F2.sens; T = F2.truthImu; R = F2.model; gkCfg = F2.cfgKullanilan;
r2d = 180/pi; d2r = pi/180; g0 = 9.80665;
tq = R.t; tEnd = R.t(end);

%% 1) Rampa hizalaması (aynı sensör modelleri, durgun rampa, 60 s)
gWorld = mean(vecnorm(R.Fg, 2, 2)./R.m_roket);
hiz = gk_padHizalama(gkCfg, T.q_nb(1,:), 60, gWorld);
Cbn0 = q2Cbn(T.q_nb(1,:));
padAccErr_mg = (hiz.fMean - (Cbn0*[0; 0; -gWorld]).')/g0*1e3;

%% 2) Önerilen kestirici
k = gk_kestiriciCfg(gkCfg, hiz);
assert(abs(k.g - gWorld) < 1e-9, 'Kestirici g (%.5f) model g (%.5f) ile aynı olmalı', k.g, gWorld);
O = gk_kestiriciKos(k, S, tEnd, tq);
C = O.ctrl; Nv = O.nav; Sg = O.sig; Fl = O.flags;
names = O.ctrlAd;
E = struct();
for i = 1:numel(names), E.(names{i}) = C(:,i); end

% Gerçek (havaya göre; kontrolcünün şu an kullandığı)
Ta.Theta = R.Theta; Ta.q = R.q; Ta.AoA = R.AoA_signed; Ta.gamma = R.gamma; Ta.h = R.h;
Ta.x = R.Xe(:,1); Ta.u_air = R.u_air; Ta.W_air = R.W_air; Ta.Va = R.V_air_mag;
Ta.Mach = R.Mach; Ta.rho = R.rho; Ta.qbar = 0.5*R.rho.*R.V_air_mag.^2;
% Gerçek (yer hızına dayalı; sıfır rüzgârda kestiricinin hedefi)
Tg = Ta;
Va_g = vecnorm(R.Vb, 2, 2);
Tg.AoA = atan2(R.Vb(:,3), R.Vb(:,1)); Tg.AoA(hypot(R.Vb(:,1), R.Vb(:,3)) < k.alphaVmin) = 0;
Tg.u_air = R.Vb(:,1); Tg.W_air = R.Vb(:,3); Tg.Va = Va_g;
Tg.Mach = Va_g./R.seshizi; Tg.qbar = 0.5*R.rho.*Va_g.^2;

W.all = tq >= 0;
W.kor = tq > 0.1 & tq < 4.9;                      % GNSS kesintisi (Faz 1/2)
W.akt = R.active_total > 0.5;                     % kontrol aktif
olc = struct('Theta', r2d, 'q', r2d, 'AoA', r2d, 'gamma', r2d, 'h', 1, 'x', 1, 'u_air', 1, ...
    'W_air', 1, 'Va', 1, 'Mach', 1, 'rho', 1, 'qbar', 1);
brm = struct('Theta', 'deg', 'q', 'deg/s', 'AoA', 'deg', 'gamma', 'deg', 'h', 'm', 'x', 'm', ...
    'u_air', 'm/s', 'W_air', 'm/s', 'Va', 'm/s', 'Mach', '-', 'rho', 'kg/m3', 'qbar', 'Pa');

%% 3) Tutarlılık, GNSS biası, port katsayısı
eTh = E.Theta - R.Theta;
in3 = @(e, s) mean(abs(e(W.all)) <= 3*s(W.all));
kTh = in3(eTh, Sg(:,1));
kVn = in3(Nv(:,5) - R.Ve(:,1), Sg(:,3)); kVd = in3(Nv(:,7) - R.Ve(:,3), Sg(:,5));
kPn = in3(Nv(:,8) - R.Xe(:,1), Sg(:,6)); kPd = in3(Nv(:,10) - R.Xe(:,3), Sg(:,8));
okG = S.gnss.fixOk & S.gnss.tEpoch >= 0;
kG = interp1(T.t, (1:numel(T.t)).', S.gnss.tEpoch(okG), 'nearest', 'extrap');
gErr = S.gnss.posNed(okG,:) - T.pos_ned(kG,:);
tG = S.gnss.tEpoch(okG);
bpG = interp1(tq, Nv(:,17:19), tG, 'previous', 'extrap');
cpTrue = interp1(gkCfg.baro.PortCpMach, gkCfg.baro.PortCpValue, R.Mach, 'linear', 'extrap');

%% 4) Varyantlar
V = {'önerilen', k};
kk = k; kk.padAcc = [];                        V(end+1,:) = {'rampa ivme ölçümü işlenmiyor', kk};
kk = k; kk.baroPortState = false; kk.baroCpUnc = 0.01;
V(end+1,:) = {'port durumu yok (yalnız gürültü büyütme)', kk};
kk = k; kk.useBaro = false;                    V(end+1,:) = {'baro kullanılmıyor', kk};
kk = k; kk.useMag = false;                     V(end+1,:) = {'manyetometre kullanılmıyor', kk};
kk = k; phi = [0 0.1 0.5]*d2r;                 % rampa ölçümü: eğim 0.1 deg, azimut 0.5 deg
kk.C0 = rodr(-phi)*Cbn0.'; kk.P0att = [0.15 0.15 0.7]*d2r;
V(end+1,:) = {'rampa açısı ölçülmüş (eğim 0.1, azimut 0.5 deg)', kk};
VR = zeros(size(V, 1), 9);
for v = 1:size(V, 1)
    if v == 1
        Ov = O;
    else
        Ov = gk_kestiriciKos(V{v,2}, S, tEnd, tq);
    end
    eT = (Ov.ctrl(:,1) - Ta.Theta)*r2d; eG = (Ov.ctrl(:,4) - Ta.gamma)*r2d;
    eA = (Ov.ctrl(:,3) - Tg.AoA)*r2d; eH = Ov.ctrl(:,5) - Ta.h;
    VR(v,:) = [max(abs(eT(W.kor))), max(abs(eH(W.kor))), rms(eT(W.akt)), max(abs(eT(W.akt))), ...
               max(abs(eG(W.akt))), max(abs(eA(W.akt))), rms(eH(W.akt)), max(abs(eH(W.akt))), Ov.flags(end,5)];
end

%% Özet
L = {};
L{end+1} = 'FAZ 3 - INS/GNSS kestiricisi (GKInsGnss), Faz 2 sensör verisiyle çevrimdışı';
L{end+1} = sprintf('Kestirici: 20 durumlu hata-durumlu EKF, 2 kHz akış, %d çağrı %.1f s (%.0f us/çağrı)', ...
    O.nCagri, O.sure, O.sure/O.nCagri*1e6);
L{end+1} = sprintf('Kalkış algılandı: %.4f s. GNSS: %d epok kabul, %d ret.', Fl(end,2), Fl(end,4), Fl(end,5));
L{end+1} = '';
L{end+1} = 'Rampa hizalaması (60 s durgun, aynı sensör modelleri ve tohumlar):';
L{end+1} = sprintf('  ivmeölçer ortalama hatası [mg] : [%.2f %.2f %.2f]  (açılış biası; 1 sigma 4 mg)', padAccErr_mg);
L{end+1} = sprintf('  hizalama hatası roll/pitch/yaw [deg] : [%.3f %.3f %.3f]', hiz.errDeg);
L{end+1} = '';
L{end+1} = 'Kontrolcü girişleri - hata (kestirim - gerçek), önerilen ayar';
L{end+1} = '  KST = kestirici hatası (yer hızına dayalı gerçekle), TOP = toplam (havaya göre gerçekle; sıfır rüzgâr dahil)';
L{end+1} = sprintf('  %-8s %-6s | %-23s | %-23s | %-23s', 'büyüklük', 'birim', ...
    'KST, GNSS kesintisi', 'KST, kontrol aktif', 'TOP, kontrol aktif');
L{end+1} = sprintf('  %-8s %-6s | %10s %12s | %10s %12s | %10s %12s', '', '', 'RMS', 'maks', 'RMS', 'maks', 'RMS', 'maks');
for i = 1:numel(names)
    n = names{i};
    eN = (E.(n) - Tg.(n))*olc.(n); eT = (E.(n) - Ta.(n))*olc.(n);
    L{end+1} = sprintf('  %-8s %-6s | %10.4g %12.4g | %10.4g %12.4g | %10.4g %12.4g', n, brm.(n), ...
        rms(eN(W.kor)), max(abs(eN(W.kor))), rms(eN(W.akt)), max(abs(eN(W.akt))), ...
        rms(eT(W.akt)), max(abs(eT(W.akt)))); %#ok<SAGROW>
end
eRho = (E.rho - Ta.rho)./Ta.rho*100; eQg = (E.qbar - Tg.qbar)./Tg.qbar*100; eQa = (E.qbar - Ta.qbar)./Ta.qbar*100;
L{end+1} = sprintf('  rho göreli hata, kontrol aktif: RMS %.3f %%, maks %.3f %%', rms(eRho(W.akt)), max(abs(eRho(W.akt))));
L{end+1} = sprintf('  qbar göreli hata, kontrol aktif: KST RMS %.2f %% maks %.2f %% | TOP RMS %.2f %% maks %.2f %%', ...
    rms(eQg(W.akt)), max(abs(eQg(W.akt))), rms(eQa(W.akt)), max(abs(eQa(W.akt))));
L{end+1} = '';
L{end+1} = 'Tutarlılık: hatanın 3 sigma içinde kaldığı oran (tüm uçuş)';
L{end+1} = sprintf('  Theta %.1f %%, vN %.1f %%, vD %.1f %%, pN %.1f %%, pD %.1f %%', 100*[kTh kVn kVd kPn kPd]);
L{end+1} = sprintf('  Theta 1 sigma: kesinti sonunda (4.9 s) %.3f deg, uçuş sonunda %.3f deg', ...
    interp1(tq, Sg(:,1), 4.9)*r2d, Sg(end,1)*r2d);
L{end+1} = '';
L{end+1} = 'GNSS konum biası (kestirilen) ile GNSS''in gerçek hatası:';
L{end+1} = sprintf('  rampa epoku (t=0) gerçek hata [m]: [%.2f %.2f %.2f]', gErr(1,:));
L{end+1} = sprintf('  fix''li epoklarda (bias - gerçek hata) RMS [m]: [%.2f %.2f %.2f]', rms(bpG(2:end,:) - gErr(2:end,:)));
L{end+1} = sprintf('Baro port katsayısı: kontrol aktifken kestirim %.4f..%.4f, gerçek (ÖRNEK tablo) %.4f..%.4f', ...
    min(Nv(W.akt,21)), max(Nv(W.akt,21)), min(cpTrue(W.akt)), max(cpTrue(W.akt)));
L{end+1} = '';
L{end+1} = 'Varyantlar (KST hataları; kesinti = 0.1-4.9 s, aktif = kontrol aktif):';
L{end+1} = sprintf('  %-48s | %9s %8s | %9s %9s %9s %9s %8s %8s | %5s', 'varyant', 'Th maks', 'h maks', ...
    'Th RMS', 'Th maks', 'gam maks', 'AoA maks', 'h RMS', 'h maks', 'GNSS ret');
L{end+1} = sprintf('  %-48s | %9s %8s | %9s %9s %9s %9s %8s %8s |', '', '[deg]', '[m]', '[deg]', '[deg]', '[deg]', '[deg]', '[m]', '[m]');
for v = 1:size(V, 1)
    L{end+1} = sprintf('  %-48s | %9.3f %8.2f | %9.3f %9.3f %9.3f %9.3f %8.2f %8.2f | %5d', V{v,1}, VR(v,1:8), VR(v,9)); %#ok<SAGROW>
end
txt = strjoin(L, newline);
fprintf('%s\n', txt);
fid = fopen(fullfile(resDir, 'faz3_ozet.txt'), 'w', 'n', 'UTF-8');
fprintf(fid, '%s\n', txt);
fclose(fid);

%% Şekil
f = figure('Visible', 'off', 'Position', [50 50 1700 1050]);
tl = tiledlayout(f, 3, 4, 'TileSpacing', 'compact');
title(tl, 'Faz 3 - GKInsGnss kestiricisi (Faz 2 sensör verisi, sıfır rüzgâr). Turuncu: GNSS kesintisi, noktalı: kontrol aktif');
akt = [tq(find(W.akt, 1)) tq(find(W.akt, 1, 'last'))];
pl = {
  'Theta hatası [deg]',  (E.Theta - Ta.Theta)*r2d, Sg(:,1)*r2d
  'q hatası [deg/s]',    (E.q - Ta.q)*r2d, []
  'gamma hatası [deg]',  (E.gamma - Ta.gamma)*r2d, []
  'h hatası [m]',        E.h - Ta.h, Sg(:,8)
  'x hatası [m]',        E.x - Ta.x, Sg(:,6)
  'AoA hatası [deg]',    [E.AoA - Tg.AoA, E.AoA - Ta.AoA]*r2d, []
  'Va hatası [m/s]',     [E.Va - Tg.Va, E.Va - Ta.Va], []
  'qbar hatası [%]',     [eQg, eQa], []
  };
for p = 1:size(pl, 1)
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    y = pl{p,2};
    lim = max(abs(y(tq > 1,:)), [], 'all')*1.2;      % kalkıştaki düşük hız geçişi ölçeği bozmasın
    if ~isempty(pl{p,3}), lim = max(lim, 3.3*max(pl{p,3}(tq > 1))); end
    patch(ax, [0.1 4.9 4.9 0.1], [-1 -1 1 1]*lim, [1 0.9 0.8], 'EdgeColor', 'none', ...
        'FaceAlpha', 0.5, 'HandleVisibility', 'off');
    plot(ax, tq, y);
    if ~isempty(pl{p,3})
        plot(ax, tq, 3*pl{p,3}, 'k--', tq, -3*pl{p,3}, 'k--');
        legend(ax, 'hata', '\pm3\sigma', 'Location', 'best');
    end
    xline(ax, akt, ':', 'HandleVisibility', 'off');
    ylim(ax, [-lim lim]); title(ax, pl{p,1});
    if size(y, 2) == 2, legend(ax, 'kestirici (KST)', 'toplam (TOP, rüzgâr dahil)', 'Location', 'best'); end
end
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
plot(ax, tq, Ta.AoA*r2d, 'k', tq, Tg.AoA*r2d, 'b--', tq, E.AoA*r2d, 'r');
xline(ax, akt, ':', 'HandleVisibility', 'off'); ylim(ax, [-4 4]);
title(ax, 'AoA [deg]'); legend(ax, 'gerçek (hava)', 'gerçek (yer = rüzgârsız)', 'kestirim', 'Location', 'best');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
plot(ax, tq, Nv(:,21), 'r', tq, cpTrue, 'k--');
plot(ax, tq, Nv(:,21) + 3*Sg(:,10), 'r:', tq, Nv(:,21) - 3*Sg(:,10), 'r:', 'HandleVisibility', 'off');
title(ax, 'Baro port katsayısı c_p'); legend(ax, 'kestirim (\pm3\sigma)', 'gerçek (ÖRNEK tablo)', 'Location', 'best');
ylim(ax, [-0.03 0.02]);
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
plot(ax, tG, gErr, '.'); set(ax, 'ColorOrderIndex', 1);
plot(ax, tq, Nv(:,17:19), '-');
title(ax, 'GNSS hatası (nokta) ve kestirilen bias (çizgi) [m]'); legend(ax, 'K', 'D', 'A', 'Location', 'best');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
plot(ax, tq, Nv(:,11:13)*r2d, '-');
title(ax, 'Kestirilen gyro biası [deg/s]'); legend(ax, 'x', 'y', 'z', 'Location', 'best');
for ax = findall(f, 'Type', 'axes')', xlabel(ax, 't [s]'); xlim(ax, [0 tEnd]); end
exportgraphics(f, fullfile(resDir, 'faz3_kestirici.png'), 'Resolution', 120);
close(f);

%% Kayıt
kestirim = O;
varyant = struct('ad', {V(:,1)}, 'sonuc', VR, 'sutun', {{'Th_maks_kesinti', 'h_maks_kesinti', ...
    'Th_RMS_aktif', 'Th_maks_aktif', 'gam_maks_aktif', 'AoA_maks_aktif', 'h_RMS_aktif', 'h_maks_aktif', 'GNSS_ret'}});
save(fullfile(resDir, 'faz3_kestirici.mat'), 'kestirim', 'k', 'hiz', 'varyant');
fprintf('Kaydedildi: %s\n', resDir);

%% ------------------------------------------------------------------------
function C = q2Cbn(q)
w = q(1); x = q(2); y = q(3); z = q(4);
C = [w^2+x^2-y^2-z^2, 2*(x*y+w*z),     2*(x*z-w*y);
     2*(x*y-w*z),     w^2-x^2+y^2-z^2, 2*(y*z+w*x);
     2*(x*z+w*y),     2*(y*z-w*x),     w^2-x^2-y^2+z^2];
end

function R = rodr(v)
a = norm(v);
S = [0 -v(3) v(2); v(3) 0 -v(1); -v(2) v(1) 0];
if a < 1e-12, R = eye(3) + S; return; end
K = S/a;
R = eye(3) + sin(a)*K + (1 - cos(a))*(K*K);
end
