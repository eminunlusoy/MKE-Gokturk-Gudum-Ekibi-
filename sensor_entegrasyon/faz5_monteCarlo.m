function faz5_monteCarlo(nKosu, sec)
%FAZ5_MONTECARLO Monte Carlo: gerçek dünya rastgele, kestirici ve kontrolcü nominal (Faz 5).
%
%   faz5_monteCarlo(20)   % 20 çekiliş x 2 (kestirimle / gerçek değerle uçan kontrolcü)
%   faz5_monteCarlo(0)    % yalnızca koşu 0 (nominal doğrulama) ve özet
%   faz5_monteCarlo(20, sec)   % kestirici varyantı (adım 3):
%       sec.etiket   sonuçlar results/faz5_<etiket>/ ve faz5_<etiket>_ozet.txt/.png/.mat
%       sec.kestAyar gk_kestiriciCfg çıktısında değiştirilecek alanlar (yapı)
%       sec.modlar   'k' ya da 'kg' (varsayılan 'kg'). g koşuları kestiriciden bağımsız olduğu
%                    için 'k' verilirse özet g için results/<gEtiket>/ koşularını kullanır.
%       sec.gEtiket  g koşularının klasörü (varsayılan 'faz5')
%       sec.sekil    true: tablo hatasına şekil hatası da eklenir (gk_mcAlan; Mach, alpha, kanat
%                    açısına bağlı çarpan). Şekil katsayıları ayrı tohumdan (2000+i) çekilir; diğer
%                    her şey saf ölçekli Faz 5 dünyalarıyla aynı.
%
%   Her çekiliş i kendi tohumundan (rng(1000+i)) üretilir: sayı sonradan artırılabilir,
%   eski çekilişler değişmez. Her koşunun sonucu bittiği anda results/faz5/kosuNN_[k|g].mat
%   dosyasına yazılır; betik yarıda kalırsa tekrar çağrıldığında biten koşular atlanır.
%
%   Koşu 0: her şey nominal, rüzgâr SonModel'in sabit 6 m/s kuzey rüzgârı. Gerçek modda
%   uçuş Faz 0 ile birebir aynı olmalı (gk_mcBelirsizlik'in nominalde etkisiz olduğunun testi).
%
%   Rastgele olanlar (ÖRNEK aralıklar, ekip onayı 2026-12-07) - bkz. cekilis():
%     sensör tohumları, rüzgâr (10 m'de 0-10 m/s, yön 0-360 deg, üstel profil p 0-0.2),
%     CN0 ölçeği, kanat ΔCN/ΔCm ölçeği, basınç merkezi, kuru kütle, yakıt kütlesi, itki,
%     servo zaman sabiti ve ofseti, rampa açısı.
%   Kestirici ve kontrolcü her koşuda NOMİNAL değerleri kullanır (tablolar, kütle tablosu,
%   servo modeli). Kestiricinin rüzgâr başlangıcı 0 ± 6 m/s.
%
%   Çıktılar (results/): faz5_ozet.txt, faz5_monteCarlo.png, faz5_monteCarlo.mat

if nargin < 1, nKosu = 20; end
if nargin < 2, sec = struct(); end
if ~isfield(sec, 'etiket'), sec.etiket = ''; end
if ~isfield(sec, 'kestAyar'), sec.kestAyar = struct(); end
if ~isfield(sec, 'modlar'), sec.modlar = 'kg'; end
if ~isfield(sec, 'gEtiket'), sec.gEtiket = 'faz5'; end
if ~isfield(sec, 'sekil'), sec.sekil = false; end
ad5 = 'faz5';
if ~isempty(sec.etiket), ad5 = ['faz5_' sec.etiket]; end
E = gk_ortam();
mdl = E.mdl;
dir5 = fullfile(E.resDir, ad5);
dirG = fullfile(E.resDir, sec.gEtiket);           % g koşuları (kestiriciden bağımsız)
if ~exist(dir5, 'dir'), mkdir(dir5); end
ilerleme = fullfile(dir5, 'ilerleme.txt');

cfg0 = gk_sensorCfg();
assignin('base', 'gkCfg', cfg0);
load_system(fullfile(E.modelDir, [mdl '.slx']));
kapat = onCleanup(@() close_system(mdl, 0));
dof = [mdl '/6DOF (Quaternion)'];
eulNom = evalin('base', get_param(dof, 'eul_0'));
aero = gk_aeroTablo();

%% Nominal kütle tablosu (uçuş bilgisayarının bildiği): İtki-Kütle Bloğu'nun aynısı
tb = evalin('base', 'time'); th = evalin('base', 'thrust');
mR = evalin('base', 'm_rocket'); mP = evalin('base', 'm_propellant'); It = evalin('base', 'I_total');
tt = (0:0.0005:4).';
thr = interp1(tb, th, tt, 'linear', 'extrap'); thr = thr.*(thr > 0);
kalan = mP - cumtrapz(tt, thr*mP/It);
mNom = [tt, mR + kalan.*(kalan > 0); 60, mR + max(kalan(end), 0)];
assignin('base', 'gkMnom', mNom);

%% Model (bellekte): sensörler, kestirici, anahtarlar, belirsizlik bağlantıları
D0 = cekilis(0, cfg0, false);
assignin('base', 'gkMC', gk_mcAlan(D0.mc));
assignin('base', 'gkRuzgar', D0.ruz);
hiz0 = gk_padHizalama(cfg0, eul2q(eulNom), 60, 9.81);
assignin('base', 'gkEst', ayarla(gk_kestiriciCfg(cfg0, hiz0, aero), sec.kestAyar));
assignin('base', 'gkKaynak', 1);
names = gk_logla(mdl);
gk_sensorEkle(mdl, 'gkCfg');
kinfo = gk_kontrolEkle(mdl, 'gkEst', 'gkKaynak');
gk_mcBelirsizlik(mdl, 'gkMC', 'gkRuzgar', 'gkMnom');
set_param(mdl, 'FixedStep', '0.0005');
dMax = evalin('base', 'delta_max');

%% Koşular
modlar = {'k', 1; 'g', 0};                 % k: kontrolcü kestirimle, g: gerçek değerle
modlar = modlar(ismember(modlar(:,1), num2cell(sec.modlar)), :);
for i = 0:nKosu
    D = cekilis(i, cfg0, sec.sekil);
    D.mc = gk_mcAlan(D.mc);
    hiz = [];
    for m = 1:size(modlar, 1)
        dosya = fullfile(dir5, sprintf('kosu%02d_%s.mat', i, modlar{m,1}));
        if exist(dosya, 'file'), continue; end
        if isempty(hiz)
            eul = eulNom; eul(2) = eul(2) + D.mc.dRail*pi/180;
            hiz = gk_padHizalama(D.cfg, eul2q(eul), 60, 9.81);
        end
        assignin('base', 'gkCfg', D.cfg);
        assignin('base', 'gkMC', D.mc);
        assignin('base', 'gkRuzgar', D.ruz);
        assignin('base', 'gkEst', ayarla(gk_kestiriciCfg(D.cfg, hiz, aero), sec.kestAyar));
        assignin('base', 'gkKaynak', modlar{m,2});
        t0 = tic;
        try
            out = sim(mdl);
            R = gk_logOku(out, names, 0.005);
            K = okuKayit(out, kinfo.logs, R.t);
            M = metrik(R, K, D, dMax);
            T = iz(R, K);
            hataMsg = '';
        catch ME
            M = struct(); T = struct(); hataMsg = getReport(ME, 'basic');
        end
        sure = toc(t0);
        save(dosya, 'D', 'M', 'T', 'hiz', 'sure', 'hataMsg');
        if isempty(hataMsg)
            s = sprintf('koşu %2d %s: %5.1f s | x-3000 %7.1f m, apogee %6.1f m, h-href RMS %5.1f m, kanat maks %4.1f deg, Cm0 RMS %.3f', ...
                i, modlar{m,1}, sure, M.xHata, M.apogee, M.ehRms, M.dMax*180/pi, M.H(12,1));
        else
            s = sprintf('koşu %2d %s: HATA %s', i, modlar{m,1}, strtok(hataMsg, newline));
        end
        fprintf('%s\n', s);
        fid = fopen(ilerleme, 'a', 'n', 'UTF-8'); fprintf(fid, '%s  %s\n', char(datetime('now')), s); fclose(fid);
        if i == 0 && modlar{m,1} == 'g' && isempty(hataMsg)
            % nominal doğrulama: Faz 0 ile karşılaştır
            F0 = load(fullfile(E.resDir, 'faz0_referans.mat'), 'ref');
            n = min(numel(R.t), numel(F0.ref.t));
            fprintf('  koşu 0 g - Faz 0 maks fark: h %.3g m, theta %.3g deg, kanat %.3g rad, m_roket(model)-gkMnom %.3g kg\n', ...
                max(abs(R.h(1:n) - F0.ref.h(1:n))), max(abs(R.Theta(1:n) - F0.ref.Theta(1:n)))*180/pi, ...
                max(abs(R.Deflection_actual(1:n) - F0.ref.Deflection_actual(1:n))), ...
                max(abs(R.m_roket - interp1(mNom(:,1), mNom(:,2), R.t, 'linear', mNom(end,2)))));
        end
    end
end

%% Özet
ozet(E, dir5, dirG, nKosu, ad5, sec);
clear kapat
end

function k = ayarla(k, ayar)
% gk_kestiriciCfg çıktısında yalnız var olan alanları değiştirir (yazım hatası -> hata)
f = fieldnames(ayar);
for j = 1:numel(f)
    assert(isfield(k, f{j}), 'faz5_monteCarlo: kestirici ayarında %s alanı yok', f{j});
    k.(f{j}) = ayar.(f{j});
end
end

%% ========================================================================
function D = cekilis(i, cfg0, sekil)
% Çekiliş i. i = 0: nominal. ÖRNEK aralıklar (ekip onayı 2026-12-07).
% sekil: tablo şekil hatası katsayıları (ÖRNEK, 2026-12-08: her terim 1σ %3, ±%6 kırpık)
D.i = i;
D.cfg = cfg0;
kes = @(x, s) max(min(x, s), -s);
if i == 0
    D.mc = struct('kCN', 1, 'kFin', 1, 'dCP', 0, 'dm', 0, 'kP', 1, 'kT', 1, ...
                  'kTau', 1, 'dServo', 0, 'dRail', 0, 'sCN', [0 0], 'sFin', [0 0 0 0]);
    D.ruz = [6 0 0 1];
    return
end
rs = RandStream('mt19937ar', 'Seed', 1000 + i);
u = @() rand(rs); g = @() randn(rs);
s = 1000*i;                                          % sensör tohumları
D.cfg.imu.Seed  = cfg0.imu.Seed + s;
D.cfg.baro.Seed = cfg0.baro.Seed + s;
D.cfg.mag.Seed  = cfg0.mag.Seed + s;
D.cfg.gps.Seed  = cfg0.gps.Seed + s;
D.cfg.gnss.Seed = cfg0.gnss.Seed + s;
U10 = 10*u(); yon = 360*u(); p = 0.2*u();
D.ruz = [U10 yon p 1];
D.mc.kCN    = 1 + kes(0.05*g(), 0.10);               % CN0 ölçeği, 1σ %5, en çok ±%10
D.mc.kFin   = 1 + kes(0.05*g(), 0.10);               % kanat ΔCN/ΔCm ölçeği
D.mc.dCP    = kes(0.01*g(), 0.02);                   % [m] basınç merkezi, 1σ 1 cm, ±2 cm
D.mc.dm     = kes(0.1*g(), 0.2);                     % [kg] kuru kütle, ±0.2 kg
D.mc.kP     = 1 + kes(0.01*g(), 0.02);               % yakıt kütlesi ±%2
D.mc.kT     = 1 + kes(0.015*g(), 0.03);              % itki ±%3
D.mc.kTau   = 1 + 0.2*(2*u() - 1);                   % servo zaman sabiti ±%20 (düzgün)
D.mc.dServo = 0.5*(2*u() - 1)*pi/180;                % [rad] servo ofseti ±0.5 deg (düzgün)
D.mc.dRail  = 0.5*(2*u() - 1);                       % [deg] rampa açısı ±0.5 deg (düzgün)
D.mc.sCN = [0 0]; D.mc.sFin = [0 0 0 0];
if sekil
    rs2 = RandStream('mt19937ar', 'Seed', 2000 + i);  % ayrı akış: diğer çekilişler değişmez
    D.mc.sCN  = kes(0.03*randn(rs2, 1, 2), 0.06);    % [Mach eğimi, alpha doğrusalsızlığı]
    D.mc.sFin = kes(0.03*randn(rs2, 1, 4), 0.06);    % [Mach, |delta|, +/- asimetri, alpha*delta]
end
end

function q = eul2q(eul)
q = angle2quat(eul(3), eul(2), eul(1));              % NED -> gövde [w x y z]
if q(1) < 0, q = -q; end
end

function K = okuKayit(out, logs, tq)
K = struct();
for i = 1:numel(logs)
    ts = out.get(logs{i});
    x = squeeze(ts.Data); ti = ts.Time(:);
    if isvector(x), x = x(:); elseif size(x, 1) ~= numel(ti), x = x.'; end
    [tu, iu] = unique(ti, 'last');
    K.(erase(logs{i}, 'gke_')) = interp1(tu, double(x(iu, :)), tq + 1e-9, 'previous', 'extrap');
end
end

function wN = ruzgarK(ruz, h)
% gerçek rüzgârın kuzey bileşeni (NED, esen yöne doğru) h irtifasında
U = ruz(1)*(max(h, ruz(4))/10).^ruz(3);
wN = -U*cos(ruz(2)*pi/180);
end

function M = metrik(R, K, D, dMax)
r2d = 180/pi;
a = R.active_total > 0.5;
dt = median(diff(R.t));
M.tStop = R.t(end);
M.apogee = max(R.h);
M.xSon = R.Xe(end,1) - R.Xe(1,1);
M.xHata = M.xSon - 3000;
M.kBas = R.t(find(a, 1, 'first'));
eh = R.h - R.href; eg = (R.gamma - R.gamma_cmd)*r2d;
M.ehRms = rms(eh(a)); M.ehMax = max(abs(eh(a)));
M.egRms = rms(eg(a));
M.dMax = max(abs(R.Deflection_actual(a)));
dd = diff(R.Deflection_actual)./diff(R.t);
M.dRateRms = rms(dd(a(2:end)));
M.doyma = sum(a & abs(R.Deflection_actual) >= dMax - 1e-4)*dt;   % [s] kanat doymada
M.alfaMax = max(abs(R.AoA_signed(a)))*r2d;
it = find(R.itki > 1e-6, 1, 'last');
M.tbItki = R.t(min(it + 1, numel(R.t)));
M.tbKest = K.flags(end, 7);
M.gnss = K.flags(end, 4:5);
M.aero = K.flags(end, 8:9);
% kestirim - gerçek (kontrol aktifken): RMS, maks
c = K.ctrl;
wN = ruzgarK(D.ruz, R.h);
e = {'theta [deg]',      (c(:,1) - R.Theta)*r2d
     'q [deg/s]',        (c(:,2) - R.q)*r2d
     'gamma [deg]',      (c(:,4) - R.gamma)*r2d
     'h [m]',            c(:,5) - R.h
     'x [m]',            c(:,6) - R.Xe(:,1)
     'alpha [deg]',      (c(:,3) - R.AoA_signed)*r2d
     'Va [m/s]',         c(:,9) - R.V_air_mag
     'Mach [-]',         c(:,10) - R.Mach
     'rho [%]',          (c(:,11)./R.rho - 1)*100
     'rüzgâr K [m/s]',   K.nav(:,22) - wN
     'yanma bayrağı',    zeros(size(R.t))
     'Cm0 [-]',          K.Cm0 - K.gkt_Cm0};
M.Had = e(:,1);
M.H = zeros(size(e, 1), 2);
for i = 1:size(e, 1)
    x = e{i,2}(a);
    M.H(i,:) = [rms(x), max(abs(x))];
end
M.H(11,:) = [M.tbKest - M.tbItki, NaN];
% 3σ tutarlılığı: hatanın ±3σ içinde kaldığı aktif örnek oranı
s = K.sig;
M.ic3s = [mean(abs(e{1,2}(a)) <= 3*s(a,1)*r2d), mean(abs(e{4,2}(a)) <= 3*s(a,8)), ...
          mean(abs(e{5,2}(a)) <= 3*s(a,6)), mean(abs(e{10,2}(a)) <= 3*s(a,11))];
M.ic3sAd = {'theta', 'h', 'x', 'rüzgâr K'};
M.wNson = [K.nav(end,22), K.sig(end,11), wN(end)];
end

function T = iz(R, K)
% şekil için seyreltilmiş (20 ms) izler
j = 1:4:numel(R.t);
T.t = R.t(j); T.x = R.Xe(j,1) - R.Xe(1,1); T.h = R.h(j);
T.defl = R.Deflection_actual(j); T.eh = R.h(j) - R.href(j);
T.ea = (K.ctrl(j,3) - R.AoA_signed(j))*180/pi;
T.eCm0 = K.Cm0(j) - K.gkt_Cm0(j);
T.aktif = R.active_total(j) > 0.5;
end

%% ------------------------------------------------------------------------
function ozet(E, dir5, dirG, nKosu, ad5, sec)
r2d = 180/pi;
S = struct('k', {{}}, 'g', {{}});
idx = [];
gDosya = @(i) fullfile(dir5, sprintf('kosu%02d_g.mat', i));
if ~contains(sec.modlar, 'g')
    gDosya = @(i) fullfile(dirG, sprintf('kosu%02d_g.mat', i));   % g kestiriciden bağımsız
end
for i = 1:nKosu
    fk = fullfile(dir5, sprintf('kosu%02d_k.mat', i)); fg = gDosya(i);
    if ~exist(fk, 'file') || ~exist(fg, 'file'), continue; end
    A = load(fk); B = load(fg);
    if ~isempty(A.hataMsg) || ~isempty(B.hataMsg), fprintf('koşu %d hatalı, özete girmedi\n', i); continue; end
    S.k{end+1} = A; S.g{end+1} = B; idx(end+1) = i; %#ok<AGROW>
end
Z0 = cell(1, 2);
mk = 'kg';
for m = 1:2
    f = fullfile(dir5, sprintf('kosu00_%s.mat', mk(m)));
    if m == 2, f = gDosya(0); end
    if exist(f, 'file'), Z0{m} = load(f); end
end
n = numel(idx);
L = {};
L{end+1} = 'FAZ 5 - Monte Carlo: gerçek dünya rastgele, kestirici ve kontrolcü nominal';
if ~isempty(sec.etiket)
    f = fieldnames(sec.kestAyar); a = '';
    for j = 1:numel(f), a = [a sprintf(' %s=%s', f{j}, mat2str(sec.kestAyar.(f{j}), 3))]; end %#ok<AGROW>
    L{end+1} = sprintf('Kestirici varyantı "%s":%s', sec.etiket, a);
    if ~contains(sec.modlar, 'g'), L{end+1} = 'g koşuları results/faz5/ içinden (kestiriciden bağımsız)'; end
end
L{end+1} = sprintf('%d çekiliş, her biri iki kez: k = kontrolcü kestirimle (önerilen), g = kontrolcü gerçek değerle', n);
L{end+1} = 'ÖRNEK aralıklar: rüzgâr 10 m''de U(0,10) m/s, yön U(0,360) deg, üstel profil p U(0,0.2);';
L{end+1} = '  CN0 ve kanat ΔCN/ΔCm ölçeği 1σ %5 (±%10 kırpık); CP 1σ 1 cm (±2 cm); kuru kütle 1σ 0.1 kg (±0.2);';
L{end+1} = '  yakıt 1σ %1 (±%2); itki 1σ %1.5 (±%3); servo τ ±%20, ofset ±0.5 deg, rampa ±0.5 deg (düzgün);';
L{end+1} = '  sensör tohumları her çekilişte yeni.';
L{end+1} = '';
if ~isempty(Z0{1}) && ~isempty(Z0{2}) && isempty(Z0{1}.hataMsg) && isempty(Z0{2}.hataMsg)
    L{end+1} = sprintf('Koşu 0 (nominal, Faz 4 ile aynı dünya): k x-3000 %.1f m, apogee %.1f m | g x-3000 %.1f m, apogee %.1f m', ...
        Z0{1}.M.xHata, Z0{1}.M.apogee, Z0{2}.M.xHata, Z0{2}.M.apogee);
    L{end+1} = '';
end
if n == 0
    yaz(E, L, ad5); return
end
P = parametreler(S.k);
pAd = {'U10 [m/s]', 'yön [deg]', 'p', 'rüzgâr K [m/s]', 'rüzgâr D [m/s]', 'kCN', 'kFin', 'dCP [cm]', ...
       'dm [kg]', 'kP', 'kT', 'kTau', 'servo ofs [deg]', 'rampa [deg]'};
L{end+1} = 'Çekilişler:';
L{end+1} = ['  koşu ' sprintf('%9s', pAd{:})];
for j = 1:n, L{end+1} = sprintf('  %4d %s', idx(j), sprintf('%9.3f', P(j,:))); end %#ok<AGROW>
L{end+1} = '';

mt = {'yer teması x - 3000 [m]', @(M) M.xHata
      '|x - 3000| [m]',          @(M) abs(M.xHata)
      'apogee [m]',              @(M) M.apogee
      'h - h_ref RMS [m]',       @(M) M.ehRms
      'h - h_ref maks [m]',      @(M) M.ehMax
      'gamma - gamma_cmd RMS [deg]', @(M) M.egRms
      'kanat maks [deg]',        @(M) M.dMax*r2d
      'kanat doymada [s]',       @(M) M.doyma
      'kanat hızı RMS [deg/s]',  @(M) M.dRateRms*r2d
      '|alpha| maks [deg]',      @(M) M.alfaMax
      'theta hata RMS [deg]',    @(M) M.H(1,1)
      'h hata RMS [m]',          @(M) M.H(4,1)
      'x hata RMS [m]',          @(M) M.H(5,1)
      'alpha hata RMS [deg]',    @(M) M.H(6,1)
      'alpha hata maks [deg]',   @(M) M.H(6,2)
      'Va hata RMS [m/s]',       @(M) M.H(7,1)
      'rüzgâr K hata RMS [m/s]', @(M) M.H(10,1)
      'Cm0 hata RMS [-]',        @(M) M.H(12,1)
      'Cm0 hata maks [-]',       @(M) M.H(12,2)
      'yanma sonu kest.-gerçek [s]', @(M) M.H(11,1)
      'theta ±3σ içinde [%]',    @(M) 100*M.ic3s(1)
      'h ±3σ içinde [%]',        @(M) 100*M.ic3s(2)
      'x ±3σ içinde [%]',        @(M) 100*M.ic3s(3)
      'rüzgâr K ±3σ içinde [%]', @(M) 100*M.ic3s(4)
      'GNSS ret [adet]',         @(M) M.gnss(2)
      'aero kabul [adet]',       @(M) M.aero(1)
      'aero ret [adet]',         @(M) M.aero(2)};
V = struct();
for m = 'kg'
    V.(m) = zeros(n, size(mt, 1));
    for j = 1:n
        for q = 1:size(mt, 1), V.(m)(j,q) = mt{q,2}(S.(m){j}.M); end
    end
end
L{end+1} = sprintf('  %-30s | %-38s | %-38s', '', 'k: kestirimle (ort / std / min / maks)', 'g: gerçek değerle');
for q = 1:size(mt, 1)
    L{end+1} = sprintf('  %-30s | %8.3f %8.3f %8.3f %8.3f   | %8.3f %8.3f %8.3f %8.3f', mt{q,1}, ...
        istat(V.k(:,q)), istat(V.g(:,q))); %#ok<AGROW>
end
L{end+1} = '';
L{end+1} = 'Koşu koşu (k / g):';
L{end+1} = sprintf('  %4s %17s %15s %15s %13s %11s %11s %11s', 'koşu', 'x-3000 [m]', 'apogee [m]', 'h-href RMS', 'kanat maks', 'doyma [s]', 'alfa h. RMS', 'Cm0 h. RMS');
for j = 1:n
    L{end+1} = sprintf('  %4d %8.1f/%8.1f %7.1f/%7.1f %7.1f/%7.1f %6.1f/%6.1f %5.2f/%5.2f %11.3f %11.3f', idx(j), ...
        V.k(j,1), V.g(j,1), V.k(j,3), V.g(j,3), V.k(j,4), V.g(j,4), V.k(j,7), V.g(j,7), V.k(j,8), V.g(j,8), ...
        V.k(j,14), V.k(j,18)); %#ok<AGROW>
end
L{end+1} = '';
L{end+1} = 'Fark k - g (aynı dünya, eşli): ort / std / min / maks';
for q = [1 2 4 6 7 8]
    L{end+1} = sprintf('  %-30s   %8.3f %8.3f %8.3f %8.3f', mt{q,1}, istat(V.k(:,q) - V.g(:,q))); %#ok<AGROW>
end
L{end+1} = '';
L{end+1} = sprintf('Parametre - sonuç korelasyonu (k koşuları, n = %d; |r| > 0.44 -> p < 0.05):', n);
sec = [1 4 7 8 14 18];
L{end+1} = ['  ' sprintf('%-17s', '') sprintf('%11s', pAd{:})];
for q = sec
    r = zeros(1, size(P, 2));
    for c = 1:size(P, 2)
        cc = corrcoef(P(:,c), V.k(:,q)); r(c) = cc(1,2);
    end
    L{end+1} = ['  ' sprintf('%-17.17s', mt{q,1}) sprintf('%11.2f', r)]; %#ok<AGROW>
end
L{end+1} = sprintf('  (g koşularında |x-3000| ile korelasyon: kCN %.2f, rüzgâr K %.2f)', ...
    kor(P(:,6), V.g(:,2)), kor(P(:,4), V.g(:,2)));
yaz(E, L, ad5);

%% Şekil
f = figure('Visible', 'off', 'Position', [100 100 1500 900]);
tl = tiledlayout(f, 2, 3, 'TileSpacing', 'compact');
title(tl, sprintf('Faz 5 - Monte Carlo, %d çekiliş (k: kontrolcü kestirimle, g: gerçek değerle)', n));
nexttile; hold on;
for j = 1:n
    plot(S.g{j}.T.x, S.g{j}.T.h, 'Color', [0.7 0.7 0.7]);
    plot(S.k{j}.T.x, S.k{j}.T.h, 'Color', [0 0.45 0.74]);
end
plot(3000, 0, 'rx', 'MarkerSize', 12, 'LineWidth', 2); grid on; xlabel('x [m]'); ylabel('h [m]');
title('Yörüngeler (mavi k, gri g)');
nexttile; plot(V.g(:,1), V.k(:,1), 'o'); hold on;
lim = [min([V.g(:,1); V.k(:,1)]) max([V.g(:,1); V.k(:,1)])] + [-5 5];
plot(lim, lim, 'k:'); grid on; axis equal; xlim(lim); ylim(lim);
xlabel('g: x - 3000 [m]'); ylabel('k: x - 3000 [m]'); title('Yer teması hatası, eşli');
nexttile; plot(V.g(:,4), V.k(:,4), 'o'); hold on;
lim = [0 max([V.g(:,4); V.k(:,4)])*1.1]; plot(lim, lim, 'k:'); grid on; axis equal; xlim(lim); ylim(lim);
xlabel('g [m]'); ylabel('k [m]'); title('h - h_{ref} RMS, eşli');
nexttile; hold on;
for j = 1:n, plot(S.k{j}.T.t(S.k{j}.T.aktif), S.k{j}.T.ea(S.k{j}.T.aktif)); end
grid on; xlabel('t [s]'); ylabel('[deg]'); title('\alpha kestirim - gerçek (k, kontrol aktif)');
nexttile; hold on;
for j = 1:n, plot(S.k{j}.T.t(S.k{j}.T.aktif), S.k{j}.T.eCm0(S.k{j}.T.aktif)); end
grid on; xlabel('t [s]'); ylabel('[-]'); title('Kontrolcünün Cm0 hatası (k)');
nexttile; scatter(P(:,6), V.k(:,18), 40, P(:,8), 'filled'); cb = colorbar; cb.Label.String = 'dCP [cm]';
grid on; xlabel('kCN'); ylabel('Cm0 hata RMS'); title('Cm0 hatası - tablo hatası (k)');
exportgraphics(f, fullfile(E.resDir, [ad5 '_monteCarlo.png']), 'Resolution', 130);
close(f);
save(fullfile(E.resDir, [ad5 '_monteCarlo.mat']), 'idx', 'P', 'pAd', 'V', 'mt');
fprintf('Kaydedildi: %s\n', E.resDir);
end

function P = parametreler(Sk)
n = numel(Sk); P = zeros(n, 14);
for j = 1:n
    D = Sk{j}.D; r = D.ruz; c = D.mc;
    P(j,:) = [r(1) r(2) r(3) -r(1)*cosd(r(2)) -r(1)*sind(r(2)) c.kCN c.kFin c.dCP*100 ...
              c.dm c.kP c.kT c.kTau c.dServo*180/pi c.dRail];
end
end

function v = istat(x)
v = [mean(x) std(x) min(x) max(x)];
end

function r = kor(a, b)
cc = corrcoef(a, b); r = cc(1,2);
end

function yaz(E, L, ad5)
fprintf('%s\n', strjoin(L, newline));
fid = fopen(fullfile(E.resDir, [ad5 '_ozet.txt']), 'w', 'n', 'UTF-8');
fprintf(fid, '%s\n', strjoin(L, newline));
fclose(fid);
end
