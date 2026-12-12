function faz5_tani(kosular)
%FAZ5_TANI Monte Carlo'da kestirimle bozulan çekilişlerin tanısı (Faz 5).
%
%   faz5_tani([17 4 19])
%   Çekilişin dünyası results/faz5/kosuNN_k.mat içindeki D'den alınır; her varyantta bir
%   şey değiştirilir:
%     k            : Monte Carlo koşusunun tekrarı (aynı sonucu vermeli)
%     k Cm0 gerçek : kontrolcünün yalnız Cm0 girişi gerçek (bozuk tablolarla hesaplanmış)
%     g Cm0 kest.  : kontrolcü gerçek değerle, yalnız Cm0 kestirim zincirinden (nominal tablo)
%     k kFin=1     : kanat tablosu hatası yok
%     k servo nom. : servo zaman sabiti ve ofseti nominal
%     k CN,CP nom. : CN0 ölçeği ve CP kayması yok
%     k tablo bilin.: bozuk tablolar kestiriciye ve kontrolcüye de veriliyor (tablo bilgisi
%                    kusursuz; kalan fark yalnız sensör/kestirim)
%   Çıktı: results/faz5_tani.txt, results/faz5_tani.mat

if nargin < 1, kosular = [17 4 19]; end
E = gk_ortam();
mdl = E.mdl;
dir5 = fullfile(E.resDir, 'faz5');
cfg0 = gk_sensorCfg();
assignin('base', 'gkCfg', cfg0);
load_system(fullfile(E.modelDir, [mdl '.slx']));
kapat = onCleanup(@() close_system(mdl, 0));
eulNom = evalin('base', get_param([mdl '/6DOF (Quaternion)'], 'eul_0'));
aero0 = gk_aeroTablo();
tabAd = {'CN_table', 'dCN_table', 'dCm_table', 'CP_table'};
tab0 = cellfun(@(n) evalin('base', n), tabAd, 'UniformOutput', false);
geriYukle = onCleanup(@() cellfun(@(n, v) assignin('base', n, v), tabAd, tab0));

tb = evalin('base', 'time'); th = evalin('base', 'thrust');
mR = evalin('base', 'm_rocket'); mP = evalin('base', 'm_propellant'); It = evalin('base', 'I_total');
tt = (0:0.0005:4).';
thr = interp1(tb, th, tt, 'linear', 'extrap'); thr = thr.*(thr > 0);
kalan = mP - cumtrapz(tt, thr*mP/It);
assignin('base', 'gkMnom', [tt, mR + kalan.*(kalan > 0); 60, mR + max(kalan(end), 0)]);

A0 = load(fullfile(dir5, sprintf('kosu%02d_k.mat', kosular(1))));
assignin('base', 'gkMC', gk_mcAlan(A0.D.mc)); assignin('base', 'gkRuzgar', A0.D.ruz);
assignin('base', 'gkEst', gk_kestiriciCfg(cfg0, A0.hiz, aero0));
assignin('base', 'gkKaynak', 1);
names = gk_logla(mdl);
gk_sensorEkle(mdl, 'gkCfg');
kinfo = gk_kontrolEkle(mdl, 'gkEst', 'gkKaynak');
gk_mcBelirsizlik(mdl, 'gkMC', 'gkRuzgar', 'gkMnom');
set_param(mdl, 'FixedStep', '0.0005');
dMax = evalin('base', 'delta_max');

c13 = ones(1, 19); c13(13) = 0;
g13 = zeros(1, 19); g13(13) = 1;
Vad = {'k', 'k Cm0 gerçek', 'g Cm0 kest.', 'k kFin=1', 'k servo nom.', 'k CN,CP nom.', 'k tablo bilin.'};
L = {'FAZ 5 tanı - kestirimle bozulan çekilişler', ''};
S = struct([]);
for i = kosular
    A = load(fullfile(dir5, sprintf('kosu%02d_k.mat', i)));
    Bg = load(fullfile(dir5, sprintf('kosu%02d_g.mat', i)));
    D = A.D;
    L{end+1} = sprintf('Çekiliş %d: U10 %.1f m/s yön %.0f deg | kCN %.3f kFin %.3f dCP %.2f cm | kTau %.2f servo ofs %.2f deg | kT %.3f dm %.2f kg', ...
        i, D.ruz(1), D.ruz(2), D.mc.kCN, D.mc.kFin, D.mc.dCP*100, D.mc.kTau, D.mc.dServo*180/pi, D.mc.kT, D.mc.dm); %#ok<AGROW>
    L{end+1} = sprintf('  MC sonucu: k x-3000 %.1f m | g x-3000 %.1f m', A.M.xHata, Bg.M.xHata); %#ok<AGROW>
    L{end+1} = sprintf('  %-15s %9s %9s %10s %9s %9s %10s %10s %10s', 'varyant', 'x-3000', 'apogee', 'h-href RMS', 'kanat', 'doyma', 'alfa h.RMS', 'Cm0 h.RMS', 'theta h.RMS'); %#ok<AGROW>
    for v = 1:numel(Vad)
        mc = D.mc; mod = 1; aero = aero0;
        cellfun(@(n, x) assignin('base', n, x), tabAd, tab0);
        switch Vad{v}
            case 'k Cm0 gerçek', mod = c13;
            case 'g Cm0 kest.',  mod = g13;
            case 'k kFin=1',     mc.kFin = 1; mc.sFin = [0 0 0 0];
            case 'k servo nom.', mc.kTau = 1; mc.dServo = 0;
            case 'k CN,CP nom.', mc.kCN = 1; mc.sCN = [0 0]; mc.dCP = 0;
            case 'k tablo bilin.'
                mA = gk_mcAlan(mc);
                assignin('base', 'CN_table', tab0{1}.*mA.fCN);
                assignin('base', 'dCN_table', tab0{2}.*mA.fFin);
                assignin('base', 'dCm_table', tab0{3}.*mA.fFin);
                assignin('base', 'CP_table', tab0{4} + mc.dCP/0.0254);
                aero = gk_aeroTablo();
                mc.kCN = 1; mc.kFin = 1; mc.sCN = [0 0]; mc.sFin = [0 0 0 0]; mc.dCP = 0;
        end
        assignin('base', 'gkCfg', D.cfg);
        assignin('base', 'gkMC', gk_mcAlan(mc));
        assignin('base', 'gkRuzgar', D.ruz);
        assignin('base', 'gkEst', gk_kestiriciCfg(D.cfg, A.hiz, aero));
        assignin('base', 'gkKaynak', mod);
        out = sim(mdl);
        R = gk_logOku(out, names, 0.005);
        K = okuKayit(out, kinfo.logs, R.t);
        M = metrik(R, K, dMax);
        s = sprintf('  %-15s %9.1f %9.1f %10.1f %9.1f %9.2f %10.3f %10.3f %10.3f', Vad{v}, M.xHata, M.apogee, M.ehRms, ...
            M.dMax*180/pi, M.doyma, M.aRms, M.cRms, M.thRms);
        fprintf('%d %s\n', i, s);
        L{end+1} = s; %#ok<AGROW>
        M.i = i; M.v = Vad{v}; M.T = iz(R, K);
        if isempty(S), S = M; else, S(end+1) = M; end %#ok<AGROW>
    end
    L{end+1} = ''; %#ok<AGROW>
    save(fullfile(E.resDir, 'faz5_tani.mat'), 'S', 'Vad', 'kosular');
end
cellfun(@(n, x) assignin('base', n, x), tabAd, tab0);
fid = fopen(fullfile(E.resDir, 'faz5_tani.txt'), 'w', 'n', 'UTF-8');
fprintf(fid, '%s\n', strjoin(L, newline)); fclose(fid);
fprintf('%s\n', strjoin(L, newline));
clear kapat geriYukle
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

function M = metrik(R, K, dMax)
r2d = 180/pi;
a = R.active_total > 0.5;
dt = median(diff(R.t));
M.xHata = R.Xe(end,1) - R.Xe(1,1) - 3000;
M.apogee = max(R.h);
M.ehRms = rms(R.h(a) - R.href(a));
M.dMax = max(abs(R.Deflection_actual(a)));
M.doyma = sum(a & abs(R.Deflection_actual) >= dMax - 1e-4)*dt;
M.aRms = rms(K.ctrl(a,3) - R.AoA_signed(a))*r2d;
M.cRms = rms(K.Cm0(a) - K.gkt_Cm0(a));
M.thRms = rms(K.ctrl(a,1) - R.Theta(a))*r2d;
end

function T = iz(R, K)
j = 1:4:numel(R.t);
T.t = R.t(j); T.aktif = R.active_total(j) > 0.5;
T.ea = (K.ctrl(j,3) - R.AoA_signed(j))*180/pi;
T.eth = (K.ctrl(j,1) - R.Theta(j))*180/pi;
T.cm0k = K.Cm0(j); T.cm0g = K.gkt_Cm0(j);
T.defl = R.Deflection_actual(j)*180/pi;
T.alfa = R.AoA_signed(j)*180/pi;
T.eh = R.h(j) - R.href(j);
end
