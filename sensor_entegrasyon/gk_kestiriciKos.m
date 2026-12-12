function O = gk_kestiriciKos(k, sens, tEnd, tq)
%GK_KESTIRICIKOS GKInsGnss'i kayıtlı sensör verisiyle (Faz 2) çevrimdışı çalıştırır.
%
%   O = gk_kestiriciKos(k, sens, tEnd, tq)
%     k    - gk_kestiriciCfg() yapısı
%     sens - faz2_sensorler.mat içindeki sens (her sensörün geçerli örnekleri ve zamanları)
%            sens.aux (isteğe bağlı): t, m [kg], delta [rad] - aerodinamik ölçüm için kütle tablosu
%            ve kanat açısı (Faz 2 kaydında modelin m_roket ve Deflection_actual sinyalleri)
%     tEnd - uçuş sonu [s]
%     tq   - çıkışların istendiği zaman ızgarası (ör. model 5 ms ızgarası)
%
%   Sensör örnekleri Simulink'teki gibi 2 kHz taban ızgarasına yerleştirilir (valid bayrakları);
%   kestirici her taban adımında değil, en az bir sensörün yeni örneği olan adımlarda çağrılır
%   (diğer adımlarda çıkışlar zaten değişmez).
%
%   O.ctrl, O.nav, O.sig, O.flags - tq ızgarasında ("önceki değer" tutularak)
%   O.sure - koşu süresi [s], O.nCagri - çağrı sayısı

dtB = 0.0005;
Ng = round(tEnd/dtB) + 1;
tg = (0:Ng-1).'*dtB;
ix = @(t) min(max(round(t/dtB) + 1, 1), Ng);
imuV = false(Ng, 1); dTh = zeros(Ng, 3); dV = zeros(Ng, 3);
i = ix(sens.imu.t); imuV(i) = true; dTh(i,:) = sens.imu.dTheta; dV(i,:) = sens.imu.dVel;
baroV = false(Ng, 1); pr = zeros(Ng, 1);
i = ix(sens.baro.t); baroV(i) = true; pr(i) = sens.baro.press;
magV = false(Ng, 1); Bm = zeros(Ng, 3);
i = ix(sens.mag.t); magV(i) = true; Bm(i,:) = sens.mag.B;
gnV = false(Ng, 1); fx = false(Ng, 1); tEp = zeros(Ng, 1); pN = zeros(Ng, 3); vN = zeros(Ng, 3);
i = ix(sens.gnss.t); gnV(i) = true; fx(i) = sens.gnss.fixOk; tEp(i) = sens.gnss.tEpoch;
pN(i,:) = sens.gnss.posNed; vN(i,:) = sens.gnss.velNed;
if isfield(sens, 'aux')
    mg = interp1(sens.aux.t, sens.aux.m, tg, 'previous', 'extrap');
    dg = interp1(sens.aux.t, sens.aux.delta, tg, 'previous', 'extrap');
else
    mg = nan(Ng, 1); dg = zeros(Ng, 1);
end

est = GKInsGnss('Cfg', k);
act = find(imuV | baroV | magV | gnV);
na = numel(act);
Oc = zeros(na, 12); On = zeros(na, 26); Os = zeros(na, 15); Of = zeros(na, 9);
t0 = tic;
for j = 1:na
    i = act(j);
    [Oc(j,:), On(j,:), Os(j,:), Of(j,:)] = est(tg(i), imuV(i), dTh(i,:), dV(i,:), baroV(i), pr(i), ...
        magV(i), Bm(i,:), gnV(i), fx(i), tEp(i), pN(i,:), vN(i,:), mg(i), dg(i));
end
O.sure = toc(t0);
O.nCagri = na;
tO = tg(act);
at = @(X) fillmissing(interp1(tO, X, tq(:) + 1e-9, 'previous', 'extrap'), 'next');
O.t = tq(:);
O.ctrl = at(Oc); O.nav = at(On); O.sig = at(Os); O.flags = at(Of);
O.ctrlAd = {'Theta', 'q', 'AoA', 'gamma', 'h', 'x', 'u_air', 'W_air', 'Va', 'Mach', 'rho', 'qbar'};
end
