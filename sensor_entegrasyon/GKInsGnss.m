classdef GKInsGnss < matlab.System
    %GKINSGNSS INS/GNSS kestiricisi (hata-durumlu EKF) - SonModel kontrolcüsü için.
    %
    %   est = GKInsGnss('Cfg', gk_kestiriciCfg(gkCfg, hiz));
    %   [ctrl, nav, sig, flags] = est(t, imuV, dTheta, dVel, baroV, press, magV, B, ...
    %                                 gnssV, fixOk, tEpoch, posNed, velNed, m, delta)
    %
    %   Taban hızda (2 kHz) çağrılır; girişler RocketSensorLib bloklarının çıkışlarıdır,
    %   her sensör yalnızca kendi valid bayrağı 1 olduğunda işlenir. MATLAB'da (çevrimdışı)
    %   ve Simulink MATLAB System bloğunda aynı şekilde çalışır.
    %
    %   Girişler
    %     t                  [s]   benzetim zamanı
    %     imuV, dTheta, dVel       ADIS16470: delta açı [rad] ve delta hız [m/s] (gövde, 1 kHz)
    %     baroV, press             BMP581 basıncı [Pa]
    %     magV, B                  RM3100 alanı [uT] (ham; kalibrasyon burada uygulanır)
    %     gnssV, fixOk, tEpoch, posNed, velNed   MAX-M10N-10B (posNed rampa orijinli NED)
    %     m                  [kg]  roket kütlesi (kütle tablosu; aerodinamik ölçüm için)
    %     delta              [rad] kanat açısı (servo komutu + servo modeli; aerodinamik ölçüm için)
    %
    %   Çıkışlar
    %     ctrl  1x12 [Theta q AoA gamma h x u_air W_air Va Mach rho qbar]
    %           Model sinyalleriyle aynı tanımlar. u_air/W_air = C_bn*(v - rüzgâr), rüzgâr kestirilen
    %           durum (Cfg.useAero) ya da sabit Cfg.windNed; AoA = atan2(W_air, u_air).
    %           q: son qAvgN gyro örneğinin ortalaması (bias düzeltilmiş)
    %           rho = ölçülen baro basıncı / (R*T), T = rampa sıcaklığı - 0.0065*h (ISA eğimi)
    %     nav   1x26 [q_nb(4) v_ned(3) p_ned(3) bg(3) ba(3) bp(3) bh cp wN wE eCN eFin d0]
    %     sig   1x15 1 sigma: [Theta yaw vN vE vD pN pE pD bh cp wN wE eCN eFin d0]
    %     flags 1x9  [kalkış algılandı, kalkış zamanı, GNSS yaşı (s), kabul edilen GNSS,
    %                 reddedilen GNSS, yanma sonu algılandı, yanma sonu zamanı,
    %                 kabul edilen / reddedilen aerodinamik ölçüm]
    %           Yanma sonu: kalkıştan en az burnMinT sonra eksenel özgül kuvvet (bias düzeltilmiş)
    %           burnN örnek boyunca burnAcc altında (itki < sürükleme). Uçuş bilgisayarının
    %           yapabileceği algılama; SonModel'in Reference_Trajectory'si gerçek itki yerine
    %           bunu kullanabilsin diye.
    %
    %   Hata durumu (25): phi(3, NED, C_gerçek = (I+[phi x]) C_kestirim), dv(3), dp(3),
    %   dbg(3), dba(3), dbp(3) GNSS konum biası (Gauss-Markov), dbh baro biası,
    %   dcp baro statik port katsayısı (p_ölçülen = p + cp*qbar), dw(2) yatay rüzgâr K/D
    %   (rastgele yürüyüş), eCN, eFin (CN0 ve kanat ΔCN tablosu ölçek hatası, Gauss-Markov),
    %   d0 (servo ofseti, sabit). Son üçü yalnız Cfg.aeroParState açıkken kestirilir
    %   (kapalıyken başlangıç belirsizliği 0 - davranış adım 3 öncesiyle aynı).
    %   Dünya: dönmeyen düz Dünya, sabit g (SonModel ile aynı).
    %
    %   Ölçümler
    %     GNSS konum + hız: tEpoch anındaki kestirimle karşılaştırılır (durum geçmişi), NIS kapısı
    %     Baro: rampa basıncına göre ISA yüksekliği; havalandırma gecikmesi kadar geçmişle
    %           karşılaştırılır; port hatası cp*qbar/(rho*g) durum olarak kestirilir
    %     Mag: yalnız yön (yaw), 10 Hz - eğim (pitch/roll) bilgisine karışmaz
    %     Rampa: kalkış algılanana ve |f| ~ g iken sıfır hız + bilinen konum
    %     Başlangıç: rampa ivme ortalaması (Cfg.padAcc) bir kez ölçüm olarak işlenir
    %     Aerodinamik (hücum açısı): raydan çıktıktan sonra gövde-z özgül kuvveti
    %           f_z = -qbar*S*((1+eCN)*CN0(alpha, M) + (1+eFin)*dCN_kanat(alpha, delta+d0, M))/m
    %           (RASAero/KTS tabloları, Cfg.aero). Hava hızı = v - rüzgâr olduğundan alpha'yı
    %           havaya göre ölçer ve rüzgârı gözlenebilir kılar. Jacobian sayısal türevle.
    %           Tablo/servo belirsizliği: durum (aeroParState), ölçüm gürültüsü (aeroParNoise,
    %           aeroTauRel) veya kanat kapısı (aeroFinMax) ile.

    properties (Nontunable)
        %Cfg gk_kestiriciCfg() yapısı
        Cfg = struct()
        %SampleTime Simulink örnekleme zamanı [s] (-1: kalıtılan; modelde 1/2000)
        SampleTime = -1
    end

    properties (Constant, Access = private)
        NX = 25
    end

    properties (Access = private)
        pC; pV; pP; pBg; pBa; pBp; pBh; pCp; pW; pPar; pDprev; pCov
        pFbuf; pFi; pAeroCnt; pNaero; pRaero; pGiCN; pGiDCN
        pTimu; pLaunched; pLaunchCnt; pTLaunch; pZuptCnt
        pBurn; pBurnCnt; pTBurn
        pHistT; pHistP; pHistV; pHistI; pHistN
        pPpad; pPpadN; pPbaro; pTmagLast; pTepLast
        pWbuf; pWi; pF
        pNacc; pNrej; pRejRun; pTgnss
        pCtrl; pSig
    end

    methods
        function obj = GKInsGnss(varargin)
            setProperties(obj, nargin, varargin{:});
        end
    end

    methods (Access = protected)
        function setupImpl(obj, varargin)
            c = obj.Cfg;
            if c.useAero
                A = c.aero;
                obj.pGiCN = griddedInterpolant({A.CN_alpha(:), A.CN_Mach(:)}, A.CN_table, 'linear', 'linear');
                obj.pGiDCN = griddedInterpolant({A.KTS_alpha(:), A.KTS_delta(:), A.KTS_Mach(:)}, ...
                    A.dCN_table, 'linear', 'linear');
            end
        end

        function resetImpl(obj)
            c = obj.Cfg;
            obj.pC = c.C0; obj.pV = zeros(3,1); obj.pP = c.padNed(:);
            obj.pBg = zeros(3,1); obj.pBa = zeros(3,1); obj.pBp = zeros(3,1);
            obj.pBh = 0; obj.pCp = 0; obj.pW = reshape(c.windNed(1:2), 2, 1);
            obj.pPar = zeros(3, 1); obj.pDprev = NaN;
            P0par = c.aeroParSig*double(c.useAero && c.aeroParState);
            obj.pCov = diag([c.P0att c.P0vel c.P0pos c.P0bg c.P0ba c.P0bp c.P0bh c.P0cp c.P0wind P0par].^2);
            obj.pFbuf = repmat([0; 0; -c.g], 1, c.aeroN); obj.pFi = 0;
            obj.pAeroCnt = 0; obj.pNaero = 0; obj.pRaero = 0;
            obj.pTimu = -1; obj.pLaunched = false; obj.pLaunchCnt = 0; obj.pTLaunch = -1;
            obj.pZuptCnt = 0;
            obj.pBurn = false; obj.pBurnCnt = 0; obj.pTBurn = -1;
            obj.pHistT = -inf(c.histLen, 1); obj.pHistP = zeros(c.histLen, 3);
            obj.pHistV = zeros(c.histLen, 3); obj.pHistI = 0; obj.pHistN = 0;
            obj.pPpad = NaN; obj.pPpadN = 0; obj.pPbaro = NaN; obj.pTmagLast = -inf;
            obj.pTepLast = -inf;
            obj.pWbuf = zeros(3, c.qAvgN); obj.pWi = 0; obj.pF = [0; 0; -c.g];
            obj.pNacc = 0; obj.pNrej = 0; obj.pRejRun = 0; obj.pTgnss = -inf;
            obj.pCtrl = zeros(1, 12); obj.pSig = zeros(1, 15);
            if ~isempty(c.padAcc)
                % Rampa ivme ortalaması ölçüm olarak: f_ölçülen = C_bn*f_n + b_a
                % (eğim hatası ile ivme biası arasındaki bağı kurar; yerçekimi yönündeki
                %  bias bileşenini kestirir)
                fn = [0; 0; -c.g];
                H = zeros(3, obj.NX); H(:, 1:3) = c.C0.'*skew(fn); H(:, 13:15) = eye(3);
                z = c.padAcc(:) - (c.C0.'*fn + obj.pBa);
                correct(obj, H, z, c.padAccSig^2*eye(3));
            end
            computeOutputs(obj);
        end

        function [ctrl, nav, sig, flags] = stepImpl(obj, t, imuV, dTh, dV, baroV, press, ...
                magV, B, gnssV, fixOk, tEp, posN, velN, m, delta)
            c = obj.Cfg;
            if imuV > 0.5
                dt = t - obj.pTimu;
                if obj.pTimu < 0 || dt <= 0 || dt > 10*c.imuDt
                    dt = c.imuDt;
                end
                obj.pTimu = t;
                propagate(obj, dTh(:), dV(:), dt);
                launchLogic(obj, t, dt);
                burnoutLogic(obj, t, dt);
                pushHist(obj, t);
                if ~obj.pLaunched && abs(norm(obj.pF) - c.g) < c.zuptTol
                    obj.pZuptCnt = obj.pZuptCnt + 1;
                    if obj.pZuptCnt >= c.zuptEvery
                        obj.pZuptCnt = 0;
                        padUpdate(obj);
                    end
                end
                if c.useAero
                    aeroUpdate(obj, m, delta);
                end
            end
            if baroV > 0.5
                baroUpdate(obj, t, press);
            end
            if magV > 0.5 && c.useMag
                magUpdate(obj, t, B(:));
            end
            if gnssV > 0.5 && fixOk > 0.5 && tEp > obj.pTepLast
                obj.pTepLast = tEp;
                gnssUpdate(obj, t, tEp, posN(:), velN(:));
            end
            computeOutputs(obj);
            ctrl = obj.pCtrl;
            nav = [dcm2q(obj.pC.'), obj.pV.', obj.pP.', obj.pBg.', obj.pBa.', obj.pBp.', obj.pBh, obj.pCp, obj.pW.', obj.pPar.'];
            sig = obj.pSig;
            flags = [double(obj.pLaunched), obj.pTLaunch, min(t - obj.pTgnss, 999), obj.pNacc, obj.pNrej, ...
                     double(obj.pBurn), obj.pTBurn, obj.pNaero, obj.pRaero];
        end

        %% ---------------- Yayılım ----------------
        function propagate(obj, dTh, dV, dt)
            c = obj.Cfg;
            n = obj.NX;
            wdt = dTh - obj.pBg*dt;
            dvb = dV - obj.pBa*dt;
            Cold = obj.pC;
            Cmid = Cold*rodr(wdt/2);
            Cn = Cold*rodr(wdt);
            obj.pC = 1.5*Cn - 0.5*(Cn*Cn.')*Cn;          % ortonormallik
            vOld = obj.pV;
            obj.pV = vOld + Cmid*dvb + [0; 0; c.g]*dt;
            obj.pP = obj.pP + 0.5*(vOld + obj.pV)*dt;
            f = dvb/dt;
            obj.pF = f;
            obj.pWi = mod(obj.pWi, c.qAvgN) + 1;
            obj.pWbuf(:, obj.pWi) = wdt/dt;
            obj.pFi = mod(obj.pFi, c.aeroN) + 1;
            obj.pFbuf(:, obj.pFi) = f;

            I3 = eye(3);
            F = zeros(n);
            F(1:3, 10:12) = -Cmid;
            F(4:6, 1:3)   = -skew(Cmid*f);
            F(4:6, 13:15) = -Cmid;
            F(7:9, 4:6)   = I3;
            F(16:18, 16:18) = -I3/c.bpTau;
            F(23, 23) = -1/c.aeroParTau(1);
            F(24, 24) = -1/c.aeroParTau(2);
            Fd = F*dt;
            Phi = eye(n) + Fd + 0.5*(Fd*Fd);
            % gyro g-duyarlılığı: rampada CBE 1 g'deki payı sıfırladı; uçuşta Gs*(f - f_rampa) kalır
            fg = norm(f - c.C0.'*[0; 0; -c.g])/c.g0;
            qphi = c.gyroND^2 + (c.gyroGs*fg)^2*c.errTau;
            qv   = c.accND^2 + (c.accSf*norm(f))^2*c.errTau;
            qpar = 2*c.aeroParSig(1:2).^2./c.aeroParTau*double(c.useAero && c.aeroParState);
            qd = [qphi*[1 1 1], qv*[1 1 1], 0 0 0, c.bgRW*[1 1 1], c.baRW*[1 1 1], ...
                  2*c.bpSig.^2/c.bpTau, c.bhRW, c.cpRW, c.windRW*[1 1], qpar, 0]*dt;
            P = Phi*obj.pCov*Phi.';
            P(1:n+1:end) = P(1:n+1:end) + qd;
            obj.pCov = 0.5*(P + P.');
        end

        function launchLogic(obj, t, dt)
            c = obj.Cfg;
            if obj.pLaunched, return; end
            if norm(obj.pF) > c.launchAcc
                obj.pLaunchCnt = obj.pLaunchCnt + 1;
            else
                obj.pLaunchCnt = 0;
            end
            if obj.pLaunchCnt >= c.launchN
                obj.pLaunched = true;
                obj.pTLaunch = t - (c.launchN - 1)*dt;
                % Serbest uçuşta rampa (1 g) g-duyarlılık payı biasa geri döner: adım belirsizliği
                i = 10:12;
                obj.pCov(i, i) = obj.pCov(i, i) + (c.gyroGs*c.g/c.g0)^2*eye(3);
            end
        end

        function burnoutLogic(obj, t, dt)
            c = obj.Cfg;
            if ~obj.pLaunched || obj.pBurn || t - obj.pTLaunch < c.burnMinT, return; end
            if obj.pF(1) < c.burnAcc
                obj.pBurnCnt = obj.pBurnCnt + 1;
            else
                obj.pBurnCnt = 0;
            end
            if obj.pBurnCnt >= c.burnN
                obj.pBurn = true;
                obj.pTBurn = t - (c.burnN - 1)*dt;
            end
        end

        function pushHist(obj, t)
            n = obj.Cfg.histLen;
            obj.pHistI = mod(obj.pHistI, n) + 1;
            obj.pHistT(obj.pHistI) = t;
            obj.pHistP(obj.pHistI, :) = obj.pP.';
            obj.pHistV(obj.pHistI, :) = obj.pV.';
            obj.pHistN = min(obj.pHistN + 1, n);
        end

        function [p, v, ok] = histAt(obj, tq)
            % tq anındaki konum/hız kestirimi (geçmişte doğrusal ara değer)
            p = obj.pP; v = obj.pV; ok = true;
            if obj.pHistN == 0 || tq >= obj.pHistT(obj.pHistI)
                return;
            end
            [ts, ord] = sort(obj.pHistT);
            i0 = find(isfinite(ts), 1);
            k = find(ts <= tq, 1, 'last');
            if isempty(k) || k < i0
                % en eski kayıttan önce: rampada (durgun) ise ilk kayıt kullanılır
                ok = tq >= ts(i0) - 0.06;
                p = obj.pHistP(ord(i0), :).'; v = obj.pHistV(ord(i0), :).';
                return;
            end
            if k == numel(ts)
                return;
            end
            a = (tq - ts(k))/(ts(k + 1) - ts(k));
            p = ((1 - a)*obj.pHistP(ord(k), :) + a*obj.pHistP(ord(k + 1), :)).';
            v = ((1 - a)*obj.pHistV(ord(k), :) + a*obj.pHistV(ord(k + 1), :)).';
        end

        %% ---------------- Ölçüm güncellemeleri ----------------
        function padUpdate(obj)
            c = obj.Cfg;
            H = zeros(6, obj.NX); H(1:3, 4:6) = eye(3); H(4:6, 7:9) = eye(3);
            z = [-obj.pV; c.padNed(:) - obj.pP];
            correct(obj, H, z, c.zuptSig^2*eye(6));
        end

        function baroUpdate(obj, t, p)
            c = obj.Cfg;
            obj.pPbaro = p;
            if ~obj.pLaunched || obj.pPpadN == 0
                % rampa basıncı: kalkışa kadarki ortalama (en az ilk örnek)
                obj.pPpadN = obj.pPpadN + 1;
                if obj.pPpadN == 1
                    obj.pPpad = p;
                else
                    obj.pPpad = obj.pPpad + (p - obj.pPpad)/obj.pPpadN;
                end
                if ~obj.pLaunched, return; end
            end
            if ~c.useBaro, return; end
            hb = c.TpadK/c.lapse*(1 - (p/obj.pPpad)^(c.Rair*c.lapse/c.g0));
            [pH, ~, ok] = histAt(obj, t - c.baroLag);
            if ~ok, return; end
            rho = obj.pCtrl(11); qbar = obj.pCtrl(12);
            kq = qbar/(max(rho, 0.1)*c.g0);              % [m] port hatası birim katsayı başına
            H = zeros(1, obj.NX); H(9) = -1; H(19) = 1;
            hPred = (c.padNed(3) - pH(3)) + obj.pBh;
            if c.baroPortState
                H(20) = -kq;
                hPred = hPred - obj.pCp*kq;
            end
            z = hb - hPred;
            sh = hypot(c.baroSig, c.baroCpUnc*kq);
            S = H*obj.pCov*H.' + sh^2;
            if z^2 > c.baroGate^2*S, return; end
            correct(obj, H, z, sh^2);
        end

        function magUpdate(obj, t, B)
            c = obj.Cfg;
            if t - obj.pTmagLast < 1/c.magRate - 1e-9, return; end
            Bc = c.magSoftInv*(B - c.magHard);
            if abs(norm(Bc)/norm(c.Bned) - 1) > c.magNormTol, return; end
            if abs(asin(max(-1, min(1, -obj.pC(3,1))))) > c.magMaxPitch, return; end
            obj.pTmagLast = t;
            Bn = obj.pC*Bc;
            z = atan2(c.Bned(2), c.Bned(1)) - atan2(Bn(2), Bn(1));
            z = atan2(sin(z), cos(z));
            H = zeros(1, obj.NX); H(3) = 1;
            correct(obj, H, z, c.magYawSig^2);
        end

        function gnssUpdate(obj, ~, tEp, pos, vel)
            c = obj.Cfg;
            [pH, vH, ok] = histAt(obj, tEp);
            if ~ok, return; end
            z = [pos - (pH + obj.pBp); vel - vH];
            H = zeros(6, obj.NX);
            H(1:3, 7:9) = eye(3); H(1:3, 16:18) = eye(3); H(4:6, 4:6) = eye(3);
            R = diag([c.gnssPosSig c.gnssVelSig].^2);
            S = H*obj.pCov*H.' + R;
            nis = z.'*(S\z);
            if nis > c.gnssGate && obj.pRejRun < c.gnssMaxRej
                obj.pRejRun = obj.pRejRun + 1;
                obj.pNrej = obj.pNrej + 1;
                return;
            end
            obj.pRejRun = 0;
            obj.pNacc = obj.pNacc + 1;
            obj.pTgnss = tEp;
            correct(obj, H, z, R);
        end

        function aeroUpdate(obj, m, delta)
            % Hücum açısı ölçümü: gövde-z özgül kuvveti ile aerodinamik normal kuvvet modeli
            c = obj.Cfg;
            if ~obj.pLaunched || ~(m > 0) || norm(obj.pP - c.padNed(:)) < c.aeroRailDist
                return;                                   % rayda normal kuvvet ray tarafından taşınır
            end
            obj.pAeroCnt = obj.pAeroCnt + 1;
            if obj.pAeroCnt < c.aeroEvery, return; end
            obj.pAeroCnt = 0;
            % kanat açısı hızı (servo zaman sabiti belirsizliği için): ardışık ölçüm anları arası
            if isnan(obj.pDprev)
                dDot = 0;
            else
                dDot = (delta - obj.pDprev)/(c.aeroEvery*c.imuDt);
            end
            obj.pDprev = delta;
            par = obj.pPar;
            [fz0, a0, qb, cn0, dcn] = aeroPred(obj, obj.pC, obj.pV, obj.pW, m, delta, par);
            if qb < c.aeroQbarMin || abs(a0) > c.aeroAlphaMax, return; end
            if abs(dcn) > c.aeroFinMax, return; end        % kanat kapısı
            fm = mean(obj.pFbuf, 2);                      % son aeroN örnek (bias düzeltilmiş)
            H = zeros(1, obj.NX);
            for i = 1:3
                e = zeros(3, 1); e(i) = c.aeroEpsPhi;
                H(i) = (aeroPred(obj, rodr(e)*obj.pC, obj.pV, obj.pW, m, delta, par) - fz0)/c.aeroEpsPhi;
                e = zeros(3, 1); e(i) = c.aeroEpsV;
                H(3 + i) = (aeroPred(obj, obj.pC, obj.pV + e, obj.pW, m, delta, par) - fz0)/c.aeroEpsV;
            end
            for i = 1:2
                e = zeros(2, 1); e(i) = c.aeroEpsV;
                H(20 + i) = (aeroPred(obj, obj.pC, obj.pV, obj.pW + e, m, delta, par) - fz0)/c.aeroEpsV;
            end
            H(15) = 1;                                    % f_ölçülen = f_gerçek + dba_z
            kf = -qb*c.aero.Sref/m;                       % [m/s^2] birim CN başına f_z
            % kanat açısına duyarlılık (servo ofseti ve zaman sabiti için), birim: m/s^2/rad
            fzD = (aeroPred(obj, obj.pC, obj.pV, obj.pW, m, delta, par + [0; 0; c.aeroEpsD]) - fz0)/c.aeroEpsD;
            if c.aeroParState
                H(23) = kf*cn0;
                H(24) = kf*dcn;
                H(25) = fzD;
            end
            z = fm(3) - fz0;
            r = c.aeroSig^2 + (c.aeroRel*fz0)^2 + (c.aeroCross*fm(1))^2;
            if c.aeroParNoise && ~c.aeroParState
                s = c.aeroParSig;
                r = r + (kf*cn0*s(1))^2 + (kf*dcn*s(2))^2 + (fzD*s(3))^2;
            end
            r = r + (fzD*c.aeroTauRel*c.aeroServoTau*dDot)^2;
            S = H*obj.pCov*H.' + r;
            if z^2 > c.aeroGate^2*S
                obj.pRaero = obj.pRaero + 1;
                return;
            end
            obj.pNaero = obj.pNaero + 1;
            correct(obj, H, z, r);
        end

        function [fz, a, qb, CN0, dCN] = aeroPred(obj, C, v, w, m, delta, par)
            % Beklenen gövde-z özgül kuvveti (SonModel aero_forces_moment_3DOF ile aynı model)
            % par = [eCN; eFin; d0]: tablo ölçek hataları ve servo ofseti (CN0, dCN düzeltilmemiş döner)
            c = obj.Cfg; A = c.aero;
            delta = delta + par(3);
            vb = C.'*(v - [w; 0]);
            u = vb(1); wz = vb(3);
            V = hypot(u, wz);
            a = atan2(wz, u);
            T = c.TpadK - c.lapse*(c.padNed(3) - obj.pP(3));
            M = V/sqrt(c.kappa*c.Rair*T);
            qb = 0.5*obj.pCtrl(11)*V^2;                   % rho: baro + ISA sıcaklık eğimi
            CN0 = sign(a)*obj.pGiCN(min(abs(a), A.alphaRasMax), M);
            dCN = 0;
            if M >= A.ktsMachMin                          % KTS_Mach_Control: Mach < 0.2 -> kanat etkisi yok
                dCN = obj.pGiDCN(min(max(a, -A.ktsAlphaMax), A.ktsAlphaMax), ...
                                 min(max(delta, -A.ktsDeltaMax), A.ktsDeltaMax), ...
                                 min(max(M, A.ktsMachMin), A.ktsMachMax));
            end
            fz = -qb*A.Sref*((1 + par(1))*CN0 + (1 + par(2))*dCN)/m;
        end

        function correct(obj, H, z, R)
            P = obj.pCov;
            PHt = P*H.';
            K = PHt/(H*PHt + R);
            dx = K*z;
            A = eye(obj.NX) - K*H;
            P = A*P*A.' + K*R*K.';
            obj.pCov = 0.5*(P + P.');
            obj.pC = rodr(dx(1:3))*obj.pC;
            obj.pV = obj.pV + dx(4:6);
            obj.pP = obj.pP + dx(7:9);
            obj.pBg = obj.pBg + dx(10:12);
            obj.pBa = obj.pBa + dx(13:15);
            obj.pBp = obj.pBp + dx(16:18);
            obj.pBh = obj.pBh + dx(19);
            obj.pCp = obj.pCp + dx(20);
            obj.pW = obj.pW + dx(21:22);
            obj.pPar = obj.pPar + dx(23:25);
            % geçmişi de düzelt (sonraki gecikmeli ölçümler tutarlı olsun)
            obj.pHistP = obj.pHistP + dx(7:9).';
            obj.pHistV = obj.pHistV + dx(4:6).';
        end

        %% ---------------- Çıkışlar ----------------
        function computeOutputs(obj)
            c = obj.Cfg;
            C = obj.pC;
            Vb = C.'*(obj.pV - [obj.pW; 0]);      % hava hızı (rüzgâr durumu; useAero kapalıysa sabit windNed)
            u = Vb(1); w = Vb(3);
            Va = norm(Vb);
            if hypot(u, w) < c.alphaVmin
                aoa = 0;
            else
                aoa = atan2(w, u);
            end
            theta = asin(max(-1, min(1, -C(3,1))));
            psi = atan2(C(2,1), C(1,1));
            qr = mean(obj.pWbuf(2, :));
            gam = atan2(-obj.pV(3), obj.pV(1));
            h = c.zGround - obj.pP(3);
            x = obj.pP(1) - c.x0;
            hp = c.padNed(3) - obj.pP(3);         % rampaya göre yükseklik
            T = c.TpadK - c.lapse*hp;
            if isnan(obj.pPbaro)
                pr = 101325*(T/288.15)^(c.g0/(c.Rair*c.lapse));
            else
                pr = obj.pPbaro;
            end
            rho = pr/(c.Rair*T);
            Mach = Va/sqrt(c.kappa*c.Rair*T);
            qbar = 0.5*rho*Va^2;
            obj.pCtrl = [theta qr aoa gam h x u w Va Mach rho qbar];
            P = obj.pCov;
            e = [-sin(psi); cos(psi); 0];          % pitch hatası ~ yatay eksen etrafında phi
            sTh = sqrt(e.'*P(1:3,1:3)*e);
            d = sqrt(diag(P)).';
            obj.pSig = [sTh d(3) d(4:6) d(7:9) d(19) d(20) d(21) d(22) d(23:25)];
        end

        %% ---------------- Simulink arayüzü ----------------
        function n = getNumInputsImpl(~),  n = 15; end
        function n = getNumOutputsImpl(~), n = 4;  end
        function [a, b, c, d] = getOutputSizeImpl(~)
            a = [1 12]; b = [1 26]; c = [1 15]; d = [1 9];
        end
        function sts = getSampleTimeImpl(obj)
            if obj.SampleTime > 0
                sts = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', obj.SampleTime);
            else
                sts = createSampleTime(obj, 'Type', 'Inherited');
            end
        end
        function [a, b, c, d] = getOutputDataTypeImpl(~)
            a = 'double'; b = 'double'; c = 'double'; d = 'double';
        end
        function [a, b, c, d] = isOutputComplexImpl(~)
            a = false; b = false; c = false; d = false;
        end
        function [a, b, c, d] = isOutputFixedSizeImpl(~)
            a = true; b = true; c = true; d = true;
        end
        function [n1, n2, n3, n4, n5, n6, n7, n8, n9, n10, n11, n12, n13, n14, n15] = getInputNamesImpl(~)
            n1 = 't'; n2 = 'imuV'; n3 = 'dTheta'; n4 = 'dVel'; n5 = 'baroV'; n6 = 'press';
            n7 = 'magV'; n8 = 'B'; n9 = 'gnssV'; n10 = 'fixOk'; n11 = 'tEpoch';
            n12 = 'posNed'; n13 = 'velNed'; n14 = 'm'; n15 = 'delta';
        end
        function [o1, o2, o3, o4] = getOutputNamesImpl(~)
            o1 = 'ctrl'; o2 = 'nav'; o3 = 'sig'; o4 = 'flags';
        end
    end
end

%% ------------------------------------------------------------------------
function S = skew(v)
S = [0 -v(3) v(2); v(3) 0 -v(1); -v(2) v(1) 0];
end

function R = rodr(v)
a = norm(v);
if a < 1e-12
    R = eye(3) + skew(v);
    return;
end
K = skew(v)/a;
R = eye(3) + sin(a)*K + (1 - cos(a))*(K*K);
end

function q = dcm2q(C)
% C = C_bn (NED -> gövde) -> q [w x y z], skaler kısım >= 0 (GK_TruthAdapter ile aynı)
tr = C(1,1) + C(2,2) + C(3,3);
if tr > max([C(1,1), C(2,2), C(3,3)])
    s = 2*sqrt(1 + tr);
    q = [s/4, (C(2,3) - C(3,2))/s, (C(3,1) - C(1,3))/s, (C(1,2) - C(2,1))/s];
elseif C(1,1) >= C(2,2) && C(1,1) >= C(3,3)
    s = 2*sqrt(1 + C(1,1) - C(2,2) - C(3,3));
    q = [(C(2,3) - C(3,2))/s, s/4, (C(1,2) + C(2,1))/s, (C(1,3) + C(3,1))/s];
elseif C(2,2) >= C(3,3)
    s = 2*sqrt(1 + C(2,2) - C(1,1) - C(3,3));
    q = [(C(3,1) - C(1,3))/s, (C(1,2) + C(2,1))/s, s/4, (C(2,3) + C(3,2))/s];
else
    s = 2*sqrt(1 + C(3,3) - C(1,1) - C(2,2));
    q = [(C(1,2) - C(2,1))/s, (C(1,3) + C(3,1))/s, (C(2,3) + C(3,2))/s, s/4];
end
q = q/norm(q);
if q(1) < 0
    q = -q;
end
end
