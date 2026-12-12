classdef MAXM10N < matlab.System
    %MAXM10N u-blox MAX-M10N-10B GNSS alıcı modeli (datasheet UBXDOC-304424225-18248 R05).
    %
    %   gnss = MAXM10N('Ozellik', Deger, ...)
    %   [lla, posNed, velNed, fixOk, valid, accEst, tEpoch] = gnss(pos, vel, acc, q_nb, w_nb)
    %
    %   Arayüz ZEDF9P ile birebir aynıdır (Simulink'te doğrudan yerine konabilir).
    %   Girdiler (N×3 / N×4, taban hız SampleRate):
    %     pos   - CG konumu, yerel NED [m] (orijin: ReferenceLLA)
    %     vel   - CG hızı, NED [m/s]
    %     acc   - CG kinematik ivmesi, NED [m/s^2] (dinamik limit kontrolü için)
    %     q_nb  - yönelim [w x y z] NED->gövde (anten kol kuvveti için)
    %     w_nb  - gövdenin NED'e göre açısal hızı, gövde eks. [rad/s]
    %   Çıktılar (yayın anında güncellenir, arada tutulur):
    %     lla    - [enlem boylam h_elipsoid] [deg deg m] (UBX-NAV-PVT çözünürlüğü)
    %     posNed - lla'nın yerel NED karşılığı [m]
    %     velNed - NED hız [m/s]
    %     fixOk  - 3B fix var mı (kilit kaybında false, son çözüm tutulur)
    %     valid  - yeni mesaj (navigasyon epoku + gecikme) bayrağı
    %     accEst - alıcının doğruluk tahmini [hAcc vAcc sAcc] (1 sigma) [m m m/s]
    %     tEpoch - çözümün geçerli olduğu zaman (ölçüm epoku) [s]
    %
    %   Datasheet'ten (tam güç modu, varsayılan):
    %     - Tek bant L1: GPS L1C/A, Galileo E1, BeiDou B1I veya B1C (GLONASS yok). Tablo 5.
    %     - Maks. navigasyon hızı (Tablo 3/4, dipnot 6: en az %98 fix oranı):
    %         GPS+GAL+BDS B1I (varsayılan) 10 Hz, GPS+GAL+BDS B1C 10 Hz, GPS+GAL 20 Hz,
    %         tek takımyıldız 25 Hz.
    %     - Yatay konum doğruluğu CEP (Tablo 2/4; 24 h statik, -130 dBm):
    %         çoklu takımyıldız 1.5 m; tek: GPS 1.5, BDS B1I 2, GAL 3, BDS B1C 2 m.
    %     - Hız doğruluğu 0.05 m/s (medyan, 30 m/s dinamik), Tablo 2.
    %     - Operasyon limitleri (Tablo 2, "Airborne 4 g" platform): dinamik <= 4 g,
    %       hız <= 500 m/s, irtifa <= 80 km.
    %     - Sıcak başlangıç TTFF 2 s (komutlu başlangıç).
    %   VARSAYIM (datasheet vermiyor):
    %     - Konum hatası: 1. derece Gauss-Markov (tau 100 s) + küçük beyaz bileşen;
    %       düşey sigma = VerticalFactor*yatay.
    %     - Hız hatası beyaz; düşey = VelVerticalFactor*yatay.
    %     - Limit aşılırsa fix kaybı; koşullar düzelince ReacqTime (= sıcak başlangıç 2 s)
    %       sonra yeniden fix. Uçuşta gerçek yeniden yakalama süresi datasheet'te yok.
    %     - Çözüm gecikmesi Latency (50 ms) ve anten kol kuvveti.
    %     - EpochDropProb: datasheet maks. hızda "en az %98 fix oranı" der (dipnot 6);
    %       0.02 vermek bu alt sınırın kötü durumunu modeller (varsayılan 0).
    %   Modellenmeyenler: LEAP güç tasarruf modu (1 Hz), RTCM ile 1 m CEP (düzeltme
    %   linki yok), yön doğruluğu, zaman darbesi.

    properties (Nontunable)
        %SampleRate Taban (simülasyon adımı) hızı [Hz]
        SampleRate = 2000
        %ReferenceLLA NED orijininin konumu [deg deg m(elipsoid)]
        ReferenceLLA = [38.9 33.4 905]
        %Constellations Kullanılan takımyıldızlar
        Constellations = 'GPS+GAL+BDS_B1I'
        %NavRate İstenen navigasyon hızı [Hz] (takımyıldız limitine kırpılır)
        NavRate = 10
        %Latency Epoktan mesaj yayınına gecikme [s] (VARSAYIM)
        Latency = 0.05
        %AntennaLeverArm Anten faz merkezi - CG, gövde eksenleri [m]
        AntennaLeverArm = [0 0 0]
        %DynamicsLimit Dinamik limit [g] (Airborne 4 g platform modeli)
        DynamicsLimit = 4
        %VelocityLimit Hız limiti [m/s]
        VelocityLimit = 500
        %AltitudeLimit İrtifa limiti [m]
        AltitudeLimit = 80000
        %ReacqTime Koşullar düzeldikten sonra yeniden fix süresi [s] (VARSAYIM: sıcak başlangıç)
        ReacqTime = 2
        %EpochDropProb Bir epokta çözüm üretilmeme olasılığı (dipnot 6: <= 0.02)
        EpochDropProb = 0
        %CepOverride Yatay CEP [m]; NaN ise takımyıldıza göre datasheet değeri
        CepOverride = NaN
        %VerticalFactor Düşey/yatay konum sigma oranı (VARSAYIM)
        VerticalFactor = 2
        %PosCorrelationTime Konum hatası korelasyon süresi [s] (VARSAYIM)
        PosCorrelationTime = 100
        %PosWhiteSigma Epoktan epoka beyaz konum gürültüsü [m] (VARSAYIM)
        PosWhiteSigma = 0.1
        %VelAccuracy Hız doğruluğu, 3B medyan [m/s]
        VelAccuracy = 0.05
        %VelVerticalFactor Düşey/yatay hız sigma oranı (VARSAYIM)
        VelVerticalFactor = 1.5
        %ErrorScale İstatistiksel hata büyüklüklerinin çarpanı (0 = ideal)
        ErrorScale = 1
        %Seed Rastgele tohum (<0: MATLAB global RNG)
        Seed = -1
    end

    properties (Constant, Hidden)
        ConstellationsSet = matlab.system.StringSet({'GPS+GAL+BDS_B1I', 'GPS+GAL+BDS_B1C', ...
            'GPS+GAL', 'GPS', 'BDS_B1I', 'GAL', 'BDS_B1C'})
    end

    properties (Nontunable)
        %EnableErrors Konum/hız hataları
        EnableErrors (1,1) logical = true
        %EnableLossOfLock Dinamik/hız/irtifa limitlerinde fix kaybı
        EnableLossOfLock (1,1) logical = true
        %EnableLatency Çözüm gecikmesi
        EnableLatency (1,1) logical = true
        %EnableQuantization UBX-NAV-PVT çözünürlüğü (1e-7 deg, 1 mm, 1 mm/s)
        EnableQuantization (1,1) logical = true
    end

    properties (Access = private)
        pStream
        pRate; pTe; pCep; pSigC; pSigWC; pPhi; pSigV; pDynLim
        pK; pLost; pTOk; pTNext; pE
        pLastLla; pLastNed; pLastVel
        pFRel; pFEp; pFLla; pFNed; pFVel; pFFix; pFAcc; pFN
        pHLla; pHNed; pHVel; pHFix; pHAcc; pHEp
        pNeedInit
    end

    methods
        function obj = MAXM10N(varargin)
            setProperties(obj, nargin, varargin{:});
        end

        function e = getTrueErrors(obj)
            %GETTRUEERRORS Etkin hız ve hata sigmaları
            e.navRate_Hz = obj.pRate;
            e.cep_m = obj.pCep;
            e.sigmaPos_NED_m = obj.pSigC;
            e.sigmaVel_NED_mps = obj.pSigV;
            e.posCorrCoef = obj.pPhi;
        end
    end

    methods (Static)
        function [rmax, cep] = constellationLimits(c)
            %CONSTELLATIONLIMITS Takımyıldıza göre maks. hız [Hz] ve CEP [m] (Tablo 2-4)
            switch c
                case {'GPS+GAL+BDS_B1I', 'GPS+GAL+BDS_B1C'}
                    rmax = 10; cep = 1.5;
                case 'GPS+GAL'
                    rmax = 20; cep = 1.5;
                case 'GPS'
                    rmax = 25; cep = 1.5;
                case {'BDS_B1I', 'BDS_B1C'}
                    rmax = 25; cep = 2;
                otherwise   % 'GAL'
                    rmax = 25; cep = 3;
            end
        end
    end

    methods (Access = protected)
        function setupImpl(obj, varargin)
            if coder.target('MATLAB') && obj.Seed >= 0
                obj.pStream = RandStream('mt19937ar', 'Seed', obj.Seed);
            end
            [rmax, cep] = MAXM10N.constellationLimits(obj.Constellations);
            rate = min(obj.NavRate, rmax);
            if rate < obj.NavRate && coder.target('MATLAB')
                warning('MAXM10N:rate', 'MAXM10N: %s için maks. navigasyon hızı %g Hz (istenen %g Hz).', ...
                    obj.Constellations, rmax, obj.NavRate);
            end
            if ~isnan(obj.CepOverride)
                cep = obj.CepOverride;
            end
            obj.pRate = rate; obj.pTe = 1/rate; obj.pCep = cep;
            es = obj.ErrorScale*obj.EnableErrors;
            sh = cep/1.1774;                              % CEP -> eksen sigması (dairesel)
            obj.pSigC = es*[sh, sh, obj.VerticalFactor*sh];
            wC = min(obj.PosWhiteSigma, 0.3*sh);
            obj.pSigWC = es*[wC, wC, obj.VerticalFactor*wC];
            obj.pPhi = exp(-obj.pTe/obj.PosCorrelationTime);
            % 3B medyan |e| ~ 0.888*sqrt(sum(sigma_i^2)) -> eksen sigması
            fv = obj.VelVerticalFactor;
            sv = obj.VelAccuracy/(0.888*sqrt(2 + fv^2));
            obj.pSigV = es*[sv, sv, fv*sv];
            obj.pDynLim = obj.DynamicsLimit*9.80665;

            obj.pK = 0; obj.pLost = false; obj.pTOk = -1; obj.pTNext = 0;
            obj.pE = zeros(1, 3);
            obj.pLastLla = zeros(1, 3); obj.pLastNed = zeros(1, 3); obj.pLastVel = zeros(1, 3);
            obj.pFRel = zeros(8, 1); obj.pFEp = zeros(8, 1);
            obj.pFLla = zeros(8, 3); obj.pFNed = zeros(8, 3); obj.pFVel = zeros(8, 3);
            obj.pFFix = false(8, 1); obj.pFAcc = zeros(8, 3); obj.pFN = 0;
            obj.pHLla = zeros(1, 3); obj.pHNed = zeros(1, 3); obj.pHVel = zeros(1, 3);
            obj.pHFix = true; obj.pHAcc = zeros(1, 3); obj.pHEp = 0;
            obj.pNeedInit = true;
        end

        function resetImpl(obj)
            obj.pK = 0; obj.pLost = false; obj.pTOk = -1; obj.pTNext = 0;
            obj.pFN = 0;
            obj.pNeedInit = true;
        end

        function [lla, posNed, velNed, fixOk, valid, accEst, tEpoch] = stepImpl(obj, pIn, vIn, aIn, qIn, wIn)
            p = rsm_rows(pIn, 3); v = rsm_rows(vIn, 3); a = rsm_rows(aIn, 3);
            q = rsm_rows(qIn, 4); w = rsm_rows(wIn, 3);
            N = size(p, 1);
            r = reshape(obj.AntennaLeverArm, 1, 3);
            if any(r ~= 0)
                rr = repmat(r, N, 1);
                pA = p + rsm_body2nav(q, rr);
                vA = v + rsm_body2nav(q, cross(w, rr, 2));
            else
                pA = p; vA = v;
            end
            aMag = sqrt(sum(a.^2, 2));
            spd  = sqrt(sum(vA.^2, 2));
            alt  = obj.ReferenceLLA(3) - pA(:,3);

            if obj.pNeedInit
                % Simülasyon başında alıcının fix'i olduğu varsayılır (rampada bekleme)
                obj.pE = obj.rnd(3, 1).';                  % normalize GM durağan başlangıç
                obj.pLastNed = pA(1,:); obj.pLastVel = vA(1,:);
                obj.pLastLla = rsm_ned2lla(pA(1,:), obj.ReferenceLLA);
                obj.pHLla = obj.pLastLla; obj.pHNed = pA(1,:); obj.pHVel = vA(1,:);
                obj.pHFix = true; obj.pHAcc = [obj.pSigC(1), obj.pSigC(3), obj.pSigV(1)];
                obj.pNeedInit = false;
            end

            dt = 1/obj.SampleRate; k0 = obj.pK;
            lost = obj.pLost; tOk = obj.pTOk; tNext = obj.pTNext;
            e = obj.pE; phi = obj.pPhi; sq = sqrt(1 - phi^2);
            doLoss = obj.EnableLossOfLock; lat = obj.Latency*obj.EnableLatency;
            pDrop = obj.EpochDropProb;
            lla = zeros(N, 3); posNed = zeros(N, 3); velNed = zeros(N, 3);
            fixOk = false(N, 1); valid = false(N, 1); accEst = zeros(N, 3); tEpoch = zeros(N, 1);
            for k = 1:N
                t = (k0 + k - 1)*dt;
                % Kilit durumu (operasyon limitleri)
                if doLoss
                    bad = aMag(k) > obj.pDynLim || spd(k) > obj.VelocityLimit || alt(k) > obj.AltitudeLimit;
                    if bad
                        lost = true; tOk = -1;
                    elseif lost
                        if tOk < 0, tOk = t; end
                        if t - tOk >= obj.ReacqTime - 1e-12
                            lost = false;
                        end
                    end
                end
                % Navigasyon epoku
                if t >= tNext - 1e-9
                    tNext = tNext + obj.pTe;
                    rn = obj.rnd(10, 1).';
                    e = phi*e + sq*rn(1:3);
                    dropped = pDrop > 0 && normcdfStd(rn(10)) < pDrop;
                    if ~dropped
                        fix = ~lost;
                        sig = obj.pSigC; sw = obj.pSigWC;
                        if fix
                            sgm = sqrt(max(sig.^2 - sw.^2, 0));
                            pm = pA(k,:) + sgm.*e + sw.*rn(4:6);
                            vm = vA(k,:) + obj.pSigV.*rn(7:9);
                            llaM = rsm_ned2lla(pm, obj.ReferenceLLA);
                            if obj.EnableQuantization
                                llaM(1:2) = round(llaM(1:2)*1e7)/1e7;
                                llaM(3) = round(llaM(3)*1e3)/1e3;
                                vm = round(vm*1e3)/1e3;
                            end
                            nedM = rsm_lla2ned(llaM, obj.ReferenceLLA);
                            accM = [sig(1), sig(3), obj.pSigV(1)];
                            obj.pLastLla = llaM; obj.pLastNed = nedM; obj.pLastVel = vm;
                        else
                            llaM = obj.pLastLla; nedM = obj.pLastNed; vm = obj.pLastVel;
                            accM = [999, 999, 99];
                        end
                        obj.fifoPush(t + lat, t, llaM, nedM, vm, fix, accM);
                    end
                end
                % Gecikmeli yayın
                while obj.pFN > 0 && t >= obj.pFRel(1) - 1e-9
                    obj.fifoPop();
                    valid(k) = true;
                end
                lla(k,:) = obj.pHLla; posNed(k,:) = obj.pHNed; velNed(k,:) = obj.pHVel;
                fixOk(k) = obj.pHFix; accEst(k,:) = obj.pHAcc; tEpoch(k) = obj.pHEp;
            end
            obj.pK = k0 + N; obj.pLost = lost; obj.pTOk = tOk;
            obj.pTNext = tNext; obj.pE = e;
        end

        % ---------------- Simulink arayüzü ----------------
        function num = getNumInputsImpl(~)
            num = 5;
        end
        function num = getNumOutputsImpl(~)
            num = 7;
        end
        function [n1, n2, n3, n4, n5] = getInputNamesImpl(~)
            n1 = 'pos_ned'; n2 = 'vel_ned'; n3 = 'acc_ned'; n4 = 'q_nb'; n5 = 'w_nb';
        end
        function [o1, o2, o3, o4, o5, o6, o7] = getOutputNamesImpl(~)
            o1 = 'lla'; o2 = 'posNed'; o3 = 'velNed'; o4 = 'fixOk'; o5 = 'valid'; o6 = 'accEst'; o7 = 'tEpoch';
        end
        function [s1, s2, s3, s4, s5, s6, s7] = getOutputSizeImpl(obj)
            n = rsm_frameRows(propagatedInputSize(obj, 1), 3);
            s1 = [n 3]; s2 = [n 3]; s3 = [n 3]; s4 = [n 1]; s5 = [n 1]; s6 = [n 3]; s7 = [n 1];
        end
        function [d1, d2, d3, d4, d5, d6, d7] = getOutputDataTypeImpl(~)
            d1 = 'double'; d2 = 'double'; d3 = 'double'; d4 = 'logical'; d5 = 'logical';
            d6 = 'double'; d7 = 'double';
        end
        function [c1, c2, c3, c4, c5, c6, c7] = isOutputComplexImpl(~)
            c1 = false; c2 = false; c3 = false; c4 = false; c5 = false; c6 = false; c7 = false;
        end
        function [f1, f2, f3, f4, f5, f6, f7] = isOutputFixedSizeImpl(~)
            f1 = true; f2 = true; f3 = true; f4 = true; f5 = true; f6 = true; f7 = true;
        end
        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', 1/obj.SampleRate);
        end
        function icon = getIconImpl(~)
            icon = sprintf('MAX-M10N\nGNSS');
        end
    end

    methods (Static, Access = protected)
        function header = getHeaderImpl
            header = matlab.system.display.Header(mfilename('class'), ...
                'Title', 'u-blox MAX-M10N-10B GNSS modeli', ...
                'Text', 'Girdi: CG konum/hız/ivme (NED), q_nb, w_nb. valid = yeni NAV-PVT mesajı.');
        end
        function groups = getPropertyGroupsImpl
            g1 = matlab.system.display.Section('Title', 'Konfigürasyon', ...
                'PropertyList', {'SampleRate', 'ReferenceLLA', 'Constellations', 'NavRate', ...
                'Latency', 'AntennaLeverArm'});
            g2 = matlab.system.display.Section('Title', 'Operasyon limitleri', ...
                'PropertyList', {'DynamicsLimit', 'VelocityLimit', 'AltitudeLimit', 'ReacqTime', ...
                'EpochDropProb'});
            g3 = matlab.system.display.Section('Title', 'Hata modeli', ...
                'PropertyList', {'ErrorScale', 'Seed', 'EnableErrors', 'EnableLossOfLock', 'EnableLatency', ...
                'EnableQuantization', 'CepOverride', 'VerticalFactor', 'PosCorrelationTime', ...
                'PosWhiteSigma', 'VelAccuracy', 'VelVerticalFactor'});
            groups = [g1, g2, g3];
        end
    end

    methods (Access = private)
        function r = rnd(obj, m, n)
            if coder.target('MATLAB')
                if obj.Seed >= 0
                    r = randn(obj.pStream, m, n);
                else
                    r = randn(m, n);
                end
            else
                r = randn(m, n);
            end
        end

        function fifoPush(obj, tRel, tEp, llaM, nedM, vm, fix, accM)
            if obj.pFN < 8
                i = obj.pFN + 1;
                obj.pFRel(i) = tRel; obj.pFEp(i) = tEp;
                obj.pFLla(i,:) = llaM; obj.pFNed(i,:) = nedM; obj.pFVel(i,:) = vm;
                obj.pFFix(i) = fix; obj.pFAcc(i,:) = accM;
                obj.pFN = i;
            end
        end

        function fifoPop(obj)
            obj.pHLla = obj.pFLla(1,:); obj.pHNed = obj.pFNed(1,:); obj.pHVel = obj.pFVel(1,:);
            obj.pHFix = obj.pFFix(1); obj.pHAcc = obj.pFAcc(1,:); obj.pHEp = obj.pFEp(1);
            n = obj.pFN;
            if n > 1
                obj.pFRel(1:n-1) = obj.pFRel(2:n); obj.pFEp(1:n-1) = obj.pFEp(2:n);
                obj.pFLla(1:n-1,:) = obj.pFLla(2:n,:); obj.pFNed(1:n-1,:) = obj.pFNed(2:n,:);
                obj.pFVel(1:n-1,:) = obj.pFVel(2:n,:); obj.pFFix(1:n-1) = obj.pFFix(2:n);
                obj.pFAcc(1:n-1,:) = obj.pFAcc(2:n,:);
            end
            obj.pFN = n - 1;
        end
    end
end

function p = normcdfStd(x)
% Standart normal dağılım fonksiyonu (Statistics Toolbox gerektirmez)
p = 0.5*erfc(-x/sqrt(2));
end
