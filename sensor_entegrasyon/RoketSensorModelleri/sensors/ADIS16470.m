classdef ADIS16470 < matlab.System
    %ADIS16470 Analog Devices ADIS16470 MEMS IMU modeli (datasheet Rev. C, 2019).
    %
    %   imu = ADIS16470('Ozellik', Deger, ...)
    %   [gyro, accel, dTheta, dVel, valid] = imu(f_b, w_b, wdot_b)
    %
    %   Girdiler (N×3, her satır bir örnek; taban hız SampleRate = 2000 Hz):
    %     f_b    - CG'de özgül kuvvet, gövde (FRD) eksenleri [m/s^2]   (f = a - g)
    %     w_b    - gövdenin ataletsel açısal hızı omega_ib, gövde eks. [rad/s]
    %     wdot_b - açısal ivme, gövde eksenleri [rad/s^2] (kol kuvveti etkisi için)
    %   Çıktılar (sensör eksenleri):
    %     gyro [rad/s], accel [m/s^2], dTheta [rad], dVel [m/s]  -> N×3
    %     valid  - yeni çıkış örneği bayrağı (N×1); çıkış hızı = 2000/(DecRate+1)
    %   Çıkışlar yeni örnek gelene kadar son değeri tutar (sıfırıncı derece tutma).
    %
    %   İşaret konvansiyonu: ivmeölçer GERÇEK cihaz gibi özgül kuvvet ölçer
    %   (durgun, seviyede, FRD: z = -9.81). MathWorks imuSensor/insEKF bunun
    %   tersini (+9.81) kullanır; o araçlara verirken accel'in işaretini çevirin.
    %
    %   Sinyal zinciri (datasheet Şekil 14-19):
    %     kol kuvveti -> montaj -> [ölçek/eksen kayması, doğrusalsızlık, g-duyarlılık,
    %     titreşim doğrultma (VRE), açılış biası, bias kararsızlığı (on yıl aralıklı
    %     Gauss-Markov toplamı = Allan tabanı), beyaz gürültü (ARW/VRW)] -> fiziksel
    %     doyma -> 550/600 Hz sensör bant genişliği ->
    %     iç nicemleme (gyro 16 bit, ivme 20 bit @2000 SPS) -> Bartlett FIR (FILT_CTRL)
    %     -> ortalama/ondalama (DEC_RATE) + delta açı/hız (trapez) -> çıkış registeri
    %     (32 bit: OUT+LOW, 16 bit: yalnız OUT = ikiye tümleyen kesme, -0.5 LSB bias)
    %
    %   Gürültü aynı RNG çağrısından örnek sıralı çekilir; bu nedenle sonuç, nesnenin
    %   kaç örneklik çerçevelerle çağrıldığından bağımsızdır (MATLAB ve Simulink aynı).
    %
    %   Bkz: rocketSensorConfig, runSensorSuite, demo_02_statik_dogrulama

    % ---------------- Konfigürasyon ----------------
    properties (Nontunable)
        %SampleRate Taban (iç işleme) hızı [Hz] - ADIS16470 için 2000
        SampleRate = 2000
        %DecRate DEC_RATE registeri (0..1999); çıkış hızı = 2000/(DecRate+1)
        DecRate = 0
        %FiltCtrl FILT_CTRL[2:0] = B (0..7); Bartlett kademesi başına 2^B tap
        FiltCtrl = 0
        %OutputBits Çıkış genişliği: 32 (OUT+LOW) | 16 (yalnız OUT, burst read)
        OutputBits = 32
        %CbeTimeBase NULL_CNFG TBC (0..12): bias tahmini süresi 64*2^TBC/2000 s
        CbeTimeBase = 10
        %LeverArm İvmeölçer referans noktası - CG, gövde eksenleri [m]
        LeverArm = [0 0 0]
        %MountingDCM Gövde -> sensör eksen dönüşümü C_sb
        MountingDCM = eye(3)
        %ErrorScale İstatistiksel hata büyüklüklerinin çarpanı (0 = ideal sensör)
        ErrorScale = 1
        %Seed Rastgele tohum (<0: MATLAB global RNG)
        Seed = -1
    end

    % ---------------- Hata modeli anahtarları ----------------
    properties (Nontunable)
        %PadBiasNull İlk örnekte (rampada, durgun) gyro bias sıfırlama (CBE, GLOB_CMD bit0)
        PadBiasNull (1,1) logical = false
        %EnableNoise Beyaz gürültü (açısal / hız rastgele yürüyüşü)
        EnableNoise (1,1) logical = true
        %EnableBiasInstability Bias kararsızlığı (Gauss-Markov)
        EnableBiasInstability (1,1) logical = true
        %EnableTurnOnBias Açılış (sıcaklık aralığı) biası
        EnableTurnOnBias (1,1) logical = true
        %EnableScaleMisalignment Ölçek faktörü hatası ve eksen kayması
        EnableScaleMisalignment (1,1) logical = true
        %EnableNonlinearity Doğrusalsızlık
        EnableNonlinearity (1,1) logical = true
        %EnableGSensitivity Gyro doğrusal ivme (g) duyarlılığı
        EnableGSensitivity (1,1) logical = true
        %EnableVRE Gyro titreşim doğrultma hatası
        EnableVRE (1,1) logical = true
        %EnableBandwidth Sensör bant genişliği (550/600 Hz)
        EnableBandwidth (1,1) logical = true
        %EnableQuantization İç ve çıkış nicemlemesi
        EnableQuantization (1,1) logical = true
        %EnableSaturation Ölçüm aralığı doyması
        EnableSaturation (1,1) logical = true
    end

    % ---------------- Datasheet parametreleri (Tablo 1) ----------------
    properties (Nontunable)
        %GyroRange Gyro dinamik aralığı [deg/s]
        GyroRange = 2000
        %GyroNoiseDensity Hız gürültü yoğunluğu, tek taraflı [deg/s/sqrt(Hz)] (ARW = ND/sqrt(2)*60 = 0.34 deg/sqrt(h))
        GyroNoiseDensity = 0.008
        %GyroBiasInstability Çalışma içi bias kararlılığı (Allan tabanı) [deg/h]
        GyroBiasInstability = 8
        %GyroBiasCorrTimes Bias kararsızlığını (1/f tabanı) yaklaşıklayan GM bileşen zaman sabitleri [s] (VARSAYIM, Şekil 8)
        GyroBiasCorrTimes = [5 50 500]
        %GyroTurnOnBias Bias hatası, -10..+75 degC, 1 sigma [deg/s]
        GyroTurnOnBias = 0.2
        %GyroScaleFactorError Hassasiyet hatası, 1 sigma [%]
        GyroScaleFactorError = 0.25
        %GyroMisalignment Eksenler arası hizalama hatası, 1 sigma [deg]
        GyroMisalignment = 0.1
        %GyroNonlinearity Doğrusalsızlık [%FS]
        GyroNonlinearity = 0.25
        %GyroGSensitivity Doğrusal ivme etkisi, 1 sigma [deg/s/g]
        GyroGSensitivity = 0.015
        %GyroVRE Titreşim doğrultma hatası [deg/s/g^2]
        GyroVRE = 0.0005
        %GyroBandwidth -3 dB bant genişliği [Hz]
        GyroBandwidth = 550
        %AccelRange İvmeölçer dinamik aralığı [g]
        AccelRange = 40
        %AccelNoiseDensity Gürültü yoğunluğu, tek taraflı [ug/sqrt(Hz)]
        AccelNoiseDensity = 100
        %AccelBiasInstability Çalışma içi bias kararlılığı [ug]
        AccelBiasInstability = 13
        %AccelBiasCorrTimes Bias kararsızlığı GM bileşen zaman sabitleri [s] (VARSAYIM, Şekil 11)
        AccelBiasCorrTimes = [30 300 3000]
        %AccelTurnOnBias Bias hatası, -10..+75 degC, 1 sigma [mg]
        AccelTurnOnBias = 4
        %AccelScaleFactorError Hassasiyet hatası, 1 sigma [%]
        AccelScaleFactorError = 0.1
        %AccelMisalignment Eksenler arası hizalama hatası, 1 sigma [deg]
        AccelMisalignment = 0.1
        %AccelNonlinRange Doğrusalsızlık ölçüm aralıkları [g]
        AccelNonlinRange = [10 20 40]
        %AccelNonlinValue Bu aralıklardaki doğrusalsızlık [%FS]
        AccelNonlinValue = [0.02 0.4 1.5]
        %AccelBandwidth -3 dB bant genişliği [Hz]
        AccelBandwidth = 600
    end

    properties (Access = private)
        pStream
        pDt; pD; pNB; pHb
        pLpBg; pLpAg; pLpBa; pLpAa; pLpZg; pLpZa
        pBzG; pBzA
        pPhiG; pPhiA; pSigXG; pSigXA; pSigWG; pSigWA; pGmZg; pGmZa
        pSigNg; pSigNa
        pBg; pBa; pTg; pTa; pGs; pVreK; pNlG; pNlA; pNlTabX; pNlTabY; pNullRes
        pHpB; pHpA; pMsB; pMsA; pVreZhp; pVreZms
        pQg; pQa; pQoG; pQoA; pQoT; pQoV; pSatG; pSatA; pMaxT; pMaxV
        pAccG; pAccA; pThA; pVA; pPrevG; pPrevA; pCnt
        pHoldG; pHoldA; pHoldT; pHoldV
        pNeedInit
    end

    methods
        function obj = ADIS16470(varargin)
            setProperties(obj, nargin, varargin{:});
        end

        function e = getTrueErrors(obj)
            %GETTRUEERRORS Bu sensör örneğinin gerçeklenmiş sabit hataları (analiz/füzyon testi için)
            %   Çağrılmadan önce nesne en az bir kez çalıştırılmış olmalı.
            d2r = pi/180; g0 = 9.80665;
            e.gyroBias_dps        = obj.pBg/d2r;      % rampada sıfırlama sonrası
            e.accelBias_mg        = obj.pBa/g0*1e3;
            e.gyroScaleMisalign   = obj.pTg;          % I + S + M
            e.accelScaleMisalign  = obj.pTa;
            e.gyroGSens_dps_per_g = obj.pGs/d2r*g0;   % 3×3
            e.gyroVRE_dps_per_g2  = obj.pVreK/d2r;
            e.gyroNonlinCoef      = obj.pNlG;
            e.accelNonlinCoef     = obj.pNlA;
        end
    end

    methods (Access = protected)
        function validatePropertiesImpl(obj)
            if obj.SampleRate ~= 2000
                error('ADIS16470: SampleRate 2000 Hz olmalı (iç işleme hızı).');
            end
            if obj.DecRate < 0 || obj.DecRate > 1999 || obj.DecRate ~= round(obj.DecRate)
                error('ADIS16470: DecRate 0..1999 arası tamsayı olmalı.');
            end
            if obj.FiltCtrl < 0 || obj.FiltCtrl > 7 || obj.FiltCtrl ~= round(obj.FiltCtrl)
                error('ADIS16470: FiltCtrl 0..7 arası tamsayı olmalı.');
            end
            if obj.OutputBits ~= 16 && obj.OutputBits ~= 32
                error('ADIS16470: OutputBits 16 veya 32 olmalı.');
            end
        end

        function setupImpl(obj, ~, ~, ~)
            if coder.target('MATLAB') && obj.Seed >= 0
                obj.pStream = RandStream('mt19937ar', 'Seed', obj.Seed);
            end
            fs = obj.SampleRate; dt = 1/fs;
            d2r = pi/180; g0 = 9.80665; es = obj.ErrorScale;
            obj.pDt = dt;
            obj.pD  = round(obj.DecRate) + 1;
            obj.pNB = 2^round(obj.FiltCtrl);
            h1 = ones(1, obj.pNB)/obj.pNB;
            obj.pHb = conv(h1, h1);                       % iki kaskat ortalama = Bartlett
            [obj.pLpBg, obj.pLpAg] = butter2(obj.GyroBandwidth, fs);
            [obj.pLpBa, obj.pLpAa] = butter2(obj.AccelBandwidth, fs);

            % Beyaz gürültü: tek taraflı yoğunluk ND -> örnek başına sigma = ND*sqrt(fs/2)
            obj.pSigNg = es*obj.EnableNoise*obj.GyroNoiseDensity*d2r*sqrt(fs/2);
            obj.pSigNa = es*obj.EnableNoise*obj.AccelNoiseDensity*1e-6*g0*sqrt(fs/2);

            % Bias kararsızlığı (Allan tabanı, ~1/f gürültü) -> on yıl aralıklı GM
            % bileşenleri toplamı. Bileşen sigması, toplamın analitik Allan sapması
            % tabanı datasheet değerine eşit olacak şekilde seçilir (gmAllanScale).
            Tg = reshape(obj.GyroBiasCorrTimes, 1, []);
            Ta = reshape(obj.AccelBiasCorrTimes, 1, []);
            obj.pPhiG  = exp(-dt./Tg);
            obj.pPhiA  = exp(-dt./Ta);
            obj.pSigXG = es*obj.EnableBiasInstability*obj.GyroBiasInstability/gmAllanScale(Tg)*d2r/3600;
            obj.pSigXA = es*obj.EnableBiasInstability*obj.AccelBiasInstability/gmAllanScale(Ta)*1e-6*g0;
            obj.pSigWG = obj.pSigXG*sqrt(1 - obj.pPhiG.^2);
            obj.pSigWA = obj.pSigXA*sqrt(1 - obj.pPhiA.^2);

            % Birime/açılışa özgü sabit hata gerçeklemeleri
            obj.pBg = es*obj.EnableTurnOnBias*obj.GyroTurnOnBias*d2r*obj.rnd(3, 1).';
            obj.pBa = es*obj.EnableTurnOnBias*obj.AccelTurnOnBias*1e-3*g0*obj.rnd(3, 1).';
            sm = es*obj.EnableScaleMisalignment;
            obj.pTg = eye(3) + sm*(diag(obj.GyroScaleFactorError/100*obj.rnd(3, 1)) + ...
                offDiag(obj.GyroMisalignment*d2r*reshape(obj.rnd(9, 1), 3, 3)));
            obj.pTa = eye(3) + sm*(diag(obj.AccelScaleFactorError/100*obj.rnd(3, 1)) + ...
                offDiag(obj.AccelMisalignment*d2r*reshape(obj.rnd(9, 1), 3, 3)));
            obj.pGs   = es*obj.EnableGSensitivity*obj.GyroGSensitivity*d2r/g0*reshape(obj.rnd(9, 1), 3, 3);
            obj.pVreK = es*obj.EnableVRE*obj.GyroVRE*d2r*obj.rnd(3, 1).';
            % Gyro: kübik şekil, en iyi doğruya göre maks. sapma = 0.4*c*FS -> c = NL/0.4
            obj.pNlG = es*obj.EnableNonlinearity*(obj.GyroNonlinearity/100/0.4)*obj.rnd(3, 1).';
            % İvme: datasheet zarfı (|a| -> sapma) * rastgele işaret/ölçek
            obj.pNlA = es*obj.EnableNonlinearity*obj.rnd(3, 1).';
            obj.pNlTabX = [0, reshape(obj.AccelNonlinRange, 1, [])];
            obj.pNlTabY = [0, reshape(obj.AccelNonlinValue, 1, [])/100.*reshape(obj.AccelNonlinRange, 1, [])];
            % CBE kalıntısı: beyaz gürültünün tA süresince ortalaması
            tA = 64*2^obj.CbeTimeBase/2000;
            obj.pNullRes = es*obj.EnableNoise*obj.GyroNoiseDensity*d2r/sqrt(2*tA)*obj.rnd(3, 1).';

            % VRE: titreşim = 10 Hz üstü ivme; ortalama karesi 0.1 s ile
            al = exp(-2*pi*10/fs);
            obj.pHpB = (1 + al)/2*[1 -1]; obj.pHpA = [1 -al];
            be = exp(-dt/0.1);
            obj.pMsB = 1 - be; obj.pMsA = [1 -be];

            % Nicemleme ve sınırlar
            obj.pQg = 0.1*d2r;                  % 16 bit @2000 SPS: 0.1 deg/s
            obj.pQa = 1.25e-3*g0/16;            % 20 bit @2000 SPS: 1.25 mg/16
            if obj.OutputBits == 16
                obj.pQoG = 0.1*d2r;            obj.pQoA = 1.25e-3*g0;
                obj.pQoT = 2160/2^15*d2r;      obj.pQoV = 400/2^15;
            else
                obj.pQoG = 0.1*d2r/65536;      obj.pQoA = 1.25e-3*g0/65536;
                obj.pQoT = 2160/2^31*d2r;      obj.pQoV = 400/2^31;
            end
            obj.pSatG = obj.GyroRange*d2r;
            obj.pSatA = obj.AccelRange*g0;
            obj.pMaxT = 2160*d2r;
            obj.pMaxV = 400;

            L = numel(obj.pHb);
            obj.pLpZg = zeros(2, 3); obj.pLpZa = zeros(2, 3);
            obj.pBzG = zeros(max(L - 1, 1), 3); obj.pBzA = zeros(max(L - 1, 1), 3);
            obj.pGmZg = zeros(numel(Tg), 3); obj.pGmZa = zeros(numel(Ta), 3);
            obj.pVreZhp = zeros(1, 3); obj.pVreZms = 0;
            obj.pAccG = zeros(1, 3); obj.pAccA = zeros(1, 3);
            obj.pThA = zeros(1, 3); obj.pVA = zeros(1, 3);
            obj.pPrevG = zeros(1, 3); obj.pPrevA = zeros(1, 3);
            obj.pCnt = 0;
            obj.pHoldG = zeros(1, 3); obj.pHoldA = zeros(1, 3);
            obj.pHoldT = zeros(1, 3); obj.pHoldV = zeros(1, 3);
            obj.pNeedInit = true;
        end

        function resetImpl(obj)
            L = numel(obj.pHb);
            obj.pLpZg = zeros(2, 3); obj.pLpZa = zeros(2, 3);
            obj.pBzG = zeros(max(L - 1, 1), 3); obj.pBzA = zeros(max(L - 1, 1), 3);
            obj.pGmZg = zeros(numel(obj.pPhiG), 3); obj.pGmZa = zeros(numel(obj.pPhiA), 3);
            obj.pVreZhp = zeros(1, 3); obj.pVreZms = 0;
            obj.pAccG = zeros(1, 3); obj.pAccA = zeros(1, 3);
            obj.pThA = zeros(1, 3); obj.pVA = zeros(1, 3);
            obj.pPrevG = zeros(1, 3); obj.pPrevA = zeros(1, 3);
            obj.pCnt = 0;
            obj.pNeedInit = true;
        end

        function [gyro, accel, dTheta, dVel, valid] = stepImpl(obj, fIn, wIn, wdIn)
            f  = rsm_rows(fIn, 3);
            w  = rsm_rows(wIn, 3);
            wd = rsm_rows(wdIn, 3);
            N  = size(f, 1);

            % 1) Kol kuvveti: a_P = a_CG + wdot x r + w x (w x r)
            r = reshape(obj.LeverArm, 1, 3);
            if any(r ~= 0)
                rr = repmat(r, N, 1);
                f = f + cross(wd, rr, 2) + cross(w, cross(w, rr, 2), 2);
            end
            % 2) Montaj: gövde -> sensör eksenleri
            a_s = f*obj.MountingDCM.';
            w_s = w*obj.MountingDCM.';

            % 3) İlk örnek: GM başlangıcı, rampada bias sıfırlama, filtre kararlı durumları
            if obj.pNeedInit
                obj.initFromFirstSample(a_s(1,:), w_s(1,:));
            end

            % 4) Hata modeli (sensör eksenlerinde, 2000 SPS)
            Kg = numel(obj.pPhiG); Ka = numel(obj.pPhiA);
            R = obj.rnd(3*Kg + 3*Ka + 6, N).';  % örnek sıralı: [GMg(Kg×3) GMa(Ka×3) Wg Wa]
            wm = w_s*obj.pTg.' + obj.pBg;
            am = a_s*obj.pTa.' + obj.pBa;
            if obj.EnableNonlinearity
                wm = wm + obj.gyroNonlin(w_s);
                am = am + obj.accelNonlin(a_s);
            end
            if obj.EnableGSensitivity
                wm = wm + a_s*obj.pGs.';
            end
            if obj.EnableVRE
                wm = wm + obj.vreTerm(a_s);
            end
            for i = 1:Kg
                c = 3*(i - 1);
                [bg, zg] = filter(1, [1 -obj.pPhiG(i)], R(:,c+1:c+3)*obj.pSigWG(i), obj.pGmZg(i,:), 1);
                obj.pGmZg(i,:) = zg;
                wm = wm + bg;
            end
            for i = 1:Ka
                c = 3*Kg + 3*(i - 1);
                [ba, za] = filter(1, [1 -obj.pPhiA(i)], R(:,c+1:c+3)*obj.pSigWA(i), obj.pGmZa(i,:), 1);
                obj.pGmZa(i,:) = za;
                am = am + ba;
            end
            c = 3*Kg + 3*Ka;
            wm = wm + R(:,c+1:c+3)*obj.pSigNg;
            am = am + R(:,c+4:c+6)*obj.pSigNa;

            % 5) Fiziksel doyma
            if obj.EnableSaturation
                wm = min(max(wm, -obj.pSatG), obj.pSatG);
                am = min(max(am, -obj.pSatA), obj.pSatA);
            end
            % 6) Sensör bant genişliği (2. derece Butterworth)
            if obj.EnableBandwidth
                [wm, obj.pLpZg] = filter(obj.pLpBg, obj.pLpAg, wm, obj.pLpZg, 1);
                [am, obj.pLpZa] = filter(obj.pLpBa, obj.pLpAa, am, obj.pLpZa, 1);
            end
            % 7) İç nicemleme (2000 SPS veri genişliği)
            if obj.EnableQuantization
                wm = round(wm/obj.pQg)*obj.pQg;
                am = round(am/obj.pQa)*obj.pQa;
            end
            % 8) Bartlett pencere FIR (FILT_CTRL)
            if obj.pNB > 1
                [wm, obj.pBzG] = filter(obj.pHb, 1, wm, obj.pBzG, 1);
                [am, obj.pBzA] = filter(obj.pHb, 1, am, obj.pBzA, 1);
            end

            % 9) Ortalama/ondalama (DEC_RATE), delta açı/hız, çıkış registeri
            D = obj.pD; hdt = 0.5*obj.pDt;
            accG = obj.pAccG; accA = obj.pAccA; thA = obj.pThA; vA = obj.pVA;
            prevG = obj.pPrevG; prevA = obj.pPrevA; cnt = obj.pCnt;
            hG = obj.pHoldG; hA = obj.pHoldA; hT = obj.pHoldT; hV = obj.pHoldV;
            gyro = zeros(N, 3); accel = zeros(N, 3);
            dTheta = zeros(N, 3); dVel = zeros(N, 3); valid = false(N, 1);
            for k = 1:N
                xg = wm(k,:); xa = am(k,:);
                accG = accG + xg; accA = accA + xa;
                thA = thA + (xg + prevG)*hdt;
                vA  = vA + (xa + prevA)*hdt;
                prevG = xg; prevA = xa;
                cnt = cnt + 1;
                if cnt >= D
                    hG = obj.qout(accG/D, obj.pQoG, obj.pSatG);
                    hA = obj.qout(accA/D, obj.pQoA, obj.pSatA);
                    hT = obj.qout(thA, obj.pQoT, obj.pMaxT);
                    hV = obj.qout(vA, obj.pQoV, obj.pMaxV);
                    accG = zeros(1, 3); accA = zeros(1, 3);
                    thA = zeros(1, 3); vA = zeros(1, 3);
                    cnt = 0;
                    valid(k) = true;
                end
                gyro(k,:) = hG; accel(k,:) = hA; dTheta(k,:) = hT; dVel(k,:) = hV;
            end
            obj.pAccG = accG; obj.pAccA = accA; obj.pThA = thA; obj.pVA = vA;
            obj.pPrevG = prevG; obj.pPrevA = prevA; obj.pCnt = cnt;
            obj.pHoldG = hG; obj.pHoldA = hA; obj.pHoldT = hT; obj.pHoldV = hV;
        end

        % ---------------- Simulink arayüzü ----------------
        function num = getNumInputsImpl(~)
            num = 3;
        end
        function num = getNumOutputsImpl(~)
            num = 5;
        end
        function [n1, n2, n3] = getInputNamesImpl(~)
            n1 = 'f_b'; n2 = 'w_b'; n3 = 'wdot_b';
        end
        function [o1, o2, o3, o4, o5] = getOutputNamesImpl(~)
            o1 = 'gyro'; o2 = 'accel'; o3 = 'dTheta'; o4 = 'dVel'; o5 = 'valid';
        end
        function [s1, s2, s3, s4, s5] = getOutputSizeImpl(obj)
            n = rsm_frameRows(propagatedInputSize(obj, 1), 3);
            s1 = [n 3]; s2 = [n 3]; s3 = [n 3]; s4 = [n 3]; s5 = [n 1];
        end
        function [d1, d2, d3, d4, d5] = getOutputDataTypeImpl(~)
            d1 = 'double'; d2 = 'double'; d3 = 'double'; d4 = 'double'; d5 = 'logical';
        end
        function [c1, c2, c3, c4, c5] = isOutputComplexImpl(~)
            c1 = false; c2 = false; c3 = false; c4 = false; c5 = false;
        end
        function [f1, f2, f3, f4, f5] = isOutputFixedSizeImpl(~)
            f1 = true; f2 = true; f3 = true; f4 = true; f5 = true;
        end
        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', 1/obj.SampleRate);
        end
        function icon = getIconImpl(~)
            icon = sprintf('ADIS16470\nIMU');
        end
    end

    methods (Static, Access = protected)
        function header = getHeaderImpl
            header = matlab.system.display.Header(mfilename('class'), ...
                'Title', 'ADIS16470 IMU modeli', ...
                'Text', ['Girdi: CG özgül kuvveti f_b [m/s^2], omega_ib [rad/s], açısal ivme [rad/s^2] (gövde FRD). ' ...
                         'Taban hız 2000 Hz. valid = yeni çıkış örneği.']);
        end
        function groups = getPropertyGroupsImpl
            g1 = matlab.system.display.Section('Title', 'Konfigürasyon (registerler)', ...
                'PropertyList', {'SampleRate', 'DecRate', 'FiltCtrl', 'OutputBits', 'PadBiasNull', 'CbeTimeBase'});
            g2 = matlab.system.display.Section('Title', 'Montaj', ...
                'PropertyList', {'LeverArm', 'MountingDCM'});
            g3 = matlab.system.display.Section('Title', 'Hata modeli', ...
                'PropertyList', {'ErrorScale', 'Seed', 'EnableNoise', 'EnableBiasInstability', ...
                'EnableTurnOnBias', 'EnableScaleMisalignment', 'EnableNonlinearity', 'EnableGSensitivity', ...
                'EnableVRE', 'EnableBandwidth', 'EnableQuantization', 'EnableSaturation'});
            g4 = matlab.system.display.Section('Title', 'Datasheet parametreleri', ...
                'PropertyList', {'GyroRange', 'GyroNoiseDensity', 'GyroBiasInstability', 'GyroBiasCorrTimes', ...
                'GyroTurnOnBias', 'GyroScaleFactorError', 'GyroMisalignment', 'GyroNonlinearity', ...
                'GyroGSensitivity', 'GyroVRE', 'GyroBandwidth', 'AccelRange', 'AccelNoiseDensity', ...
                'AccelBiasInstability', 'AccelBiasCorrTimes', 'AccelTurnOnBias', 'AccelScaleFactorError', ...
                'AccelMisalignment', 'AccelNonlinRange', 'AccelNonlinValue', 'AccelBandwidth'});
            groups = [g1, g2, g3, g4];
        end
    end

    methods (Access = private)
        function r = rnd(obj, m, n)
            % Normal dağılımlı rastgele sayılar (Seed>=0 ise nesneye özel akış)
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

        function initFromFirstSample(obj, a0, w0)
            % GM bileşenleri durağan dağılımdan başlar (filter durumu = phi*x0)
            Kg = numel(obj.pPhiG); Ka = numel(obj.pPhiA);
            Xg = obj.pSigXG*reshape(obj.rnd(3*Kg, 1), 3, Kg).';
            Xa = obj.pSigXA*reshape(obj.rnd(3*Ka, 1), 3, Ka).';
            obj.pGmZg = obj.pPhiG.'.*Xg;
            obj.pGmZa = obj.pPhiA.'.*Xa;
            xg = sum(Xg, 1);
            xa = sum(Xa, 1);
            gDet = w0*obj.pTg.' + obj.pBg + xg;
            aDet = a0*obj.pTa.' + obj.pBa + xa;
            if obj.EnableNonlinearity
                gDet = gDet + obj.gyroNonlin(w0);
                aDet = aDet + obj.accelNonlin(a0);
            end
            if obj.EnableGSensitivity
                gDet = gDet + a0*obj.pGs.';
            end
            if obj.PadBiasNull
                % CBE: rampadaki ortalama gyro çıkışı (bias + g-duyarlılık + yer dönüş
                % hızı izdüşümü dahil) bias registerine yazılır -> kalıntı gürültü kalır
                obj.pBg = obj.pBg - gDet + obj.pNullRes;
                gDet = obj.pNullRes;
            end
            obj.pLpZg = lpSteady(obj.pLpBg, obj.pLpAg, gDet);
            obj.pLpZa = lpSteady(obj.pLpBa, obj.pLpAa, aDet);
            gq = gDet; aq = aDet;
            if obj.EnableQuantization
                gq = round(gq/obj.pQg)*obj.pQg;
                aq = round(aq/obj.pQa)*obj.pQa;
            end
            if obj.pNB > 1
                obj.pBzG = firSteady(obj.pHb, gq);
                obj.pBzA = firSteady(obj.pHb, aq);
            end
            obj.pVreZhp = -obj.pHpB(1)*a0;
            obj.pVreZms = 0;
            obj.pPrevG = gq; obj.pPrevA = aq;
            Ddt = obj.pD*obj.pDt;
            obj.pHoldG = obj.qout(gq, obj.pQoG, obj.pSatG);
            obj.pHoldA = obj.qout(aq, obj.pQoA, obj.pSatA);
            obj.pHoldT = obj.qout(gq*Ddt, obj.pQoT, obj.pMaxT);
            obj.pHoldV = obj.qout(aq*Ddt, obj.pQoV, obj.pMaxV);
            obj.pNeedInit = false;
        end

        function d = gyroNonlin(obj, w)
            % Saf kübik: küçük hızlarda eğim değişmez (ölçek hatası ayrı modellenir);
            % ±FS üzerinde en iyi doğruya göre maks. sapma = 0.4*c*FS = datasheet %FS
            FS = obj.pSatG;
            x = w/FS;
            d = x.^3.*(obj.pNlG*FS);
        end

        function d = accelNonlin(obj, a)
            g0 = 9.80665;
            ag = min(abs(a)/g0, obj.pNlTabX(end));
            e = interp1(obj.pNlTabX, obj.pNlTabY, ag, 'pchip');
            d = sign(a).*e.*obj.pNlA*g0;
        end

        function d = vreTerm(obj, a)
            [hp, obj.pVreZhp] = filter(obj.pHpB, obj.pHpA, a, obj.pVreZhp, 1);
            s = sum(hp.^2, 2)/9.80665^2;                       % titreşim^2 [g^2]
            [ms, obj.pVreZms] = filter(obj.pMsB, obj.pMsA, s, obj.pVreZms, 1);
            d = ms*obj.pVreK;
        end

        function y = qout(obj, x, q, lim)
            % Çıkış registeri: 32 bit yuvarlama, 16 bit = OUT sözcüğü (ikiye tümleyen kesme)
            if obj.EnableQuantization
                if obj.OutputBits == 16
                    y = floor(x/q)*q;
                else
                    y = round(x/q)*q;
                end
            else
                y = x;
            end
            y = min(max(y, -lim), lim);
        end
    end
end

%% ---------------- Yerel fonksiyonlar ----------------
function [b, a] = butter2(fc, fs)
% 2. derece Butterworth alçak geçiren (bilineer, ön-bükmeli)
K = tan(pi*fc/fs);
nrm = 1/(1 + sqrt(2)*K + K^2);
b0 = K^2*nrm;
b = [b0, 2*b0, b0];
a = [1, 2*(K^2 - 1)*nrm, (1 - sqrt(2)*K + K^2)*nrm];
end

function z = lpSteady(b, a, x0)
% filter() (DF2T) durumlarını sabit x0 girdisi için kararlı duruma getirir (DC kazanç 1)
z2 = (b(3) - a(3))*x0;
z1 = (b(2) - a(2))*x0 + z2;
z = [z1; z2];
end

function z = firSteady(h, x0)
L = numel(h);
z = zeros(L - 1, 3);
for i = 1:L - 1
    z(i,:) = sum(h(i + 1:end))*x0;
end
end

function M = offDiag(M)
M = M - diag(diag(M));
end

function kappa = gmAllanScale(T)
% Birim sigma'lı GM bileşenleri toplamının Allan sapması tabanı (log-ortalama).
% Tek GM için: tepe 0.617*sigma, tau = 1.89*T (IEEE Std 952, Ek C).
tau = logspace(log10(1.89*min(T)), log10(1.89*max(T)), 200);
s2 = zeros(size(tau));
for i = 1:numel(T)
    u = tau/T(i);
    s2 = s2 + (2./u).*(1 - (3 - 4*exp(-u) + exp(-2*u))./(2*u));
end
kappa = exp(mean(log(sqrt(s2))));
end
