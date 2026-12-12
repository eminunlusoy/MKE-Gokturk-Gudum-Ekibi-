classdef RM3100 < matlab.System
    %RM3100 PNI RM3100 manyeto-endüktif manyetometre modeli (User Manual r06).
    %
    %   mag = RM3100('Ozellik', Deger, ...)
    %   [B, counts, valid] = mag(B_ned, q_nb)
    %   [B, counts, valid] = mag(B_ned, q_nb, Bdist_b)   % HasDisturbanceInput = true
    %
    %   Girdiler (taban hız SampleRate):
    %     B_ned   - yer manyetik alanı, NED [µT] (N×3)
    %     q_nb    - yönelim kuaterniyonu [w x y z], NED->gövde (N×4)
    %     Bdist_b - (opsiyonel) araç kaynaklı değişken bozucu alan, gövde [µT] (N×3)
    %               ör. servo/motor akımları
    %   Çıktılar:
    %     B       - ölçülen alan, sensör eksenleri [µT] (nominal kazançla sayımdan çevrilmiş;
    %               sert/yumuşak demir DAHİL, yani kalibrasyon öncesi ham veri) (N×3)
    %     counts  - 24 bit ikiye tümleyen ham sayım değerleri (N×3)
    %     valid   - yeni örnek bayrağı (N×1)
    %
    %   Model:
    %     B_b = C_bn B_ned -> yumuşak demir W ve sert demir h (araç) -> montaj C_sb
    %     -> sensör kazanç hatası + eksen kayması (VARSAYIM, ayrık bobin yerleşimi)
    %     -> CMM ölçüm çevrimi: X, Y, Z eksenleri SIRAYLA ölçülür; her eksen kendi
    %        penceresinde (t_eksen ~ 1/maks tek eksen hızı) ortalanır -> dönen
    %        rokette eksenler arası zaman kayması hatası
    %     -> gürültü (Tablo 3-1, nicemleme dahil toplam) -> nicemleme (Gain LSB/µT)
    %     -> ±800 µT doyma
    %   Güncelleme hızı: TMRC registeri (Tablo 5-4, ~%7 tolerans), çevrim sayısının izin
    %   verdiği 3-eksen maksimum hızla (tek eksen hızı / 3) sınırlanır.

    properties (Nontunable)
        %SampleRate Taban (simülasyon adımı) hızı [Hz]
        SampleRate = 2000
        %CycleCount Çevrim sayısı (CCX=CCY=CCZ); 50/100/200 datasheet noktaları
        CycleCount = 200
        %Tmrc TMRC registeri (146=0x92 ... 159=0x9F); varsayılan 0x96 (~37 Hz)
        Tmrc = 150
        %HardIron Sert demir ofseti, gövde eksenleri [µT]
        HardIron = [0 0 0]
        %SoftIron Yumuşak demir matrisi (gövde)
        SoftIron = eye(3)
        %MountingDCM Gövde -> sensör eksen dönüşümü C_sb
        MountingDCM = eye(3)
        %GainErrorSigma Eksen kazanç hatası 1 sigma [%] (VARSAYIM: REXT/Rbias toleransı)
        GainErrorSigma = 1
        %MisalignmentSigma Bobin yerleşim/eğim hatası 1 sigma [deg] (VARSAYIM)
        MisalignmentSigma = 0.5
        %RateTolerance TMRC güncelleme hızı toleransı 1 sigma [%]
        RateTolerance = 7
        %Range Ölçüm aralığı [µT]
        Range = 800
        %ErrorScale İstatistiksel hata büyüklüklerinin çarpanı (0 = ideal sensör)
        ErrorScale = 1
        %Seed Rastgele tohum (<0: MATLAB global RNG)
        Seed = -1
    end

    properties (Nontunable)
        %HasDisturbanceInput Araç kaynaklı bozucu alan girişi ekle
        HasDisturbanceInput (1,1) logical = false
        %EnableNoise Ölçüm gürültüsü
        EnableNoise (1,1) logical = true
        %EnableQuantization Sayım nicemlemesi
        EnableQuantization (1,1) logical = true
        %EnableSaturation ±Range doyması
        EnableSaturation (1,1) logical = true
        %EnableGainMisalignment Sensör kazanç hatası ve eksen kayması
        EnableGainMisalignment (1,1) logical = true
        %EnableAxisTimeSkew Eksenlerin sırayla ölçülmesi (zaman kayması)
        EnableAxisTimeSkew (1,1) logical = true
        %EnableRateError TMRC hız toleransı
        EnableRateError (1,1) logical = true
    end

    properties (Constant, Hidden)
        CcTable      = [50 100 200]       % çevrim sayısı (Tablo 3-1)
        GainTable    = [20 38 75]         % [LSB/µT]
        NoiseTable   = [30 20 15]         % [nT]
        MaxRateTable = [1600 850 440]     % [Hz] tek eksen
        % TMRC 0x92..0x9F güncelleme hızları [Hz] (Tablo 5-4; 0x9E için 0.015 yazım hatası -> 0.15)
        TmrcRates    = [600 300 150 75 37 18 9 4.5 2.3 1.2 0.6 0.3 0.15 0.075]
    end

    properties (Access = private)
        pStream
        pGain; pSigN; pTAx; pPer; pTm
        pK; pT0; pS; pC
        pHoldB; pHoldC
        pNeedInit
    end

    methods
        function obj = RM3100(varargin)
            setProperties(obj, nargin, varargin{:});
        end

        function e = getTrueErrors(obj)
            %GETTRUEERRORS Gerçeklenmiş sabit hatalar ve zamanlama
            e.gain_LSBperuT = obj.pGain;
            e.noise_uT = obj.pSigN;
            e.axisTime_ms = obj.pTAx*1e3;
            e.updateRate_Hz = 1/obj.pPer;
            e.sensorGainMisalign = obj.pTm;
            e.hardIron_uT = obj.HardIron;
            e.softIron = obj.SoftIron;
        end
    end

    methods (Access = protected)
        function setupImpl(obj, varargin)
            if coder.target('MATLAB') && obj.Seed >= 0
                obj.pStream = RandStream('mt19937ar', 'Seed', obj.Seed);
            end
            es = obj.ErrorScale; d2r = pi/180;
            cc = obj.CycleCount;
            obj.pGain = interp1(obj.CcTable, obj.GainTable, cc, 'linear', 'extrap');
            if cc >= 50 && cc <= 200
                nz = interp1(obj.CcTable, obj.NoiseTable, cc);
            else
                nz = 15*sqrt(200/cc);
            end
            % Datasheet gürültüsü çıkışta ölçülür (nicemleme dahil) -> nicemleme payını çıkar
            sq = (1/obj.pGain)^2/12*obj.EnableQuantization;
            obj.pSigN = es*obj.EnableNoise*sqrt(max((nz/1000)^2 - sq, 0));
            obj.pTAx = interp1(obj.CcTable, 1./obj.MaxRateTable, cc, 'linear', 'extrap');
            idx = min(max(round(obj.Tmrc) - 145, 1), 14);
            clk = 1 + es*obj.EnableRateError*obj.RateTolerance/100*obj.rnd(1, 1);
            obj.pPer = max(1/(obj.TmrcRates(idx)*clk), 3*obj.pTAx);
            gm = es*obj.EnableGainMisalignment;
            dg = obj.GainErrorSigma/100*obj.rnd(3, 1);
            M = obj.MisalignmentSigma*d2r*reshape(obj.rnd(9, 1), 3, 3);
            obj.pTm = eye(3) + gm*(diag(dg) + (M - diag(diag(M))));
            obj.pK = 0; obj.pT0 = 0; obj.pS = zeros(1, 3); obj.pC = zeros(1, 3);
            obj.pHoldB = zeros(1, 3); obj.pHoldC = zeros(1, 3);
            obj.pNeedInit = true;
        end

        function resetImpl(obj)
            obj.pK = 0; obj.pT0 = 0; obj.pS = zeros(1, 3); obj.pC = zeros(1, 3);
            obj.pNeedInit = true;
        end

        function [B, counts, valid] = stepImpl(obj, Bin, qin, varargin)
            Bn = rsm_rows(Bin, 3);
            q  = rsm_rows(qin, 4);
            N  = size(Bn, 1);
            Bb = rsm_nav2body(q, Bn);
            Bv = Bb*obj.SoftIron.' + reshape(obj.HardIron, 1, 3);
            if obj.HasDisturbanceInput
                Bv = Bv + rsm_rows(varargin{1}, 3);
            end
            Bs = Bv*(obj.pTm*obj.MountingDCM).';
            if obj.pNeedInit
                obj.pHoldB = Bs(1,:);
                obj.pHoldC = round(Bs(1,:)*obj.pGain);
                obj.pNeedInit = false;
            end

            dt = 1/obj.SampleRate; k0 = obj.pK; t0 = obj.pT0;
            ta = obj.pTAx; per = obj.pPer; skew = obj.EnableAxisTimeSkew;
            S = obj.pS; C = obj.pC;
            B = zeros(N, 3); counts = zeros(N, 3); valid = false(N, 1);
            lim = obj.Range*obj.pGain;
            for k = 1:N
                t = (k0 + k - 1)*dt;
                if t >= t0 - 1e-12 && t < t0 + 3*ta
                    if skew
                        ax = min(max(floor((t - t0)/ta + 1e-9) + 1, 1), 3);   % kayan nokta payı: t0'dan ~1e-12 s önce ax=0 olmasın
                        S(ax) = S(ax) + Bs(k, ax);
                        C(ax) = C(ax) + 1;
                    else
                        S = S + Bs(k,:);
                        C = C + 1;
                    end
                end
                if t >= t0 + 3*ta - 1e-12
                    for ax = 1:3
                        if C(ax) == 0
                            S(ax) = Bs(k, ax); C(ax) = 1;
                        end
                    end
                    Bm = S./C + obj.pSigN*obj.rnd(3, 1).';
                    cnt = Bm*obj.pGain;
                    if obj.EnableQuantization
                        cnt = round(cnt);
                    end
                    if obj.EnableSaturation
                        cnt = min(max(cnt, -lim), lim);
                    end
                    obj.pHoldC = cnt;
                    obj.pHoldB = cnt/obj.pGain;
                    valid(k) = true;
                    S = zeros(1, 3); C = zeros(1, 3);
                    t0 = t0 + per;
                    if t0 + 3*ta <= t
                        t0 = t + dt;
                    end
                end
                B(k,:) = obj.pHoldB; counts(k,:) = obj.pHoldC;
            end
            obj.pK = k0 + N; obj.pT0 = t0; obj.pS = S; obj.pC = C;
        end

        % ---------------- Simulink arayüzü ----------------
        function num = getNumInputsImpl(obj)
            num = 2 + obj.HasDisturbanceInput;
        end
        function num = getNumOutputsImpl(~)
            num = 3;
        end
        function varargout = getInputNamesImpl(obj)
            varargout = {'B_ned', 'q_nb', 'Bdist_b'};
            varargout = varargout(1:2 + obj.HasDisturbanceInput);
        end
        function [o1, o2, o3] = getOutputNamesImpl(~)
            o1 = 'B'; o2 = 'counts'; o3 = 'valid';
        end
        function [s1, s2, s3] = getOutputSizeImpl(obj)
            n = rsm_frameRows(propagatedInputSize(obj, 1), 3);
            s1 = [n 3]; s2 = [n 3]; s3 = [n 1];
        end
        function [d1, d2, d3] = getOutputDataTypeImpl(~)
            d1 = 'double'; d2 = 'double'; d3 = 'logical';
        end
        function [c1, c2, c3] = isOutputComplexImpl(~)
            c1 = false; c2 = false; c3 = false;
        end
        function [f1, f2, f3] = isOutputFixedSizeImpl(~)
            f1 = true; f2 = true; f3 = true;
        end
        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', 1/obj.SampleRate);
        end
        function icon = getIconImpl(~)
            icon = sprintf('RM3100\nManyetometre');
        end
    end

    methods (Static, Access = protected)
        function header = getHeaderImpl
            header = matlab.system.display.Header(mfilename('class'), ...
                'Title', 'RM3100 manyetometre modeli', ...
                'Text', 'Girdi: yer alanı B_ned [µT], q_nb (NED->gövde). Çıkış ham (kalibrasyonsuz) alan [µT].');
        end
        function groups = getPropertyGroupsImpl
            g1 = matlab.system.display.Section('Title', 'Konfigürasyon (registerler)', ...
                'PropertyList', {'SampleRate', 'CycleCount', 'Tmrc'});
            g2 = matlab.system.display.Section('Title', 'Montaj / araç manyetizması', ...
                'PropertyList', {'HardIron', 'SoftIron', 'MountingDCM', 'HasDisturbanceInput'});
            g3 = matlab.system.display.Section('Title', 'Hata modeli', ...
                'PropertyList', {'ErrorScale', 'Seed', 'GainErrorSigma', 'MisalignmentSigma', 'RateTolerance', ...
                'Range', 'EnableNoise', 'EnableQuantization', 'EnableSaturation', 'EnableGainMisalignment', ...
                'EnableAxisTimeSkew', 'EnableRateError'});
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
    end
end
