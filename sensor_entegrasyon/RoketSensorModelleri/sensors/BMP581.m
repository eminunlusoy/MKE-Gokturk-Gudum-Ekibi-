classdef BMP581 < matlab.System
    %BMP581 Bosch BMP581 barometrik basınç sensörü modeli (datasheet BST-BMP581-DS004-13, Rev 1.13).
    %
    %   baro = BMP581('Ozellik', Deger, ...)
    %   [press, temp, valid, inRange] = baro(pStatic, mach, Tsensor)
    %
    %   Girdiler (N×1, taban hız SampleRate):
    %     pStatic - serbest akış statik basıncı [Pa]
    %     mach    - Mach sayısı (statik port basınç hatası için)
    %     Tsensor - sensör (aviyonik bölme) sıcaklığı [degC]
    %   Çıktılar (N×1):
    %     press   - ölçülen basınç [Pa] (1/64 Pa çözünürlük)
    %     temp    - ölçülen sıcaklık [degC] (1/65536 degC)
    %     valid   - yeni örnek (veri hazır) bayrağı
    %     inRange - ham ölçüm 30-125 kPa çalışma aralığında mı
    %   Çıkışlar yeni örnek gelene kadar son değeri tutar.
    %
    %   Model zinciri:
    %     statik port hatası p_port = p*(1 + 0.7*M^2*Cp(M))  [kurulum, VARSAYIM tablo]
    %     -> havalandırma gecikmesi (1. derece, VentTimeConstant)       [kurulum]
    %     -> ölçüm çevrimi: ODR periyodunda sıcaklık (t_conv_t) ardından basınç
    %        (t_conv_p) dönüşüm penceresi, pencere ortalaması (Tablo 4)
    %     -> ofset (±0.5 hPa maks, lehim kayması), göreli kazanç hatası (6 Pa/10 kPa),
    %        TCO (±0.5 Pa/K), OSR'ye bağlı RMS gürültü (Tablo 9)
    %     -> 30-125 kPa doyma -> IIR filtre (DSP_IIR) -> 1/64 Pa nicemleme
    %   ODR doğruluğu ±%10 (saat hatası) tüm zamanlamaya uygulanır.
    %   NORMAL modda Tablo 7'ye göre geçersiz OSR/ODR seçiminde cihaz gibi
    %   varsayılan OSR'ye düşer (ODR>=160 Hz: 1/1, aksi 2/2) ve uyarı verir.

    properties (Nontunable)
        %SampleRate Taban (simülasyon adımı) hızı [Hz]
        SampleRate = 2000
        %PowerMode Güç modu: normal (ODR ile) | continuous (maks. hız)
        PowerMode = 'normal'
        %OsrP Basınç aşırı örnekleme (1,2,4,...,128)
        OsrP = 8
        %OsrT Sıcaklık aşırı örnekleme (1,2,4,...,128)
        OsrT = 1
        %Odr NORMAL mod çıkış hızı [Hz]; tablodaki en yakın değere yuvarlanır
        Odr = 120
        %IirCoeffP Basınç IIR katsayısı (0=bypass,1,3,7,15,31,63,127)
        IirCoeffP = 0
        %IirCoeffT Sıcaklık IIR katsayısı
        IirCoeffT = 0
        %VentTimeConstant Aviyonik bölme havalandırma gecikmesi [s] (VARSAYIM)
        VentTimeConstant = 0.05
        %PortCpMach Statik port basınç katsayısı tablosu - Mach kırılma noktaları
        PortCpMach = [0 0.8 0.9 1.0 1.1 1.2 2.0]
        %PortCpValue Statik port basınç katsayısı Cp(M) (VARSAYIM - CFD/test verisiyle değiştirin)
        PortCpValue = [0 -0.015 -0.03 -0.07 0 0.01 0]
        %ErrorScale İstatistiksel hata büyüklüklerinin çarpanı (0 = ideal sensör)
        ErrorScale = 1
        %Seed Rastgele tohum (<0: MATLAB global RNG)
        Seed = -1
    end

    properties (Constant, Hidden)
        PowerModeSet = matlab.system.StringSet({'normal', 'continuous'})
        % ODR registeri değerleri [Hz] (bölüm 7.34)
        OdrTable = [240 218.537 199.111 179.2 160 149.333 140 129.855 120 110.164 100.299 89.6 ...
                    80 70 60 50.056 45.025 40 35 30 25.005 20 15 10 5 4 3 2 1 0.5 0.25 0.125]
        % NORMAL modda OSR_P (satır) / OSR_T (sütun) için maksimum ODR [Hz] (Tablo 7)
        MaxOdrTable = [240 240 240 240 200 130 80 40; ...
                       240 240 240 220 180 120 70 40; ...
                       220 220 200 180 140 100 70 40; ...
                       140 140 130 120 100  80 50 35; ...
                        80  80  80  70  70  50 45 30; ...
                        45  45  40  40  40  35 30 20; ...
                        20  20  20  20  20  20 15 15; ...
                        10  10  10  10  10  10 10  5]
    end

    properties (Nontunable)
        %UseIirOutput Veri registerinde IIR çıkışı (shdw_sel_iir_p)
        UseIirOutput (1,1) logical = true
        %EnableMachError Statik port Mach hatası (kurulum etkisi)
        EnableMachError (1,1) logical = false
        %EnableVentLag Havalandırma gecikmesi (kurulum etkisi)
        EnableVentLag (1,1) logical = true
        %SaturateOutOfRange 30-125 kPa dışında doyma
        SaturateOutOfRange (1,1) logical = true
        %EnableNoise RMS gürültü
        EnableNoise (1,1) logical = true
        %EnableOffset Mutlak ofset (basınç ve sıcaklık)
        EnableOffset (1,1) logical = true
        %EnableGainError Göreli doğruluk (kazanç) hatası
        EnableGainError (1,1) logical = true
        %EnableTco Ofset sıcaklık katsayısı
        EnableTco (1,1) logical = true
        %EnableQuantization Çıkış nicemlemesi
        EnableQuantization (1,1) logical = true
        %EnableOdrError ODR / saat doğruluğu hatası
        EnableOdrError (1,1) logical = true
    end

    properties (Nontunable)
        %NoiseRmsTable Basınç RMS gürültüsü, OSR_P = 1..128 [Pa] (Tablo 9)
        NoiseRmsTable = [0.78 0.58 0.41 0.30 0.21 0.15 0.11 0.08]
        %ConvTimePTable Basınç dönüşüm süresi, OSR = 1..128 [ms] (Tablo 4)
        ConvTimePTable = [1.0 1.7 2.9 5.4 10.4 20.4 40.4 80.4]
        %ConvTimeTTable Sıcaklık dönüşüm süresi, OSR = 1..128 [ms] (Tablo 4)
        ConvTimeTTable = [1.0 1.1 1.5 2.1 3.3 5.8 10.8 20.8]
        %OffsetSigma Mutlak basınç ofseti 1 sigma [Pa] (±75 Pa tam aralık/lehim sonrası = 3 sigma)
        OffsetSigma = 25
        %GainErrorSigma Göreli doğruluk 1 sigma [%] (6 Pa / 10 kPa)
        GainErrorSigma = 0.06
        %TcoSigma Ofset sıcaklık katsayısı 1 sigma [Pa/K]
        TcoSigma = 0.5
        %TempOffsetSigma Sıcaklık mutlak doğruluğu 1 sigma [K]
        TempOffsetSigma = 0.5
        %TempNoise Sıcaklık gürültüsü [K] (VARSAYIM)
        TempNoise = 0.005
        %OdrAccuracy ODR doğruluğu [%] (3 sigma)
        OdrAccuracy = 10
        %PressureMin Çalışma aralığı alt sınırı [Pa]
        PressureMin = 30000
        %PressureMax Çalışma aralığı üst sınırı [Pa]
        PressureMax = 125000
    end

    properties (Access = private)
        pStream
        pEffOdr; pOdrValid
        pDt; pTP; pTT; pPer; pSigP; pSigT; pOff; pGain; pTco; pTOff; pVentA
        pK; pT0; pSumP; pNP; pSumT; pNT
        pVentZ; pIirP; pIirT; pFirstMeas
        pHoldP; pHoldT; pHoldR
        pNeedInit
    end

    methods
        function obj = BMP581(varargin)
            setProperties(obj, nargin, varargin{:});
        end

        function e = getTrueErrors(obj)
            %GETTRUEERRORS Gerçeklenmiş sabit hatalar
            e.pressureOffset_Pa = obj.pOff;
            e.gainError = obj.pGain;
            e.tco_PaPerK = obj.pTco;
            e.tempOffset_K = obj.pTOff;
            e.effectiveOdr_Hz = obj.pEffOdr;
            e.odrIsValid = obj.pOdrValid;
            e.convTimeP_ms = obj.pTP*1e3;
            e.convTimeT_ms = obj.pTT*1e3;
        end
    end

    methods (Access = protected)
        function setupImpl(obj, ~, ~, ~)
            if coder.target('MATLAB') && obj.Seed >= 0
                obj.pStream = RandStream('mt19937ar', 'Seed', obj.Seed);
            end
            es = obj.ErrorScale; dt = 1/obj.SampleRate;
            obj.pDt = dt;
            iP = osrIndex(obj.OsrP); iT = osrIndex(obj.OsrT);
            [~, iO] = min(abs(obj.OdrTable - obj.Odr));
            odr = obj.OdrTable(iO);
            isNormal = strcmp(obj.PowerMode, 'normal');
            valid = true;
            if isNormal && odr > obj.MaxOdrTable(iP, iT) + 1e-9
                valid = false;
                if odr >= 160
                    iP = 1; iT = 1;
                else
                    iP = 2; iT = 2;
                end
                if coder.target('MATLAB')
                    warning('BMP581:invalidOdr', ...
                        'BMP581: OSR_P=%d/OSR_T=%d ile %.3f Hz geçersiz (Tablo 7). Cihaz OSR=%d/%d kullanır.', ...
                        obj.OsrP, obj.OsrT, odr, 2^(iP - 1), 2^(iT - 1));
                end
            end
            obj.pOdrValid = valid;
            clk = 1 + es*obj.EnableOdrError*(obj.OdrAccuracy/300)*obj.rnd(1, 1);  % saat oranı
            obj.pTP = obj.ConvTimePTable(iP)*1e-3/clk;
            obj.pTT = obj.ConvTimeTTable(iT)*1e-3/clk;
            if isNormal
                obj.pPer = 1/(odr*clk);
            else
                obj.pPer = obj.pTP + obj.pTT;
            end
            obj.pEffOdr = 1/obj.pPer;
            obj.pSigP = es*obj.EnableNoise*obj.NoiseRmsTable(iP);
            obj.pSigT = es*obj.EnableNoise*obj.TempNoise;
            obj.pOff  = es*obj.EnableOffset*obj.OffsetSigma*obj.rnd(1, 1);
            obj.pGain = es*obj.EnableGainError*obj.GainErrorSigma/100*obj.rnd(1, 1);
            obj.pTco  = es*obj.EnableTco*obj.TcoSigma*obj.rnd(1, 1);
            obj.pTOff = es*obj.EnableOffset*obj.TempOffsetSigma*obj.rnd(1, 1);
            if obj.EnableVentLag && obj.VentTimeConstant > 0
                obj.pVentA = exp(-dt/obj.VentTimeConstant);
            else
                obj.pVentA = 0;
            end
            obj.pK = 0; obj.pT0 = 0;
            obj.pSumP = 0; obj.pNP = 0; obj.pSumT = 0; obj.pNT = 0;
            obj.pVentZ = 0; obj.pIirP = 0; obj.pIirT = 0; obj.pFirstMeas = true;
            obj.pHoldP = 0; obj.pHoldT = 0; obj.pHoldR = true;
            obj.pNeedInit = true;
        end

        function resetImpl(obj)
            obj.pK = 0; obj.pT0 = 0;
            obj.pSumP = 0; obj.pNP = 0; obj.pSumT = 0; obj.pNT = 0;
            obj.pVentZ = 0; obj.pIirP = 0; obj.pIirT = 0; obj.pFirstMeas = true;
            obj.pNeedInit = true;
        end

        function [press, temp, valid, inRange] = stepImpl(obj, pIn, mIn, tIn)
            pInf = pIn(:); mach = mIn(:); Ts = tIn(:);
            N = numel(pInf);

            % Statik port basıncı (Mach'a bağlı kurulum hatası)
            pPort = pInf;
            if obj.EnableMachError
                mq = min(max(mach, obj.PortCpMach(1)), obj.PortCpMach(end));
                cp = interp1(obj.PortCpMach, obj.PortCpValue, mq, 'linear');
                pPort = pInf.*(1 + 0.7*mach.^2.*cp);
            end
            if obj.pNeedInit
                obj.pVentZ = obj.pVentA*pPort(1);
                obj.pHoldP = pPort(1); obj.pHoldT = Ts(1);
                obj.pNeedInit = false;
            end
            % Havalandırma gecikmesi
            [pBay, obj.pVentZ] = filter(1 - obj.pVentA, [1 -obj.pVentA], pPort, obj.pVentZ, 1);

            % Ölçüm çevrimleri
            dt = obj.pDt; k0 = obj.pK; t0 = obj.pT0;
            tT = obj.pTT; tP = obj.pTP; per = obj.pPer;
            sP = obj.pSumP; nP = obj.pNP; sT = obj.pSumT; nT = obj.pNT;
            press = zeros(N, 1); temp = zeros(N, 1);
            valid = false(N, 1); inRange = true(N, 1);
            for k = 1:N
                t = (k0 + k - 1)*dt;
                if t >= t0 - 1e-12
                    if t < t0 + tT
                        sT = sT + Ts(k); nT = nT + 1;
                    elseif t < t0 + tT + tP
                        sP = sP + pBay(k); nP = nP + 1;
                    end
                end
                if t >= t0 + tT + tP - 1e-12
                    if nP == 0, sP = pBay(k); nP = 1; end
                    if nT == 0, sT = Ts(k); nT = 1; end
                    obj.measure(sP/nP, sT/nT);
                    valid(k) = true;
                    sP = 0; nP = 0; sT = 0; nT = 0;
                    t0 = t0 + per;
                    if t0 + tT + tP <= t
                        t0 = t + dt;      % zamanlama kayması koruması
                    end
                end
                press(k) = obj.pHoldP; temp(k) = obj.pHoldT; inRange(k) = obj.pHoldR;
            end
            obj.pK = k0 + N; obj.pT0 = t0;
            obj.pSumP = sP; obj.pNP = nP; obj.pSumT = sT; obj.pNT = nT;
        end

        % ---------------- Simulink arayüzü ----------------
        function num = getNumInputsImpl(~)
            num = 3;
        end
        function num = getNumOutputsImpl(~)
            num = 4;
        end
        function [n1, n2, n3] = getInputNamesImpl(~)
            n1 = 'p_static'; n2 = 'mach'; n3 = 'T_sensor';
        end
        function [o1, o2, o3, o4] = getOutputNamesImpl(~)
            o1 = 'press'; o2 = 'temp'; o3 = 'valid'; o4 = 'inRange';
        end
        function [s1, s2, s3, s4] = getOutputSizeImpl(obj)
            n = prod(propagatedInputSize(obj, 1));
            s1 = [n 1]; s2 = [n 1]; s3 = [n 1]; s4 = [n 1];
        end
        function [d1, d2, d3, d4] = getOutputDataTypeImpl(~)
            d1 = 'double'; d2 = 'double'; d3 = 'logical'; d4 = 'logical';
        end
        function [c1, c2, c3, c4] = isOutputComplexImpl(~)
            c1 = false; c2 = false; c3 = false; c4 = false;
        end
        function [f1, f2, f3, f4] = isOutputFixedSizeImpl(~)
            f1 = true; f2 = true; f3 = true; f4 = true;
        end
        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', 1/obj.SampleRate);
        end
        function icon = getIconImpl(~)
            icon = sprintf('BMP581\nBarometre');
        end
    end

    methods (Static, Access = protected)
        function header = getHeaderImpl
            header = matlab.system.display.Header(mfilename('class'), ...
                'Title', 'BMP581 barometre modeli', ...
                'Text', 'Girdi: statik basınç [Pa], Mach, sensör sıcaklığı [degC]. valid = veri hazır.');
        end
        function groups = getPropertyGroupsImpl
            g1 = matlab.system.display.Section('Title', 'Konfigürasyon (registerler)', ...
                'PropertyList', {'SampleRate', 'PowerMode', 'OsrP', 'OsrT', 'Odr', 'IirCoeffP', ...
                'IirCoeffT', 'UseIirOutput'});
            g2 = matlab.system.display.Section('Title', 'Kurulum etkileri', ...
                'PropertyList', {'EnableMachError', 'PortCpMach', 'PortCpValue', 'EnableVentLag', ...
                'VentTimeConstant'});
            g3 = matlab.system.display.Section('Title', 'Hata modeli', ...
                'PropertyList', {'ErrorScale', 'Seed', 'SaturateOutOfRange', 'EnableNoise', 'EnableOffset', ...
                'EnableGainError', 'EnableTco', 'EnableQuantization', 'EnableOdrError'});
            g4 = matlab.system.display.Section('Title', 'Datasheet parametreleri', ...
                'PropertyList', {'NoiseRmsTable', 'ConvTimePTable', 'ConvTimeTTable', 'OffsetSigma', ...
                'GainErrorSigma', 'TcoSigma', 'TempOffsetSigma', 'TempNoise', 'OdrAccuracy', ...
                'PressureMin', 'PressureMax'});
            groups = [g1, g2, g3, g4];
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

        function measure(obj, pTrue, TTrue)
            rn = obj.rnd(2, 1);
            pr = pTrue*(1 + obj.pGain) + obj.pOff + obj.pTco*(TTrue - 25) + obj.pSigP*rn(1);
            tr = TTrue + obj.pTOff + obj.pSigT*rn(2);
            inr = pr >= obj.PressureMin && pr <= obj.PressureMax;
            if obj.SaturateOutOfRange
                pr = min(max(pr, obj.PressureMin), obj.PressureMax);
            end
            cP = obj.IirCoeffP; cT = obj.IirCoeffT;
            if obj.pFirstMeas
                obj.pIirP = pr; obj.pIirT = tr;
                obj.pFirstMeas = false;
            else
                obj.pIirP = (obj.pIirP*cP + pr)/(cP + 1);
                obj.pIirT = (obj.pIirT*cT + tr)/(cT + 1);
            end
            if obj.UseIirOutput
                pq = obj.pIirP; tq = obj.pIirT;
            else
                pq = pr; tq = tr;
            end
            if obj.EnableQuantization
                pq = round(pq*64)/64;
                tq = round(tq*65536)/65536;
            end
            obj.pHoldP = pq; obj.pHoldT = tq; obj.pHoldR = inr;
        end
    end
end

function i = osrIndex(osr)
i = min(max(round(log2(max(osr, 1))) + 1, 1), 8);
end
