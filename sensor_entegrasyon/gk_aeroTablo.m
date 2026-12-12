function A = gk_aeroTablo()
%GK_AEROTABLO Kestiricinin aerodinamik ölçüm modeli için SonModel tablolarını toplar.
%
%   A = gk_aeroTablo()
%   Tablolar SonModel'in 'Workspace Kod.txt' ve RASAero LUT betiklerinin base workspace'e
%   yazdığı değişkenlerden okunur (önce gk_ortam() çalışmış olmalı; değilse çağrılır).
%   Modeldeki bloklarla aynı:
%     CN0  : 2-D Lookup Table1 (CN_table; |alpha| <= 15 deg, Mach), işaret sign(alpha)
%     dCN  : n-D Lookup Table1 (dCN_table; alpha +-10 deg, delta +-15 deg, Mach 0.2-0.84 kırpılmış)
%            KTS_Mach_Control: Mach < 0.2 iken kanat etkisi 0
%     Sref : referans alanı
%   VARSAYIM: uçuş bilgisayarındaki aerodinamik veritabanı modeldekiyle aynı (kusursuz tablo).
%   Tablo belirsizliği Faz 5'te (Monte Carlo) ele alınacak.

if ~evalin('base', 'exist(''CN_table'', ''var'')')
    gk_ortam();
end
b = @(n) evalin('base', n);
A.CN_table   = b('CN_table');
A.CN_alpha   = b('CN_alpha_rad_vec');
A.CN_Mach    = b('CN_Mach_vec');
A.dCN_table  = b('dCN_table');
A.KTS_alpha  = b('KTS_alpha_rad_vec');
A.KTS_delta  = b('KTS_delta_rad_vec');
A.KTS_Mach   = b('KTS_Mach_vec');
A.Sref       = b('Sref');
A.alphaRasMax = 15*pi/180;        % calc_alpha_3DOF: RASAero |alpha| sınırı
A.ktsAlphaMax = 10*pi/180;        % Saturation3
A.ktsDeltaMax = 15*pi/180;        % Saturation4
A.ktsMachMin  = 0.20;             % KTS_Mach_Control
A.ktsMachMax  = 0.84;
A.servoTau    = b('servo_tau');   % [s] servo modelinin (Transfer Fcn) zaman sabiti
end
