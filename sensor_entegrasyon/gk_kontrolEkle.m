function info = gk_kontrolEkle(mdl, estVar, modVar)
%GK_KONTROLEKLE Kestiriciyi modele ekler ve kontrolcü girişlerine gerçek/kestirim anahtarı koyar.
%
%   info = gk_kontrolEkle('SonModel', 'gkEst', 'gkKaynak')
%     estVar - base workspace'teki gk_kestiriciCfg() yapısının adı
%     modVar - base workspace'teki anahtar değişkeni: 0 = gerçek değer (SonModel'in orijinal
%              bağlantısı), 1 = kestirim
%   Önce gk_sensorEkle çağrılmış olmalı (GK_IMU, GK_BARO, GK_MAG, GK_GNSS blokları).
%   Model dosyası kaydedilmez; her şey bellektedir.
%
%   Eklenenler
%     GK_Saat     Digital Clock (1/2000 s)
%     GK_INS      MATLAB System (GKInsGnss), 2 kHz, yorumlanan mod
%     GK_from_m, GK_ServoRL, GK_ServoTF  aerodinamik ölçüm için kütle ve kanat açısı kestirimi
%                 (servo komutu + SonModel'deki servo modelinin kopyası)
%     GK_Ayir     kestirici çıkışlarını ayırır; yanma bayrağı (kalkış var, yanma sonu yok -> 1)
%     GKH_*       kontrol tarafının kestirimle beslenen kopyaları. SonModel'deki bloklar
%                 add_block ile kopyalanır (kod/tablo/parametre birebir aynı kalır):
%                   GKH_F5     <- MATLAB Function5  (Flight_Signals: x, h, gamma, valid_motion)
%                   GKH_Alpha  <- MATLAB Function   (calc_alpha_3DOF)
%                   GKH_MachCtl<- MATLAB Function10 (KTS_Mach_Control: MachLut)
%                   GKH_CN_LUT, GKH_CP_LUT, GKH_Gain4/10/11, GKH_CNs, GKH_Lref, GKH_Cm0
%                              <- 2-D Lookup Table1/2, Gain4/10/11, MATLAB Function6/8, Constant17
%                              (kontrolcünün taban moment katsayısı Cm0; gerçek modelde gerçek
%                               alpha ve Mach'tan hesaplanıyordu)
%     GK_Mod_<n>  anahtar sabitleri (modVar(min(n,end))); GKS_<n> Switch blokları (u2 > 0.5 -> kestirim)
%
%   Anahtarlanan bağlantılar (yalnızca kontrolcü tarafı; aerodinamik/fizik gerçek değerde kalır)
%     ZOH2 gamma, ZOH3 Theta, ZOH4 AoA, ZOH5 q            -> Attitude Rate Control (100 Hz)
%     Attitude Rate Control u_air, W_air (aktivasyon Va > 5)
%     Path Guidance h, gamma
%     Reference_Trajectory (MATLAB Function19) itki, x, h, gamma
%     Moment_Allocation_DI (MATLAB Function21) Cm0, u_air, W_air, rho
%     DeltaCm_Curve_DI (MATLAB Function4) AoA, MachLut    (lut_valid -> active_total)
%     AND giriş 1 valid_motion                              (-> active_total)
%   Kütle/atalet tabloları (Iyy, cg) modelden gelmeye devam eder (ekip kararı).

%% Kestirici
x0 = -900; y0 = 2800;
add_block('simulink/Sources/Digital Clock', [mdl '/GK_Saat'], 'SampleTime', '1/2000', ...
    'Position', [x0-200 y0 x0-140 y0+30]);
ins = [mdl '/GK_INS'];
add_block('simulink/User-Defined Functions/MATLAB System', ins, 'System', 'GKInsGnss', ...
    'Position', [x0 y0 x0+220 y0+420]);
set_param(ins, 'Cfg', estVar, 'SampleTime', '1/2000');
set_param(ins, 'SimulateUsing', 'Interpreted execution');
src = {'GK_Saat', 1; 'GK_IMU', 5; 'GK_IMU', 3; 'GK_IMU', 4; 'GK_BARO', 3; 'GK_BARO', 1; ...
       'GK_MAG', 3; 'GK_MAG', 1; 'GK_GNSS', 5; 'GK_GNSS', 4; 'GK_GNSS', 7; 'GK_GNSS', 2; 'GK_GNSS', 3};
for i = 1:size(src, 1)
    add_line(mdl, outP(mdl, src{i,1}, src{i,2}), inP(mdl, 'GK_INS', i), 'autorouting', 'on');
end
% Aerodinamik ölçüm girişleri: kütle (modelin kütle tablosu) ve kanat açısı kestirimi.
% Kanat açısı: uçuş bilgisayarının servo komutu (Saturation7 çıkışı) SonModel'deki servo
% modelinin (Rate Limiter + Transfer Fcn) kopyasından geçirilir - servo konum ölçümü yok varsayımı.
add_block('simulink/Signal Routing/From', [mdl '/GK_from_m'], 'GotoTag', 'm_roket', ...
    'Position', [x0-200 y0+440 x0-140 y0+460]);
add_line(mdl, outP(mdl, 'GK_from_m', 1), inP(mdl, 'GK_INS', 14), 'autorouting', 'on');
add_block(blk(mdl, 'Rate Limiter'), [mdl '/GK_ServoRL'], 'Position', [x0-300 y0+480 x0-260 y0+510]);
add_block(blk(mdl, 'Transfer Fcn'), [mdl '/GK_ServoTF'], 'Position', [x0-200 y0+480 x0-140 y0+510]);
add_line(mdl, srcOf(mdl, 'Rate Limiter', 1), inP(mdl, 'GK_ServoRL', 1), 'autorouting', 'on');
add_line(mdl, outP(mdl, 'GK_ServoRL', 1), inP(mdl, 'GK_ServoTF', 1), 'autorouting', 'on');
add_line(mdl, outP(mdl, 'GK_ServoTF', 1), inP(mdl, 'GK_INS', 15), 'autorouting', 'on');

ay = [mdl '/GK_Ayir'];
add_block('simulink/User-Defined Functions/MATLAB Function', ay, 'Position', [x0+320 y0 x0+480 y0+300]);
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', ay);
ch.Script = ayirCode();
kp = [1 2 4];                                             % ctrl, nav, flags (sig değil)
for i = 1:3
    add_line(mdl, outP(mdl, 'GK_INS', kp(i)), inP(mdl, 'GK_Ayir', i), 'autorouting', 'on');
end
% GK_Ayir çıkışları: 1 Theta, 2 q, 3 u_air, 4 W_air, 5 rho, 6 Mach, 7 Xe, 8 Ve, 9 itki

%% Kontrol tarafı kopyaları
cp = @(srcName, newName, dx, dy) add_block(blk(mdl, srcName), [mdl '/' newName], ...
    'Position', [x0+600+dx y0+dy x0+720+dx y0+dy+60]);
cp('MATLAB Function5',  'GKH_F5',      0,   0);
cp('MATLAB Function',   'GKH_Alpha',   0, 120);
cp('MATLAB Function10', 'GKH_MachCtl', 0, 240);
cp('2-D Lookup Table1', 'GKH_CN_LUT',  200, 120);
cp('2-D Lookup Table2', 'GKH_CP_LUT',  200, 240);
cp('Gain4',             'GKH_Gain4',   400, 240);
cp('Gain10',            'GKH_Gain10',  550, 240);
cp('Gain11',            'GKH_Gain11',  550, 360);
cp('MATLAB Function6',  'GKH_CNs',     400, 120);
cp('Constant17',        'GKH_Lref',    550, 480);
cp('MATLAB Function8',  'GKH_Cm0',     750, 200);
add_block('simulink/Signal Routing/From', [mdl '/GKH_from_cg'], 'GotoTag', 'cg', ...
    'Position', [x0+1000 y0+360 x0+1060 y0+380]);

L = @(a, ap, b, bp) add_line(mdl, outP(mdl, a, ap), inP(mdl, b, bp), 'autorouting', 'on');
L('GK_Ayir', 7, 'GKH_F5', 1);                          % Xe
L('GK_Ayir', 8, 'GKH_F5', 2);                          % Ve
% x0 ve z_ground: SonModel'de Flight_Signals'a bağlı sabitler (aynı bloklar)
add_line(mdl, srcOf(mdl, 'MATLAB Function5', 3), inP(mdl, 'GKH_F5', 3), 'autorouting', 'on');
add_line(mdl, srcOf(mdl, 'MATLAB Function5', 4), inP(mdl, 'GKH_F5', 4), 'autorouting', 'on');
L('GK_Ayir', 3, 'GKH_Alpha', 1);                       % u_air
L('GK_Ayir', 4, 'GKH_Alpha', 2);                       % W_air
L('GK_Ayir', 6, 'GKH_MachCtl', 1);                     % Mach
L('GKH_Alpha', 2, 'GKH_CN_LUT', 1);                    % |alpha| (RASAero)
L('GK_Ayir', 6, 'GKH_CN_LUT', 2);
L('GKH_Alpha', 1, 'GKH_CP_LUT', 1);                    % signed alpha
L('GK_Ayir', 6, 'GKH_CP_LUT', 2);
L('GKH_CP_LUT', 1, 'GKH_Gain4', 1);
L('GKH_Gain4', 1, 'GKH_Gain10', 1);
L('GKH_CN_LUT', 1, 'GKH_CNs', 1);
L('GKH_Alpha', 1, 'GKH_CNs', 2);
L('GKH_from_cg', 1, 'GKH_Gain11', 1);
L('GKH_CNs', 1, 'GKH_Cm0', 1);
L('GKH_Gain11', 1, 'GKH_Cm0', 2);
L('GKH_Gain10', 1, 'GKH_Cm0', 3);
L('GKH_Lref', 1, 'GKH_Cm0', 4);
add_block('simulink/Sinks/Terminator', [mdl '/GKH_term_kts'], 'Position', [x0+800 y0+260 x0+820 y0+280]);
L('GKH_MachCtl', 2, 'GKH_term_kts', 1);

% Kestirim kaynakları
E = struct();
E.Theta = outP(mdl, 'GK_Ayir', 1);
E.q     = outP(mdl, 'GK_Ayir', 2);
E.u_air = outP(mdl, 'GK_Ayir', 3);
E.W_air = outP(mdl, 'GK_Ayir', 4);
E.rho   = outP(mdl, 'GK_Ayir', 5);
E.itki  = outP(mdl, 'GK_Ayir', 9);
E.x     = outP(mdl, 'GKH_F5', 1);
E.h     = outP(mdl, 'GKH_F5', 2);
E.gamma = outP(mdl, 'GKH_F5', 3);
E.valid_motion = outP(mdl, 'GKH_F5', 4);
E.AoA   = outP(mdl, 'GKH_Alpha', 1);
E.MachLut = outP(mdl, 'GKH_MachCtl', 1);
E.Cm0   = outP(mdl, 'GKH_Cm0', 1);

%% Anahtarlar
% Her anahtarın kendi sabiti: modVar skaler ise hepsi aynı, 19 elemanlı vektör ise tek tek
% (ör. yalnız seyrüsefer sinyalleri kestirimden, hava verisi gerçekten - tanı koşuları için)
spec = {'Zero-Order Hold2',      1, 'gamma',        'gamma'
        'Zero-Order Hold3',      1, 'Theta',        'Theta'
        'Zero-Order Hold4',      1, 'AoA_signed',   'AoA'
        'Zero-Order Hold5',      1, 'q',            'q'
        'Attitude Rate Control', 6, 'u_air',        'u_air'
        'Attitude Rate Control', 7, 'W_air',        'W_air'
        'Path Guidance',         3, 'h',            'h'
        'Path Guidance',         4, 'gamma',        'gamma'
        'MATLAB Function19',     2, 'itki',         'itki'
        'MATLAB Function19',     3, 'x',            'x'
        'MATLAB Function19',     4, 'h',            'h'
        'MATLAB Function19',     5, 'gamma',        'gamma'
        'MATLAB Function21',     3, 'Cm0',          'Cm0'
        'MATLAB Function21',     4, 'u_air',        'u_air'
        'MATLAB Function21',     5, 'W_air',        'W_air'
        'MATLAB Function21',     6, 'rho',          'rho'
        'MATLAB Function4',      1, 'AoA_signed',   'AoA'
        'MATLAB Function4',      2, 'MachLut',      'MachLut'
        'AND',                   1, 'valid_motion', 'valid_motion'};
for i = 1:size(spec, 1)
    dst = blk(mdl, spec{i,1});
    ph = get_param(dst, 'PortHandles');
    dP = ph.Inport(spec{i,2});
    ln = get_param(dP, 'Line');
    sb = get_param(ln, 'SrcBlockHandle');
    sP = get_param(ln, 'SrcPortHandle');
    assert(strcmp(get_param(sb, 'BlockType'), 'From') && strcmp(get_param(sb, 'GotoTag'), spec{i,3}), ...
        'gk_kontrolEkle: %s giriş %d beklenen From(%s) değil - model değişmiş olabilir', spec{i,1}, spec{i,2}, spec{i,3});
    delete_line(mdl, sP, dP);
    pos = get_param(dst, 'Position');
    sw = sprintf('GKS_%02d_%s', i, spec{i,4});
    add_block('simulink/Signal Routing/Switch', [mdl '/' sw], 'Criteria', 'u2 > Threshold', ...
        'Threshold', '0.5', 'Position', [pos(1)-90 pos(2)-60-40*i pos(1)-60 pos(2)-20-40*i]);
    swP = get_param([mdl '/' sw], 'PortHandles');
    mb = sprintf('GK_Mod_%02d', i);
    add_block('simulink/Sources/Constant', [mdl '/' mb], 'Value', sprintf('%s(min(%d, end))', modVar, i), ...
        'Position', [pos(1)-180 pos(2)-60-40*i pos(1)-130 pos(2)-40-40*i]);
    add_line(mdl, outP(mdl, mb, 1), swP.Inport(2), 'autorouting', 'on');
    add_line(mdl, E.(spec{i,4}), swP.Inport(1), 'autorouting', 'on');
    add_line(mdl, sP, swP.Inport(3), 'autorouting', 'on');
    add_line(mdl, swP.Outport(1), dP, 'autorouting', 'on');
end

%% Kayıtlar (5 ms)
lg = {'GK_INS', 1, 'gke_ctrl'; 'GK_INS', 2, 'gke_nav'; 'GK_INS', 3, 'gke_sig'; 'GK_INS', 4, 'gke_flags'; ...
      'GKH_Cm0', 1, 'gke_Cm0'; 'GK_Ayir', 9, 'gke_itki'; 'GKH_F5', 4, 'gke_valid'; 'GKH_MachCtl', 1, 'gke_MachLut'};
for i = 1:size(lg, 1)
    tb = sprintf('%s/zz_%s', mdl, lg{i,3});
    add_block('simulink/Sinks/To Workspace', tb, 'VariableName', lg{i,3}, 'SaveFormat', 'Timeseries', ...
        'SampleTime', '0.005', 'Position', [x0+1400 y0+40*i x0+1500 y0+40*i+20]);
    add_line(mdl, outP(mdl, lg{i,1}, lg{i,2}), inP(mdl, ['zz_' lg{i,3}], 1), 'autorouting', 'on');
end
% Karşılaştırma için gerçek değer tarafı (kontrolcünün gerçek modda gördüğü)
tr = {'Cm0', 'gkt_Cm0'; 'MachLut', 'gkt_MachLut'; 'valid_motion', 'gkt_valid'; 'x', 'gkt_x'};
for i = 1:size(tr, 1)
    fb = ['zz_from_' tr{i,2}];
    tb = ['zz_' tr{i,2}];
    add_block('simulink/Signal Routing/From', [mdl '/' fb], 'GotoTag', tr{i,1}, ...
        'Position', [x0+1250 y0+400+40*i x0+1310 y0+420+40*i]);
    add_block('simulink/Sinks/To Workspace', [mdl '/' tb], 'VariableName', tr{i,2}, 'SaveFormat', 'Timeseries', ...
        'SampleTime', '0.005', 'Position', [x0+1400 y0+400+40*i x0+1500 y0+420+40*i]);
    add_line(mdl, [fb '/1'], [tb '/1']);
end
info.logs = [lg(:,3); tr(:,2)].';
info.anahtarlar = spec;
end

%% ------------------------------------------------------------------------
function b = blk(mdl, name)
% Blok adındaki satır sonlarını boşluk gibi eşleyerek tam yolu döndürür
c = find_system(mdl, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'FollowLinks', 'on');
n = strrep(get_param(c, 'Name'), newline, ' ');
k = find(strcmp(n, name));
assert(numel(k) == 1, 'gk_kontrolEkle: blok bulunamadı: %s', name);
b = c{k};
end

function p = outP(mdl, name, k)
ph = get_param(blk(mdl, name), 'PortHandles');
p = ph.Outport(k);
end

function p = inP(mdl, name, k)
ph = get_param(blk(mdl, name), 'PortHandles');
p = ph.Inport(k);
end

function p = srcOf(mdl, name, k)
% name bloğunun k. girişini besleyen çıkış portu
ln = get_param(inP(mdl, name, k), 'Line');
p = get_param(ln, 'SrcPortHandle');
end

function code = ayirCode()
code = strjoin({
'function [Theta, q, u_air, W_air, rho, Mach, Xe, Ve, itki] = gk_ayir(ctrl, nav, flags)'
'%#codegen'
'% GKInsGnss çıkışları -> kontrolcü sinyalleri (gk_kontrolEkle.m)'
'% ctrl = [Theta q AoA gamma h x u_air W_air Va Mach rho qbar]'
'% nav  = [q_nb(4) v_ned(3) p_ned(3) ...], flags(1) kalkış, flags(6) yanma sonu'
'Theta = ctrl(1);'
'q     = ctrl(2);'
'u_air = ctrl(7);'
'W_air = ctrl(8);'
'rho   = ctrl(11);'
'Mach  = ctrl(10);'
'Ve = reshape(nav(5:7), 3, 1);'
'Xe = reshape(nav(8:10), 3, 1);'
'% Reference_Trajectory itki > 0 görünce kurulur, itki = 0 olunca yanma sonunu yakalar:'
'% kalkıştan yanma sonu algılanana kadar 1, sonra 0'
'itki = double(flags(1) > 0.5 && flags(6) < 0.5);'
'end'}, newline);
end
