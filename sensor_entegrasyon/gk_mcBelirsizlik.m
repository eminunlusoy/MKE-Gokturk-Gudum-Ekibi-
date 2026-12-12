function info = gk_mcBelirsizlik(mdl, mcVar, ruzVar, mNomVar)
%GK_MCBELIRSIZLIK Monte Carlo için "gerçek dünya" parametrelerini değişkene bağlar (Faz 5).
%
%   info = gk_mcBelirsizlik('SonModel', 'gkMC', 'gkRuzgar', 'gkMnom')
%
%   gk_kontrolEkle'den SONRA çağrılmalı: kontrolcü tarafındaki kopyalar (GKH_*, GK_ServoRL/TF)
%   o anda kopyalandığı için nominal kalır; yalnızca SonModel'in gerçek dünya blokları
%   değişir. Değişiklikler bellekte, .slx kaydedilmez.
%
%   mcVar (base workspace yapısı) alanları; nominal değerler parantez içinde:
%     fCN   (1)  CN0 tablosu çarpan alanı          2-D Lookup Table1
%     fFin  (1)  kanat ΔCN ve ΔCm çarpan alanı     n-D Lookup Table1, n-D Lookup Table
%                (gk_mcAlan kCN/kFin ve isteğe bağlı şekil katsayılarından üretir)
%     dCP   (0)  basınç merkezi kayması [m] (+ kuyruğa doğru)   2-D Lookup Table2 (inç)
%     dm    (0)  kuru kütle farkı [kg]            İtki-Kütle Bloğu/Constant5
%     kP    (1)  yakıt kütlesi ölçeği             İtki-Kütle Bloğu/Constant2, Constant4
%     kT    (1)  itki ölçeği (toplam itki de aynı oranda; yanma süresi aynı)
%                                                 İtki-Kütle Bloğu/1-D Lookup Table, Constant1
%     kTau  (1)  servo zaman sabiti ölçeği        Transfer Fcn
%     dServo(0)  servo ofseti [rad]               Transfer Fcn çıkışına eklenen Bias
%     dRail (0)  rampa açısı farkı [deg]          6DOF eul_0
%   ruzVar: [U10 [m/s], geldiği yön [deg], üstel profil katsayısı p, h_min [m]]
%     U(h) = U10*(max(h, h_min)/10)^p  ->  [6 0 0 1] SonModel'in sabit rüzgârının aynısı.
%   mNomVar: [t m] nominal kütle tablosu. Kestiricinin aerodinamik ölçümündeki kütle girişi
%     artık modelin (gerçek) kütlesi değil bu tablo: uçuş bilgisayarı yalnız nominali bilir.

info = struct();

%% 1) Rüzgâr: MATLAB Function11 irtifaya bağlı, parametreli
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/MATLAB Function11']);
assert(numel(ch) == 1 && contains(ch.Script, 'wind_speed_mps = 6.0;'), ...
    'MATLAB Function11 beklenen rüzgâr fonksiyonu değil');
ch.Script = ruzgarKodu();
ruz = [mdl '/GK_MC_Ruzgar'];
add_block('simulink/Sources/Constant', ruz, 'Value', ruzVar, 'Position', [-1300 -400 -1200 -380]);
add_block('simulink/Signal Routing/From', [mdl '/GK_MC_fromZ'], 'GotoTag', 'Z', ...
    'Position', [-1300 -440 -1240 -420]);
ph = get_param([mdl '/MATLAB Function11'], 'PortHandles');
assert(numel(ph.Inport) == 4, 'Rüzgâr fonksiyonunun giriş sayısı güncellenmedi');
add_line(mdl, outP(mdl, 'GK_MC_fromZ'), ph.Inport(3), 'autorouting', 'on');
add_line(mdl, outP(mdl, 'GK_MC_Ruzgar'), ph.Inport(4), 'autorouting', 'on');

%% 2) Aerodinamik tablolar (gerçek dünya)
% çarpan alanları gk_mcAlan ile (saf ölçekte sabit alan = kCN, kFin)
ayarla(mdl, '2-D Lookup Table1', 'Table', 'CN_table', ['CN_table.*' mcVar '.fCN']);
ayarla(mdl, 'n-D Lookup Table1', 'Table', 'dCN_table', ['dCN_table.*' mcVar '.fFin']);
ayarla(mdl, 'n-D Lookup Table', 'Table', 'dCm_table', ['dCm_table.*' mcVar '.fFin']);
ayarla(mdl, '2-D Lookup Table2', 'Table', 'CP_table', ['CP_table + ' mcVar '.dCP/0.0254']);

%% 3) Kütle ve itki
ik = 'İtki-Kütle Bloğu/';
ayarla(mdl, [ik 'Constant5'], 'Value', 'm_rocket', ['m_rocket + ' mcVar '.dm']);
ayarla(mdl, [ik 'Constant2'], 'Value', 'm_propellant', ['m_propellant*' mcVar '.kP']);
ayarla(mdl, [ik 'Constant4'], 'Value', 'm_propellant', ['m_propellant*' mcVar '.kP']);
ayarla(mdl, [ik '1-D Lookup Table'], 'Table', 'thrust', ['thrust*' mcVar '.kT']);
ayarla(mdl, [ik 'Constant1'], 'Value', 'I_total', ['I_total*' mcVar '.kT']);

%% 4) Servo: zaman sabiti ve ofset
ayarla(mdl, 'Transfer Fcn', 'Denominator', '[servo_tau 1]', ['[servo_tau*' mcVar '.kTau 1]']);
tf = blk(mdl, 'Transfer Fcn');
ph = get_param(tf, 'PortHandles');
ln = get_param(ph.Outport, 'Line');
dst = get_param(ln, 'DstPortHandle');
delete_line(ln);
p = get_param(tf, 'Position');
add_block('simulink/Math Operations/Bias', [mdl '/GK_MC_ServoOfset'], 'Bias', [mcVar '.dServo'], ...
    'Position', [p(3)+15 p(2) p(3)+45 p(4)]);
add_line(mdl, ph.Outport, inP(mdl, 'GK_MC_ServoOfset'), 'autorouting', 'on');
for k = 1:numel(dst)
    add_line(mdl, outP(mdl, 'GK_MC_ServoOfset'), dst(k), 'autorouting', 'on');
end
info.servoHedef = numel(dst);

%% 5) Rampa açısı
ayarla(mdl, '6DOF (Quaternion)', 'eul_0', '[0 45*pi/180 0]', ['[0 (45+' mcVar '.dRail)*pi/180 0]']);

%% 6) Kestiricinin kütle girişi: nominal tablo
fm = [mdl '/GK_from_m'];
ph = get_param(fm, 'PortHandles');
ln = get_param(ph.Outport, 'Line');
dst = get_param(ln, 'DstPortHandle');
p = get_param(fm, 'Position');
delete_line(ln);
delete_block(fm);
add_block('simulink/Lookup Tables/1-D Lookup Table', [mdl '/GK_mNom'], ...
    'Table', [mNomVar '(:,2)'], 'BreakpointsForDimension1', [mNomVar '(:,1)'], ...
    'ExtrapMethod', 'Clip', 'Position', p + [0 0 20 10]);
add_line(mdl, outP(mdl, 'GK_Saat'), inP(mdl, 'GK_mNom'), 'autorouting', 'on');
add_line(mdl, outP(mdl, 'GK_mNom'), dst, 'autorouting', 'on');
end

%% ------------------------------------------------------------------------
function ayarla(mdl, ad, prm, eski, yeni)
b = blk(mdl, ad);
v = get_param(b, prm);
assert(strcmp(strtrim(v), eski), '%s.%s beklenen "%s", bulunan "%s"', ad, prm, eski, v);
set_param(b, prm, yeni);
end

function b = blk(mdl, ad)
% ad içinde '/' varsa alt sistem yolu; satır sonu boşluk sayılır
parca = strsplit(ad, '/');
kok = mdl;
for i = 1:numel(parca)
    c = find_system(kok, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'FollowLinks', 'on');
    c = c(2:end);
    nm = strrep(get_param(c, 'Name'), newline, ' ');
    j = find(strcmp(nm, parca{i}));
    assert(numel(j) == 1, 'Blok bulunamadı: %s', ad);
    kok = c{j};
end
b = kok;
end

function h = outP(mdl, ad)
ph = get_param(blk(mdl, ad), 'PortHandles'); h = ph.Outport(1);
end

function h = inP(mdl, ad)
ph = get_param(blk(mdl, ad), 'PortHandles'); h = ph.Inport(1);
end

function s = ruzgarKodu()
s = strjoin({
'function [V_air_b, V_wind_b, V_air_mag] = WindRelativeVelocity_OpenRocket(V_ground_b, DCM_be, Z, ruz)'
'%#codegen'
'% GOKTURK 1stageVson rüzgâr modeli - Faz 5 (Monte Carlo) sürümü, gk_mcBelirsizlik.m ekledi.'
'% SonModel''in sabit rüzgârı ruz = [6 0 0 1] ile birebir aynıdır.'
'%'
'% ruz = [U10 from_deg p h_min]: 10 m''deki hız [m/s], geldiği yön [deg] (0 = kuzeyden),'
'%       üstel profil U(h) = U10*(max(h,h_min)/10)^p.'
'% Z   : NED aşağı konum (rampa Z = 0), h = -Z.'
'% Frame: Earth NED: +X North, +Y East, +Z Down. Body: +X Forward, +Y Right, +Z Down.'
''
'h = max(-Z, 0.0);'
'wind_speed_mps = ruz(1) * (max(h, ruz(4)) / 10.0)^ruz(3);'
'wind_from_rad = ruz(2) * pi / 180.0;'
''
'% Wind direction is where the wind COMES FROM.'
'V_wind_e = [-wind_speed_mps*cos(wind_from_rad);'
'            -wind_speed_mps*sin(wind_from_rad);'
'             0.0];'
''
'% Earth -> body rotation, from 6DOF output.'
'V_wind_b = DCM_be * V_wind_e;'
''
'% Relative velocity for aerodynamic coefficients and qbar.'
'V_air_b = V_ground_b - V_wind_b;'
''
'V_air_mag = sqrt(V_air_b(1)^2 + V_air_b(2)^2 + V_air_b(3)^2);'
'end'
}, newline);
end
