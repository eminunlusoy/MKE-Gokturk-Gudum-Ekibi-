function info = gk_sensorEkle(mdl, cfgVar)
%GK_SENSOREKLE Modele (yalnızca bellekte) gerçek-değer adaptörü ve dört sensör bloğu ekler.
%
%   info = gk_sensorEkle('SonModel', 'gkCfg')
%     cfgVar - base workspace'teki gk_sensorCfg() yapısının adı (blok parametreleri
%              'gkCfg.imu.DecRate' gibi ifadelere bağlanır)
%
%   Eklenenler:
%     GK_TruthAdapter  (MATLAB Function) 6DOF çıkışları + model etiketleri -> sensör girdileri
%       f_b      = Abb + wb x Vb - Fg/m      özgül kuvvet (CG, gövde) [m/s^2]
%       w_ib_b   = wb                        (dönmeyen düz Dünya)
%       wdot_b   = dwb
%       p_static = basinc (model ISA), mach = Mach (havaya göre)
%       T_sensor = gkCfg.T_sensorC: rampadaki hava sıcaklığı + bölme ofseti (uçuş boyunca
%                  sabit; bölme ısıl zaman sabiti ~10 dk >> 23 s uçuş)
%       q_nb     = DCMbe'den kuaterniyon [w x y z]
%       pos/vel_ned = Xe/Ve, acc_ned = DCMbe' * (Abb + wb x Vb), w_nb_b = wb
%     GK_IMU (ADIS16470), GK_BARO (BMP581), GK_MAG (RM3100), GK_GNSS (MAX-M10N-10B)
%       RocketSensorLib bloklarıdır; taban hız 2 kHz -> modelin sabit adımı 0.5 ms olmalı.
%     To Workspace kayıtları: gkt_<ad> (adaptör çıkışları), gks_<sensör>_<çıkış>
%   Sensörler bu fazda kontrolcüye bağlanmaz (yalnızca dinler).

lib = 'RocketSensorLib';
load_system(lib);
cfg = evalin('base', cfgVar);
dof = '6DOF (Quaternion)';

%% Gerçek-değer adaptörü
ad = [mdl '/GK_TruthAdapter'];
add_block('simulink/User-Defined Functions/MATLAB Function', ad, 'Position', [-900 1500 -700 1900]);
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', ad);
ch.Script = adapterCode();

% Girdiler: 6DOF çıkışları ve model etiketleri
dofIn = {'Ve', 1; 'Xe', 2; 'DCMbe', 4; 'Vb', 5; 'wb', 6; 'dwb', 7; 'Abb', 8};
for i = 1:size(dofIn, 1)
    add_line(mdl, sprintf('%s/%d', dof, dofIn{i,2}), sprintf('GK_TruthAdapter/%d', i), 'autorouting', 'off');
end
tagIn = {'Fg', 'm_roket', 'basinc', 'Mach'};
for i = 1:numel(tagIn)
    fb = sprintf('GK_from_%s', tagIn{i});
    add_block('simulink/Signal Routing/From', [mdl '/' fb], 'GotoTag', tagIn{i}, ...
        'Position', [-1100 1500+40*i -1040 1520+40*i]);
    add_line(mdl, [fb '/1'], sprintf('GK_TruthAdapter/%d', 7 + i));
end
add_block('simulink/Sources/Constant', [mdl '/GK_Tsensor'], 'Value', [cfgVar '.T_sensorC'], ...
    'Position', [-1100 1760 -1040 1780]);
add_line(mdl, 'GK_Tsensor/1', 'GK_TruthAdapter/12');
add_block('simulink/Sources/Constant', [mdl '/GK_Bned'], 'Value', [cfgVar '.B_ned'], ...
    'Position', [-700 2000 -640 2020]);

outNames = {'f_b', 'w_ib_b', 'wdot_b', 'p_static', 'mach', 'T_sensor', 'q_nb', ...
            'pos_ned', 'vel_ned', 'acc_ned', 'w_nb_b'};
P = containers.Map(outNames, num2cell(1:numel(outNames)));
for i = 1:numel(outNames)
    tb = sprintf('gkt_log_%s', outNames{i});
    add_block('simulink/Sinks/To Workspace', [mdl '/' tb], 'VariableName', ['gkt_' outNames{i}], ...
        'SaveFormat', 'Timeseries', 'SampleTime', '1/2000', 'Position', [-600 1500+30*i -500 1520+30*i]);
    add_line(mdl, sprintf('GK_TruthAdapter/%d', i), [tb '/1']);
end

%% Sensörler
sens = {'GK_IMU',  'ADIS16470 IMU',       'imu',  {'f_b', 'w_ib_b', 'wdot_b'}, ...
                   {'gyro', 'accel', 'dTheta', 'dVel', 'valid'}; ...
        'GK_BARO', 'BMP581 Barometre',    'baro', {'p_static', 'mach', 'T_sensor'}, ...
                   {'press', 'temp', 'valid', 'inRange'}; ...
        'GK_MAG',  'RM3100 Manyetometre', 'mag',  {'#Bned', 'q_nb'}, ...
                   {'B', 'counts', 'valid'}; ...
        'GK_GNSS', 'MAX-M10N-10B GNSS',   'gnss', {'pos_ned', 'vel_ned', 'acc_ned', 'q_nb', 'w_nb_b'}, ...
                   {'lla', 'posNed', 'velNed', 'fixOk', 'valid', 'accEst', 'tEpoch'}};
y0 = 1500;
logs = {};
for s = 1:size(sens, 1)
    bp = [mdl '/' sens{s,1}];
    add_block([lib '/' sens{s,2}], bp, 'Position', [-300 y0 -120 y0 + 200]);
    applyCfg(bp, cfg.(sens{s,3}), [cfgVar '.' sens{s,3}]);
    set_param(bp, 'SimulateUsing', 'Interpreted execution');
    ins = sens{s,4};
    for k = 1:numel(ins)
        if strcmp(ins{k}, '#Bned')
            add_line(mdl, 'GK_Bned/1', sprintf('%s/%d', sens{s,1}, k));
        else
            add_line(mdl, sprintf('GK_TruthAdapter/%d', P(ins{k})), sprintf('%s/%d', sens{s,1}, k));
        end
    end
    outs = sens{s,5};
    for k = 1:numel(outs)
        vn = sprintf('gks_%s_%s', sens{s,3}, outs{k});
        add_block('simulink/Sinks/To Workspace', [mdl '/' vn], 'VariableName', vn, ...
            'SaveFormat', 'Timeseries', 'Position', [0 y0+30*k 100 y0+20+30*k]);
        add_line(mdl, sprintf('%s/%d', sens{s,1}, k), [vn '/1']);
        logs{end+1} = vn; %#ok<AGROW>
    end
    y0 = y0 + 300;
end

info.truthNames = strcat('gkt_', outNames);
info.sensorLogs = logs;
end

%% ------------------------------------------------------------------------
function applyCfg(blk, s, varName)
% cfg alanlarını MATLAB System bloğu parametrelerine bağlar (buildSensorSimulink ile aynı)
fn = fieldnames(s);
for i = 1:numel(fn)
    v = s.(fn{i});
    if islogical(v)
        val = 'off'; if v, val = 'on'; end
        try
            set_param(blk, fn{i}, val);
        catch
            set_param(blk, fn{i}, mat2str(v));
        end
    elseif ischar(v) || isstring(v)
        set_param(blk, fn{i}, char(v));
    else
        set_param(blk, fn{i}, sprintf('%s.%s', varName, fn{i}));
    end
end
end

function code = adapterCode()
code = strjoin({
'function [f_b, w_ib_b, wdot_b, p_static, mach, T_sensor, q_nb, pos_ned, vel_ned, acc_ned, w_nb_b] = ...'
'    gk_truthAdapter(Ve, Xe, DCMbe, Vb, wb, dwb, Abb, Fg, m, basinc, Mach, Tsens)'
'%#codegen'
'% SonModel 6DOF çıkışları -> RocketSensorLib sensör girdileri (gk_sensorEkle.m açıklamasına bakın)'
'a_b = Abb(:) + cross(wb(:), Vb(:));        % eylemsiz ivme, gövde'
'f_b = (a_b - Fg(:)/m).'';                  % özgül kuvvet'
'w_ib_b = reshape(wb, 1, 3);'
'wdot_b = reshape(dwb, 1, 3);'
'p_static = basinc;'
'mach = Mach;'
'T_sensor = Tsens;'
'C = DCMbe;'
'tr = C(1,1) + C(2,2) + C(3,3);'
'if tr > max([C(1,1), C(2,2), C(3,3)])'
'    s = 2*sqrt(1 + tr);'
'    q = [s/4, (C(2,3) - C(3,2))/s, (C(3,1) - C(1,3))/s, (C(1,2) - C(2,1))/s];'
'elseif C(1,1) >= C(2,2) && C(1,1) >= C(3,3)'
'    s = 2*sqrt(1 + C(1,1) - C(2,2) - C(3,3));'
'    q = [(C(2,3) - C(3,2))/s, s/4, (C(1,2) + C(2,1))/s, (C(1,3) + C(3,1))/s];'
'elseif C(2,2) >= C(3,3)'
'    s = 2*sqrt(1 + C(2,2) - C(1,1) - C(3,3));'
'    q = [(C(3,1) - C(1,3))/s, (C(1,2) + C(2,1))/s, s/4, (C(2,3) + C(3,2))/s];'
'else'
'    s = 2*sqrt(1 + C(3,3) - C(1,1) - C(2,2));'
'    q = [(C(1,2) - C(2,1))/s, (C(1,3) + C(3,1))/s, (C(2,3) + C(3,2))/s, s/4];'
'end'
'q = q/norm(q);'
'if q(1) < 0           % işaret: skaler kısım pozitif (pitch-düzlemi uçuşunda sürekli)'
'    q = -q;'
'end'
'q_nb = q;'
'pos_ned = reshape(Xe, 1, 3);'
'vel_ned = reshape(Ve, 1, 3);'
'acc_ned = (C.'' * a_b).'';'
'w_nb_b = reshape(wb, 1, 3);'
'end'}, newline);
end
