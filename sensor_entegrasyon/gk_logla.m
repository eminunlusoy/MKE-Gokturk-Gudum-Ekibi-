function names = gk_logla(mdl)
%GK_LOGLA Modele (yalnızca bellekte) To Workspace kayıt blokları ekler.
%
%   names = gk_logla('SonModel')
%   Kaydedilen her sinyal 'log_<ad>' değişkeni olarak sim çıktısına yazılır;
%   gk_logOku(out, names) ile okunur. Model dosyası kaydedilmez.
%
%   Kayıtlar:
%     - 6DOF (Quaternion) bloğunun doğrudan çıkışları: Ve, Xe, euler, DCMbe, Vb, wb, dwb, Abb
%     - SonModel'deki Goto etiketleri (kontrolcü, aerodinamik, atmosfer, kütle)

dof = [mdl '/6DOF (Quaternion)'];
ph = get_param(dof, 'PortHandles');
dofNames = {'Ve', 'Xe', 'euler', 'DCMbe', 'Vb', 'wb', 'dwb', 'Abb'};
nOut = min(numel(ph.Outport), numel(dofNames));

tags = {'h', 'gamma', 'gamma_cmd', 'gamma_ref', 'href', 'AoA_signed', 'Theta', 'q', ...
        'qdot_cmd', 'u_air', 'W_air', 'V_air_b', 'V_wind_b', 'V_air_mag', 'Mach', ...
        'Deflection_actual', 'defkomut_deg', 'active_total', 'enabled', 'blend', ...
        'F_applied', 'M_applied', 'Fg', 'm_roket', 'itki', ...
        'basinc', 'Kelvin', 'rho', 'seshizi'};

names = {};
y = 20;
for i = 1:nOut
    nm = dofNames{i};
    tb = sprintf('%s/zz_log_%s', mdl, nm);
    add_block('simulink/Sinks/To Workspace', tb, 'VariableName', ['log_' nm], ...
        'SaveFormat', 'Timeseries', 'Position', [-400 y -300 y+20]);
    add_line(mdl, sprintf('6DOF (Quaternion)/%d', i), sprintf('zz_log_%s/1', nm), 'autorouting', 'off');
    names{end+1} = nm; %#ok<AGROW>
    y = y + 40;
end
for i = 1:numel(tags)
    nm = tags{i};
    fb = sprintf('%s/zz_from_%s', mdl, nm);
    tb = sprintf('%s/zz_log_%s', mdl, nm);
    add_block('simulink/Signal Routing/From', fb, 'GotoTag', nm, 'Position', [-560 y -480 y+20]);
    add_block('simulink/Sinks/To Workspace', tb, 'VariableName', ['log_' nm], ...
        'SaveFormat', 'Timeseries', 'Position', [-400 y -300 y+20]);
    add_line(mdl, sprintf('zz_from_%s/1', nm), sprintf('zz_log_%s/1', nm));
    names{end+1} = nm; %#ok<AGROW>
    y = y + 40;
end
end
