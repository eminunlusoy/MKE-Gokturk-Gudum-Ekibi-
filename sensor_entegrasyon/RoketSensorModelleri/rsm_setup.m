function rsm_setup()
%RSM_SETUP Sensör modelleri kopyasının klasörlerini MATLAB yoluna ekler.
%   Entegrasyon kopyası için kısaltılmış sürüm: yalnızca config, sensors, simulink ve utils.
%   RocketSensorLib.slx yüklenirken PreLoadFcn bu fonksiyonu çağırır; entegrasyon betikleri
%   aynı işi gk_sensorYolu.m ile yapar.

root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'config'), fullfile(root, 'sensors'), ...
        fullfile(root, 'simulink'), fullfile(root, 'utils'));
end
