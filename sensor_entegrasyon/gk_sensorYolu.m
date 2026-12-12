function kok = gk_sensorYolu(intDir)
%GK_SENSORYOLU Sensör modellerinin (RoketSensorModelleri kopyası) klasörlerini MATLAB yoluna ekler.
%
%   kok = gk_sensorYolu()          % sensor_entegrasyon klasörü bu dosyanın klasörü
%   kok = gk_sensorYolu(intDir)
%
%   Sensör sınıfları (ADIS16470, BMP581, RM3100, MAXM10N, ZEDF9P), yardımcı rsm_* fonksiyonları,
%   rocketSensorConfig ve RocketSensorLib.slx bu klasörün altındaki RoketSensorModelleri/
%   klasöründen yüklenir; klasör tek başına çalışır, başka bir projeye ihtiyaç yoktur.
%   Ayrıntı: RoketSensorModelleri/README.md

if nargin < 1, intDir = fileparts(mfilename('fullpath')); end
kok = fullfile(intDir, 'RoketSensorModelleri');
alt = {'config', 'sensors', 'simulink', 'utils'};
for i = 1:numel(alt)
    k = fullfile(kok, alt{i});
    if ~exist(k, 'dir')
        error('gk_sensorYolu:eksik', 'Sensör modeli klasörü bulunamadı: %s', k);
    end
    addpath(k);
end
end
