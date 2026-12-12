function E = gk_ortam()
%GK_ORTAM Uçuş benzetim modelini (SonModel.slx) çalıştırmak için ortamı hazırlar.
%
%   E = gk_ortam()
%     E.modelDir  - SonModel.slx'in bulunduğu klasör (bu klasörün bir üstü)
%     E.intDir    - sensor_entegrasyon klasörü
%     E.resDir    - sonuç klasörü (sensor_entegrasyon/results)
%     E.mdl       - model adı ('SonModel')
%
%   Yapılanlar:
%     1) Simulink önbellek/kod üretim klasörü geçici klasöre yönlendirilir; böylece
%        modelin yanındaki slprj/ ve SonModel.slxc değişmez (GitHub'a yüklenecek dosyalar
%        temiz kalır).
%     2) SonModel'in 'Workspace Kod.txt' betiği ve üç RASAero LUT betiği base
%        workspace'te çalıştırılır (model bu değişkenleri base workspace'ten okur).
%     3) Sensör modellerinin yolu eklenir (bu klasördeki RoketSensorModelleri/ kopyası,
%        gk_sensorYolu.m).
%   SonModel.slx hiçbir zaman kaydedilmez; eklenen bloklar yalnızca bellektedir.

E.intDir   = fileparts(mfilename('fullpath'));
E.modelDir = fileparts(E.intDir);
E.resDir   = fullfile(E.intDir, 'results');
E.mdl      = 'SonModel';
if ~exist(E.resDir, 'dir'), mkdir(E.resDir); end

% 1) Simulink önbelleği -> geçici klasör
cache = fullfile(tempdir, 'gk_simulink_cache');
if ~exist(cache, 'dir'), mkdir(cache); end
Simulink.fileGenControl('set', 'CacheFolder', cache, 'CodeGenFolder', cache, 'createDir', true);

% 2) SonModel'in çalışma alanı betikleri (göreli dosya adları için model klasöründe)
addpath(E.modelDir);
old = cd(E.modelDir);
c = onCleanup(@() cd(old));
evalin('base', fileread(fullfile(E.modelDir, 'Workspace Kod.txt')));
lut = {'CA_RASAero_2DLUT_Gokturk_1stageVson', 'CN_RASAero_2DLUT_Gokturk_1stageVson', ...
       'CP_RASAero_2DLUT_Gokturk_1stageVson'};
for i = 1:numel(lut)
    evalin('base', [lut{i} ';']);
end

% 3) Sensör modelleri (bu klasördeki kopya)
addpath(E.intDir);
gk_sensorYolu(E.intDir);
end
