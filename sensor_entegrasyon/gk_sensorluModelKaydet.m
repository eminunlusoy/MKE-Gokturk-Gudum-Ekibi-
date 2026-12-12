function dosya = gk_sensorluModelKaydet()
%GK_SENSORLUMODELKAYDET Sensör ve kestirici blokları eklenmiş modeli ayrı bir dosyaya kaydeder.
%
%   dosya = gk_sensorluModelKaydet()
%
%   SonModel.slx açılır, Faz 4'teki bloklar bellekte eklenir (gk_logla, gk_sensorEkle,
%   gk_kontrolEkle; çözücü adımı 0.5 ms) ve sonuç bu klasöre SonModel_sensorlu.slx olarak
%   kaydedilir. SonModel.slx'e dokunulmaz.
%
%   SonModel_sensorlu.slx yalnızca açıp incelemek ve elle koşmak içindir. Asıl kaynak bu
%   betiklerdir: SonModel.slx güncellenince bu fonksiyonu yeniden çalıştırın; kaydedilen
%   dosyayı elle düzenlemeyin (düzenleme bir sonraki üretimde kaybolur).
%   Açmak için: gk_sensorluModelAc

E = gk_ortam();
mdl = E.mdl;
yeni = 'SonModel_sensorlu';
dosya = fullfile(E.intDir, [yeni '.slx']);
if bdIsLoaded(yeni), close_system(yeni, 0); end
load_system(fullfile(E.modelDir, [mdl '.slx']));
kapat = onCleanup(@() kapatHepsi({mdl, yeni}));

gk_calismaAlani(mdl, 1);
gk_logla(mdl);
gk_sensorEkle(mdl, 'gkCfg');
gk_kontrolEkle(mdl, 'gkEst', 'gkKaynak');
set_param(mdl, 'FixedStep', '0.0005');

try
    not = Simulink.Annotation([mdl '/GK bilgi']);
    not.Text = sprintf(['SonModel_sensorlu: SonModel.slx + sensörler (GK_IMU, GK_BARO, GK_MAG, GK_GNSS)\n' ...
        '+ kestirici (GK_INS) + kontrolcü girişlerinde gerçek/kestirim anahtarları (GKS_*).\n' ...
        'gk_sensorluModelKaydet.m ile üretildi (%s). Elle düzenlemeyin; SonModel.slx değişince yeniden üretin.\n' ...
        'Açmak için: gk_sensorluModelAc  (gkKaynak = 0 gerçek değer, 1 kestirim)'], ...
        char(datetime('now', 'Format', 'yyyy-MM-dd')));
    not.Position = [-900 1300 -300 1420];
catch hata
    warning('gk_sensorluModelKaydet:not', 'Bilgi notu eklenemedi: %s', hata.message);
end

save_system(mdl, dosya);   % bellekteki model yeni adı alır; SonModel.slx yazılmaz
fprintf('Kaydedildi: %s\n', dosya);
end

function kapatHepsi(adlar)
for i = 1:numel(adlar)
    if bdIsLoaded(adlar{i}), close_system(adlar{i}, 0); end
end
end
