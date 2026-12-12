function gk_sensorluModelAc(kaynak)
%GK_SENSORLUMODELAC SonModel_sensorlu.slx'i çalışma alanıyla birlikte hazırlayıp açar.
%
%   gk_sensorluModelAc        % kontrolcü kestirimle (gkKaynak = 1)
%   gk_sensorluModelAc(0)     % kontrolcü gerçek değerle (SonModel ile aynı uçuş)
%
%   Ortam (gk_ortam) ve base workspace değişkenleri (gkCfg, gkEst, gkKaynak; gk_calismaAlani)
%   hazırlanır, model açılır. Sonra Simulink'te Run ile ya da out = sim('SonModel_sensorlu')
%   ile koşulabilir. Kayıtlar sim çıktısında timeseries olarak gelir: SonModel sinyalleri
%   out.log_<ad> (örn. out.log_h, out.log_Theta; liste gk_logla.m), sensör girdilerinin gerçek
%   değerleri out.gkt_<ad>, kestirici ve anahtar kayıtları gk_kontrolEkle.m'deki adlarla.
%   Dosya yoksa önce gk_sensorluModelKaydet çalıştırın.

if nargin < 1, kaynak = 1; end
E = gk_ortam();
mdl = 'SonModel_sensorlu';
dosya = fullfile(E.intDir, [mdl '.slx']);
if ~exist(dosya, 'file')
    error('gk_sensorluModelAc:yok', '%s yok; önce gk_sensorluModelKaydet çalıştırın.', dosya);
end
load_system(dosya);
gk_calismaAlani(mdl, kaynak);
open_system(mdl);
if isscalar(kaynak)
    ad = {'gerçek değer', 'kestirim'};
    fprintf('%s açıldı; kontrolcü girişleri: %s (gkKaynak = %d).\n', mdl, ad{(kaynak > 0.5) + 1}, kaynak);
else
    fprintf('%s açıldı; kontrolcü girişleri gkKaynak vektörüne göre.\n', mdl);
end
end
