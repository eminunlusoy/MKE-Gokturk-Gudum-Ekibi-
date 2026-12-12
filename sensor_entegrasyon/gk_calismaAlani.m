function gk_calismaAlani(mdl, kaynak)
%GK_CALISMAALANI Sensörlü modelin base workspace değişkenlerini hazırlar: gkCfg, gkEst, gkKaynak.
%
%   gk_calismaAlani(mdl, kaynak)
%     mdl    - yüklü model adı ('SonModel' veya 'SonModel_sensorlu'); rampa açısı 6DOF bloğundan okunur
%     kaynak - kontrolcü girişleri: 0 = gerçek değer, 1 = kestirim (varsayılan 1). 19 elemanlı
%              vektör verilirse her giriş ayrı seçilir (sıra gk_kontrolEkle.m içinde)
%
%   faz4_kapaliCevrim.m'nin hazırlık bölümüyle aynıdır: sensör parametreleri, 60 s rampa
%   hizalaması, önerilen kestirici ayarı (α ivmeölçerden, tablo/servo hata durumları açık).
%   Önce gk_ortam() çağrılmış olmalı.

if nargin < 2, kaynak = 1; end
gkCfg = gk_sensorCfg();
assignin('base', 'gkCfg', gkCfg);
dof = [mdl '/6DOF (Quaternion)'];
eul0 = evalin('base', get_param(dof, 'eul_0'));            % [roll pitch yaw] [rad]
q0 = angle2quat(eul0(3), eul0(2), eul0(1));                % NED -> gövde [w x y z]
if q0(1) < 0, q0 = -q0; end
hiz = gk_padHizalama(gkCfg, q0, 60, 9.81);
assignin('base', 'gkEst', gk_kestiriciCfg(gkCfg, hiz, gk_aeroTablo()));
assignin('base', 'gkKaynak', kaynak);
end
