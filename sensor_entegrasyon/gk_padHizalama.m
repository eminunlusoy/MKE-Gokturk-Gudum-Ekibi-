function hiz = gk_padHizalama(gkCfg, q_nb0, Tpad, g)
%GK_PADHIZALAMA Rampadaki ilk hizalamayı (kaba hizalama, TRIAD) taklit eder.
%
%   hiz = gk_padHizalama(gkCfg, q_nb0, Tpad, g)
%     gkCfg - gk_sensorCfg() (modeldeki sensörlerle aynı parametre ve tohumlar)
%     q_nb0 - rampadaki gerçek yönelim [w x y z] (NED -> gövde); yalnızca sensörleri
%             beslemek ve hizalama hatasını raporlamak için kullanılır
%     Tpad  - rampada bekleme süresi [s] (son yarısı ortalamaya girer)
%     g     - yerçekimi [m/s^2] (SonModel: 9.81)
%
%   SonModel uçuşu t=0'da ateşlemeyle başlıyor; rampa bekleme verisi yok. Bu fonksiyon
%   aynı ADIS16470 ve RM3100 modellerini (aynı tohum -> aynı açılış biası, sert/yumuşak demir)
%   durgun rampada çalıştırır ve uçuş bilgisayarının yapacağı kaba hizalamayı uygular:
%     - eğim (pitch/roll): ivmeölçer ortalaması (yerçekimi yönü)
%     - yön (yaw): kalibre edilmiş manyetometre ortalaması
%   Hizalama hatası sensörlerin gerçek bias/kalibrasyon kalıntılarından gelir.
%
%   hiz.C_nb   - kestirilen gövde -> NED DCM (kestirici başlangıcı)
%   hiz.errDeg - [roll pitch yaw] hizalama hatası [deg] (yalnız rapor için)

fs = gkCfg.imu.SampleRate;
N = round(Tpad*fs);
Cbn = q2Cbn(q_nb0);                          % NED -> gövde
f_b = (Cbn*[0; 0; -g]).';
args = namedargs2cell(gkCfg.imu);
imu = ADIS16470(args{:});
[gyr, acc, ~, ~, vI] = imu(repmat(f_b, N, 1), zeros(N, 3), zeros(N, 3));
args = namedargs2cell(gkCfg.mag);
mag = RM3100(args{:});
[Bm, ~, vM] = mag(repmat(gkCfg.B_ned(:).', N, 1), repmat(q_nb0, N, 1));

tt = (0:N-1).'/fs;
sel = tt >= Tpad/2;
fm = mean(acc(vI & sel, :), 1);
wm = mean(gyr(vI & sel, :), 1);              % CBE sonrası kalan gyro biası (rampa ortalaması)
bm = mean(Bm(vM & sel, :), 1);
bm = (gkCfg.mag.SoftIron\(bm(:) - gkCfg.mag.HardIron(:))).';   % yer kalibrasyonu

% TRIAD: gövde ve NED'de (aşağı, doğu) üçlüleri
db = -fm/norm(fm);
eb = cross(db, bm); eb = eb/norm(eb);
nb = cross(eb, db);
dn = [0 0 1];
en = cross(dn, gkCfg.B_ned(:).'); en = en/norm(en);
nn = cross(en, dn);
CbnHat = [nb.' eb.' db.'] * [nn.' en.' dn.'].';
hiz.C_nb = CbnHat.';

% Hizalama hatası (rapor): C_gerçek = (I + [phi x]) C_kestirim
E = Cbn.'*CbnHat;          % = C_nb_gerçek * C_bn_kestirim ~ I + [phi x]
phi = [E(3,2) - E(2,3); E(1,3) - E(3,1); E(2,1) - E(1,2)]/2;
hiz.phiNed = phi.';
eT = eul(Cbn); eH = eul(CbnHat);
d = (eH - eT)*180/pi;
d(3) = mod(d(3) + 180, 360) - 180;
hiz.errDeg = d;
hiz.fMean = fm; hiz.wMean = wm; hiz.bMeanCal = bm; hiz.Tpad = Tpad;
end

function C = q2Cbn(q)
w = q(1); x = q(2); y = q(3); z = q(4);
C = [w^2+x^2-y^2-z^2, 2*(x*y+w*z),     2*(x*z-w*y);
     2*(x*y-w*z),     w^2-x^2+y^2-z^2, 2*(y*z+w*x);
     2*(x*z+w*y),     2*(y*z-w*x),     w^2-x^2-y^2+z^2];
end

function e = eul(Cbn)
% 3-2-1 Euler [roll pitch yaw] (C_bn'den)
e = [atan2(Cbn(2,3), Cbn(3,3)), -asin(max(-1, min(1, Cbn(1,3)))), atan2(Cbn(1,2), Cbn(1,1))];
end
