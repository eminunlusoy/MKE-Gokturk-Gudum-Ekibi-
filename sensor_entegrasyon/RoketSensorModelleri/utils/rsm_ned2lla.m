function lla = rsm_ned2lla(ned, lla0)
%RSM_NED2LLA Yerel NED (referans noktada teğet düzlem) -> WGS84 [enlem boylam h_elipsoid]
%   ned  : N×3 [m]
%   lla0 : 1×3 [deg deg m] referans (NED orijini), elipsoid yüksekliği
%   lla  : N×3 [deg deg m]

a = 6378137; f = 1/298.257223563; e2 = f*(2 - f);
lat0 = lla0(1)*pi/180; lon0 = lla0(2)*pi/180; h0 = lla0(3);
sl = sin(lat0); cl = cos(lat0); so = sin(lon0); co = cos(lon0);
N0 = a/sqrt(1 - e2*sl^2);
x0 = (N0 + h0)*cl*co;  y0 = (N0 + h0)*cl*so;  z0 = (N0*(1 - e2) + h0)*sl;

n = ned(:,1); e = ned(:,2); d = ned(:,3);
X = x0 - sl*co*n - so*e - cl*co*d;
Y = y0 - sl*so*n + co*e - cl*so*d;
Z = z0 + cl*n - sl*d;

lon = atan2(Y, X);
p = sqrt(X.^2 + Y.^2);
lat = atan2(Z, p*(1 - e2));
h = zeros(size(p));
for it = 1:6
    Nn = a./sqrt(1 - e2*sin(lat).^2);
    h = p./cos(lat) - Nn;
    lat = atan2(Z, p.*(1 - e2*Nn./(Nn + h)));
end
lla = [lat*180/pi, lon*180/pi, h];
end
