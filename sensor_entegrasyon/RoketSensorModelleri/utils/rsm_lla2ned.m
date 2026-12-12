function ned = rsm_lla2ned(lla, lla0)
%RSM_LLA2NED WGS84 [enlem boylam h_elipsoid] -> yerel NED (lla0 noktasında teğet düzlem)
%   lla  : N×3 [deg deg m];  lla0 : 1×3 [deg deg m];  ned : N×3 [m]

a = 6378137; f = 1/298.257223563; e2 = f*(2 - f);
la = lla(:,1)*pi/180; lo = lla(:,2)*pi/180; h = lla(:,3);
Nn = a./sqrt(1 - e2*sin(la).^2);
X = (Nn + h).*cos(la).*cos(lo);
Y = (Nn + h).*cos(la).*sin(lo);
Z = (Nn*(1 - e2) + h).*sin(la);

lat0 = lla0(1)*pi/180; lon0 = lla0(2)*pi/180; h0 = lla0(3);
sl = sin(lat0); cl = cos(lat0); so = sin(lon0); co = cos(lon0);
N0 = a/sqrt(1 - e2*sl^2);
dx = X - (N0 + h0)*cl*co;
dy = Y - (N0 + h0)*cl*so;
dz = Z - (N0*(1 - e2) + h0)*sl;

ned = [-sl*co*dx - sl*so*dy + cl*dz, ...
       -so*dx + co*dy, ...
       -cl*co*dx - cl*so*dy - sl*dz];
end
