function g = rsm_gravity(latDeg, h)
%RSM_GRAVITY WGS84 normal yerçekimi büyüklüğü (Somigliana + serbest hava düzeltmesi) [m/s^2]
%   latDeg : enlem [deg];  h : elipsoid/MSL yüksekliği [m] (vektör olabilir)
%   Merkezkaç terimi dahildir (yerel "çekül" yerçekimi).

phi = latDeg*pi/180; s2 = sin(phi).^2;
ge = 9.7803253359; k = 0.00193185265241; e2 = 0.00669437999013;
a = 6378137; f = 1/298.257223563; m = 0.00344978600308;
g0 = ge*(1 + k*s2)./sqrt(1 - e2*s2);
g = g0.*(1 - 2/a*(1 + f + m - 2*f*s2).*h + 3*h.^2/a^2);
end
