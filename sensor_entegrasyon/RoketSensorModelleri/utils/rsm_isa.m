function [T, p, rho, a] = rsm_isa(hMsl, dT, p0)
%RSM_ISA Standart atmosfer (ISA 1976, 0-32 km) + sabit sıcaklık sapması.
%   [T, p, rho, a] = rsm_isa(hMsl, dT, p0)
%   hMsl : geometrik irtifa MSL [m] (vektör olabilir)
%   dT   : ISA'dan sıcaklık sapması [K] (sıcak gün > 0), varsayılan 0
%   p0   : deniz seviyesi basıncı [Pa], varsayılan 101325
%   T [K], p [Pa], rho [kg/m^3], a (ses hızı) [m/s]
%   Not: dT tüm katmanlara uygulanır; hidrostatik denge bu sıcaklıkla çözülür.

if nargin < 2 || isempty(dT), dT = 0; end
if nargin < 3 || isempty(p0), p0 = 101325; end
R = 287.05287; g0 = 9.80665; Re = 6356766;
H = Re*hMsl./(Re + hMsl);                 % geopotansiyel irtifa
T0 = 288.15 + dT;
T11 = T0 - 0.0065*11000;
p11 = p0*(T11/T0)^(g0/(R*0.0065));
p20 = p11*exp(-g0*9000/(R*T11));

T = zeros(size(H)); p = zeros(size(H));
i1 = H <= 11000; i2 = H > 11000 & H <= 20000; i3 = H > 20000;
T(i1) = T0 - 0.0065*H(i1);
p(i1) = p0*(T(i1)/T0).^(g0/(R*0.0065));
T(i2) = T11;
p(i2) = p11*exp(-g0*(H(i2) - 11000)/(R*T11));
T(i3) = T11 + 0.001*(H(i3) - 20000);
p(i3) = p20*(T(i3)/T11).^(-g0/(R*0.001));
rho = p./(R*T);
a = sqrt(1.4*R*T);
end
