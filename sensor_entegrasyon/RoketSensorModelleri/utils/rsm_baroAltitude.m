function h = rsm_baroAltitude(p, pRef, TRef)
%RSM_BAROALTITUDE Basınçtan referans noktaya göre irtifa (ISA troposfer gradyanı ile).
%   h = rsm_baroAltitude(p, pRef, TRef)
%   p    : ölçülen basınç [Pa]
%   pRef : referans (rampa) basıncı [Pa]
%   TRef : referans noktadaki hava sıcaklığı [K]. ISA varsayımı yerine ölçülen rampa
%          sıcaklığını kullanmak, standart dışı günlerde ölçek hatasını büyük ölçüde giderir.
%          Varsayılan 288.15 K.
%   Not: 11 km üzeri (tropopoz) için geçerli değildir; BMP581 zaten ~9 km'de (30 kPa) doyar.

if nargin < 3 || isempty(TRef), TRef = 288.15; end
L = 0.0065; R = 287.05287; g0 = 9.80665;
h = (TRef/L).*(1 - (p./pRef).^(R*L/g0));
end
