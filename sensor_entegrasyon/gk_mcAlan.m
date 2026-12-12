function mc = gk_mcAlan(mc)
%GK_MCALAN Monte Carlo tablo hatasını çarpan alanlarına çevirir (gk_mcBelirsizlik tablolarına uygulanır).
%
%   mc = gk_mcAlan(mc)
%   Gerçek dünya tabloları:  CN_table  .* mc.fCN   (alpha x Mach)
%                            dCN_table .* mc.fFin  (alpha x delta x Mach)
%                            dCm_table .* mc.fFin  (kanat kuvveti ve momenti aynı oranda)
%
%   Saf ölçek (Faz 5): fCN = kCN, fFin = kFin her yerde (sabit alan; eski sonuçlarla birebir aynı).
%   Şekil hatası (adım 3 devamı): mc.sCN = [aM aA], mc.sFin = [bM bD bA bX] verilirse
%     fCN (alpha, M)    = kCN *(1 + aM*m + aA*a)
%     fFin(alpha, d, M) = kFin*(1 + bM*m + bD*dd + bA*sign(d) + bX*(alpha/5deg)*(d/10deg))
%   m  = (M - 0.45)/0.25        Mach'a göre eğim (uçuş Mach 0.2-0.62 -> m -1..0.7)
%   a  = (|alpha| - 5deg)/5deg  CN0'ın alpha'ya göre doğrusalsızlığı
%   dd = (|d| - 7.5deg)/7.5deg  kanat etkinliğinin büyük açıda düşmesi/artması
%   sign(d)                     + ve - kanat açısı arasında asimetri
%   alpha*d                     hücum açısı - kanat etkileşimi
%   Her normalize terim [-1.5, 1.5] ile, toplam çarpan [0.7, 1.3] ile sınırlanır.
%   Izgaralar base workspace'teki tablo vektörlerinden okunur (önce gk_ortam).

d2r = pi/180;
b = @(n) evalin('base', n);
if ~isfield(mc, 'sCN') || isempty(mc.sCN), mc.sCN = [0 0]; end
if ~isfield(mc, 'sFin') || isempty(mc.sFin), mc.sFin = [0 0 0 0]; end
k = @(x) max(min(x, 1.5), -1.5);
s = @(x) max(min(x, 1.3), 0.7);

[A, M] = ndgrid(b('CN_alpha_rad_vec'), b('CN_Mach_vec'));
assert(isequal(size(A), size(b('CN_table'))), 'gk_mcAlan: CN_table boyutu ızgarayla uyuşmuyor');
if all(mc.sCN == 0)
    mc.fCN = mc.kCN*ones(size(A));
else
    mc.fCN = mc.kCN*s(1 + mc.sCN(1)*k((M - 0.45)/0.25) + mc.sCN(2)*k((abs(A) - 5*d2r)/(5*d2r)));
end

[A, D, M] = ndgrid(b('KTS_alpha_rad_vec'), b('KTS_delta_rad_vec'), b('KTS_Mach_vec'));
assert(isequal(size(A), size(b('dCN_table'))) && isequal(size(A), size(b('dCm_table'))), ...
    'gk_mcAlan: dCN/dCm tablo boyutu ızgarayla uyuşmuyor');
if all(mc.sFin == 0)
    mc.fFin = mc.kFin*ones(size(A));
else
    c = mc.sFin;
    mc.fFin = mc.kFin*s(1 + c(1)*k((M - 0.45)/0.25) + c(2)*k((abs(D) - 7.5*d2r)/(7.5*d2r)) ...
        + c(3)*sign(D) + c(4)*k((A/(5*d2r)).*(D/(10*d2r))));
end
end
