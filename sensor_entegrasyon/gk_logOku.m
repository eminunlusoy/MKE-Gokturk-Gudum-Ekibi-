function S = gk_logOku(out, names, dtOut)
%GK_LOGOKU gk_logla ile eklenen kayıtları yapı olarak okur.
%
%   S = gk_logOku(out, names)          % simülasyon örnekleri
%   S = gk_logOku(out, names, dtOut)   % ortak dtOut [s] ızgarasına seyreltilmiş
%
%   S.t   - zaman [s] (sütun)
%   S.<ad> - N×k (vektörler) veya 3×3×N (DCMbe)
%   Tüm sinyaller ilk kaydın zamanına (dtOut verilirse ortak ızgaraya) taşınır.

if nargin < 3, dtOut = []; end
ts0 = out.get(['log_' names{1}]);
t = ts0.Time(:);
if ~isempty(dtOut)
    tq = (t(1):dtOut:t(end)).';
else
    tq = t;
end
S.t = tq;
for i = 1:numel(names)
    ts = out.get(['log_' names{i}]);
    x = ts.Data;
    ti = ts.Time(:);
    if ndims(x) == 3 && size(x, 1) == 3 && size(x, 2) == 3
        % 3x3xN (DCM): en yakın örnek
        idx = interp1(ti, 1:numel(ti), tq + 1e-9, 'previous', 'extrap');
        S.(names{i}) = x(:, :, idx);
        continue;
    end
    x = squeeze(x);
    if isvector(x)
        x = x(:);
    elseif size(x, 1) ~= numel(ti)
        x = x.';
    end
    x = double(x);
    if numel(ti) ~= numel(tq) || any(ti ~= tq)
        % Tekrarlanan zaman damgalarını (ayrık güncellemeler) temizle, son değer kalsın.
        % +1e-9 s tolerans: kayan nokta yuvarlamasıyla ızgaranın hemen üstüne düşen
        % örneklerin bir adım öncekiyle karıştırılmasını önler.
        [tu, iu] = unique(ti, 'last');
        x = interp1(tu, x(iu, :), tq + 1e-9, 'previous', 'extrap');
    end
    S.(names{i}) = x;
end
end
