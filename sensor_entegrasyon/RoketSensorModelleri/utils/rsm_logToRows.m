function Y = rsm_logToRows(X)
%RSM_LOGTOROWS To Workspace 'Array' kaydını N×d (satır = zaman) biçimine çevirir.
%   1×d×N (2-B sinyal) veya N×d girdileri kabul eder.
if ndims(X) == 3
    Y = reshape(permute(X, [3 2 1]), size(X, 3), []);
else
    Y = X;
end
end
