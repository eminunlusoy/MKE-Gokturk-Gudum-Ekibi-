function y = rsm_rows(x, nc)
%RSM_ROWS Girdiyi N×nc (satır = örnek) biçimine getirir.
%   Simulink'te 1-B vektör sinyalleri System object'e nc×1 sütun olarak gelir;
%   bu durumda 1×nc satıra çevrilir. N×nc girdiler aynen döner.
if size(x, 2) == nc
    y = x;
else
    y = reshape(x, [], nc);
end
end
