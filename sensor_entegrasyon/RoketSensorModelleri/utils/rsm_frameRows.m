function n = rsm_frameRows(sz, nc)
%RSM_FRAMEROWS Girdi boyutundan (N×nc veya nc×1) çerçevedeki örnek sayısını bulur.
%   System object'lerin getOutputSizeImpl yöntemlerinde kullanılır.
if numel(sz) >= 2 && sz(2) == nc
    n = sz(1);
else
    n = prod(sz) / nc;
end
end
