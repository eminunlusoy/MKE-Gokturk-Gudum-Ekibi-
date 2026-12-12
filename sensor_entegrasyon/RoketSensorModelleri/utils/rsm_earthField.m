function [Bned, modelName] = rsm_earthField(lat, lon, hMsl, dateVec)
%RSM_EARTHFIELD World Magnetic Model ile yer manyetik alanı (NED, µT).
%   [Bned, modelName] = rsm_earthField(lat, lon, hMsl, dateVec)
%   lat, lon [deg]; hMsl [m] (vektör olabilir); dateVec = [yıl ay gün]
%   Bned : numel(hMsl)×3 [µT]
%   Aerospace Toolbox wrldmagm kullanır (WMM2025, yoksa WMM2020).

dy = decyear(dateVec(1), dateVec(2), dateVec(3));
models = {'2025', '2020'};
Bned = zeros(numel(hMsl), 3);
modelName = '';
for m = 1:numel(models)
    try
        for k = 1:numel(hMsl)
            Bned(k,:) = wrldmagm(hMsl(k), lat, lon, dy, models{m}).' / 1000;
        end
        modelName = ['WMM' models{m}];
        return
    catch err
        if m == numel(models)
            rethrow(err);
        end
    end
end
end
