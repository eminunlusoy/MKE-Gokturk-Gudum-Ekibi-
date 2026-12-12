function q = rsm_dcm2quat(C)
%RSM_DCM2QUAT C_bn (3×3×N) -> kuaterniyon q (N×4, [w x y z]); Shepperd yöntemi.
%   Ardışık örnekler arasında işaret sürekliliği korunur (q ile -q aynı dönüşüm).

N = size(C, 3);
q = zeros(N, 4);
for k = 1:N
    c = C(:,:,k);
    tr = c(1,1) + c(2,2) + c(3,3);
    if tr > max([c(1,1), c(2,2), c(3,3)])
        s = 2*sqrt(1 + tr);
        qk = [s/4, (c(2,3) - c(3,2))/s, (c(3,1) - c(1,3))/s, (c(1,2) - c(2,1))/s];
    elseif c(1,1) >= c(2,2) && c(1,1) >= c(3,3)
        s = 2*sqrt(1 + c(1,1) - c(2,2) - c(3,3));
        qk = [(c(2,3) - c(3,2))/s, s/4, (c(1,2) + c(2,1))/s, (c(1,3) + c(3,1))/s];
    elseif c(2,2) >= c(3,3)
        s = 2*sqrt(1 + c(2,2) - c(1,1) - c(3,3));
        qk = [(c(3,1) - c(1,3))/s, (c(1,2) + c(2,1))/s, s/4, (c(2,3) + c(3,2))/s];
    else
        s = 2*sqrt(1 + c(3,3) - c(1,1) - c(2,2));
        qk = [(c(1,2) - c(2,1))/s, (c(1,3) + c(3,1))/s, (c(2,3) + c(3,2))/s, s/4];
    end
    qk = qk / norm(qk);
    if k == 1
        if qk(1) < 0, qk = -qk; end
    elseif qk*q(k-1,:).' < 0
        qk = -qk;
    end
    q(k,:) = qk;
end
end
