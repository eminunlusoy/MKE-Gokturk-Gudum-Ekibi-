function vb = rsm_nav2body(q, vn)
%RSM_NAV2BODY Navigasyon (NED) vektörlerini gövde eksenlerine çevirir: v_b = C_bn(q)*v_n
%   q  : N×4 veya 1×4 kuaterniyon [w x y z], NED -> gövde ÇERÇEVE dönüşümü
%        (Aerospace Toolbox quat2dcm ve Navigation Toolbox rotmat(q,'frame') ile aynı)
%   vn : N×3 veya 1×3 (satır vektörleri)

w = q(:,1); x = q(:,2); y = q(:,3); z = q(:,4);
n2 = w.^2 + x.^2 + y.^2 + z.^2;
c11 = (w.^2 + x.^2 - y.^2 - z.^2)./n2;  c12 = 2*(x.*y + w.*z)./n2;  c13 = 2*(x.*z - w.*y)./n2;
c21 = 2*(x.*y - w.*z)./n2;  c22 = (w.^2 - x.^2 + y.^2 - z.^2)./n2;  c23 = 2*(y.*z + w.*x)./n2;
c31 = 2*(x.*z + w.*y)./n2;  c32 = 2*(y.*z - w.*x)./n2;  c33 = (w.^2 - x.^2 - y.^2 + z.^2)./n2;
vb = [c11.*vn(:,1) + c12.*vn(:,2) + c13.*vn(:,3), ...
      c21.*vn(:,1) + c22.*vn(:,2) + c23.*vn(:,3), ...
      c31.*vn(:,1) + c32.*vn(:,2) + c33.*vn(:,3)];
end
