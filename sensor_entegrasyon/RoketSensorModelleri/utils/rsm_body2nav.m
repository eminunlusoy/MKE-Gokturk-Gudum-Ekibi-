function vn = rsm_body2nav(q, vb)
%RSM_BODY2NAV Gövde vektörlerini NED'e çevirir: v_n = C_bn(q)' * v_b
%   q  : N×4 veya 1×4 [w x y z] (NED -> gövde çerçeve dönüşümü)
%   vb : N×3 veya 1×3

w = q(:,1); x = q(:,2); y = q(:,3); z = q(:,4);
n2 = w.^2 + x.^2 + y.^2 + z.^2;
c11 = (w.^2 + x.^2 - y.^2 - z.^2)./n2;  c12 = 2*(x.*y + w.*z)./n2;  c13 = 2*(x.*z - w.*y)./n2;
c21 = 2*(x.*y - w.*z)./n2;  c22 = (w.^2 - x.^2 + y.^2 - z.^2)./n2;  c23 = 2*(y.*z + w.*x)./n2;
c31 = 2*(x.*z + w.*y)./n2;  c32 = 2*(y.*z - w.*x)./n2;  c33 = (w.^2 - x.^2 - y.^2 + z.^2)./n2;
vn = [c11.*vb(:,1) + c21.*vb(:,2) + c31.*vb(:,3), ...
      c12.*vb(:,1) + c22.*vb(:,2) + c32.*vb(:,3), ...
      c13.*vb(:,1) + c23.*vb(:,2) + c33.*vb(:,3)];
end
