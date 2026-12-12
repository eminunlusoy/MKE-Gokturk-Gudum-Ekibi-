function [f_s, w_s] = rsm_imuTruthAtSensor(imuCfg, truth)
%RSM_IMUTRUTHATSENSOR IMU'nun montaj noktasında, sensör eksenlerinde ideal (hatasız,
%   titreşimsiz) özgül kuvvet ve açısal hız. Ölçüm-gerçek karşılaştırmaları için.
%   imuCfg : rocketSensorConfig().imu (LeverArm, MountingDCM alanları kullanılır)

N = numel(truth.t);
r = zeros(1,3);
if isfield(imuCfg, 'LeverArm'), r = reshape(imuCfg.LeverArm, 1, 3); end
Csb = eye(3);
if isfield(imuCfg, 'MountingDCM'), Csb = imuCfg.MountingDCM; end
rr = repmat(r, N, 1);
w = truth.w_ib_b;
f = truth.f_b + cross(truth.wdot_b, rr, 2) + cross(w, cross(w, rr, 2), 2);
f_s = f*Csb.';
w_s = w*Csb.';
end
