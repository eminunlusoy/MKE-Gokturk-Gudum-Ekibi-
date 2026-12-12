function rsmIn = rsm_truthToSimulink(truth)
%RSM_TRUTHTOSIMULINK Gerçek yörüngeyi RocketSensorHarness From Workspace girdilerine çevirir.
%   rsmIn = rsm_truthToSimulink(truth)
%   Her alan 'Structure with time' biçimindedir; rsmIn.tEnd simülasyon bitiş süresidir.
%   IMU özgül kuvvet girdisine yapısal titreşim (vib_b) eklenir.

t = truth.t;
mk = @(X) struct('time', t, 'signals', struct('values', X, 'dimensions', size(X, 2)));
rsmIn.f_b      = mk(truth.f_b + truth.vib_b);
rsmIn.w_ib_b   = mk(truth.w_ib_b);
rsmIn.wdot_b   = mk(truth.wdot_b);
rsmIn.p_static = mk(truth.p_static);
rsmIn.mach     = mk(truth.mach);
rsmIn.T_sensor = mk(truth.T_sensor);
rsmIn.B_ned    = mk(truth.B_ned);
rsmIn.q_nb     = mk(truth.q_nb);
rsmIn.pos_ned  = mk(truth.pos_ned);
rsmIn.vel_ned  = mk(truth.vel_ned);
rsmIn.acc_ned  = mk(truth.acc_ned);
rsmIn.w_nb_b   = mk(truth.w_nb_b);
rsmIn.tEnd     = t(end);
end
