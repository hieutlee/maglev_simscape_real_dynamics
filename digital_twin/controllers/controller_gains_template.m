function G = controller_gains_template()
%CONTROLLER_GAINS_TEMPLATE  Layout of a gains file handed from a design
%   notebook to a controller running on the digital twin.
%
%   A notebook designs the controller and saves a struct with exactly these
%   fields (sizes fixed, so the controller can be compiled):
%     controllers/solution_gains.mat  -> CTRL.solution  (Solutions_up_to_LQI.mlx)
%     controllers/student_gains.mat   -> CTRL.student   (your own notebook)
%   maglev_init loads them; your controller function reads them from C.
%
%   Fields
%     valid   true once a notebook has saved real gains
%     Ts      sampling period the gains were designed for [s] (must be CTRL.Ts)
%     Kd      1x3 state-feedback gain on [gap; velocity; current] deviations
%     Ki      1x1 integral gain (integrator q(k+1) = q(k) + (r - y(k)))
%     x_bar   3x1 design equilibrium [gap; 0; current] [m; m/s; A]
%     u_bar   1x1 equilibrium coil voltage [V]
%     Qk      3x3 EKF process-noise covariance (per sample)
%     Rk      1x1 EKF measurement-noise variance [m^2]
%     P0      3x3 EKF initial covariance
%     p       constants of the simplified model used by the controller (EKF):
%             x1_dot = x2
%             x2_dot = g - b/m x2 - k/m x3^2/(x1+z0)^2
%             x3_dot = (-R x3 + u)/(L0 + L1/(x1+z0))
G.valid = false;
G.Ts = 1e-4;
G.Kd = zeros(1,3);
G.Ki = 0;
G.x_bar = zeros(3,1);
G.u_bar = 0;
G.Qk = eye(3);
G.Rk = 1;
G.P0 = eye(3);
G.p = struct('m', 1, 'g', 0, 'b', 0, 'k', 1, 'R', 1, 'L0', 1, 'L1', 0, 'z0', 0);
end
