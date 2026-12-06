function out = clik_dls(DH, T_tool, q0, t, p_d, v_d, R_d, opts)
% CLIK_DLS  Closed-loop inverse kinematics with damped least squares (DLS).
%
%   out = clik_dls(DH, T_tool, q0, t, p_d, v_d, R_d, opts)
%
%   Makes the tool point (pen tip) follow a desired path p_d(t) while the tool
%   orientation stays at the constant rotation R_d (pen axis normal to the paper).
%
%   DH, T_tool : robot model (my_fkine / my_jacob format)
%   q0         : 1x6 start configuration [rad]; should satisfy FK(q0) ~ p_d(1)
%   t          : Nx1 time vector [s] (fine, e.g. 1 ms steps)
%   p_d, v_d   : Nx3 desired pen-tip position [m] and velocity [m/s] in {0}
%   R_d        : 3x3 desired tool rotation in {0} (constant, so w_d = 0)
%   opts       : struct with fields
%                  K          feedback gain [1/s] (position and orientation)
%                  w0         manipulability below which damping switches on
%                  lambda_max maximum damping factor
%
%   Per step k (closed-loop inverse kinematics with the axis-type orientation
%   error and damped least squares, as in Siciliano et al., Robotics:
%   Modelling, Planning and Control, Springer 2009, Ch. 3):
%     e_p = p_d - p(q)                                  position error
%     e_O = 1/2 (n x n_d + s x s_d + a x a_d)           orientation error
%     v   = [v_d + K e_p ; 0 + K e_O]                   reference velocity
%     w   = sqrt(det(J J')) = |det J|                   manipulability
%     lambda^2 = lambda_max^2 (1 - w/w0)^2  if w < w0, else 0
%     qdot = J' (J J' + lambda^2 I)^-1 v                DLS solution
%     q(k+1) = q(k) + qdot(k) * dt                      Euler integration
%   Away from singularities lambda = 0 and qdot = J^-1 v exactly.
%
%   out: q (Nx6) [rad], qd (Nx6) [rad/s], w (Nx1), lambda (Nx1),
%        comp_time [s] (total time of the loop)

N  = numel(t);
q  = zeros(N, 6);  qd = zeros(N, 6);
w  = zeros(N, 1);  lambda = zeros(N, 1);
q(1, :) = q0;

tic;
for k = 1:N
    T = my_fkine(DH, q(k,:), 0, T_tool);
    J = my_jacob(DH, q(k,:), T_tool);

    e_p = p_d(k,:)' - T(1:3,4);
    e_O = 0.5 * (cross(T(1:3,1), R_d(:,1)) + cross(T(1:3,2), R_d(:,2)) ...
               + cross(T(1:3,3), R_d(:,3)));

    w(k) = abs(det(J));
    lam2 = 0;
    if w(k) < opts.w0
        lam2 = opts.lambda_max^2 * (1 - w(k)/opts.w0)^2;
    end
    lambda(k) = sqrt(lam2);

    v = [v_d(k,:)' + opts.K * e_p;
         opts.K * e_O];
    qd(k, :) = (J' * ((J*J' + lam2*eye(6)) \ v))';

    if k < N
        q(k+1, :) = q(k, :) + qd(k, :) * (t(k+1) - t(k));
    end
end
out.comp_time = toc;
out.q = q;  out.qd = qd;  out.w = w;  out.lambda = lambda;
end
