function [q, iters, nfk, njac] = ikine_lm(DH, T_tool, Td, q0)
% IKINE_LM  Exact re-implementation of Robotics Toolbox 10.4 SerialLink/ikine
%   (Levenberg-Marquardt path, default options: ilimit 500, rlimit 100,
%   tol 1e-10, lambda 0.1, all 6 pose components) for ONE pose, but built on
%   our own my_fkine / my_jacob instead of the toolbox's object-oriented
%   fkine / jacobe. Purpose (A4): compare computation time of the ALGORITHMS
%   on equal footing; the toolbox's own ikine is also timed "as used".
%
%   [q, iters, nfk, njac] = ikine_lm(DH, T_tool, Td, q0)
%   Td    : desired 4x4 tool pose in {0};  q0 : 1x6 start guess [rad]
%   q     : 1x6 solution [rad], or [] if it did not converge (as ikine)
%   iters : loop iterations;  nfk, njac : number of FK / Jacobian evaluations
%
%   Same steps as the toolbox source (@SerialLink/ikine.m):
%     e = tr2delta(T(q), Td)   pose error in the tool frame
%     J = jacobe(q)            Jacobian in the tool frame
%     dq = inv(J'J + lambda I) J' e;  accept if |e(q+dq)| < |e(q)| (lambda/2),
%     else reject (lambda*2); wrap revolute angles to [-pi, pi] after a step.

ilimit = 500;  rlimit = 100;  tol = 1e-10;  lambda = 0.1;
q = q0(:)';  iters = 0;  nfk = 0;  njac = 0;  rej = 0;
while true
    iters = iters + 1;
    if iters > ilimit, q = []; return; end
    T = my_fkine(DH, q, 0, T_tool);  nfk = nfk + 1;
    e = delta(T, Td);
    if norm(e) < tol, break; end

    J0 = my_jacob(DH, q, T_tool);  njac = njac + 1;      % geometric, base frame
    R  = T(1:3,1:3);
    J  = [R' * J0(1:3,:); R' * J0(4:6,:)];               % = toolbox jacobe
    dq = inv(J'*J + lambda*eye(6)) * J' * e;             %#ok<MINV> as in the toolbox
    qnew = q + dq';
    Tn = my_fkine(DH, qnew, 0, T_tool);  nfk = nfk + 1;
    if norm(delta(Tn, Td)) < norm(e)
        q = qnew;  lambda = lambda / 2;  rej = 0;        % step accepted
    else
        lambda = lambda * 2;  rej = rej + 1;             % step rejected
        if rej > rlimit, q = []; return; end
        continue;
    end
    q(q >  pi) = q(q >  pi) - 2*pi;                      % wrap revolute joints
    q(q < -pi) = q(q < -pi) + 2*pi;
end
end

function d = delta(T0, T1)
% Toolbox tr2delta(T0, T1): translation and vex(R - I) of inv(T0)*T1
TD = inv(T0) * T1;                                  %#ok<MINV> as in the toolbox
S  = TD(1:3,1:3) - eye(3);
d  = [TD(1:3,4); 0.5 * [S(3,2) - S(2,3); S(1,3) - S(3,1); S(2,1) - S(1,2)]];
end
