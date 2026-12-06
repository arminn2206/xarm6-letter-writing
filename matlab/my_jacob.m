function J = my_jacob(DHtable, q, T_tool)
% MY_JACOB  Geometric Jacobian in the base frame {0} (Lab 2), standard DH,
%           revolute joints, extended with an optional tool transform.
%
%   J = my_jacob(DHtable, q)           Jacobian of the last DH frame {n} (flange)
%   J = my_jacob(DHtable, q, T_tool)   Jacobian of the tool point (pen tip)
%
%   DHtable : n x 4, rows [theta_i0  d_i  l_i  alpha_i] (same format as my_fkine)
%   q       : n joint angles [rad]
%   T_tool  : optional 4x4 transform from {n} to the tool frame {E}; default eye(4)
%   J       : 6 x n, [v; w] = J * qdot with v [m/s] = linear velocity of the
%             tool point and w [rad/s] = angular velocity, both in {0}.
%
%   Column i (revolute joint, Lecture 5):  J_i = [ z_(i-1) x (p_E - o_(i-1)) ;
%                                                  z_(i-1)                   ]
%   z_(i-1), o_(i-1) = axis and origin of frame {i-1}; p_E = tool point.

if nargin < 3 || isempty(T_tool)
    T_tool = eye(4);             % no tool: Jacobian of the flange, as in Lab 2
end

n = size(DHtable, 1);
if numel(q) ~= n
    error('q must have %d elements (one per row of DHtable).', n);
end

T = eye(4);
u  = zeros(3, n);                % u(:,i)  = z_(i-1), axis of joint i
pA = zeros(3, n);                % pA(:,i) = o_(i-1), a point on that axis
for i = 1:n
    u(:, i)  = T(1:3, 3);
    pA(:, i) = T(1:3, 4);

    theta = q(i) + DHtable(i,1);
    d     = DHtable(i,2);
    l     = DHtable(i,3);
    alpha = DHtable(i,4);
    A = [cos(theta)  -sin(theta)*cos(alpha)   sin(theta)*sin(alpha)  l*cos(theta);
         sin(theta)   cos(theta)*cos(alpha)  -cos(theta)*sin(alpha)  l*sin(theta);
         0            sin(alpha)              cos(alpha)             d;
         0            0                       0                      1];
    T = T * A;
end
TE = T * T_tool;                 % tool frame in {0}
pE = TE(1:3, 4);                 % the point whose velocity J describes

J = zeros(6, n);
for i = 1:n
    J(:, i) = [cross(u(:, i), pE - pA(:, i)); u(:, i)];
end
end
