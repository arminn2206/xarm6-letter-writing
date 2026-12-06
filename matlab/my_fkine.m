function T = my_fkine(DHtable, q, draw, T_tool)
% MY_FKINE  Forward kinematics of a serial robot (standard DH, revolute joints)
%
%   T = my_fkine(DHtable, q, draw)           (Lab 1, unchanged behaviour)
%   T = my_fkine(DHtable, q, draw, T_tool)   (Topic 8: adds the tool frame)
%
%   DHtable : n x 4 matrix, one row per joint, columns [theta_i0  d_i  l_i  alpha_i]
%             theta_i0 = constant offset added to the joint angle (usually 0) [rad]
%             d_i      = joint offset [m]
%             l_i      = link length  [m]
%             alpha_i  = link twist   [rad]
%   q       : joint configuration, n elements [rad]
%   draw    : if nonzero, a simplified robot is drawn (frame origins O0..On
%             connected by straight lines; the tool as a red segment)
%   T_tool  : optional 4x4 fixed transform T_E^n from the last DH frame {n}
%             (flange) to the tool frame {E} (pen tip), Lecture 3 Sec. 2.7.
%             Default eye(4).
%   T       : 4x4 homogeneous transformation T_n^0 * T_tool
%             (= end-effector pose T_n^0 when no tool is given)

if nargin < 3 || isempty(draw)
    draw = 0;                    % allows the short call my_fkine(DHtable, q)
end
if nargin < 4 || isempty(T_tool)
    T_tool = eye(4);             % no tool: T is the flange pose, as in Lab 1
end

n = size(DHtable, 1);            % number of joints = number of DH rows
if numel(q) ~= n
    error('q must have %d elements (one per row of DHtable).', n);
end

T = eye(4);                      % T_0^0 = I_4
O = zeros(3, n+1);               % column i+1 = origin O_i in frame {0}; O_0 = [0;0;0]

for i = 1:n
    theta = q(i) + DHtable(i,1); % theta_i = q_i + theta_i0
    d     = DHtable(i,2);
    l     = DHtable(i,3);
    alpha = DHtable(i,4);

    % Link transformation A_i = T_i^(i-1), standard DH matrix (lab eq. 2)
    A = [cos(theta)  -sin(theta)*cos(alpha)   sin(theta)*sin(alpha)  l*cos(theta);
         sin(theta)   cos(theta)*cos(alpha)  -cos(theta)*sin(alpha)  l*sin(theta);
         0            sin(alpha)              cos(alpha)             d;
         0            0                       0                      1];

    T = T * A;                   % T_i^0 = T_(i-1)^0 * A_i  (lab eq. 5)
    O(:, i+1) = T(1:3, 4);       % origin O_i = first three elements of column 4
end

T_flange = T;                    % T_n^0
T = T_flange * T_tool;           % T_E^0 = T_n^0 * T_E^n (tool frame)

if draw
    figure;
    plot3(O(1,:), O(2,:), O(3,:), '-o', 'LineWidth', 2);
    hold on; grid on; axis equal;
    text(O(1,1),   O(2,1),   O(3,1),   '  \{0\}');
    text(O(1,end), O(2,end), O(3,end), sprintf('  \\{%d\\}', n));
    if any(any(T_tool ~= eye(4)))
        % tool: red segment from the flange origin to the tool origin (pen tip)
        plot3([T_flange(1,4) T(1,4)], [T_flange(2,4) T(2,4)], [T_flange(3,4) T(3,4)], ...
              'r-', 'LineWidth', 3);
        text(T(1,4), T(2,4), T(3,4), '  \{E\}');
    end
    xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
    view(3);
end
end
