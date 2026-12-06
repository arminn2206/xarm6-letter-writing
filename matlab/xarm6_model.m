function [robot, xarm] = xarm6_model(L_pen)
%XARM6_MODEL  Kinematic model of the UFACTORY xArm6 with a pen as the tool.
%
%   robot        = xarm6_model(L_pen)   own model only (no toolbox needed)
%   [robot,xarm] = xarm6_model(L_pen)   also a Robotics Toolbox SerialLink object
%
%   L_pen : distance from the flange to the pen tip along the flange z axis [m].
%           Default 0.20 m is a NOMINAL value (gripper TCP 0.172 m + pen
%           protrusion). Replace it with Davud's measured value (task D4).
%
%   Source of the DH table: UFACTORY "xArm6 kinematic and dynamic parameters"
%   (standard DH), https://docs.supportarticle.ufactory.cc/support_articles/
%   developer/kinematic-and-dynamic-parameters/xArm_Series/xarm-6.html
%   Joint limits: xarm_ros2 (humble) "limited" model, used by the lab's launch file.

if nargin < 1 || isempty(L_pen), L_pen = 0.20; end

% Joint 2/3 geometry: the upper arm has a 53.5 mm side offset, so UFACTORY
% uses one straight link of length a2 plus angle offsets of +-atan(284.5/53.5).
a2  = sqrt(0.2845^2 + 0.0535^2);   % 0.28948866 m
off = atan(0.2845 / 0.0535);       % 1.3849179 rad

%           theta_off   d        l        alpha      (Lab 1 format, m / rad)
robot.DH = [ 0,         0.267,   0,       -pi/2;     % joint 1
            -off,       0,       a2,       0;        % joint 2
             off,       0,       0.0775,  -pi/2;     % joint 3
             0,         0.3425,  0,        pi/2;     % joint 4
             0,         0,       0.076,   -pi/2;     % joint 5
             0,         0.097,   0,        0];       % joint 6

% Pen tool: pure translation along the flange z axis, no rotation (Lecture 3, Sec. 2.7)
robot.L_pen  = L_pen;
robot.T_tool = [eye(3), [0; 0; L_pen];
                0 0 0,  1];

% Joint position limits [rad], rows = joints, columns = [min max]
robot.qlim = [-0.99*pi,  0.99*pi;
              -2.059,    2.0944;
              -0.99*pi,  0.19198;
              -0.99*pi,  0.99*pi;
              -1.69297,  0.99*pi;
              -0.99*pi,  0.99*pi];

% Planning limits (lab configs use 1-1.5 rad/s and 10 rad/s^2; URDF allows 3.14 rad/s)
robot.qd_max  = 1.0;   % [rad/s]
robot.qdd_max = 10;    % [rad/s^2]

% Robotics Toolbox object, built only when asked for (needs the toolbox).
% Toolbox name 'a' = course symbol l; 'offset' = theta_off (added to q by fkine).
if nargout > 1
    for i = 1:6
        L(i) = Link('d', robot.DH(i,2), 'a', robot.DH(i,3), 'alpha', robot.DH(i,4), ...
                    'offset', robot.DH(i,1), 'qlim', robot.qlim(i,:)); %#ok<AGROW>
    end
    xarm = SerialLink(L, 'name', 'xArm6 + pen', 'tool', robot.T_tool);
end
end
