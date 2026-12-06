%% A9 (part 1): nominal paper frame T_0P + dummy trajectory for Davud
% Topic 8 seminar, task A9. Due 9 Dec 2026.
% Needs (same folder): my_fkine.m, xarm6_model.m; Robotics Toolbox 10.4.
% Run from the repo's matlab folder:   A9_T0P_and_dummy
%
% Writes (folders are created if missing):
%   ../config/T_0P_nominal.csv     4x4 paper-to-base transform [m]
%   ../config/q_write_home.csv     1x6 pen-down posture at the paper centre [rad]
%   ../traj/dummy.csv              test trajectory, 100 Hz, header row, units:
%                                  t [s], q1..q6 [rad], qd1..qd6 [rad/s],
%                                  pen [1 down / 0 up], x y z desired pen tip in {0} [m]
%   ../results/A9_output.txt, ../results/A9_writing_home.png
%
% ASSUMPTIONS (nominal until the TA / Davud confirm, then replace T_0P):
%   - paper lies on the robot's mounting surface (z0 = 0)
%   - A4 landscape, sheet centre 0.45 m in front of the base on the x0 axis
%   - L_pen = 0.20 m (nominal; Davud measures it in D4)

clear; clc; close all;
start_log('A9');                       % Command Window output -> results/A9_output.txt

here = fileparts(mfilename('fullpath'));      % ...\matlab
root = fileparts(here);                        % repo root
L_pen = 0.20;                                  % [m] NOMINAL
[robot, xarm] = xarm6_model(L_pen);
DH = robot.DH;
allPass = true;

%% 1. Paper frame {P}
% x_P, y_P lie in the paper, z_P points out of the paper (up).
% Reader sits at the robot base looking along +x0, so the page "bottom"
% is the edge nearest the robot:  x_P = -y0,  y_P = +x0,  z_P = +z0.
paper_w = 0.297;                               % [m] along x_P (A4 landscape)
paper_h = 0.210;                               % [m] along y_P
centre0 = [0.45; 0; 0];                        % [m] sheet centre in {0}
R_0P = [0 1 0;
       -1 0 0;
        0 0 1];                                % columns = x_P, y_P, z_P in {0}
o_0P = centre0 - R_0P*[paper_w/2; paper_h/2; 0];   % origin = lower-left corner
T_0P = [R_0P, o_0P; 0 0 0 1];

% Pen orientation, fixed for all writing: pen axis z_E = -z_P (pointing into
% the paper); x_E = y_P, y_E = x_P (rotation about the pen axis held constant).
R_PE = [0 1 0;
        1 0 0;
        0 0 -1];
R_0E = R_0P * R_PE;                            % = diag(1,-1,-1) for this T_0P

% Pen-tip pose in {0} for a point (xP, yP, zP) given in paper coordinates [m]
paper_pose = @(xP, yP, zP) [R_0E, T_0P(1:3,:)*[xP; yP; zP; 1]; 0 0 0 1];

fprintf('T_0P (nominal) =\n'); disp(T_0P);

%% 2. Writing home: pen down at the sheet centre
% Numerical IK (the xArm6 has no spherical wrist, so no analytic solution).
% Seed = elbow-up posture found offline; ikine converges to the nearby branch.
q_seed = [0, 0.22, -0.83, 0, 0.61, 0];
q_home = xarm.ikine(paper_pose(paper_w/2, paper_h/2, 0), 'q0', q_seed);
if isempty(q_home), error('ikine failed at the paper centre: check T_0P / L_pen.'); end
T_chk = my_fkine(DH, q_home, 0, robot.T_tool);
e_home = norm(T_chk(1:3,4) - centre0)*1000;
fprintf('Writing home q [rad]: %s\n', sprintf('%8.4f', q_home));
fprintf('  pen tip error %.1e mm, pen z axis = [%.3f %.3f %.3f] (want 0 0 -1)\n', ...
        e_home, T_chk(1:3,3));
allPass = report(e_home < 1e-6 && norm(T_chk(1:3,3) - [0;0;-1]) < 1e-9, allPass);

%% 3. Reachability of the whole sheet (pen down and 30 mm hover)
% For each grid point: IK from q_home, then joint-limit margin and
% manipulability w = sqrt(det(J*J')) of the pen-tip Jacobian (jacob0 includes
% the tool). w is only for comparing poses: J mixes metres and radians.
h_hover = 0.03;                                % [m] pen-up height for tests
xs = linspace(0, paper_w, 9);
ys = linspace(0, paper_h, 8);
nFail = 0; minMargin = inf; minW = inf; maxErr = 0;
for zP = [0, h_hover]
    for xP = xs
        for yP = ys
            Td = paper_pose(xP, yP, zP);
            q = xarm.ikine(Td, 'q0', q_home, 'quiet');
            if isempty(q), nFail = nFail + 1; continue; end
            T = my_fkine(DH, q, 0, robot.T_tool);
            maxErr = max(maxErr, norm(T(1:3,4) - Td(1:3,4))*1000);
            minMargin = min(minMargin, min(min(q' - robot.qlim(:,1), robot.qlim(:,2) - q')));
            J = xarm.jacob0(q);
            minW = min(minW, sqrt(abs(det(J*J'))));
        end
    end
end
fprintf('\nSheet check (%d poses): IK failures %d, max pos error %.1e mm,\n', ...
        2*numel(xs)*numel(ys), nFail, maxErr);
fprintf('  min joint-limit margin %.2f rad, min manipulability %.4f (home: %.4f)\n', ...
        minMargin, minW, sqrt(abs(det(xarm.jacob0(q_home)*xarm.jacob0(q_home)'))));
allPass = report(nFail == 0 && maxErr < 1e-6 && minMargin > 0.3, allPass);

%% 4. Dummy trajectory: 50 mm line in the air, there and back, pen up
% Pen tip 30 mm above the sheet centre (plan: first runs 30 mm above paper).
% Timing: hold 1 s | move 2 s | hold 0.5 s | move back 2 s | hold 1 s.
% Each move uses a quintic profile: zero velocity and acceleration at both ends.
dt = 0.01;                                     % [s] 100 Hz
t  = (0:dt:6.5)';
s5 = @(u) 10*u.^3 - 15*u.^4 + 6*u.^5;          % quintic, u in [0,1] -> [0,1]
s  = zeros(size(t));
k1 = t >= 1   & t < 3;    s(k1) = s5((t(k1) - 1)/2);
k2 = t >= 3   & t < 3.5;  s(k2) = 1;
k3 = t >= 3.5 & t < 5.5;  s(k3) = 1 - s5((t(k3) - 3.5)/2);

xA = paper_w/2;  yA = paper_h/2;  L_line = 0.05;   % [m] start point, line length
N  = numel(t);
TT = zeros(4, 4, N);
for k = 1:N
    TT(:,:,k) = paper_pose(xA + L_line*s(k), yA, h_hover);
end
p_des = squeeze(TT(1:3, 4, :))';               % N x 3 desired pen tip in {0}

% IK for the whole sequence: ikine seeds each pose with the previous solution
q = xarm.ikine(TT, 'q0', q_home);
if isempty(q), error('ikine failed on the dummy path.'); end

% Joint velocities and accelerations by central differences.
% ponytail: finite differences are fine for a dummy; A3 (differential IK)
% gives qd directly for the real trajectories.
qd = zeros(N, 6);  qdd = zeros(N, 6);
for j = 1:6
    qd(:, j)  = gradient(q(:, j),  dt);
    qdd(:, j) = gradient(qd(:, j), dt);
end
pen = zeros(N, 1);                             % pen up for the whole dummy

% Checks on the trajectory
ePath = 0;
for k = 1:N
    T = my_fkine(DH, q(k,:), 0, robot.T_tool);
    ePath = max(ePath, norm(T(1:3,4) - p_des(k,:)')*1000);
end
inLim  = all(all(q >= robot.qlim(:,1)' & q <= robot.qlim(:,2)'));
maxQd  = max(abs(qd(:)));
maxQdd = max(abs(qdd(:)));
maxDq  = max(max(abs(diff(q))));               % continuity: no branch jumps
fprintf('\nDummy trajectory: %d samples, %.2f s\n', N, t(end));
fprintf('  max path error %.1e mm | within joint limits: %d\n', ePath, inLim);
fprintf('  max |qd| %.4f rad/s (limit %.1f) | max |qdd| %.4f rad/s^2 (limit %.0f)\n', ...
        maxQd, robot.qd_max, maxQdd, robot.qdd_max);
fprintf('  max |dq| between samples %.2e rad\n', maxDq);
allPass = report(ePath < 1e-6 && inLim && maxQd < robot.qd_max && ...
                 maxQdd < robot.qdd_max && maxDq < 0.01, allPass);

%% 5. Write the files
cfg = fullfile(root, 'config');  trj = fullfile(root, 'traj');
if ~exist(cfg, 'dir'), mkdir(cfg); end
if ~exist(trj, 'dir'), mkdir(trj); end
writeNumbers(fullfile(cfg, 'T_0P_nominal.csv'), T_0P, '');
writeNumbers(fullfile(cfg, 'q_write_home.csv'), q_home, 'q1,q2,q3,q4,q5,q6');
writeNumbers(fullfile(trj, 'dummy.csv'), [t, q, qd, pen, p_des], ...
    't,q1,q2,q3,q4,q5,q6,qd1,qd2,qd3,qd4,qd5,qd6,pen,x,y,z');
fprintf('\nWrote config/T_0P_nominal.csv, config/q_write_home.csv, traj/dummy.csv\n');

if allPass
    fprintf('\nALL CHECKS PASSED\n');
else
    fprintf('\nSOME CHECKS FAILED - do not send the files to Davud\n');
end

%% 6. Picture: robot at writing home, sheet outline, dummy path
my_fkine(DH, q_home, 1, robot.T_tool);
corners = T_0P * [0 paper_w paper_w 0 0; 0 0 paper_h paper_h 0; zeros(1,5); ones(1,5)];
plot3(corners(1,:), corners(2,:), corners(3,:), 'k-', 'LineWidth', 1.5);
plot3(p_des(:,1), p_des(:,2), p_des(:,3), 'g-', 'LineWidth', 3);
text(o_0P(1), o_0P(2), o_0P(3), '  \{P\}');
quiver3(o_0P(1), o_0P(2), 0, R_0P(1,1)*0.08, R_0P(2,1)*0.08, 0, 0, 'm', 'LineWidth', 2);  % x_P
quiver3(o_0P(1), o_0P(2), 0, R_0P(1,2)*0.08, R_0P(2,2)*0.08, 0, 0, 'c', 'LineWidth', 2);  % y_P
title('Writing home, A4 sheet (black), dummy path 30 mm above (green)');
legend('robot', 'pen', 'sheet', 'dummy path', 'Location', 'best');
save_fig(gcf, 'A9_writing_home');
diary off

%% local functions
function allPass = report(ok, allPass)
if ok, fprintf('  -> PASS\n'); else, fprintf('  -> FAIL\n'); end
allPass = allPass && ok;
end

function writeNumbers(file, M, header)
% CSV with an optional header row; 10 significant digits (well below 1 um / 1 urad)
fid = fopen(file, 'w');
if ~isempty(header), fprintf(fid, '%s\n', header); end
fmt = [repmat('%.10g,', 1, size(M,2) - 1), '%.10g\n'];
fprintf(fid, fmt, M');
fclose(fid);
end
