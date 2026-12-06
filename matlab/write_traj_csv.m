function write_traj_csv(file, t, q, qd, pen, p_d)
% WRITE_TRAJ_CSV  Joint trajectory file for Davud's ROS 2 node (agreed format).
%   Header row, then one row per sample:
%   t [s], q1..q6 [rad], qd1..qd6 [rad/s], pen [1 down / 0 up],
%   x y z = desired pen tip in the robot base frame {0} [m].
%   10 significant digits (well below 1 um / 1 urad).
fid = fopen(file, 'w');
if fid < 0, error('Cannot open %s for writing.', file); end
fprintf(fid, 't,q1,q2,q3,q4,q5,q6,qd1,qd2,qd3,qd4,qd5,qd6,pen,x,y,z\n');
fprintf(fid, [repmat('%.10g,', 1, 16), '%.10g\n'], [t(:), q, qd, pen(:), p_d]');
fclose(fid);
end
