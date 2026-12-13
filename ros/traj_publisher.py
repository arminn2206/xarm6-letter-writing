#!/usr/bin/env python3
"""D3: publish one traj/*.csv (from Armin's MATLAB code) to the xArm6 trajectory controller.

Usage (after `source source_dirs.bash` in xarm6-etf-lab, with `make sim_static` running):
    python3 traj_publisher.py ../traj/dummy.csv
    python3 traj_publisher.py ../traj/dummy.csv --approach 6 --log ../results/D3_dummy_log.csv

CSV columns: t, q1..q6 [rad], qd1..qd6 [rad/s], pen, x, y, z  (100 Hz)
The first CSV row becomes an approach point reached after --approach seconds,
then the letter follows with its own timing. Positions AND velocities are sent,
so the controller uses cubic splines instead of linear interpolation.
Based on xarm6-etf-lab sim_bringup/scripts/test_move_xarm6.py (cite in the paper).
"""
import argparse
import csv
import math
import sys

TOPIC = '/xarm6_traj_controller/joint_trajectory'
STATE_TOPIC = '/xarm6_traj_controller/state'
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
QD_MAX = 1.0  # [rad/s] planning limit from the project plan
QLIM = [(-0.99 * math.pi, 0.99 * math.pi), (-2.059, 2.094), (-0.99 * math.pi, 0.192),
        (-0.99 * math.pi, 0.99 * math.pi), (-1.693, 0.99 * math.pi), (-0.99 * math.pi, 0.99 * math.pi)]


def load_and_check(path):
    """Read the CSV and refuse anything unsafe. Returns list of (t, q[6], qd[6])."""
    rows = []
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            t = float(r['t'])
            q = [float(r[f'q{i}']) for i in range(1, 7)]
            qd = [float(r[f'qd{i}']) for i in range(1, 7)]
            rows.append((t, q, qd))
    if len(rows) < 2:
        sys.exit('CSV has fewer than 2 rows')
    for k, (t, q, qd) in enumerate(rows):
        if any(math.isnan(v) for v in [t] + q + qd):
            sys.exit(f'NaN in row {k}')
        if k > 0 and t <= rows[k - 1][0]:
            sys.exit(f'time not increasing at row {k}')
        for j in range(6):
            lo, hi = QLIM[j]
            if not lo <= q[j] <= hi:
                sys.exit(f'row {k}: q{j+1}={q[j]:.3f} outside limit [{lo:.3f}, {hi:.3f}]')
            if abs(qd[j]) > QD_MAX:
                sys.exit(f'row {k}: |qd{j+1}|={abs(qd[j]):.3f} > {QD_MAX} rad/s')
    if any(abs(v) > 1e-6 for v in rows[0][2]):
        sys.exit('first row must have zero velocity (it is the approach target)')
    return rows


def to_duration(sec):
    from builtin_interfaces.msg import Duration
    s = int(math.floor(sec))
    return Duration(sec=s, nanosec=int(round((sec - s) * 1e9)) % 1_000_000_000)


def build_msg(rows, approach):
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    msg = JointTrajectory()
    msg.joint_names = JOINTS
    t0 = rows[0][0]
    for t, q, qd in rows:
        p = JointTrajectoryPoint()
        p.positions = q
        p.velocities = qd
        p.time_from_start = to_duration(approach + (t - t0))
        msg.points.append(p)
    return msg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--approach', type=float, default=5.0, help='seconds to reach the first point')
    ap.add_argument('--log', default=None, help='write controller state (desired/actual) to this CSV')
    a = ap.parse_args()

    rows = load_and_check(a.csv)
    total = a.approach + rows[-1][0] - rows[0][0]
    print(f'{len(rows)} points, letter {rows[-1][0]-rows[0][0]:.2f} s + approach {a.approach:.1f} s')

    import rclpy
    from rclpy.node import Node
    from trajectory_msgs.msg import JointTrajectory
    from control_msgs.msg import JointTrajectoryControllerState

    rclpy.init()
    node = Node('letter_traj_publisher')
    pub = node.create_publisher(JointTrajectory, TOPIC, 10)

    log_rows = []
    def on_state(m):
        tnow = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        des = getattr(m, 'desired', None) or m.reference   # Humble: desired/actual
        act = getattr(m, 'actual', None) or m.feedback
        log_rows.append([tnow] + list(des.positions) + list(act.positions))
    if a.log:
        node.create_subscription(JointTrajectoryControllerState, STATE_TOPIC, on_state, 10)

    # wait until the controller is listening, then publish once
    while pub.get_subscription_count() == 0 and rclpy.ok():
        node.get_logger().info('waiting for the trajectory controller...')
        rclpy.spin_once(node, timeout_sec=0.5)
    pub.publish(build_msg(rows, a.approach))
    node.get_logger().info(f'published, running for {total:.1f} s')

    end = node.get_clock().now().nanoseconds * 1e-9 + total + 1.0
    while rclpy.ok() and node.get_clock().now().nanoseconds * 1e-9 < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    if a.log:
        with open(a.log, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t'] + [f'q{i}_des' for i in range(1, 7)] + [f'q{i}_act' for i in range(1, 7)])
            w.writerows(log_rows)
        print(f'logged {len(log_rows)} state samples to {a.log}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
