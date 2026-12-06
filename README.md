# xarm6-letter-writing
Learning to write letters with a UFACTORY xArm6: movement primitives + damped least squares IK in MATLAB, execution via ROS 2. Robotics Fundamentals seminar (Topic 8), ETF Sarajevo 2026/27.

## Requirements
MATLAB R2024b, Robotics Toolbox for MATLAB 10.4 (P. Corke), Windows 11.

## Reproduce everything
In MATLAB, go to the `matlab` folder and run `run_all`.
Each script saves its Command Window output and figures in `results/`.

| Script | What it does |
|---|---|
| `A1_check_model` | xArm6 DH model + pen tool, checked against the toolbox |
| `A2_check_jacobian` | Jacobian at the pen tip, checked 3 ways |
| `A9_T0P_and_dummy` | nominal paper frame, writing home, dummy trajectory |
| `A3_line_circle` | damped least squares IK: line, circle, reach failure |

## Folders
`matlab/` code · `results/` outputs and figures · `traj/` joint trajectories for ROS 2 (100 Hz CSV) · `config/` paper frame and writing home

## Status of parameters
`T_0P` and pen length (0.20 m) are **nominal** until measured in the lab. `traj/T1_line.csv` and `traj/T2_circle.csv` are for Gazebo only until `T_0P` is calibrated.
