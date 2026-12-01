# Wall-following autonomous car

Group 17’s AAE3004 lab uses MATLAB, ROS 1, and LiDAR to make a small robot car follow a wall. The straight-wall experiment used Vicon motion capture to compare six proportional-derivative (PD) gain settings.

## MATLAB controller

- [Wall-following script](wall-following%20autonomous%20car.m) is the original repository script.
- [Task 4 script](T4GP17%20shorten.m) is the commented version supplied with the lab materials.

Both scripts expect MATLAB with Robotics System Toolbox and ROS Toolbox, a ROS 1 connection, a LiDAR publisher on `/scan`, and a robot velocity subscriber on `/cmd_vel`. The scripts set a 0.50 m target wall distance, a 0.40 m lookahead distance, a 0.165 m wheelbase, and default gains of `Kp = 1.2` and `Kd = 0.005`. They use two LiDAR ranges to estimate wall orientation and predict the wall distance ahead. The PD controller converts the distance error into a steering angle, and the bicycle model converts steering into a yaw-rate command. The speed settings are 0.40 m/s below 5°, 0.30 m/s from 5° to below 10°, and 0.25 m/s at 10° and above.

The scripts are preserved as submitted for the lab. Before running them on a robot, correct the `Lidscan.Rangs` field typo and validate timeout handling, invalid ranges, scan angle indexing, and derivative timing with the actual LiDAR scan layout.

## Straight-wall trajectories

![Six Vicon trajectories for three proportional gains and two derivative gains, plotted in millimetres alongside the target line and a schematic wall](docs/trajectory-comparison.png)

The figure uses the six X/Y column pairs and the plotted row range (4–4770) from the [combined trajectory workbook](data/analysis/car%20trajectory.xlsx). The dashed line marks `Y = 0 mm`, the reference 500 mm from the wall. In these runs, both `Kp = 0.5` trajectories peaked above `Y = 100 mm`. The trajectories at `Kp = 1.2` and `Kp = 2` stayed below `Y = 60 mm` at their peaks.

| Kp | Kd = 0 | Kd = 0.01 |
| --- | --- | --- |
| 0.5 | [gp17_kp05.xlsx](data/trials/gp17_kp05.xlsx) | [gp17_kp05_kd001.csv.xlsx](data/trials/gp17_kp05_kd001.csv.xlsx) |
| 1.2 | [gp17_kp12.csv.xlsx](data/trials/gp17_kp12.csv.xlsx) | [gp17_kp12_kd001.xlsx](data/trials/gp17_kp12_kd001.xlsx) |
| 2 | [gp17_kp2.xlsx](data/trials/gp17_kp2.xlsx) | [gp17_kp2_kd001.xlsx](data/trials/gp17_kp2_kd001.xlsx) |

The individual Vicon workbooks contain translation (`TX`, `TY`, `TZ`) in millimetres and rotation (`RX`, `RY`, `RZ`) in radians. The [plot template](data/analysis/Plot_Template0.xlsx) illustrates the coordinate frame, target line, and foam wall layout.

## Lab report

The [public lab report](docs/GP17_AAE3004_Lab_report.docx) describes the setup, controller, and test results. This copy omits the student roster, setup screenshots with machine-specific connection details, linked local chart sources, and Office author metadata. The workbooks also omit Office author metadata.
