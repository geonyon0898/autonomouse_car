# Wall-following autonomous car

MATLAB, ROS 1, and LiDAR controller from the AAE3004 lab. The robot estimates its distance from a wall and uses proportional–derivative (PD) steering to follow it. The straight-wall experiment compared six gain settings using Vicon motion capture.

## Straight-wall experiment

![Six Vicon trajectories in millimetres beside a 500 mm target reference line and a schematic wall](docs/trajectory-comparison.png)

The dashed line at `Y = 0 mm` is the 500 mm wall-distance reference. Peak Y is the largest signed Y coordinate in the chart range. Both runs with `Kp = 0.5` exceeded 100 mm, while the four runs using `Kp = 1.2` or `Kp = 2` stayed below 60 mm. The comparison describes these six recorded runs.

| Kp | Kd = 0 | Peak Y (mm) | Kd = 0.01 | Peak Y (mm) |
| ---: | --- | ---: | --- | ---: |
| 0.5 | [kp05.xlsx](data/trials/kp05.xlsx) | 120.7 | [kp05_kd001.csv.xlsx](data/trials/kp05_kd001.csv.xlsx) | 109.8 |
| 1.2 | [kp12.csv.xlsx](data/trials/kp12.csv.xlsx) | 56.1 | [kp12_kd001.xlsx](data/trials/kp12_kd001.xlsx) | 42.5 |
| 2.0 | [kp2.xlsx](data/trials/kp2.xlsx) | 40.2 | [kp2_kd001.xlsx](data/trials/kp2_kd001.xlsx) | 30.1 |

To reproduce the comparison in Excel, open the combined workbook and use the six adjacent X/Y column pairs in `Sheet1` (`A:B` through `K:L`). The chart uses rows 4–4770 and pairs with numeric X and Y values. The trial workbooks record `TX`, `TY`, and `TZ` in millimetres and `RX`, `RY`, and `RZ` in radians. The template shows the Vicon axes and foam wall layout. [Combined workbook](data/analysis/car%20trajectory.xlsx) · [Plot template](data/analysis/Plot_Template0.xlsx)

## MATLAB controller

The original and commented Task 4 scripts use two LiDAR ranges to estimate the wall orientation and predict the lateral distance ahead. The PD controller turns the error into a steering angle, then a bicycle model maps steering and linear speed to the yaw-rate command. [Original script](wall-following%20autonomous%20car.m) · [Commented script](shorten.m)

| Script setting | Value |
| --- | --- |
| Target wall distance | 0.50 m |
| Lookahead and front-distance threshold | 0.40 m |
| Wheelbase | 0.165 m |
| Default controller gains | `Kp = 1.2`, `Kd = 0.005` |
| Linear speed by absolute steering angle | 0.40 m/s below 5°, 0.30 m/s from 5° to below 10°, 0.25 m/s at 10° and above |

The controller expects MATLAB with ROS Toolbox and `rosReadLidarScan`, a ROS 1 connection, `sensor_msgs/LaserScan` on `/scan`, and `geometry_msgs/Twist` on `/cmd_vel`. The scripts contain a `Lidscan.Rangs` typo and process the scan before checking whether reception succeeded. Hardware validation needs the robot’s ROS and MATLAB versions, a representative `/scan` sample to confirm angle indexing and orientation, and checks for timeouts, invalid ranges, and derivative timing.

## Lab report

The report covers the setup, wall-following model, and test results. The public copy omits the student roster, machine-specific setup screenshots, linked local chart sources, and Office author metadata. [AAE3004 lab report](docs/Lab_report.docx)
