# MANIP lab: modelling of manipulators (KR16, Turret, UR-10)

Lab report for the Modelling of Manipulators course (M1 Control & Robotics, École Centrale de Nantes), by Surriya.

**Report:** [Surriya_MANIP_lab_report.pdf](Surriya_MANIP_lab_report.pdf)

The six lab exercises (direct and inverse geometric models, Jacobian, point-to-point and straight-line motion, velocity control) were run on three robots in the `ecn_manip` ROS 2 simulator: a KUKA KR16, a Turret RRP robot and a Universal Robots UR-10. One controller (`code/control.cpp`) runs all three; only the robot model changes.

## Contents

| Folder | What it holds |
|---|---|
| `code/` | My robot models (`robot_kr16.cpp`, `robot_turret.cpp`, `robot_ur10.cpp`, `kr16.yml`, headers) and the controller `control.cpp` |
| `report/` | LaTeX source, figures and the screenshots used in the report |
| `data/` | Logs of the runs: tool/target poses and joints at 20 Hz (`log.csv`), GUI events (`events.csv`), controller output (`control.log`), and computed metrics (`metrics.json`) |
| `tools/` | Scripts that drove the GUI, captured the screenshots (`driver.py`, `run_robot.sh`) and computed the metrics and figures (`models.py`, `analysis.py`, `compose.py`) |

## Main results

- Direct models match the simulator to better than 1e-12 m.
- Turret: a 6×3 Jacobian cannot follow a tool-frame translation with least squares (1.4 % of the commanded speed), because metres and radians are weighted equally.
- Exercise 5: the template's fixed 1 s straight line is too fast for the KR16. The line now starts from the measured pose and its duration comes from the joint limits. Between the two lab targets, the KR16's line still needs a wrist flip, because q5 would exceed its ±2.27 rad limit.
- Exercise 6 (λ = 2) converges to 0.2 mm (KR16), 0.02 mm (Turret) and 0.002 mm (UR-10). With λ = 5 the KR16 fails on its joint limits.

The `ecn_manip` framework itself is by O. Kermorgant: https://github.com/oKermorgant/ecn_manip
