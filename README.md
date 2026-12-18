# Modelling of Manipulators: lab (KR16, Turret, UR-10) and UR10e cable-insertion research project

Report for the Modelling of Manipulators course (M1 Control & Robotics, École Centrale de Nantes), by Surriya Balachandar. 12 pages. Part I (about 5 pages) summarises the six lab exercises on three robots. Part II (about 6 pages) is the research project: moving the Intrinsic AI for Industry Challenge cable-insertion pipeline from a UR5e to a UR10e. Its code, raw data and scripts are in https://github.com/Surriya1010/aic-ur10e-cable-insertion

**Report:** [Surriya_MANIP_lab_report.pdf](Surriya_MANIP_lab_report.pdf)

The six lab exercises (direct and inverse geometric models, Jacobian, point-to-point and straight-line motion, velocity control) were run on three robots in the `ecn_manip` ROS 2 simulator: a KUKA KR16, a Turret RRP robot and a Universal Robots UR-10. One controller (`code/control.cpp`) runs all three; only the robot model changes.

## Contents

| Folder | What it holds |
|---|---|
| `code/` | My robot models (`robot_kr16.cpp`, `robot_turret.cpp`, `robot_ur10.cpp`, `kr16.yml`, headers) and the controller `control.cpp` |
| `report/` | LaTeX source, figures and the screenshots used in the report |
| `data/` | Logs of the runs: tool/target poses and joints at 20 Hz (`log.csv`), GUI events (`events.csv`), controller output (`control.log`), and computed metrics (`metrics.json`) |
| `data/research/` | Official scores (`scoring_*.yaml`), run comparison, kinematic metrics and home-pose retarget from the research project |
| `report/figures/research/` | Research-project figures |
| `tools/` | Scripts that drove the GUI, captured the screenshots (`driver.py`, `run_robot.sh`) and computed the metrics and figures (`models.py`, `analysis.py`, `compose.py`) |

## Main results: research project (Part II)

- With the home pose retargeted by an inverse geometric model (residual 2.5e-9 m; reusing the UR5e joint angles would shift the tool 263 mm), the UR10e runs the AIC pipeline.
- Kinematics favours the UR10e: 75 % vs 37 % top-down reachable area, mean manipulability 0.115 vs 0.078, same conditioning, about 20 % more joint-error amplification.
- Official scores: UR5e 274.99/300 (3/3 insertions); UR10e 204.07 and 196.19/300. Trial 1 fails in both UR10e runs (start 0.37 m from the port vs 0.13 m, force penalties up to 316.6 N). Successful insertions are equally accurate (0.25 vs 0.22 mm).
- Conclusion: the losses come from control tuning and the policy's clamped integrator, not from the kinematics.

## Main results: lab (Part I)

- Direct models match the simulator to better than 1e-12 m.
- Turret: a 6×3 Jacobian cannot follow a tool-frame translation with least squares (1.4 % of the commanded speed), because metres and radians are weighted equally.
- Exercise 5: the template's fixed 1 s straight line is too fast for the KR16. The line now starts from the measured pose and its duration comes from the joint limits. Between the two lab targets, the KR16's line still needs a wrist flip, because q5 would exceed its ±2.27 rad limit.
- Exercise 6 (λ = 2) converges to 0.2 mm (KR16), 0.02 mm (Turret) and 0.002 mm (UR-10). With λ = 5 the KR16 fails on its joint limits.

The `ecn_manip` framework itself is by O. Kermorgant: https://github.com/oKermorgant/ecn_manip
