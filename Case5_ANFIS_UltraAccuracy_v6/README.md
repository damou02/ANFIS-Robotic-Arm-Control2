# Case5_ANFIS_UltraAccuracy_v6 — feedforward torque added: error about 30x smaller than v5

v5 was the limit of the PID alone (a feedback loop needs an error to make torque). v6 adds a **feedforward torque**: the block `Feedforward`
(yellow, between the two PID controllers and the robot) computes the torque the arm needs for the planned motion and adds it to the PID output.
The PID only corrects what the calculation misses.

## What changed
- New block **Feedforward** (double-click to look inside). The PID outputs, theta1d and theta2d from the ANFIS go in; torque 1 and torque 2 = PID + feedforward go to the robot.
  The robot, forward kinematics and XY graph blocks moved to the right to make room (nothing else changed).
- PID gains, N and the converter filter are the same as v5 (1080/27000/6.46 and 260/6500/1.55, N = 10000, filter 0.05 ms).

## What the block computes (physics)
For the planned angles theta_d, the arm needs the torque
tau_ff = M(theta_d) * theta_d'' + C(theta_d, theta_d') * theta_d' + G(theta_d) + B * theta_d'
- M theta'' : inertia, torque to accelerate the links and the gripper (up to 0.7 N.m during the moves);
- C theta' : Coriolis and centrifugal torque (links moving relative to each other);
- G : gravity (joint 2 needs 0.12 N.m just to hold the arm at P1);
- B theta' : joint damping (b1 = 0.022, b2 = 0.007).
For this 2-link arm (k = 3.219e-3 kg m^2, c11 = 8.816e-3, c12 = 2.889e-3 kg m^2, gravity terms 0.3672 and 0.1858 N.m, from the TP data):
tau1 = (c11 + 2k cos(th2)) th1'' + (c12 + k cos(th2)) th2'' - k sin(th2)(2 th1' th2' + th2'^2) - 0.3672 cos(th1) - 0.1858 cos(th1+th2) + b1 th1'
tau2 = (c12 + k cos(th2)) th1'' + c12 th2'' + k sin(th2) th1'^2 - 0.1858 cos(th1+th2) + b2 th2'
The derivatives of theta_d come from two Transfer Fcn blocks per joint, s/(0.0005 s + 1) and s^2/(0.0005 s + 1)^2, applied to theta_d minus its start value
(so there is no spike at t = 0). The two torques are written in the Fcn blocks "tau_ff joint 1" and "tau_ff joint 2".

## Expected result (Python dynamic model, aluminium gripper, ANFIS IKM)
| | v3 (your run) | v5 | **v6** |
|---|---|---|---|
| RMS error theta1 / theta2 (deg) | 0.217 / 0.354 | 0.0019 / 0.0034 | **0.00005 / 0.00009** |
| max error theta1 / theta2 (deg) | 2.07 / 2.92 | 0.019 / 0.030 | **0.0007 / 0.0014** |
| tip position error RMS / max | 1.83 mm / 17.1 mm | 0.017 mm / 0.15 mm | **0.0005 mm / 0.007 mm (7 micrometres)** |
| error in the first 0.5 s (gravity sag) | 1.34° | 0.023° | **0.0002°** |
| error at the end of each hold | about 0 | 0 | **0** |
| peak torque joint 1 / 2 (N.m) | 0.81 / 0.38 | 0.69 / 0.33 | 0.69 / 0.33 |

The block generated in the .slx was run through a time-domain interpreter and gives the same torque as the reference calculation (difference 0).
If the model of the arm used by the feedforward is wrong by 20 %: max error 0.004° / 0.006° (still 5x better than v5). With a steel gripper (the feedforward assumes
aluminium): 0.017° / 0.040°, the same as v5, because the PID corrects the difference. The Simulink solver tolerance does not limit this level (tested).

## How to run
Current Folder = `Case5_ANFIS_UltraAccuracy_v6`, open `Case5_ANFIS_UltraAccuracy_v6.slx`, Ctrl+D, Run.
Same folder: `Case5_ANFIS_MaxAccuracy_v5.slx` and `Case5_ANFIS_HighAccuracy_v3.slx` (the one you ran). If v6 gives an error message, oscillates or runs very slowly, use v5 and send me the message or a screenshot.

## What to remember
- The feedforward constants are for the aluminium gripper (Gripper_DataFile.m default). With another material change the numbers in the two Fcn blocks (`python_tools/ff_model.py` prints them) or the error goes back to the v5 level.
- A simulation with an ideal torque source; a real motor would not allow these gains.
- I checked everything in my model of the robot (it reproduced your v3 run) and with interpreters of the generated blocks; I could not run Simulink here.
