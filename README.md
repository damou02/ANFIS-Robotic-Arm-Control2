# ANFIS-Based Robotic Arm Control Using MATLAB & Simulink

An intelligent robotic arm control project combining **Adaptive Neuro-Fuzzy Inference System (ANFIS)**, inverse kinematics, PID feedback control, and model-based feedforward torque compensation.

The project aims to improve robotic arm trajectory tracking accuracy using intelligent control techniques and dynamic compensation.

## Project Overview

This project focuses on the modeling, simulation, and intelligent control of a two-link robotic arm equipped with a gripper.

The control architecture combines:
- **ANFIS:** Intelligent inverse kinematics for generating joint reference angles.
- **PID Controllers:** Feedback control for correcting tracking errors.
- **Feedforward Compensation:** Model-based torque calculation to compensate for robot dynamics.
- **MATLAB/Simulink:** Modeling, simulation, and analysis.
- **Python:** Supporting scripts for ANFIS training, model generation, and evaluation.

## Main Features

- Two-link robotic arm model.
- ANFIS-based inverse kinematics.
- Desired trajectory generation.
- Independent joint control.
- PID feedback controllers.
- Dynamic feedforward torque compensation.
- Forward kinematics and end-effector trajectory visualization.
- Accuracy comparison between different model versions.

## Control Architecture

The control system follows this general structure:

1. Generate the desired end-effector trajectory.
2. Use ANFIS inverse kinematics to calculate desired joint angles.
3. Apply PID feedback control to minimize joint tracking errors.
4. Calculate feedforward torques using the robot dynamic model.
5. Combine PID and feedforward torques.
6. Apply the resulting torques to the robotic arm.
7. Evaluate the actual trajectory and tracking accuracy.

## Project Structure

```text
ANFIS-Robotic-Arm-Control/
│
├── Case5_ANFIS_UltraAccuracy_v6.slx
├── Case5_ANFIS_MaxAccuracy_v5.slx
├── Case5_ANFIS_HighAccuracy_v3.slx
│
├── inverse_kinematics.m
├── inverse_kinematics_exact.m
├── Desired_Trajectory.m
├── robot_animation.m
├── compare_anfis_vs_ikm.m
│
├── Gripper_DataFile.m
├── TWO_link_ROBOTIC_ARM_ASSEMpBLyY_DataFile.m
│
├── Part_1_Arm__1_Default_sldprt.STEP
├── Part_2_Arm__2_Default_sldprt.STEP
├── Part_3_Gripper.STL
│
├── media/
│   ├── model_animation.mp4
│   ├── ANFIS_how_it_learns.mp4
│   ├── accuracy_comparison.png
│   └── v3_v5_v6.png
│
└── python_tools/
    ├── anfis_ik_train.py
    ├── anfis_shared.py
    ├── ff_model.py
    ├── robot_dyn.py
    └── other supporting scripts
```

## Simulation Results

The existing project documentation reports the following expected results from its Python dynamic-model evaluation:

| Performance metric | v3 | v5 | v6 |
|---|---:|---:|---:|
| Joint 1 RMS error | 0.217° | 0.0019° | 0.00005° |
| Joint 2 RMS error | 0.354° | 0.0034° | 0.00009° |
| End-effector RMS error | 1.83 mm | 0.017 mm | 0.0005 mm |

**Note:** These figures are reported from the Python dynamic-model evaluation, not independently verified MATLAB/Simulink experimental measurements.

## How to Run

1. Download or clone this repository.
2. Extract the project folder if downloaded as a ZIP.
3. Open MATLAB.
4. Set the MATLAB Current Folder to the project directory.
5. Open `Case5_ANFIS_UltraAccuracy_v6.slx`.
6. Press `Ctrl + D` to update the Simulink diagram.
7. Click **Run** to start the simulation.

For Python-based supporting tools, use the scripts available in the `python_tools` directory.

## Technologies Used

- MATLAB
- Simulink
- ANFIS
- Fuzzy Logic
- PID Control
- Python
- Robotic Dynamics
- Inverse Kinematics
- Forward Kinematics
- 3D Mechanical Modeling

## Project Objective

The main objective is to investigate how intelligent neuro-fuzzy control and model-based dynamic compensation can improve the trajectory tracking performance of robotic manipulators.

This project demonstrates the integration of artificial intelligence, control engineering, robotics, and numerical simulation.

## Author

**Damou Soufyane**

Mechanical Engineering Student  
Specialization: Special Energetics

GitHub: https://github.com/damou02

## License

No license has currently been assigned to this repository. Please contact the author before redistributing or reusing project materials.
