# UAV — Plus Configuration Quadrotor Attitude Control (MATLAB)

This repository contains a MATLAB simulation of a **plus-configuration quadrotor** with full **6-DOF attitude control** using **PID and P-PD control**. All three rotational degrees of freedom — **roll, pitch, and yaw** — are independently controlled. An additional outer loop can be added to extend the system to include altitude control.

---

## Repository Structure

| File | Description |
|------|-------------|
| `parameters_p_pd_control.m` | Defines all physical parameters of the quadrotor — mass, inertia, arm length, motor constants, etc. |
| `quad_plus_model_6dof_act.m` | Contains the full 6-DOF dynamic equations of motion — translational and rotational dynamics of the quadrotor body. |
| `execution_act_p_pd_control.m` | Main simulation entry point — sets up the controller, runs the simulation, and generates output plots. |

---

## How It Works

### Quadrotor Configuration
The drone is modelled in a **plus (+) configuration**, where four rotors are aligned along the X and Y axes. This is distinct from the X configuration and affects how roll, pitch, and yaw moments are mixed from individual motor thrusts.

### Dynamics Model
The model (`quad_plus_model_6dof_act.m`) implements the full **6 Degrees-of-Freedom rigid body dynamics**, covering:
- **Translational dynamics** — forces along X, Y, Z axes in the inertial frame
- **Rotational dynamics** — moments about the roll, pitch, and yaw axes using Newton-Euler equations
- Coordinate transformations between body frame and inertial frame via rotation matrices

### Control System
Attitude control is implemented using a **P-PD control architecture**:
- **P controller** on the outer loop (angle error → desired angular rate)
- **PD controller** on the inner loop (angular rate error → motor commands)
- Independent control channels for **roll (φ), pitch (θ), and yaw (ψ)**

This cascaded structure is a standard approach in UAV attitude stabilisation and mirrors what is used in flight controllers like Pixhawk.

### Extending to Altitude Control
The current implementation controls attitude only. Altitude control can be incorporated by wrapping an additional **outer P or PID loop** around the Z-axis dynamics, feeding a desired thrust command into the existing system.

---

## Output

Running the simulation generates **plots** showing the time evolution of:
- Roll, pitch, and yaw angles vs. reference setpoints
- Angular rates
- Control inputs (motor thrust commands)

---

## Requirements

- **MATLAB R2025b** or later
- No additional toolboxes required — pure MATLAB implementation

---

## How to Run

1. Clone or download this repository
2. Place all three `.m` files in the **same folder**
3. Open MATLAB and navigate to that folder
4. Run the execution file:
```matlab
run('execution_act_p_pd_control.m')
```
Plots will appear automatically on completion.

---

## Physical Parameters

All quadrotor parameters are defined in `parameters_p_pd_control.m`. To adapt the simulation to a different quadrotor, modify this file. Key parameters include:

- **Mass** (kg)
- **Moment of inertia** — Ixx, Iyy, Izz (kg·m²)
- **Arm length** (m)
- **Motor thrust and torque coefficients**
- **Gravitational acceleration**

---

## Background

This simulation was developed as part of the **UAV-I** coursework at **IIT Bhilai** (Mechatronics Engineering). The goal was to model and control the attitude of a quadrotor from first principles — deriving the equations of motion, implementing a cascaded PID controller, and validating the closed-loop response through simulation.

---

## Author

**Ketan Rakesh**
B.Tech Mechatronics Engineering, IIT Bhilai
[GitHub](https://github.com/K10rakesh) · [LinkedIn](https://www.linkedin.com/in/ketan-rakesh)
