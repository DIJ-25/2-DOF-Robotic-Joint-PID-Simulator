# 2-DOF Robotic Joint PID Simulator

A high-fidelity simulation framework for a planar 2-degree-of-freedom (2-DOF) robotic arm controlled via discrete-time PID controllers. This project models the complete dynamics of a shoulder-elbow robotic manipulator operating in a vertical plane, with gravity compensation, joint torque saturation, and anti-windup integral control.

**Use Case**: Validate PID control parameters for a real 2-DOF robotic arm without physical hardware. Execute multi-waypoint trajectories, visualize joint tracking performance, and analyze control loop behavior.

---

## Table of Contents

- [Overview](#overview)
- [Features](#features)
- [Project Structure](#project-structure)
- [System Requirements](#system-requirements)
- [Building & Installation](#building--installation)
- [Running the Simulator](#running-the-simulator)
- [Output & Results](#output--results)
- [Technical Details](#technical-details)
- [Configuration](#configuration)
- [Author](#author)

---

## Overview

This simulator models a planar 2-link robotic arm with the following characteristics:

- **Kinematics**: Forward kinematics transforms joint angles (θ₁, θ₂) to end-effector position (x, y)
- **Dynamics**: Rigid-body inverse dynamics with:
  - Inertia matrix M(q) accounting for link masses and rotational inertias
  - Coriolis/centripetal coupling matrix C(q, q̇)
  - Gravity compensation torques g(q) for vertical plane operation
- **Control**: Independent discrete-time PID controllers for each joint with:
  - Anti-windup (clamping-based integral limiter)
  - Derivative filtering for noise rejection
  - Output saturation to enforce actuator torque limits
- **Integration**: 4th-order Runge-Kutta numerical integration at 1000 Hz control rate
- **Logging**: Full telemetry (joint angles, velocities, efforts, end-effector position) to CSV for post-processing

---

## Features

✅ **Full Nonlinear Dynamics**
- Complete rigid-body model with 2×2 inertia matrix
- Gravity compensation for vertical-plane operation
- Coriolis/centripetal effects modeled

✅ **Industrial-Grade PID Control**
- Tustin (bilinear) discretization for superior frequency response
- Anti-windup with clamping and saturation limits
- Derivative low-pass filtering (configurable cutoff)

✅ **Multi-Waypoint Trajectory Execution**
- Linear interpolation between 5 target waypoints
- Default trajectory demonstrates pick-and-place motion:
  - Waypoint 0: Home (0°, 0°)
  - Waypoint 1: Reach object (45°, 60°)
  - Waypoint 2: Grasp (45°, 30°)
  - Waypoint 3: Transfer (90°, 45°)
  - Waypoint 4: Home (0°, 0°)

✅ **Real-Time Console Feedback**
- Progress bar with time-to-completion estimates
- Per-joint error reporting
- Simulation statistics

✅ **CSV Data Logging**
- Time, joint angles, velocities, efforts
- End-effector position, command trajectory
- Tuning of control gains through experimentation

---

## Project Structure

```
2-DOF-Robotic-Joint-PID-Simulator/
├── CMakeLists.txt               # CMake build configuration
├── README.md                    # This file
├── main.cpp                     # Simulation entry point & main loop
├── RobotArm2DOF.cpp/.hpp        # Arm dynamics, kinematics, RK4 integration
├── PIDController.cpp/.hpp       # Discrete-time PID with anti-windup
├── CSVLogger.cpp/.hpp           # CSV file I/O for telemetry
└── robot_pid_sim_project/       # Relocated source for organized builds
    └── robot_pid_sim/
        ├── CMakeLists.txt
        ├── include/             # Header files
        └── src/                 # Source files
```

---

## System Requirements

- **C++ Standard**: C++17 or later
- **Compiler**: GCC, Clang, or MSVC (with C++17 support)
- **CMake**: Version 3.15 or later
- **Build System**: Unix Makefiles or Ninja (Windows: MSVC project generator)
- **Dependencies**: None (standard library only)
- **Operating System**: Linux, macOS, or Windows

---

## Building & Installation

### 1. Clone or Extract the Repository

```bash
cd 2-DOF-Robotic-Joint-PID-Simulator
```

### 2. Create a Build Directory

```bash
mkdir build && cd build
```

### 3. Configure with CMake

```bash
cmake .. -DCMAKE_BUILD_TYPE=Release
```

Options:
- `-DCMAKE_BUILD_TYPE=Release` — Optimized build for production
- `-DCMAKE_BUILD_TYPE=Debug` — Debug symbols and assertions

### 4. Compile

```bash
make -j4
```

Or on Windows with Visual Studio:
```bash
cmake --build . --config Release
```

### 5. Verify Build

Executable location:
- **Linux/macOS**: `build/robot_pid_sim`
- **Windows**: `build\Release\robot_pid_sim.exe`

---

## Running the Simulator

### Basic Execution

```bash
./robot_pid_sim
```

The simulator will:
1. Initialize the 2-DOF arm at the home position (0°, 0°)
2. Execute a multi-waypoint pick-and-place trajectory
3. Log all telemetry to `simulation_output.csv`
4. Display real-time console progress and statistics

**Expected output**:
```
[===== 25% ====================================] Elapsed: 5.12s, Est. Completion: 15.3s

Joint 1 Angle Error: 0.0234 rad | Joint 2 Angle Error: 0.0156 rad
End-Effector Position: (0.45, 0.32) m
...

Simulation Complete!
Total Duration: 12.0s
Data logged to: simulation_output.csv
```

### Output File

After execution, inspect `simulation_output.csv` containing columns:
```
Time (s) | Shoulder Position (rad) | Elbow Position (rad) | Shoulder Velocity (rad/s) | ...
         | Shoulder Effort (N·m)   | Elbow Effort (N·m)   | End-Effector X (m)        | ...
```

Use Python/MATLAB/Excel to plot joint angles vs. command trajectory, control effort over time, etc.

---

## Output & Results

### Expected Behavior

1. **Trajectory Tracking**: PID controllers drive both joints to follow the commanded waypoints with minimal overshoot (~5–15%)
2. **Control Effort**: Joint torques reflect dynamics (gravity, acceleration, damping)
3. **Convergence**: Steady-state error should be < 0.1 rad under nominal conditions
4. **Computation Time**: Typical full simulation (~12s) completes in < 2s wall-clock time

### Post-Processing

Example Python script to visualize results:
```python
import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv('simulation_output.csv')
fig, axes = plt.subplots(3, 1, figsize=(10, 8))

# Joint positions
axes[0].plot(df['Time'], df['Shoulder Position'], label='Actual', linewidth=2)
axes[0].plot(df['Time'], df['Shoulder Command'], label='Command', linestyle='--')
axes[0].set_ylabel('Shoulder Angle (rad)')
axes[0].legend()
axes[0].grid(True)

# Joint velocities
axes[1].plot(df['Time'], df['Shoulder Velocity'], linewidth=2)
axes[1].set_ylabel('Shoulder Velocity (rad/s)')
axes[1].grid(True)

# Control efforts
axes[2].plot(df['Time'], df['Shoulder Effort'], label='Joint 1', linewidth=2)
axes[2].plot(df['Time'], df['Elbow Effort'], label='Joint 2', linewidth=2)
axes[2].set_ylabel('Torque (N·m)')
axes[2].set_xlabel('Time (s)')
axes[2].legend()
axes[2].grid(True)

plt.tight_layout()
plt.savefig('arm_simulation.png', dpi=150)
plt.show()
```

---

## Technical Details

### Rigid-Body Dynamics Model

The 2-DOF arm obeys the standard inverse dynamics equation:

$$M(q) \ddot{q} + C(q, \dot{q}) \dot{q} + g(q) = \tau$$

Where:
- **M(q)** — 2×2 symmetric positive-definite inertia matrix
- **C(q, q̇)** — Coriolis/centripetal coupling matrix
- **g(q)** — Gravity compensation torque vector
- **τ** — Joint torques from PID controllers

### Gravity Compensation

For a vertical-plane 2-link arm with link centers of mass:

$$g_1(q) = (m_1 l_{c1} + m_2 l_1) g \cos(\theta_1) + m_2 l_{c2} g \cos(\theta_1 + \theta_2)$$
$$g_2(q) = m_2 l_{c2} g \cos(\theta_1 + \theta_2)$$

This ensures static stability and reduces the integral-gain burden in PID tuning.

### Inertia Matrix

Point-mass approximation (extended with link rotational inertias I₁, I₂):

$$M_{11} = (m_1 l_{c1}^2 + m_2(l_1^2 + l_{c2}^2 + 2 l_1 l_{c2} \cos(\theta_2))) + I_1 + I_2$$
$$M_{12} = M_{21} = m_2(l_{c2}^2 + l_1 l_{c2} \cos(\theta_2)) + I_2$$
$$M_{22} = m_2 l_{c2}^2 + I_2$$

### PID Control Strategy

**Discrete-time PID** (Tustin bilinear discretization):

$$u(k) = K_p e(k) + K_i \sum_{j=0}^{k} e(j) \Delta t + K_d \frac{e(k) - e(k-1)}{\Delta t}$$

With modifications:
- **Anti-windup**: Integral term frozen when output saturates
- **Derivative filter**: Low-pass filtered error rate (cutoff = N × ωc)
- **Saturation**: u ∈ [u_min, u_max] (typical: ±50 N·m)

### Numerical Integration

Joint accelerations are computed via inverse dynamics:

$$\ddot{q} = M(q)^{-1} \left[ \tau - C(q, \dot{q}) \dot{q} - g(q) \right]$$

State integration uses **4th-order Runge-Kutta** at Δt = 1 ms (1 kHz control rate) for numerical stability and accuracy.

---

## Configuration

### Adjusting Trajectory Waypoints

Edit the waypoints in `main.cpp` (lines ~80–95):

```cpp
std::vector<Waypoint> waypoints = {
    {{0.0, 0.0}, 2.0},      // Home: (shoulder=0°, elbow=0°), 2.0s
    {{45.0, 60.0}, 3.0},    // Reach: (shoulder=45°, elbow=60°), 3.0s
    {{45.0, 30.0}, 2.0},    // Grasp: (shoulder=45°, elbow=30°), 2.0s
    {{90.0, 45.0}, 3.0},    // Transfer: (shoulder=90°, elbow=45°), 3.0s
    {{0.0, 0.0}, 2.0},      // Home: (shoulder=0°, elbow=0°), 2.0s
};
```

### Tuning PID Gains

Edit the controller initialization in `main.cpp` (lines ~110–130):

```cpp
auto joint1_pid = std::make_unique<PIDController>(
    10.0,     // Kp (proportional gain) [N·m/rad]
    2.0,      // Ki (integral gain) [N·m/(rad·s)]
    1.5,      // Kd (derivative gain) [N·m·s/rad]
    dt,       // Timestep [s]
    -50.0,    // u_min torque limit [N·m]
    50.0,     // u_max torque limit [N·m]
    10.0      // Filter coefficient N (1–20 typical)
);
```

**Tuning Guide**:
- **Increase Kp** → Faster response, risk of instability if too high
- **Increase Ki** → Eliminate steady-state error, risk of oscillation
- **Increase Kd** → Damping and stability, sensitive to noise
- **Increase filter N** → Less noise attenuation, faster derivative

### Adjusting Arm Physical Parameters

Edit link parameters in `main.cpp` (lines ~40–60):

```cpp
robot_sim::LinkParams link1 = {
    2.0,      // mass [kg]
    0.5,      // length [m]
    0.25,     // lc (CoM distance) [m]
    0.08,     // inertia [kg·m²]
    "Shoulder"
};
```

---

## Author

**Dhiraj Jandu**  
Masters Year — Programming for Performance (PforP) Course  
June 2026

---

## License

This project is provided for educational purposes. Modifications and redistribution are permitted with attribution.

---

## Troubleshooting

### Build Fails with "CMake not found"
```bash
sudo apt-get install cmake  # Ubuntu/Debian
brew install cmake          # macOS
# Windows: Download from https://cmake.org/download/
```

### Executable Crashes on Launch
- Ensure C++17 support: `-std=c++17` in compiler flags
- Check CSV output directory is writable
- Verify trajectory durations sum to correct total time

### Simulation Diverges (Control Becomes Unstable)
- **Reduce Kp and Kd** to lower control bandwidth
- **Increase Ki gradually** for steady-state tracking
- **Increase filter N** to reduce derivative noise
- Verify link mass and inertia parameters are realistic

### CSV File Not Generated
- Check write permissions in working directory
- Ensure full simulation completes without crashes
- Look for error messages in console output

---

## References

- Craig, J. J. (2005). *Introduction to Robotics: Mechanics and Control* (3rd ed.)
- Spong, M. W., Hutchinson, S., & Vidyasagar, M. (2006). *Robot Modeling and Control*
- Franklin, G. F., Powell, J. D., & Workman, M. L. (1998). *Digital Control of Dynamic Systems* (3rd ed.)