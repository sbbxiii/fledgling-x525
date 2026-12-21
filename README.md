# Fledgling — X525 Quadcopter Simscape Digital Twin & 6-DOF Flight Pipeline

[![MATLAB](https://img.shields.io/badge/MATLAB-R2024b%20%2F%20R2025b-orange.svg)](https://www.mathworks.com/products/matlab.html)
[![Simscape Multibody](https://img.shields.io/badge/Simscape-Multibody-blue.svg)](https://www.mathworks.com/products/simscape-multibody.html)
[![License](https://img.shields.io/badge/License-Academic%20%2F%20Thesis-green.svg)]()
[![Status](https://img.shields.io/badge/Status-Complete%20%26%20Locked-brightgreen.svg)]()

A high-fidelity **6-DOF Multibody Digital Twin** built in **MATLAB & Simscape Multibody** for control systems research, academic thesis documentation, and dynamic trajectory validation. The current airframe is the **X525 V2 quadcopter**, and the pipeline can be swapped for other 3D CAD/URDF models.

### Demo Preview

![Fledgling X525 Simscape Cinematic Demo](results/X525_cinematic_preview.gif)

*(Full HD videos: [`results/X525_cinematic_simscape.mp4`](results/X525_cinematic_simscape.mp4) · [`results/X525_mission_simscape.mp4`](results/X525_mission_simscape.mp4))*

---

## 🚀 Key Features

* **Physics Engines (Triple-Engine Architecture)**:
  * **Simscape Multibody**: 3D multibody dynamic formulation with CAD solid bodies, rigid transforms, and revolute joints.
  * **Simulink**: 6-DOF nonlinear block-diagram dynamic representation.
  * **Pure MATLAB ODE**: Fast vector ODE (`ode45`) formulation for rapid iterative gain tuning and headless verification.
* **Control Architecture (Cascaded PID-to-PD)**:
  * **Outer Loop**: Position PID controller with gravity feedforward tracking $x(t)$, $y(t)$, and $z(t)$.
  * **Inner Loop**: Geometric attitude tracking on the Lie group $SO(3)$ with quaternion error dynamics (PD formulation eliminating integrator windup during high-rate transients).
  * **Actuation Loop**: PI motor speed regulation with quadratic thrust and aerodynamic drag allocation ($f = k_T \Omega^2$, $\tau = k_Q \Omega^2$).
* **Trajectory Profile**: Full 17-second smooth quintic polynomial mission:
  $$\text{Takeoff } (z=1\text{m}) \longrightarrow \text{Right } (+x=1\text{m}) \longrightarrow \text{Forward } (+y=1\text{m}) \longrightarrow \text{Yaw } (\psi=45^\circ) \longrightarrow \text{Return } (0,0,0) \longrightarrow \text{Landing}$$
* **Multi-Format Export Pipeline**:
  1. **300 DPI High-Resolution CAD Figures** (Isometric, Top-down, Rotor Macro, Avionics Hub, Landing Gear, Banked Flight).
  2. **9:16 Vertical Video Telemetry Dashboard** (Real-time tracking curves, live gauges, dynamic 3D camera tracking).
  3. **16:9 Full HD Cinematic Video** (Clean 1080p motion view with smooth target tracking).
  4. **Publication-Ready 4-Quadrant Plot** (Clean overhead legends with non-overlapping signal traces).

---

## 📁 Repository Structure

```
X525_Quadcopter_Simscape/
├── setupX525.m                     # Environment setup & path initialization
├── runX525Mission.m                # Master mission runner (Pics -> Vid -> Cinematic)
├── README.md                       # Root project documentation
│
├── params/
│   ├── x525Params.m                # Physical, aerodynamic, actuator & controller parameters
│   └── x525PhysicalParams.m        # Mass, inertia tensors, geometry dimensions
│
├── controller/
│   ├── positionControl.m           # Outer-loop PID with gravity compensation
│   ├── attitudeControlSO3.m        # Inner-loop geometric SO(3) PD attitude tracker
│   ├── controlAllocation.m         # Quadratic mixer matrix for quadrotor 'X' config
│   ├── rotorSpeedLoop.m            # PI motor rate controller
│   └── missionReference.m          # Quintic multi-segment trajectory generator
│
├── plant/
│   ├── quadRigidBody.m             # 6-DOF Euler-Newton equations of motion
│   ├── groundContact.m             # Compliant spring-damper ground contact model
│   ├── rotmToEulZYX.m              # Rotation matrix to Euler angles (ZYX sequence)
│   └── quatToRotm.m                # Quaternion to rotation matrix conversion
│
├── model/
│   ├── X525_Quadcopter_Simscape.slx  # Master Simscape Multibody 3D physics model
│   └── X525_Quadcopter_Simulink.slx  # Simulink block-diagram dynamic model
│
├── geometry/                       # High-resolution STL CAD assets
│   ├── plate_top.stl, plate_bottom.stl
│   ├── arm_front_right.stl, etc.
│   ├── motor_mount_*.stl
│   ├── rotor_*.stl
│   └── landing_gear_*.stl
│
├── run/
│   ├── simulateX525Simscape.m      # Simscape simulation runner & signal logger
│   ├── simulateX525Simulink.m      # Simulink simulation runner
│   ├── simulateX525Matlab.m        # Headless ODE simulation runner
│   ├── x525Metrics.m               # Dynamic performance evaluation & RMS errors
│   ├── x525VideoStyle.m            # Visual styling, palettes & typography
│   ├── makeX525Video.m             # 9:16 vertical telemetry video renderer
│   ├── makeX525CinematicVideo.m    # 16:9 cinematic video renderer
│   └── plotX525Results.m           # 4-quadrant publication plot generator
│
├── tools/
│   ├── renderX525ThesisFigures.m   # High-resolution 300 DPI multi-angle renderer
│   ├── x525_complete_project_guide.md # Comprehensive engineering handbook & log
│   ├── decimateStl.m               # Mesh optimization utility
│   └── step_to_stl.py              # CAD STEP-to-STL converter
│
└── results/                        # Generated simulation outputs
    ├── results_simscape.png        # 4-quadrant performance plot
    ├── mission_simscape.mat        # Full state trajectory logs
    ├── X525_mission_simscape.mp4   # 9:16 Telemetry video
    ├── X525_cinematic_simscape.mp4 # 16:9 Cinematic video
    └── thesis_figures/             # 6x 300 DPI high-res presentation figures
```

---

## ⚡ Quick Start

### 1. Initialize MATLAB Environment
In the MATLAB command prompt:
```matlab
cd /path/to/X525_Quadcopter_Simscape
setupX525;
```

### 2. Run Complete Mission & Full Render Pipeline
To run the full simulation and generate all outputs (**Thesis Figures $\to$ Dashboard Video $\to$ Cinematic Video $\to$ Quadrant Plots**):
```matlab
runX525Mission;
```

### 3. Generate High-Resolution Thesis Figures Only
```matlab
renderX525ThesisFigures();
```

### 4. Fast Headless Testing (Pure MATLAB ODE)
To run a fast numerical check without opening Simulink or rendering video:
```matlab
runX525Mission('engine', 'matlab', 'renderVideo', false, 'renderCinematic', false, 'renderPics', false);
```

---

## 📊 Performance Benchmark (Simscape Flight)

| Metric | Measured Value | Standard Limit | Status |
| :--- | :---: | :---: | :---: |
| **RMS Position Error (Flight)** | **$3.8\text{ cm}$** | $< 10.0\text{ cm}$ | ✅ Optimal |
| **Max Altitude Error (Hover)** | **$0.4\text{ cm}$** | $< 2.0\text{ cm}$ | ✅ Optimal |
| **Landing Offset from Start** | **$0.1\text{ cm}$** | $< 1.0\text{ cm}$ | ✅ Centered |
| **Max Roll Angle ($\phi$)** | **$11.79^\circ$** | $< 20.0^\circ$ | ✅ Stable |
| **Max Pitch Angle ($\theta$)** | **$11.79^\circ$** | $< 20.0^\circ$ | ✅ Stable |
| **Max Yaw Achieved ($\psi$)** | **$45.25^\circ$** | Setpoint: $45.0^\circ$ | ✅ Precise |
| **Hover Rotor Speed ($\Omega_0$)** | **$466\text{ rad/s}$** ($4446\text{ rpm}$) | Safe limit: $800\text{ rad/s}$ | ✅ Balanced |

---

## 📜 References & Engineering Documentation

* Full details on the equations of motion, aerodynamic derivation, Simscape Multibody joints, and parameter references are detailed in [`tools/x525_complete_project_guide.md`](tools/x525_complete_project_guide.md).
