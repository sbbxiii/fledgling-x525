# X525 Quadcopter Simscape Digital Twin: Complete Project Guide & Engineering Manual

> [!NOTE]
> This guide is a complete architectural manual and recipe book for the **X525 Quadcopter Digital Twin** project located at [`/Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape). It explains the purpose of every file, how data flows through the system, and provides exact recipes for common customizations (tuning, flight paths, physical parameters, video dashboard, and reporting).

---

## 1. System Architecture & Workflow

The digital twin models the full physical dynamics of an **X525 quadcopter airframe** executing a multi-phase mission: **Takeoff $\rightarrow$ Hover $\rightarrow$ Right Maneuver $\rightarrow$ Left Maneuver $\rightarrow$ Return to Center $\rightarrow$ Soft Landing**.

```mermaid
flowchart TD
    subgraph Guidance ["1. Guidance & Trajectory"]
        WP["params/x525Params.m<br/>(P.mission.phases)"] --> Traj["controller/missionReference.m<br/>Minimum-Jerk Reference<br/>(p_ref, v_ref, a_ref, psi_ref)"]
    end

    subgraph FCS ["2. Flight Control System"]
        Traj --> PosPID["controller/positionControl.m<br/>Cascaded Position PID<br/>Total Thrust F_d & Att. R_d"]
        PosPID --> AttSO3["controller/attitudeControlSO3.m<br/>Geometric SO(3) Attitude Loop<br/>Torque Vector M = [Mx, My, Mz]"]
        AttSO3 --> Mixer["controller/controlAllocation.m<br/>Quadcopter Mixer Matrix<br/>Desired Rotor Speeds Omega_d"]
        Mixer --> MotorLag["controller/rotorSpeedLoop.m<br/>1st-order Motor/ESC Lag<br/>Actual Rotor Speeds Omega"]
    end

    subgraph Plant ["3. Physics Engine (Choice of 3)"]
        MotorLag --> Simscape["model/X525_Quadcopter_Simscape.slx<br/>Simscape Multibody 3D Twin<br/>(CAD Solids, Bushing Joint, Contact)"]
        MotorLag -.-> Simulink["model/X525_Quadcopter_Simulink.slx<br/>Simulink Newton-Euler Equations"]
        MotorLag -.-> RK4["run/simulateX525Matlab.m<br/>Pure MATLAB ODE / RK4 Solver"]
    end

    subgraph Outputs ["4. Analysis & Deliverables"]
        Simscape --> Log["results/mission_simscape.mat"]
        Log --> Plot["run/plotX525Results.m<br/>results/results_simscape.png"]
        Log --> Vid["run/makeX525Video.m<br/>results/X525_mission_simscape.mp4"]
        Log --> Report["analysis/generateX525Report.m<br/>analysis/X525_Dynamic_Analysis_Report.pdf"]
    end
```

---

## 2. File-by-File Directory Guide

### Root Level
| File | Role & Functionality |
| :--- | :--- |
| [`runX525Mission.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/runX525Mission.m) | **Master Entry Point.** Runs the entire pipeline with one command: loads parameters, auto-selects engine (`simscape`, `simulink`, or `matlab`), runs simulation, evaluates performance metrics, exports telemetry plot, and renders video. |
| [`setupX525.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/setupX525.m) | **Environment Configuration.** Adds all project subdirectories (`params`, `controller`, `plant`, `model`, `run`, `analysis`, `geometry`) to MATLAB's search path dynamically using `mfilename('fullpath')`. |

---

### `params/` — Parameters & Physical Constants
The single source of truth for the entire project.

| File | Role & Functionality |
| :--- | :--- |
| [`params/x525Params.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/params/x525Params.m) | **Master Configuration Struct (`P`).** Defines physical mass ($1.150\text{ kg}$), arm length ($0.265\text{ m}$), inertia tensor $J$, motor limits, aerodynamic constants ($k_T, k_M$), ground contact stiffness/damping, controller PID gains, mission waypoints, and CAD colors. |
| [`params/loadX525Params.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/params/loadX525Params.m) | **Simulink Pre-load Hook.** Executed automatically by the `.slx` model's `InitFcn` callback. Instantiates `P`, numeric struct `Pc`, sample time `Ts`, and initial state `x0` in the MATLAB base workspace. |
| [`params/x525NumericParams.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/params/x525NumericParams.m) | **Code Generation Filter.** Strips strings, cell arrays, and sub-structs from `P` to produce a pure numeric struct `Pc` compatible with Simulink MATLAB Function blocks and C/C++ code generation. |

---

### `controller/` — Flight Avionics & Control Algorithms
Modular MATLAB functions that execute both inside Simulink MATLAB Function blocks and pure MATLAB ODE simulations.

| File | Role & Functionality |
| :--- | :--- |
| [`controller/missionReference.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/controller/missionReference.m) | **Trajectory Generator.** Computes smooth, continuous 5th-order minimum-jerk reference trajectories ($\mathbf{p}_{\text{ref}}, \mathbf{v}_{\text{ref}}, \mathbf{a}_{\text{ref}}, \psi_{\text{ref}}$) for each flight phase based on simulation clock $t$. |
| [`controller/positionControl.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/controller/positionControl.m) | **Outer-Loop Position PID.** Uses tracking error $\mathbf{e}_p = \mathbf{p} - \mathbf{p}_{\text{ref}}$ and $\mathbf{e}_v = \mathbf{v} - \mathbf{v}_{\text{ref}}$ to compute target acceleration, total required thrust $F_d$, and desired attitude matrix $R_d \in SO(3)$. |
| [`controller/attitudeControlSO3.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/controller/attitudeControlSO3.m) | **Inner-Loop Attitude Controller.** Computes geometric error on the Lie group $SO(3)$: $\mathbf{e}_R = \frac{1}{2} (R_d^T R - R^T R_d)^\vee$ and angular rate error $\mathbf{e}_\omega = \omega - R^T R_d \omega_d$, outputting body torque commands $\mathbf{M} = [M_x, M_y, M_z]^T$. |
| [`controller/controlAllocation.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/controller/controlAllocation.m) | **Control Allocator / Mixer.** Inverts the $4 \times 4$ airframe geometry matrix to map $[F_d, M_x, M_y, M_z]^T$ to individual rotor thrusts $f_1 \dots f_4$ and rotor speeds $\Omega_{d,1} \dots \Omega_{d,4}$. |
| [`controller/rotorSpeedLoop.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/controller/rotorSpeedLoop.m) | **Motor & ESC Actuator Dynamics.** Simulates 1st-order brushless motor response ($\tau_m \approx 0.03\text{ s}$), acceleration slew-rate limiting, and hard physical speed saturation $[\Omega_{\text{min}}, \Omega_{\text{max}}]$. |

---

### `model/` — Simulink & Simscape Multibody Models
| File | Role & Functionality |
| :--- | :--- |
| [`model/X525_Quadcopter_Simscape.slx`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/model/X525_Quadcopter_Simscape.slx) | **Simscape Multibody Model.** The primary digital twin. Connects 3D CAD STL solids (arms, carbon plates, cobalt legs, orange propellers) via Bushing/6-DOF joints, models physical ground contact forces, and feeds 3D Mechanics Explorer. |
| [`model/X525_Quadcopter_Simulink.slx`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/model/X525_Quadcopter_Simulink.slx) | **Simulink Model.** Standard block diagram implementing Newton–Euler 6-DOF equations of motion. Useful when Simscape Multibody license is not available. |
| [`model/buildX525Simscape.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/model/buildX525Simscape.m) | **Programmatic Simscape Builder.** MATLAB script that creates `X525_Quadcopter_Simscape.slx` entirely from scratch using the Simulink API. Allows rebuilding the diagram cleanly if block configurations become corrupted. |
| [`model/buildX525Simulink.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/model/buildX525Simulink.m) | **Programmatic Simulink Builder.** Rebuilds `X525_Quadcopter_Simulink.slx` from code. |
| [`model/x525AddController.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/model/x525AddController.m) | Helper that wires the controller subsystems into the models. |
| [`model/x525AddLogging.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/model/x525AddLogging.m) | Helper that sets up signal logging (`out.t`, `out.p`, `out.v`, `out.eul`, `out.Omega`). |
| [`model/x525AddMatlabFunction.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/model/x525AddMatlabFunction.m) | Injects MATLAB Function blocks into Simulink models with correct I/O ports. |
| [`model/x525SimscapeDiagnostics.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/model/x525SimscapeDiagnostics.m) | Diagnostic utility to inspect Simscape block parameters and connection topology. |

---

### `plant/` — Mathematical Rigid-Body Dynamics
| File | Role & Functionality |
| :--- | :--- |
| [`plant/quadRigidBody.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/plant/quadRigidBody.m) | **Nonlinear 6-DOF Equations of Motion.** Computes state derivatives: position $\dot{\mathbf{p}} = \mathbf{v}$, linear momentum $m\dot{\mathbf{v}} = R\mathbf{e}_3 F - mg\mathbf{e}_3 + \mathbf{f}_c$, quaternion kinematics $\dot{q}$, and angular momentum $J\dot{\omega} = \mathbf{M} - \omega \times J\omega$. |
| [`plant/groundContact.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/plant/groundContact.m) | **Hunt–Crossley Ground Model.** Evaluates contact penetration of the 4 landing feet against the floor plane ($z = 0$) with spring-damper reaction forces and friction, preventing ground clipping. |
| [`plant/quatToRotm.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/plant/quatToRotm.m) | Fast, vectorised quaternion-to-rotation matrix converter. |
| [`plant/rotmToEulZYX.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/plant/rotmToEulZYX.m) | Extracts Euler angles (Roll $\phi$, Pitch $\theta$, Yaw $\psi$) in ZYX sequence. |

---

### `run/` — Execution, Telemetry & Rendering
| File | Role & Functionality |
| :--- | :--- |
| [`run/x525VideoStyle.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/run/x525VideoStyle.m) | **Video Dashboard Configuration.** Master style file for the video dashboard: toggles individual panels on/off (`equations`, `systemModel`, `plot`, `telemetry`, `title`), specifies colors, camera position, and FPS. |
| [`run/makeX525Video.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/run/makeX525Video.m) | **Video Dashboard Engine.** Replays logged simulation state, transforms 3D STL meshes, updates telemetry values and tracking plots, and renders frames to an MP4 video. |
| [`run/makeX525CinematicVideo.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/run/makeX525CinematicVideo.m) | **Cinematic 16:9 Video Engine.** Renders a clean widescreen 16:9 Full HD ($1920 \times 1080$) video showing 100% 3D simulation with title header only (zero clutter, no equations, plots, or telemetry). |
| [`run/plotX525Results.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/run/plotX525Results.m) | **Engineering Results Figure.** Generates the 6-panel summary plot: Altitude tracking ($z$), Lateral tracking ($x$), Attitude Euler angles ($\phi,\theta,\psi$), Signed Rotor Speeds ($\Omega_i$), Thrust/Torques ($F, M_i$), and Tracking Errors. |
| [`run/simulateX525Matlab.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/run/simulateX525Matlab.m) | **Standalone RK4 Solver.** Runs the simulation directly in pure MATLAB without opening Simulink or Simscape. Runs in $<1\text{ second}$. |
| [`run/x525Metrics.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/run/x525Metrics.m) | **KPI Calculation.** Calculates flight metrics: RMS position error, hover altitude error, landing accuracy, max roll/pitch/yaw, and hover RPM. |
| [`run/x525CollectLogs.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/run/x525CollectLogs.m) | Standardizes simulation logs into a uniform structure `out`. |
| [`run/x525LoadMeshes.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/run/x525LoadMeshes.m) | Loads the 12 STL files from `geometry/`, applies decimation via `reducepatch`, and assigns FreeCAD colors for rendering. |

---

### `geometry/` — CAD Assets
| File | Role & Functionality |
| :--- | :--- |
| `x525_arms.stl`, `x525_plates.stl`, `x525_legs.stl`, `x525_hardware.stl` | STL mesh representations of the airframe chassis components. |
| `rotor_FL_blade.stl`, `rotor_FL_hub.stl` (and FR, RL, RR) | High-resolution STL propeller and motor adapter meshes. |
| `rotor_hubs.csv` | Exact 3D Cartesian coordinates of the 4 motor mounts relative to the airframe CoG. |
| `X525_Quadcopter_Frame.step` | Complete master 3D STEP CAD assembly exported from FreeCAD. |

---

### `analysis/` — Reporting
| File | Role & Functionality |
| :--- | :--- |
| [`analysis/generateX525Report.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/analysis/generateX525Report.m) | Generates the formal engineering PDF report: mass properties, linear state-space $A, B$ matrices, closed-loop poles, Monte Carlo parameter robustness study, and validation comparisons. |
| [`analysis/Report.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/analysis/Report.m) | MATLAB object-oriented PDF document formatting utility. |

---

## 3. Practical Customization Recipes

### Recipe 1: How to Change the Flight Mission Waypoints
**File:** [`params/x525Params.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/params/x525Params.m#L106-L125)  
Scroll to `P.mission.phases`:
```matlab
P.mission.phases = {
    'SPIN-UP',    0.0,  1.0, 'idle'   % Motors idle spin-up
    'TAKEOFF',    1.0,  3.0, 'vert'   % Climb to z = 1.0 m
    'HOVER',      3.0,  4.0, 'idle'   % Hold position
    'RIGHT',      4.0,  6.0, 'lat'    % Move to x = +1.0 m
    'HOVER',      6.0,  7.0, 'idle'   % Hold position
    'LEFT',       7.0,  9.0, 'lat'    % Move to x = -1.0 m
    'HOVER',      9.0, 10.0, 'idle'   % Hold position
    'CENTER',    10.0, 11.5, 'lat'    % Return to x = 0.0 m
    'LANDING',   11.5, 14.2, 'vert'   % Descend and touch down
    'MOTORS OFF', 14.2, 15.0, 'idle'  % Disarm
};
```
- To change hold altitude: edit `P.mission.zHover = 1.5;` (e.g. for $1.5\text{ m}$).
- To change lateral distance: edit `P.mission.xLateral = 1.5;` (e.g. for $\pm 1.5\text{ m}$).

---

### Recipe 2: How to Tune Controller Gains
**File:** [`params/x525Params.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/params/x525Params.m#L70-L95)  
- **Altitude Hold ($z$ axis):**
  ```matlab
  P.control.kp_z = 25;    % Proportional gain: increase for faster climb, decrease if oscillating
  P.control.kd_z = 10;    % Derivative gain: increase for stronger damping
  P.control.ki_z = 5.0;   % Integral gain: eliminates steady-state altitude droop
  ```
- **Horizontal Position ($x, y$ axes):**
  ```matlab
  P.control.kp_xy = 3.5;  % Increase for crisper lateral tracking
  P.control.kd_xy = 3.0;  % Increase to prevent overshoot during stops
  ```
- **Attitude / Tilt ($SO(3)$ loop):**
  ```matlab
  P.control.kR = [1.8, 1.8, 1.2];   % Attitude stiffness (roll, pitch, yaw)
  P.control.kOmega = [0.18, 0.18, 0.12]; % Angular rate damping
  ```

---

### Recipe 3: How to Toggle Panels in the Video Dashboard
**File:** [`run/x525VideoStyle.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/run/x525VideoStyle.m#L17-L22)  
Any panel set to `false` is omitted, and the 3D flight viewport dynamically expands to occupy the freed space:
```matlab
S.panels.systemModel = true;   % Drone schematic + physical parameter list
S.panels.equations   = false;  % Newton-Euler equations box (set true/false)
S.panels.title       = true;   % Title + subtitle header
S.panels.telemetry   = true;   % Live time, phase pill, x, z, tilt, rotor speed
S.panels.plot        = true;   % Live position tracking plot with phase bands
```

---

### Recipe 4: How to Change Airframe & Ground Colors
**File:** [`params/x525Params.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/params/x525Params.m#L131-L140)  
Colors are specified as normalized $[R, G, B]$ triplets ($0.0 \dots 1.0$):
```matlab
P.colors.arms     = [0.851 0.651 0.122];  % Anodized Gold/Yellow
P.colors.plates   = [0.161 0.161 0.180];  % Dark Carbon
P.colors.legs     = [0.122 0.349 0.820];  % Cobalt Blue
P.colors.hardware = [0.800 0.800 0.830];  % Silver Steel
P.colors.blades   = [1.000 0.420 0.051];  % Orange Propellers
P.colors.ground   = [0.12 0.32 0.14];     % Deep Earthy Dark Green
```
*Note: After changing physical solid colors, rebuild the Simscape model using `buildX525Simscape` so the Mechanics Explorer updates.*

---

### Recipe 5: Dual Video Output (Vertical Dashboard vs 16:9 Cinematic Full HD)
The project provides two distinct video generators designed for different purposes:

| Feature | 1. Vertical Dashboard (`makeX525Video`) | 2. Cinematic Simulation (`makeX525CinematicVideo`) |
| :--- | :--- | :--- |
| **Aspect Ratio** | **9:16 Portrait** ($720 \times 1280$) | **16:9 Widescreen** ($1920 \times 1080$ Full HD) |
| **Output File** | `results/X525_mission_simscape.mp4` | `results/X525_cinematic_simscape.mp4` |
| **Content** | Multi-panel telemetry dashboard | 100% full-viewport 3D simulation |
| **On-Screen Elements**| Title, Drone Schematic, Parameters, Live Telemetry, Tracking Plot, Equations (optional) | **Title & subtitle banner only** (zero clutter, no equations, no graphs, no telemetry) |
| **Panel Toggling** | **Yes** via [`run/x525VideoStyle.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/run/x525VideoStyle.m) (`S.panels.equations = false`) | Minimalist by design (always clean full-screen 3D) |
| **Rendering Engine** | Software offscreen print (preserves pixel DPI) | Fast direct 3D animation |

#### How to Control Which Videos are Rendered:
Running `runX525Mission` generates **both** videos automatically. You can toggle either off:
```matlab
runX525Mission;                     % Generates BOTH dashboard and cinematic 16:9 videos
runX525Mission('video', false);      % Skip the vertical dashboard, render ONLY 16:9 cinematic
runX525Mission('cinematic', false);  % Skip the 16:9 cinematic, render ONLY vertical dashboard
```

#### Re-rendering Videos Without Re-simulating:
Since simulation data is permanently saved in `results/mission_simscape.mat`, you can re-render either video at any time in seconds without running the physical model:
```matlab
load('results/mission_simscape.mat', 'out');
P = x525Params();

% Render 16:9 Full HD Cinematic Video:
makeX525CinematicVideo(out, P, 'results/X525_cinematic_simscape.mp4');

% Render 9:16 Vertical Dashboard (with equations OFF):
S = x525VideoStyle();
S.panels.equations = false; % Toggle off equations
makeX525Video(out, P, 'results/X525_mission_simscape.mp4', S);
```

---

### Recipe 6: Quick MATLAB Command Reference
Run these directly in the MATLAB Command Window:

```matlab
% 1. Run standard mission (simulate + metrics + plot + both videos):
runX525Mission;

% 2. Fast simulation only (no video rendering):
runX525Mission('video', false, 'cinematic', false);

% 3. Force rebuild of the Simscape Multibody model from scratch:
runX525Mission('rebuild', true);

% 4. Run pure MATLAB simulation (instant, no Simulink needed):
out = simulateX525Matlab(x525Params());
plotX525Results(out);

% 5. Generate engineering analysis PDF report:
generateX525Report;
```

---

## 7. Project History & Milestones Log

### Milestone: Baseline Stable Flight & Dual Video Architecture (2026-10-29)
* **Status**: Fully verified, benchmarked, and stable.
* **Flight Performance Metrics**:
  * RMS position tracking error: **3.8 cm**
  * Max altitude error (hover): **0.4 cm**
  * Landing offset from start: **0.1 cm**
  * Lateral roll: **0.00°** | Max tilt: **11.8°** | Max yaw deviation: **0.00°**
  * Hover rotor speed: **466 rad/s (4,446 RPM)**
* **Key Features & Architecture State**:
  * **Dual Video Pipeline**: Master runner `runX525Mission.m` orchestrates both the vertical 9:16 dashboard (`makeX525Video.m`) and 16:9 cinematic video (`makeX525CinematicVideo.m`).
  * **Clean Dashboard Style**: Equations panel toggled OFF by default (`S.panels.equations = false`) in `x525VideoStyle.m`.
  * **Resource Safety & Crash Prevention**: Robust `onCleanup` figure garbage collection and video overwriting protections installed across video generators to prevent memory pressure.
  * **Local Snapshot**: Archived in local version control as base commit `3927a90` (`master`).

### Milestone: Full 3D Flight & Yaw Telemetry Implementation (2026-10-29)
* **Status**: Implemented & ready for simulation.
* **New Maneuver Profile**:
  * **Takeoff**: Smooth quintic ascent to $z = 1.0\text{ m}$.
  * **Lateral Right**: Translation along $+x$ ($x = 1.0\text{ m}$).
  * **Longitudinal Forward**: Translation along $+y$ ($y = 1.0\text{ m}$).
  * **Active Heading Yaw**: $45^\circ$ heading turn under geometric $SO(3)$ attitude control.
  * **Coordinated Return**: Simultaneous 3D translation & heading reset to origin ($x=0, y=0, \psi=0^\circ$).
  * **Touchdown**: Soft descent to ground.
* **Telemetry & Visualization Updates**:
  * **Telemetry Bar**: Re-engineered 6-column layout displaying live $x$ (blue), $y$ (green), $z$ (red), and $\psi$ heading (purple).
  * **Real-Time Plot**: Added live green $y(t)$ curve, target reference, and moving marker dot.
  * **Dynamic Camera**: Enabled smooth 3D camera tracking (`S.camera.follow = true`) across both dashboard and 16:9 cinematic videos.
  * **Plotting & Analytics**: Attitude graph now includes dashed reference tracking for yaw angle; phase shading colorizes forward and yaw stages.

### Milestone: High-Resolution Thesis CAD Figures & Unified Render Pipeline (2026-10-29)
* **Status**: Implemented, verified & benchmarked.
* **New Tool**: [`tools/renderX525ThesisFigures.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/tools/renderX525ThesisFigures.m)
* **Generated Renders (300 DPI in `results/thesis_figures/`)**:
  1. `01_hero_isometric_300dpi.png`: 3/4 perspective with 4-point studio lighting.
  2. `02_top_down_plan_view.png`: Orthographic top-down symmetry view.
  3. `03_propulsion_rotor_macro.png`: Zoomed macro close-up on Rotor 1 motor mount and hub.
  4. `04_avionics_hub_macro.png`: Macro close-up on center sandwich plates and standoffs.
  5. `05_side_elevation_landing.png`: Side elevation profile showing landing gear ground clearance.
  6. `06_inflight_banking_maneuver.png`: Perspective shot of the drone actively banked in flight.
* **Pipeline Execution Order**: `runX525Mission` now executes strictly:
  $$\text{1. Pics (Thesis Figures)} \longrightarrow \text{2. Video (Dashboard MP4)} \longrightarrow \text{3. Cinematic Video (16:9 MP4)}$$

### Milestone: Publication-Ready Quadrant Plot Optimization & Legend Overhaul (2026-10-30)
* **Status**: Complete, validated, and locked in.
* **Component**: [`run/plotX525Results.m`](file:///Users/osakwe/Documents/GeminiCLI/X525_Quadcopter_Simscape/run/plotX525Results.m)
* **Visual Optimizations**:
  * **Zero Curve Occlusion**: Relocated all four quadrant legends from interior plot boxes (`southwest`/`south`) to exterior top positions using `'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off'`.
  * **Dynamic Headroom & Symmetrical Scaling**: Expanded and centered the positive and negative axis limits across all four quadrants so that peaks never clip or crowd the plot borders:
    * **Position Tracking**: Scaled to $[-0.25,\, 1.45]\text{ m}$ (comfortably accommodates $z=1.0\text{ m}$, $x,y=1.0\text{ m}$, and negative overshoot margins).
    * **Attitude**: Scaled to $[-25^\circ,\, 65^\circ]$ (clean headroom for $\psi=45^\circ$ yaw and $\pm 12^\circ$ pitch/roll banks).
    * **Rotor Speeds**: Symmetrically scaled to $[-650,\, 650]\text{ rad/s}$ with $\pm\text{hover}$ and zero baselines clearly demarcated.
    * **Motor Torques**: Symmetrically scaled to $[-240,\, 240]\text{ mN}\cdot\text{m}$.
  * **Enhanced Presentation Canvas**: Scaled canvas to $1180 \times 880$ px with bold typography and clean phase background shading.


