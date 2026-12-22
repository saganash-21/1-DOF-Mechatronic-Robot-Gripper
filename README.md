# 1-DOF Mechatronic Robot Gripper

![Autodesk Inventor](https://img.shields.io/badge/CAD%2FCAE-Autodesk%20Inventor-E51937?style=flat-square&logo=autodesk&logoColor=white)
![MATLAB](https://img.shields.io/badge/Kinematics-MATLAB-0076A8?style=flat-square)
![Mechanism](https://img.shields.io/badge/Architecture-8--Link%201--DOF-2EA44F?style=flat-square)
![Validation](https://img.shields.io/badge/Validation-3D%20Dynamic%20Simulation-555555?style=flat-square)

Parametric 8-link, 1-DOF dual-finger robot gripper modeled with stepped Z-planes in **Autodesk Inventor**, synthesized analytically in **MATLAB**, and validated under load via **3D Multi-Body Dynamic Simulation**.

![Gripper Isometric Render](docs/Gripper_isometric.jpeg)

---

## 1. Problem Statement & Design Objectives

Multi-finger robotic end-effectors often rely on multiple actuators or complex gear trains to synchronize jaw motion, increasing distal mass, cost, and mechanical complexity. This project solves that trade-off using a purely mechanical **single-actuator (`1-DOF`) linkage** engineered to meet four core targets:

* **Synchronized Dual-Jaw Closure:** Drive two opposing fingers symmetrically from a single rotary input shaft without gears or belts.
* **Collision-Free Planar Motion:** Eliminate crossing-link interference across the full operating sweep using an offset stepped Z-plane architecture.
* **Guaranteed Force Transmission:** Maintain favorable transmission angles throughout closure to avoid toggle lockup under load.
* **Validated Structural & Actuator Margins:** Size the drive motor and pivot hardware against a sustained **10 N** clamping force per fingertip (**20 N** total grip load) prior to fabrication.

---

## 2. Mechanism Architecture & Parametric CAD (`Autodesk Inventor`)

### Kinematic Topology (Grübler & Grashof Synthesis)
The mechanism couples a **Grashof crank-rocker four-bar drive** ($O_1\text{–}A\text{–}B\text{–}O_2$) with a **symmetric dual slider-crank output stage** ($O_2\text{–}C_1\text{–}S$ and $O_3\text{–}C_2\text{–}S$):

* **Links ($N = 8$):** Ground chassis plate (`Link 1`), input crank (`Link 2`), coupler (`Link 3`), upper jaw bell-crank (`Link 4`), upper connecting rod (`Link 5`), central linear slider (`Link 6`), lower connecting rod (`Link 7`), and lower jaw bell-crank (`Link 8`).
* **Joints ($J_1 = 10$):** 9 revolute pin joints and 1 prismatic linear guide slot, yielding exact single-degree-of-freedom mobility:
  $$M = 3(N - 1) - 2J_1 = 3(8 - 1) - 2(10) = 1\text{ DOF}$$

### Stepped Z-Plane Multi-Body Design
Because crossing links in a planar mechanism collide if extruded on a single plane, the assembly is distributed across **four stepped Z-planes** (`5 mm` link thickness) driven associatively by a **15-parameter master skeleton** (`Gripper.ipt` $\rightarrow$ `Gripper_asss2.iam`):

| Z-Layer | Offset Plane | Components | Functional Role |
| :--- | :--- | :--- | :--- |
| **Layer 0** | `0 mm` | Ground Chassis Baseplate (`Link 1`) | Structural frame, fixed pivots ($O_1, O_2, O_3$), and linear guide slot |
| **Layer 1** | `5 mm` | Upper & Lower Jaws (`Links 4, 8`) + Slider (`Link 6`) | Coplanar clamping jaws and guided linear carriage |
| **Layer 2** | `10 mm` | Input Crank (`Link 2`) + Connecting Rod 1 (`Link 5`) | Primary actuator input and upper slider-to-jaw transmission |
| **Layer 3** | `15 mm` | Coupler (`Link 3`) + Connecting Rod 2 (`Link 7`) | Clears Layer 1 and Layer 2 links without interference |

All link perimeters feature **0.5 mm chamfers** for edge stress relief, ease of assembly, and clear visual separation between Z-layers.

---

## 3. Kinematic Synthesis (`MATLAB`)

An analytical vector-loop kinematic solver was implemented in **MATLAB** to sweep the input crank across its rated $45^\circ$ working stroke ($\theta_2 = 15^\circ \rightarrow 60^\circ$) and evaluate motion transfer:

* **Jaw Closing Sweep:** **47.0 mm** total fingertip travel across the rated stroke (reaching a **38.16 mm** minimum gap at $45^\circ$ crank rotation).
* **Transmission Angle Band:** Remains between **48° and 53°** throughout the working range—well inside the $40^\circ\text{–}140^\circ$ optimal window for smooth force transfer without binding.
* **Linear Slider Travel:** Tracks monotonically from **31.2 mm** (open pose) to **36.7 mm** at rated closure, extending to **39.9 mm** at the four-bar geometric toggle limit ($92^\circ$ crank rotation).

---

## 4. 3D Dynamic Simulation & Structural Validation (`Inventor CAE`)

To verify actuator sizing and joint loads under real operating conditions, two multi-body **Dynamic Simulations** were executed in `Gripper_asss2.iam` with opposing **10 N** clamping forces applied normal to both fingertip grip faces:

### Simulation 1: Full $360^\circ$ Crank Revolution (`8.0 s` at `45°/s`)
Validates continuous kinematic operation across a full rotation without lockup and maps the complete actuator torque envelope (`U_imposed[1]` at ground pivot $O_1$):
* **Active Closing Peak:** **0.640 N·m (`640 N·mm`)** at stroke initiation, where mechanical advantage is lowest.
* **Toggle Crossover:** Torque decreases smoothly as mechanical advantage rises, crossing `0 N·mm` at the $92^\circ$ toggle limit (`t = 2.05 s`) and reversing to `+730 N·mm` during the return half-cycle.

![Full Stroke Driving Torque](simulation/full_stroke_torque.png)

### Simulation 2: Rated Open → Close → Open Grasp Cycle (`2.0 s`)
Isolates the working grasp cycle to track linear slider displacement (`P[1]` at `Prismatic:1`) and central slider pin reaction force (`Force` at `Cylindrical:10`):
* **Slider Position (`P[1]`):** Advances smoothly from **31.2 mm** (open) to **39.9 mm** (closed) and returns cleanly to **31.2 mm**.
* **Central Pin Reaction Load (`Force`):** Peaks at **87.1 N** at stroke initiation (closely matching the **77.2 N** analytical kinetostatic prediction) and drops to **24.8 N** at full closure.

![Rated Grasp Slider and Pin Force](simulation/rated_slider_force.png)

### Summary of Verified Engineering Metrics

| Metric | Analytical / MATLAB | Inventor 3D CAE | Design Specification & Margin |
| :--- | :--- | :--- | :--- |
| **Mechanism Mobility** | `1 DOF` ($N=8, J_1=10$) | `1 DOF` (Verified) | Deterministic single-actuator drive |
| **Rated Jaw Sweep** | `47.0 mm` | `47.0 mm` | Symmetric dual-jaw closure |
| **Transmission Angle** | `48° – 53°` | Smooth cycle | Optimal $>40^\circ$ force transfer |
| **Slider Stroke (`P[1]`)** | `31.4 – 39.9 mm` | `31.2 – 39.9 mm` | Fully contained within chassis slot |
| **Peak Driving Torque (`U_imposed[1]`)** | `0.756 N·m` (frictionless) | **`0.640 N·m`** (`640 N·mm`) | **`2.34×` margin** with `1.5 N·m` (`20 kg·cm`) servo |
| **Central Pin Load (`Force` at $S$)** | `77.2 N` | **`87.1 N`** | Closely aligned kinetostatic agreement |
| **M4 Steel Pin Shear Stress** | `6.14 MPa` | **`6.94 MPa`** | **`17.3×` safety factor** ($\tau_{\text{allow}} = 120\text{ MPa}$) |

---

## 5. Repository Structure & Usage

```text
1-DOF-Mechatronic-Robot-Gripper/
├── cad/
│   ├── Gripper.ipt                 # 15-parameter master kinematic skeleton
│   ├── Gripper_asss2.iam           # Multi-body stepped Z-plane Inventor assembly
│   └── Gripper_asss2.stp           # Neutral STEP export for universal 3D viewing
├── matlab/
│   └── gripper_kinematics.m        # Vector-loop position & transmission-angle script
├── simulation/
│   ├── full_stroke_cycle.mp4       # 360° crank rotation & U_imposed[1] torque plot
│   ├── rated_grasp_cycle.mp4       # Open-Close-Open grasp & P[1] / Force plots
│   ├── full_stroke_torque.png      # Output Grapher plot: U_imposed[1] (N·mm)
│   └── rated_slider_force.png      # Output Grapher plot: P[1] (mm) & Force (N)
├── docs/
│   └── gripper_isometric.png       # Shaded isometric render of stepped Z-planes
└── README.md
