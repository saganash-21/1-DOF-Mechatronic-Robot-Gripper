# 1-DOF Mechatronic Robot Gripper

![Autodesk Inventor](https://img.shields.io/badge/CAD%2FCAE-Autodesk%20Inventor-E51937?style=flat-square&logo=autodesk&logoColor=white)
![MATLAB](https://img.shields.io/badge/Kinematics-MATLAB-0076A8?style=flat-square)
![Mechanism](https://img.shields.io/badge/Architecture-8--Link%201--DOF-2EA44F?style=flat-square)
![Validation](https://img.shields.io/badge/Validation-3D%20Dynamic%20Simulation-555555?style=flat-square)

Parametric 8-link, 1-DOF dual-finger robot gripper modeled with stepped Z-planes in **Autodesk Inventor**, synthesized analytically in **MATLAB**, and validated under load via **3D Multi-Body Dynamic Simulation**.

<p align="center">
  <img src="docs/Isometric_view.png" alt="Isometric View of Stepped Z-Plane Robot Gripper" width="85%">
</p>

---

## Key Engineering Results

| Metric | Analytical / MATLAB | Inventor 3D CAE | Design Specification & Margin |
| :--- | :--- | :--- | :--- |
| **Mechanism Mobility** | `1 DOF` ($N = 8, J_1 = 10$) | `1 DOF` (Verified) | Deterministic single-actuator drive |
| **Rated Jaw Sweep** | `47.0 mm` | `47.0 mm` | Symmetric dual-finger closure |
| **Transmission Angle** | `48° – 53°` | Smooth cycle | Optimal $>40^\circ$ force transfer |
| **Slider Travel (`P[1]`)** | `31.4 – 39.9 mm` | `31.2 – 39.9 mm` | Fully contained within chassis slot |
| **Peak Driving Torque (`U_imposed[1]`)** | `0.756 N·m` (frictionless) | **`0.640 N·m`** (`640 N·mm`) | **`2.34×` margin** on `1.5 N·m` (`20 kg·cm`) servo |
| **Central Pin Load (`Force` at $S$)** | `77.2 N` | **`87.1 N`** | Closely aligned kinetostatic agreement |
| **M4 Steel Pin Shear Stress** | `6.14 MPa` | **`6.94 MPa`** | **`17.3×` safety factor** ($\tau_{\text{allow}} = 120\text{ MPa}$) |

---

## 1. Problem Statement & Design Objectives

Multi-finger robotic end-effectors frequently rely on multiple actuators or complex gear trains to synchronize jaw motion, increasing distal mass, cost, and mechanical complexity. This design achieves synchronized dual-finger grasping using a purely mechanical **single-actuator (`1-DOF`) linkage** engineered to meet four core targets:

* **Synchronized Dual-Jaw Closure:** Actuate both opposing fingers symmetrically from a single rotary input shaft without gears or belts.
* **Collision-Free Planar Motion:** Eliminate crossing-link interference across the full sweep using an offset stepped Z-plane architecture.
* **Favorable Force Transmission:** Maintain transmission angles safely away from toggle lockup throughout the clamping stroke.
* **Verified Structural & Actuator Margins:** Validate motor torque and pivot pin shear safety under a sustained **10 N** normal clamping load per fingertip (**20 N** total grip force).

---

## 2. Mechanism Architecture & Parametric CAD (`Autodesk Inventor`)

### Kinematic Topology (Grübler & Grashof Synthesis)
The linkage couples a **Grashof crank-rocker four-bar drive** ($O_1\text{–}A\text{–}B\text{–}O_2$) with a **symmetric dual slider-crank output stage** ($O_2\text{–}C_1\text{–}S$ and $O_3\text{–}C_2\text{–}S$):

* **Links ($N = 8$):** Ground chassis baseplate (`Link 1`), input crank (`Link 2`), coupler (`Link 3`), upper jaw bell-crank (`Link 4`), upper connecting rod (`Link 5`), central linear slider (`Link 6`), lower connecting rod (`Link 7`), and lower jaw bell-crank (`Link 8`).
* **Joints ($J_1 = 10$):** 9 revolute pin joints and 1 prismatic linear guide slot, confirming exact single-degree-of-freedom mobility:
  $$M = 3(N - 1) - 2J_1 = 3(8 - 1) - 2(10) = 1\text{ DOF}$$

### Stepped Z-Plane Multi-Body Layout
To prevent crossing links from colliding in 3D, components are distributed across **four stepped Z-planes** (`5 mm` link thickness) with **0.5 mm perimeter chamfers** and driven associatively by a **15-parameter master skeleton** (`cad/Gripper.ipt` $\rightarrow$ `cad/Gripper_asss2.iam`):

| Z-Layer | Offset Plane | Components | Functional Role |
| :--- | :--- | :--- | :--- |
| **Layer 0** | `0 mm` | Ground Chassis Baseplate (`Link 1`) | Structural frame, fixed pivots ($O_1, O_2, O_3$), and linear guide slot |
| **Layer 1** | `5 mm` | Upper & Lower Jaws (`Links 4, 8`) + Slider (`Link 6`) | Coplanar clamping jaws and guided linear carriage |
| **Layer 2** | `10 mm` | Input Crank (`Link 2`) + Connecting Rod 1 (`Link 5`) | Primary actuator input and upper slider-to-jaw transmission |
| **Layer 3** | `15 mm` | Coupler (`Link 3`) + Connecting Rod 2 (`Link 7`) | Clears Layer 1 and Layer 2 links without interference |

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/Gripper_front.jpg" alt="Front View of Dual-Jaw Linkage"><br>
      <sub><b>Front View:</b> Symmetric dual-jaw linkage & linear guide slot</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/Dual%20Finger%20Robot%20gripper.jpeg" alt="Kinematic Schematic"><br>
      <sub><b>Kinematic Schematic:</b> Coupled four-bar & slider-crank loops</sub>
    </td>
  </tr>
  <tr>
    <td colspan="2" align="center">
      <img src="cad/parameters.png" alt="Autodesk Inventor Parametric Table" width="80%"><br>
      <sub><b>Parametric Control:</b> 15 associative dimensions governing link lengths, pivot coordinates, and Z-offsets</sub>
    </td>
  </tr>
</table>

---

## 3. Kinematic Synthesis (`MATLAB`)

An analytical vector-loop solver (`MatLab/Gripper%20MatLab%20Source%20Code.m`) was developed in **MATLAB** to sweep the input crank across its rated $45^\circ$ working stroke ($\theta_2 = 15^\circ \rightarrow 60^\circ$) and verify motion transfer prior to 3D modeling:

* **Jaw Closing Sweep:** **47.0 mm** total fingertip travel across the rated stroke (reaching a **38.16 mm** minimum gap at $45^\circ$ crank rotation).
* **Transmission Angle Band:** Remains between **48° and 53°** across the operating range—well inside the $40^\circ\text{–}140^\circ$ optimal window for smooth force transfer.
* **Linear Slider Travel:** Advances monotonically from **31.2 mm** (open) to **36.7 mm** at rated closure, reaching **39.9 mm** at the four-bar geometric toggle limit ($92^\circ$ crank rotation).

<table>
  <tr>
    <td align="center" width="50%">
      <img src="MatLab/Four%20Bar%20Kinematics.png" alt="Four-Bar Kinematic Response"><br>
      <sub><b>Four-Bar Drive Stage:</b> Rocker angle & transmission angle sweep</sub>
    </td>
    <td align="center" width="50%">
      <img src="MatLab/Gripper%20Jaw%20&%20Slider%20Output.png" alt="Gripper Jaw and Slider Output"><br>
      <sub><b>Output Stage:</b> Linear slider travel & symmetric jaw closure</sub>
    </td>
  </tr>
  <tr>
    <td colspan="2" align="center">
      <img src="MatLab/Command%20WIndow%20Output.png" alt="MATLAB Command Window Verification" width="75%"><br>
      <sub><b>Analytical Verification Summary:</b> Automated mobility, Grashof condition, and stroke output</sub>
    </td>
  </tr>
</table>

---

## 4. 3D Dynamic Simulation & Structural Validation (`Inventor CAE`)

Two multi-body **Dynamic Simulations** were executed in `cad/Gripper_asss2.iam` with opposing **10 N** clamping forces applied normal to both fingertip grip faces:

### Simulation 1: Full $360^\circ$ Crank Revolution (`8.0 s` at `45°/s`)
* **Video Recording:** [Watch Full Stroke Simulation (`simulation/Full stroke.mp4`)](simulation/Full%20stroke.mp4)
* **Peak Active Driving Torque (`U_imposed[1]` at $O_1$):** Peaked at **0.640 N·m (`640 N·mm`)** at stroke initiation where mechanical advantage is lowest, confirming a **2.34× torque margin** for a standard `1.5 N·m` (`20 kg·cm`) metal-gear servo.
* **Toggle Crossover:** Torque drops smoothly as mechanical advantage increases, crossing `0 N·mm` at the $92^\circ$ toggle limit (`t = 2.05 s`) and reversing to `+730 N·mm` during the return half-cycle.

### Simulation 2: Rated Open → Close → Open Grasp Cycle (`2.0 s`)
* **Video Recording:** [Watch Rated Gripping Stroke (`simulation/Gripping Stroke.mp4`)](simulation/Gripping%20Stroke.mp4)
* **Linear Slider Position (`P[1]` at `Prismatic:1`):** Advances smoothly from **31.2 mm** (open) to **39.9 mm** (closed) and returns cleanly to **31.2 mm**.
* **Central Slider Pin Force (`Force` at `Cylindrical:10`):** Peaks at **87.1 N** at stroke initiation (generating `6.94 MPa` single-shear stress on an M4 steel pin—a **17.3× safety factor**) and decreases to **24.8 N** at full closure.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="simulation/Full%20stroke%20Graph.png" alt="Full Stroke Driving Torque Plot"><br>
      <sub><b>Simulation 1 Output:</b> 360° actuator driving torque <code>U_imposed[1]</code> (N·mm)</sub>
    </td>
    <td align="center" width="50%">
      <img src="simulation/Gripping%20stroke%20graph.png" alt="Rated Grasp Slider and Pin Force Plot"><br>
      <sub><b>Simulation 2 Output:</b> Slider position <code>P[1]</code> (mm) & pin load <code>Force</code> (N)</sub>
    </td>
  </tr>
</table>

---

## 5. System & Development Workflow Context

<details>
<summary><b>View System Architecture & Concurrent Engineering Workflow Diagrams</b></summary>
<br>
<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/system_architecture.jpeg" alt="Mechatronic System Architecture"><br>
      <sub><b>System Architecture:</b> Target actuator, sensing, and control interface</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/Parallel%20Work%20Streams.jpeg" alt="Concurrent Engineering Workflow"><br>
      <sub><b>Development Workflow:</b> Parallel mechanical, analytical, and CAE verification streams</sub>
    </td>
  </tr>
</table>
</details>

---

## 6. Repository Structure & Usage

```text
1-DOF-Mechatronic-Robot-Gripper/
├── MatLab/
│   ├── Gripper MatLab Source Code.m     # Vector-loop position & transmission-angle script
│   ├── Command WIndow Output.png        # Analytical summary readout
│   ├── Four Bar Kinematics.png          # Four-bar rocker & transmission angle curves
│   └── Gripper Jaw & Slider Output.png  # Linear slider & dual-jaw sweep plots
├── cad/
│   ├── Gripper.ipt                      # 15-parameter master kinematic skeleton
│   ├── Gripper_asss2.iam                # Multi-body stepped Z-plane Inventor assembly
│   ├── Gripper_assembly.stp             # Neutral STEP export for universal 3D viewing
│   └── parameters.png                   # Inventor fx parameter table
├── docs/
│   ├── Isometric_view.png               # Shaded isometric render of stepped Z-planes
│   ├── Gripper_front.jpg                # Front orthographic render of linkage layout
│   ├── Dual Finger Robot gripper.jpeg   # Kinematic loop schematic
│   ├── Parallel Work Streams.jpeg       # Concurrent engineering workflow diagram
│   └── system_architecture.jpeg         # System-level control & sensing architecture
├── simulation/
│   ├── Full stroke.mp4                  # 360° crank rotation & U_imposed[1] video
│   ├── Full stroke Graph.png            # Output Grapher plot: U_imposed[1] (N·mm)
│   ├── Gripping Stroke.mp4              # Rated Open-Close-Open grasp video
│   └── Gripping stroke graph.png        # Output Grapher plot: P[1] (mm) & Force (N)
└── README.md
