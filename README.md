# Controller Design for Autonomous Vehicle

A series of controller design projects for an autonomous vehicle (Tesla Model 3) simulation using [Webots](https://cyberbotics.com/). The vehicle follows the CMU Buggy track using progressively advanced control strategies — from basic PID to EKF SLAM.

Built as part of **24-677: Modern Control Theory** at Carnegie Mellon University.

## Projects

| # | Folder | Controller | Description |
|---|--------|------------|-------------|
| 1 | `P1_PID` | PID | Design PID **lateral and longitudinal** controllers |
| 2 | `P2_Pole_Placement` | Full-State Feedback | Design a pole-placement **lateral** controller |
| 3 | `P3_LQR_and_AStar` | LQR + A* | Design an optimal LQR **lateral** controller; implement A* path planning with obstacle avoidance |
| 4 | `P4_EKF_SLAM` | EKF SLAM | Implement EKF SLAM to control the vehicle without default sensor input |

## Setup

### Prerequisites

- [Webots R2021b](https://github.com/cyberbotics/webots/releases/tag/R2021b)
- Python 3.8 or 3.9
- Conda (recommended)

### Installation

1. **Install Webots R2021b**

   Download and install from the [Webots R2021b release page](https://github.com/cyberbotics/webots/releases/tag/R2021b).

2. **Create a conda environment**

   ```bash
   conda create -n controller_design python=3.9 -y
   conda activate controller_design
   ```

3. **Install Python dependencies**

   ```bash
   pip install numpy scipy matplotlib
   ```

4. **Point Webots to your Python installation**

   Open Webots, go to **Tools → Preferences**, and set the **Python command** to the Python binary inside your conda environment. You can find it with:

   ```bash
   which python      # Linux / macOS
   where python       # Windows
   ```

   Copy the output path and paste it into the Webots preference field.

### Running a Simulation

1. Open Webots and load the `.wbt` world file from the desired project's `worlds/` folder.
2. Press the **Play** button (real-time), **Fast-Forward** (as fast as possible), or **Triple Fast-Forward** (no rendering) to run the simulation.
3. On successful track completion, a performance plot is generated via matplotlib showing the vehicle trajectory and state variations over time.

## Vehicle Model

All projects use a **bicycle model** for the vehicle with the following parameters:

| Parameter | Value | Unit |
|-----------|-------|------|
| Vehicle mass (*m*) | 1888.6 | kg |
| Front axle to CG (*l_f*) | 1.55 | m |
| Rear axle to CG (*l_r*) | 1.39 | m |
| Cornering stiffness (*C_α*) | 20000 | N/rad |
| Yaw inertia (*I_z*) | 25854 | kg·m² |
| Rolling resistance (*f*) | 0.019 | — |
| Simulation timestep (*δt*) | 0.032 | s |

**Control inputs:** steering angle *δ* and longitudinal force *F*.

**Constraints:** |*δ*| ≤ π/6 rad, 0 ≤ *F* ≤ 15736 N.

## Repository Structure

```
Controller-Design_Autonomous-Vehicle/
├── README.md
├── P1_PID/
│   ├── controllers/
│   │   └── main/
│   └── worlds/
├── P2_Pole_Placement/
│   ├── controllers/
│   │   └── main/
│   └── worlds/
├── P3_LQR_and_AStar/
│   ├── P3-LQR/
│   │   ├── controllers/
│   │   └── worlds/
│   └── P3-AStar/
│       ├── AStar-scripts/
│       ├── controllers/
│       └── worlds/
└── P4_EKF_SLAM/
    ├── controllers/
    │   └── main/
    └── worlds/
```
