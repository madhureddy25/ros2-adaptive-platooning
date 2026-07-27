# 🤖 Adaptive Cooperative Platooning Under Communication Degradation

> A 1:10-scale connected-autonomous-vehicle testbed (3× Waveshare UGV Rover AMRs) that keeps a leader–follower platoon **safe and string-stable when V2V communication degrades** — via a communication-aware adaptive controller, leader-motion prediction during dropouts, and camera-based verification of communicated states.

![ROS2](https://img.shields.io/badge/ROS2-Humble-22314E?logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic%2FFortress-FF6600)
![Python](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)
![PyTorch](https://img.shields.io/badge/PyTorch-LSTM-EE4C2C?logo=pytorch&logoColor=white)
![License](https://img.shields.io/badge/License-MIT-green.svg)
![Status](https://img.shields.io/badge/status-active%20research-blue)

<!-- 🎥 DEMO (highest-impact item): record 10–15s of the 3 AMRs platooning through a simulated V2V blackout, convert to GIF, drop it in assets/ with this exact name. -->
<p align="center">
  <img src="assets/platooning-demo.gif" alt="Adaptive platooning demo" width="720"/>
  <br/><em>Leader + 2 followers holding formation and recovering after an injected V2V blackout.</em>
</p>

---

## 🎯 Problem Statement & Research Question

Vehicle platooning lets vehicles travel at small, tightly controlled gaps by exchanging state over vehicle-to-vehicle (V2V) links — Cooperative Adaptive Cruise Control (CACC). Small gaps improve road capacity and cut energy use, **but only while the link is reliable.** Real V2V/Wi-Fi links suffer latency, packet loss, jitter, and full dropouts; a platoon that assumes perfect data becomes unstable or unsafe.

> **Research question:** *How can a platoon of connected autonomous vehicles maintain safe and stable operation when V2V communication becomes delayed, intermittent, or unavailable?*

**Core contribution:** an *adaptive intelligence layer* that detects communication quality and changes the platooning strategy accordingly — **not** a brand-new CACC controller (classical CACC is already mature). Validated in Gazebo first, then deployed **unchanged** to three physical AMRs (sim-to-real).

## 🧩 Contributions

| ID | Contribution | What it does |
| :--- | :--- | :--- |
| **C1** | Communication-quality monitor | Online estimation of latency, packet-loss and message rate; classifies the link as **NORMAL / WARNING / CRITICAL**. |
| **C2** | Adaptive platooning controller | Changes following distance, speed and acceleration policy based on the measured link state. |
| **C3** | Leader-motion prediction | Fallback predictor (Constant-Velocity → Kalman → LSTM) that keeps the platoon moving safely during dropouts. |
| **C4** | Scaled hardware validation | Experimental proof on a 3-AMR connected-vehicle testbed, mapped to SDV / connected-vehicle concepts. |

## ✨ Key Features

- **Scaled CAV testbed** — 3× Waveshare UGV Rover AMRs (Leader + Follower 1 + Follower 2) as 1:10-scale connected vehicles.
- **CACC platooning** — PID spacing baseline, then true CACC with velocity/acceleration feed-forward shared over V2V.
- **Communication degradation model** — inject 20/50/100/200 ms delay, packet loss, jitter and blackouts with Linux `tc`/`netem`.
- **Communication-aware adaptive controller** — a NORMAL/WARNING/CRITICAL state machine that opens the gap, slows down and leans on prediction as the link worsens, then relaxes on recovery.
- **Leader-motion prediction during dropouts** — CV / Kalman / LSTM predictors compared head-to-head.
- **Vision verification** — camera (ArUco/AprilTag) estimates the leader's relative pose and cross-checks it against the communicated pose; flags spoofed/stale/faulty messages (a bridge to a cyber-security follow-up).

> **Hardware reality check:** the AMRs have **only a camera + SLAM pose — no LiDAR, radar, or RTK-GPS.** The method deliberately avoids range-dependent techniques, which is exactly why vision-based prediction and verification fit this platform.

## 🧭 System Architecture

End-to-end sim-to-real pipeline. Each stage is a milestone you can build and verify independently.

```mermaid
flowchart LR
    subgraph Sensing["Per-robot sensing (camera + SLAM only)"]
        CAM[160° Camera] --> PER
        SLAM[SLAM Toolbox Pose] --> PER
    end
    PER[Perception & State Estimation] --> CTRL
    V2V[V2V State Msgs<br/>vel · pos · heading · timestamp] --> MON
    NETEM[tc/netem Degradation<br/>delay · loss · jitter · blackout] --> V2V
    MON[Comm-Monitor<br/>NORMAL / WARNING / CRITICAL] --> CTRL
    MON --> PRED[Leader-Motion Predictor<br/>CV → Kalman → LSTM]
    PRED --> CTRL
    PER --> VER[Vision Verifier<br/>ArUco/AprilTag pose cross-check]
    V2V --> VER
    VER --> CTRL
    CTRL[Adaptive CACC Controller] --> CMD[/cmd_vel/]
    CMD --> ROBOT[(Waveshare AMR)]
    ROBOT -->|feedback| SLAM
```

### ROS 2 node / topic design

The leader publishes its state; each follower subscribes to the vehicle ahead. A `comm_monitor` node taps the same traffic to measure link quality; the adaptive controller issues the final `/cmd_vel`. Robots run under namespaces `/robot1`, `/robot2`, `/robot3`.

## 🗂️ Repository Structure

```
ros2-adaptive-platooning/
├── simulation/      # Gazebo worlds, robot spawns, launch files
├── robots/          # per-robot ROS 2 nodes (leader, followers, controllers)
├── communication/   # V2V publisher/subscriber, comm-monitor, tc/netem scripts
├── ml/              # predictors (CV, Kalman, LSTM), vision verifier
├── hardware/        # deployment launch files & configs for the AMRs
├── results/         # logs (CSV), plots, experiment data
└── paper/           # thesis chapters, figures, journal draft
```

See **[ROADMAP.md](ROADMAP.md)** (Phases 0–10, 16-week plan) and **[MILESTONES.md](MILESTONES.md)** (25-milestone checklist).

## 🛠️ Tech Stack

| Layer | Tools |
| :--- | :--- |
| OS / Middleware | Ubuntu 22.04 LTS, ROS 2 Humble (DDS) |
| Simulation | Gazebo (Harmonic/Fortress), RViz2 |
| Navigation | Nav2 + SLAM Toolbox |
| Languages | Python 3.10, C++ |
| Control | PID spacing → CACC (vel/accel feed-forward) → adaptive state machine |
| Prediction | Constant-Velocity, Kalman filter, LSTM (PyTorch) |
| Vision | OpenCV + ArUco / AprilTag |
| Comms degradation | Linux `tc` / `netem` |
| Analysis | NumPy, Pandas, Matplotlib |
| Hardware | 3× Waveshare UGV Rover (Raspberry Pi 4B/5 + ESP32), Wi-Fi as V2V |

## 📈 Experimental Design & Results

Compare **4 methods × 4 communication scenarios**, each repeated and averaged.

| Method \ Scenario | Perfect link | 100 ms delay | Packet loss | Blackout |
| :--- | :---: | :---: | :---: | :---: |
| Naïve (assumes perfect V2V) | `—` | `—` | `—` | `—` |
| PID spacing | `—` | `—` | `—` | `—` |
| CACC | `—` | `—` | `—` | `—` |
| **Adaptive (proposed)** | `—` | `—` | `—` | `—` |

**Metrics logged to CSV for every run:** gap error (RMS), string stability, injected vs. measured latency/loss/jitter, collision rate & minimum gap kept, recovery time after link returns, and mission completion / travel time / average speed / battery use.

> Fill each cell with your measured value (e.g. gap-error RMS in cm). Expected story: naïve/PID degrade and eventually collide as the link worsens, while the adaptive method keeps the gap safe and recovers quickly — that contrast is the headline result.

## 🚀 Getting Started

```bash
# 1. Clone
git clone https://github.com/madhureddy25/ros2-adaptive-platooning.git
cd ros2-adaptive-platooning

# 2. Environment (Ubuntu 22.04 + ROS 2 Humble)
source /opt/ros/humble/setup.bash
pip install -r requirements.txt

# 3. Spawn the 3-robot digital twin in Gazebo (namespaces /robot1 /robot2 /robot3)
ros2 launch simulation spawn_three_robots.launch.py

# 4. Start the platoon (leader + 2 followers + comm-monitor + adaptive controller)
ros2 launch simulation platoon_bringup.launch.py

# 5. Inject V2V degradation on the Wi-Fi interface and watch it adapt
sudo bash communication/netem/degrade.sh --iface wlan0 --delay 100 --loss 0.2
#    ...restore the link:
sudo bash communication/netem/clear.sh --iface wlan0
```

## 🗺️ Roadmap (Phases 0 → 10)

- [ ] **P0** Dev environment + repo (Week 1)
- [ ] **P1** Learn the robot: teleop, camera, SLAM, topic table (Week 2)
- [ ] **P2** Digital twin: 3 robots in Gazebo under namespaces (Week 3)
- [ ] **P3** Basic leader–follower platooning (Week 4)
- [ ] **P4** Communication layer + CSV logger (Week 5)
- [ ] **P5** Communication degradation via tc/netem (Week 6)
- [ ] **P6** Adaptive intelligence — comm-monitor + adaptive controller (Weeks 7–8) — **C1, C2**
- [ ] **P7** Leader-motion prediction (Week 9) — **C3**
- [ ] **P8** Vision verification (Week 10)
- [ ] **P9** Hardware deployment on 3 AMRs (Weeks 11–12) — **C4**
- [ ] **P10** Research evaluation + publication figures (Week 13)

## 📄 License

Released under the MIT License — see [`LICENSE`](LICENSE).

## 📫 Contact

**Madhu Reddy Baki** · [LinkedIn](https://www.linkedin.com/in/madhusudhana-reddy-baki-b83a901ba/) · [bakimadhu348@gmail.com](mailto:bakimadhu348@gmail.com)

<sub>Project scaffold generated from the M.Tech <em>Adaptive Cooperative Platooning Under Communication Degradation</em> workbook. Code files are structured stubs marked <code>TODO</code> — implement one milestone at a time.</sub>
