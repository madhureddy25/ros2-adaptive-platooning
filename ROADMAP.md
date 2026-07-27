# 🗺️ Roadmap — Phases 0 → 10 (16-week plan)

Build the project like Lego — one working brick at a time. Never move on until the current module works, is committed to GitHub, and (per the workbook) has your guide's sign-off. Record a short video of every successful milestone; those become demo + paper evidence.

| Phase | Week(s) | Do | Deliverable |
| :--- | :--- | :--- | :--- |
| **P0 — Dev environment** | 1 | Install Ubuntu 22.04, ROS 2 Humble, Gazebo, Nav2, SLAM Toolbox, RViz2, Python 3.10. Create the ROS 2 workspace + this repo structure. | A workspace that builds cleanly and an organised, committed repo. |
| **P1 — Learn the robot** | 2 | Teleop one AMR, view its camera, run SLAM/navigation, list ROS topics. | One-page table of every topic: name, type, freq, publisher, subscriber. |
| **P2 — Digital twin** | 3 | Spawn one robot in Gazebo; then three under namespaces `/robot1 /robot2 /robot3`. | Three robots coexisting and moving in Gazebo. |
| **P3 — Basic platooning** | 4 | No AI yet. Follower 1 follows Leader; Follower 2 follows Follower 1 with simple spacing. | A stable 3-robot platoon in simulation. |
| **P4 — Communication layer** | 5 | Publish `{velocity, position, heading, timestamp}`; followers subscribe. Add a logger for latency/rate/loss. | A communication logger writing clean CSV. |
| **P5 — Communication degradation** | 6 | Use `tc`/`netem` to inject 20/50/100/200 ms delay, loss, jitter, blackouts. | Simulation reproduces poor V2V on demand. |
| **P6 — Adaptive intelligence** | 7–8 | Build the comm-monitor (NORMAL/WARNING/CRITICAL) and the controller that changes gap/speed/accel accordingly. | A controller that visibly adapts — **Contribution C1 + C2**. |
| **P7 — Prediction module** | 9 | Predict the leader's motion during dropouts. Compare CV, Kalman, (optional) LSTM. | Platoon continues safely through a blackout — **Contribution C3**. |
| **P8 — Vision verification** | 10 | Detect the leader (ArUco/AprilTag), estimate relative pose, cross-check vs. communicated pose; flag inconsistencies. | A working visual cross-check that flags bad messages. |
| **P9 — Hardware deployment** | 11–12 | Run the same ROS 2 nodes on the 3 AMRs. Demo perfect Wi-Fi, 100 ms delay, loss, blackout. | Real fleet reproduces sim results; every run recorded — **Contribution C4**. |
| **P10 — Research evaluation** | 13 | Compare all methods across all scenarios; collect metrics; make publication-quality figures. | Complete experimental results for thesis + paper. |

**Weeks 14–16** are reserved for experiments, thesis writing, and the journal paper.

## Contributions map to phases
- **C1** Communication-quality monitor → P6
- **C2** Adaptive platooning controller → P6
- **C3** Leader-motion prediction (CV → Kalman → LSTM) → P7
- **C4** Scaled hardware validation → P9

## Golden rules (from the workbook)
1. Never skip a module — each is a foundation for the next.
2. Never write code you can't explain in your viva.
3. Every module must fully work before you move on.
4. Commit to GitHub after every milestone.
5. Record a short video of every successful milestone.
