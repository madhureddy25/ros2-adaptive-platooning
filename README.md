# PLATOON-X: Cooperative Adaptive Platooning on Three Autonomous Ground Robots

Decentralized cooperative adaptive cruise control (CACC) for a three-rover platoon. The control laws were developed and validated in a vehicle-dynamics simulation, ported unchanged to the robots, and tested on real hardware behind a layered, fail-safe safety stack.

![Python](https://img.shields.io/badge/python-3-blue)
![Platform](https://img.shields.io/badge/platform-Raspberry%20Pi%205%20%2B%20ESP32-c51a4a)
![Control loop](https://img.shields.io/badge/control%20loop-10%20Hz-informational)
![Status](https://img.shields.io/badge/status-hardware%20validated-success)

> **Status (December 2026):** the core platooning stack, degraded-communication handling and leader election are validated on three rovers. Join/rejoin, lift-fault, road-event and combined scenarios pass software-in-the-loop tests; hardware trials are next.

## Contents

- [Overview](#overview)
- [Key features](#key-features)
- [System architecture](#system-architecture)
- [Hardware](#hardware)
- [Results](#results)
- [Known limitations](#known-limitations)
- [Repository structure](#repository-structure)
- [Getting started](#getting-started)
- [Roadmap](#roadmap)

## Overview

- **Three rovers drive in a line.** R1 leads; R2 and R3 follow at a speed-dependent gap of 0.90 m plus a 0.5 s time gap.
- **Control is decentralized.** Every rover computes its own commands on board in a 10 Hz loop. Rovers share position, speed and acceleration over Wi-Fi (UDP vehicle-to-vehicle messages) and measure the gap ahead with a LiDAR.
- **Simulation first, then hardware.** The control laws were developed and tuned on a full-size vehicle-dynamics model, then ported to the rovers without changing the maths. Automated equivalence tests check that the rover code gives the same outputs as the simulation code.
- **Safety has the last word.** A safety layer on every rover can override the controller and stop the motors.

## Key features

| Area | What is implemented |
|---|---|
| Controllers | Seven pluggable strategies behind one interface: baseline CACC (constant time gap), event-triggered CACC, distributed MPC, consensus, fault-tolerant control, a learned (MARL) time-gap policy and a string-stable CACC |
| Communication-aware control | Information-age adaptive time gap, delay compensation, and a link-quality estimator (NORMAL / WARNING / CRITICAL) that drives a speed and acceleration envelope |
| Degraded or faulty V2V | Automatic CACC → LiDAR-ACC fallback with a blended hand-back; V2V–LiDAR cross-check that detects false position or speed data |
| Cooperative manoeuvres | Decentralized leader election with epoch fencing; join and rejoin; lift-fault handling; road events (stop line, speed zone, obstacle) |
| Safety | LiDAR STOP below 0.35 m and CAUTION below 0.65 m; watchdogs on ESP32 data (0.25 s), LiDAR (0.50 s), V2V (0.60 s) and loop time (0.25 s); ESP32 hardware motor watchdog; UDP emergency stop; operator heartbeat; battery start gate |
| Lab tooling | Laptop orchestrator and GUIs, campaigns defined as data, software-in-the-loop simulator, log analyser with mean ± confidence-interval tables |

## System architecture

```mermaid
flowchart LR
    OP["Operator laptop<br/>orchestrator, GUI<br/>start, heartbeat, E-stop, logs"]
    AP(("Wi-Fi<br/>access point"))
    R1["R1 (leader)<br/>10 Hz loop"]
    R2["R2 (follower)<br/>10 Hz loop"]
    R3["R3 (follower)<br/>10 Hz loop"]
    OP <--> AP
    AP <-->|V2V over UDP| R1
    AP <-->|V2V over UDP| R2
    AP <-->|V2V over UDP| R3
```

Inside each rover, one 10 Hz cycle:

```mermaid
flowchart LR
    S["Sensors<br/>wheel odometry and IMU via ESP32<br/>LiDAR gap<br/>V2V messages"] --> E["State estimate<br/>position, speed, acceleration<br/>gap, information age"]
    E --> C["Controller<br/>CACC strategy + adaptive gap<br/>+ envelope + ACC fallback"]
    C --> G["Safety layer<br/>final authority"]
    G --> M["Motor PWM via ESP32<br/>+ heading hold"]
```

## Hardware

| Item | Detail |
|---|---|
| Robots | 3 × Waveshare 6-wheel UGV rover (R1, R2, R3) |
| Computer | Raspberry Pi 5 Model B (4 GB) on every rover |
| Low-level controller | ESP32 chassis board: JSON over UART, telemetry at about 20 Hz, motor watchdog that cuts the motors about 3.0 s after commands stop |
| Sensors | STL-19P / LD19 360° 2D LiDAR (10 Hz, forward sector used for the gap), 6-axis IMU, wheel encoders (about 103–104 ticks per metre) |
| Network | Local Wi-Fi access point; UDP V2V messages at 10 Hz |
| Operating point | 0.22 m/s cruise, 0.90 m standstill gap, 0.5 s time gap |

The control parameters scale from the simulated full-size vehicle (20 m/s cruise, 4.0 m standstill gap, −4.0 / +3.0 m/s² limits) to the rovers (0.22 m/s, 0.90 m, −0.60 / +0.30 m/s²). The time-based values (time gaps, information-age thresholds, switching times) carry over unchanged.

## Results

All numbers in this section come from the logs and reports in this repository (`reports/`, `logs/`, `lab_kit/lab_results/`). The results of the full-size vehicle simulation are in [`simulation/`](simulation/README.md).

### Simulation and software-in-the-loop

- **The port is exact.** Equivalence tests run the rover code and the original simulation code side by side at the simulation's 2 ms step. The CACC law, DMPC, consensus, FTC, MARL, the link estimator, the envelope, the ACC tracker and the fallback switch match exactly or to round-off. The adaptive gap differs by at most 0.4 ms of time gap.
- **Closed-loop check.** In an offline three-rover simulation of each of the six original strategies, with a normal link and with a 2.5 s V2V blackout during a leader slow-down, the clear gap never fell below 0.87 m and there was no collision. The RMS gap error in CACC mode was 0.009–0.026 m.
- **Software-in-the-loop.** The real rover program runs against simulated rovers over real UDP. Lab campaigns, including the leader-election, join/rejoin, lift-fault and road-event scenarios, are checked this way before they run on the rovers.

**Simulation vs. hardware, baseline CACC (3 m run):**

| Metric | Offline simulation | Hardware |
|---|---|---|
| Collisions / safety stops | 0 | 0 |
| Minimum clear gap | 0.892 m | 0.977 m (R2), 0.975 m (R3) |
| Steady gap (target 1.01 m) | 1.010 m | 1.011 m (R2), 1.075 m (R3) |
| RMS gap error | 1.3 cm | 5.4 cm (R2), 6.3 cm (R3) |
| V2V message age | about 50 ms | up to 125 ms |

### Hardware

| Capability | Result on the rovers |
|---|---|
| Stale-sensor watchdogs | A frozen LiDAR stream stopped the rover in 465–504 ms (limit 500 ms). A silent V2V link stopped the follower in 612 ± 8 ms (limit 600 ms). The ESP32 hardware watchdog cut the motors 2.99–3.07 s after commands stopped. |
| V2V link quality | 0 % packet loss and ±7.8 ms jitter between two stationary rovers. |
| Distance-keeping platoon | Three rovers over 3 m: final gap errors −1.3 cm (R2) and +5.2 cm (R3) against a 1.00 m target. |
| Baseline CACC | Three rovers over 3 m: RMS gap error 5.4–6.3 cm, with no collisions, cautions, serial errors, loop overruns or V2V timeouts. |
| Event-triggered V2V (good link) | About 45 % fewer V2V transmissions with an RMS gap error of 5.7–6.1 cm. |
| Event-triggered V2V (degraded link: 100 ms delay, 5 % loss) | The information age crossed the 0.6 s safety limit and the platoon stopped in every attempt, as predicted from the logged transmit times; a periodic 10 Hz controller never stopped. Design rule derived: timeout ≥ τ + (k+1)·T_max, where τ is the message age at delivery, T_max the longest silence between messages and k the number of lost messages to tolerate. |
| V2V blackout just before the leader brakes | With the LiDAR-ACC fallback the platoon kept moving every time, against a stop every time with a hard V2V stop. Blind window 0.20–0.48 s after the brake; undershoot at most 5.1 cm below the 0.90 m standstill gap. No false switches on a nominal link. |
| Link-aware speed envelope | Under a 0 → 0.3 s delay ramp the leader slowed itself from 0.231 to 0.158–0.178 m/s and recovered; the followers' time gap went 0.5 → 1.2 → 0.5 s. |
| Faulty V2V data | False leader position (+0.5 m) and speed (+0.15 m/s) were detected in 0.21–0.36 s. The position fault was handled by removing the estimated 0.50–0.51 m bias while staying in CACC; the speed fault by ACC → blend → CACC. No gap was lost. |
| Adaptive time gap + delay compensation | Kept 7–13 cm more distance in the leader's slow-down. In the start-up phase it was 0.3–2.6 cm less accurate than the plain baseline; after 6 s the two were within ±1.2 cm. |
| Leader election | When the leader went silent, the front-most surviving rover took over in 0.43–0.51 s (mean 0.46 s), including two leaders lost one after the other. Short single-packet Wi-Fi dropouts caused no false election; epoch fencing rejected every message from a replaced leader. No safety stops; gaps stayed at 0.81 m or more. |
| Real Wi-Fi outages | Network-wide outages of 0.76–1.0 s occurred about 3.6 times per hour of platoon driving. |

## Known limitations

- **Central access point.** All V2V traffic goes through one Wi-Fi access point. In software-in-the-loop, a network-wide outage during leader election produced two leaders: the platoon stayed safe (each rover keeps its distance with its own LiDAR) but lost cooperative control. A fix is designed (a rover only takes over if it can still hear another rover; the front-most claimant wins a tie) but not yet built.
- **Event-triggered V2V has no dropout margin** under a hard 0.6 s information-age stop unless the timeout follows the design rule in the results table.
- **Lateral drift.** R2 drifts 0–20 cm sideways over a run depending on how carefully it is aligned at the start, which eats into the LiDAR's forward sector. A heading-integral correction exists but is off by default.
- **Lab scale.** Indoor runs of 3–5 m at 0.22 m/s on three rovers. The MARL time-gap policy was trained on the full-size simulation model and is used as a heuristic on the rovers.
- **Scenarios not yet run on hardware:** join/rejoin, lift fault, road events and the combined scenario (software-in-the-loop only).

## Repository structure

```text
.
├── lab_kit/                 current rover software and lab tooling (start here)
│   ├── platoonx_ctrl/       control stack: 7 strategies, adaptive gap, envelope, fallback, V2V link, run logger
│   ├── rover_lab/           on-rover runtime: ESP32 and LiDAR drivers, safety, election, join, road events
│   ├── rover_main.py        the program that runs on every rover
│   ├── laptop/              orchestrator, GUIs, campaign definitions, analysis scripts
│   ├── sil/                 software-in-the-loop platoon (simulated rovers, real UDP)
│   ├── hw_tests/            pre-flight check, link probe, LiDAR calibration, compute load
│   ├── tests/               unit, equivalence, closed-loop and software-in-the-loop tests
│   ├── lab_results/         analysed results per campaign (JSON and Markdown)
│   ├── original_sim_code/   reference copy of the simulation code used by the equivalence tests
│   └── LAB_RUNBOOK.md       how to run the hardware campaigns
├── simulation/              Project Chrono vehicle simulation, surrogate model, tests, results and figure scripts
├── rover/                   first standalone hardware controllers (distance platoon, baseline CACC)
├── gui/                     first operator and E-stop GUIs
├── platoonx_ctrl/           first version of the control package (kept for the early milestones)
├── tests/                   tests for the first package
├── reports/                 validation and calibration reports, rover specification
└── logs/                    curated milestone logs (calibration, safety, distance platoon, CACC)
```

Raw run logs are kept locally and are not part of the repository because of their size; the analysed results are in `lab_kit/lab_results/`.

## Getting started

**Requirements:** Python 3. The control stack, the rover program and the tests in `lab_kit/` use only the standard library; the simulation needs the packages in `simulation/requirements.txt`. The first-generation GUIs in `gui/` also need `paramiko` and `websocket-client`.

**Run the offline tests** (no hardware needed):

```bash
git clone https://github.com/madhureddy25/ros2-adaptive-platooning.git
cd ros2-adaptive-platooning/lab_kit
python tests/test_equivalence.py          # rover control laws == simulation code
python tests/test_equivalence_v3.py       # fallback v3, string-stable CACC, stability maths
python tests/test_rover_closed_loop.py    # three rovers, every strategy, normal link and blackout
python tests/test_v2v_link.py             # UDP relay, packet filtering, disturbance injector
python tests/test_lab_units.py            # rover runtime units
python tests/test_topology.py             # leader election
python tests/test_groupc_units.py         # lift fault, join, road events, heading-hold integral
python tests/test_lab_sil.py              # software-in-the-loop campaigns (slower)
```

**Simulation:** the full simulation code and its results are in [`simulation/`](simulation/README.md). Checking the published tables needs only Python; new multibody runs need Project Chrono:

```bash
cd ros2-adaptive-platooning/simulation
python paper_figures/verify_paper.py      # recomputes the simulation tables of the paper from the stored runs
```

**Run on the rovers:** follow [`lab_kit/LAB_RUNBOOK.md`](lab_kit/LAB_RUNBOOK.md). In short: copy `lab_kit` to each rover, set up key-based SSH from the laptop, then start a campaign with `python laptop/orchestrator.py` or `python laptop/lab_gui.py`. Always start with the wheels off the ground, then one follower, then all three rovers, and keep the E-stop within reach.

**First-generation GUIs (`gui/`):** rover logins are not stored in the repository. Copy `gui/rover_secrets.example.json` to `gui/rover_secrets.json` (ignored by git) and fill it in, or set the environment variables `PLATOONX_SSH_USER`, `PLATOONX_SSH_PASS` and `PLATOONX_R3_TOKEN`.

## Roadmap

- Hardware trials of join/rejoin, lift fault, road events and the combined scenario.
- Leader-election fix for network-wide outages (witness rule and tie-break), then direct rover-to-rover radio (for example ESP-NOW) so V2V does not depend on one access point.
- More seeds per condition, Wi-Fi dropouts close to the 0.35 s election threshold, and longer, faster runs.

## Author

Maintained by [@madhureddy25](https://github.com/madhureddy25) as part of an M.Tech research project on cooperative vehicle platooning.
