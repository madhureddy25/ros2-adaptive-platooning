<p align="center">
  <img src="docs/assets/banner.svg" alt="PLATOON-X: vehicle platooning that keeps its distance when the radio link fails" width="100%">
</p>

<p align="center">
  <img alt="Python 3" src="https://img.shields.io/badge/Python-3-257de0">
  <img alt="Project Chrono 10.0" src="https://img.shields.io/badge/simulation-Project%20Chrono%2010.0-257de0">
  <img alt="Raspberry Pi 5 and ESP32" src="https://img.shields.io/badge/hardware-Raspberry%20Pi%205%20%2B%20ESP32-257de0">
  <img alt="Control loop 10 Hz" src="https://img.shields.io/badge/rover%20control%20loop-10%20Hz-257de0">
</p>

<p align="center">
  <a href="#how-it-works">How it works</a> ·
  <a href="#simulation">Simulation</a> ·
  <a href="#hardware">Hardware</a> ·
  <a href="#quick-start">Quick start</a> ·
  <a href="#known-limits">Known limits</a> ·
  <a href="#citation">Citation</a>
</p>

Vehicles in a platoon drive close together by sharing their motion over a vehicle-to-vehicle (V2V) radio link. When messages arrive late or stop, a follower reacts to an old picture of the vehicle ahead. PLATOON-X measures how old that data is and adapts: it predicts the missing motion, widens the gap, slows down, or switches to its own LiDAR. The control laws were developed on full-size vehicles in simulation, then ported to three rovers and tested on real hardware.

<table>
  <tr>
    <td width="50%"><img src="docs/assets/chrono-platoon.gif" alt="Three simulated full-size vehicles driving in a platoon in Project Chrono" width="100%"></td>
    <td width="50%"><img src="docs/assets/rovers.gif" alt="Three real six-wheel rovers driving in a platoon in the lab" width="100%"></td>
  </tr>
  <tr>
    <td align="center"><b>Simulation:</b> full-size vehicles in Project Chrono (sped up)</td>
    <td align="center"><b>Hardware:</b> three rovers in the lab (2× speed)</td>
  </tr>
</table>

## Results at a glance

| | Result | Where |
|---|---|---|
| **0 of 100** | collisions when the leader brakes hard during a V2V blackout, with the sensor fallback on (4 of 100 without it) | Simulation |
| **5.13&nbsp;→&nbsp;1.20&nbsp;m** | spacing error on the slowest link, once followers predict the motion behind late messages | Simulation |
| **10 of 10** | blackout runs completed with the LiDAR fallback on (0 of 10 without it: the platoon stops) | Rovers |
| **0.43–0.51 s** | for a surviving rover to take over from a silent leader, in all 12 takeovers | Rovers |

## How it works

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/assets/flow-dark.svg">
    <img src="docs/assets/flow-light.svg" alt="Flow chart. Top: full-size simulation, equivalence tests, software in the loop, three rovers. Below, one control cycle: V2V messages, LiDAR and odometry feed a state estimate; fresh and consistent V2V data leads to cooperative control, otherwise to the LiDAR fallback; then the link-aware envelope, the safety layer and the motors." width="820">
  </picture>
</p>

Every rover runs this loop by itself; there is no central controller. Rovers exchange position, speed and acceleration over Wi-Fi.

| Layer | What it does |
|---|---|
| **Control laws** | Seven interchangeable strategies: baseline CACC, event-triggered, distributed MPC, consensus, fault-tolerant, learned time gap (MARL) and string-stable CACC |
| **Prediction and adaptive gap** | Estimates where the vehicle ahead is now, and opens the time gap from 0.5 s to as much as 1.2 s as the data gets older |
| **Link-aware envelope** | Rates the link NORMAL, WARNING or CRITICAL, and limits speed and acceleration to match |
| **Sensor fallback** | Switches from CACC to LiDAR-based ACC when V2V fails, then blends back; compares V2V with LiDAR to catch false data |
| **Supervisors** | Leader election, joining, lift-fault handling and road rules (stop line, speed zone, obstacle) |
| **Safety layer** | Has the last word: LiDAR stop below 0.35 m, watchdogs on every data source, emergency stop |

## Simulation

Full-size vehicles are simulated with [Project Chrono](https://projectchrono.org), including suspension, tyres and powertrain, over a V2V channel with configurable delay, message rate and loss. A faster surrogate model, calibrated against Chrono, covers events too rare to find with the full model. In simulation, a language model also diagnoses incidents and suggests recovery actions, but it has no path to the controls.

<p align="center">
  <img src="docs/assets/system-overview.png" alt="Simulated system in four levels: an advisory language model, deterministic supervisors, the control stack of each vehicle, and the vehicles with their V2V links and range sensors" width="820">
  <br><sub>The simulated system: who decides what, from the advisory layer down to the vehicles.</sub>
</p>

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/assets/chart-prediction-dark.svg">
    <img src="docs/assets/chart-prediction-light.svg" alt="Line chart of RMS spacing error over five V2V links. With a fixed gap it grows from 2.24 m to 5.13 m as the link gets slower; with prediction it stays between 1.18 m and 1.20 m." width="640">
  </picture>
  <br><sub>With prediction, the spacing error stays almost constant as the link gets slower. Mean of 20 runs per point.</sub>
</p>

| Question | Result |
|---|---|
| Is a blackout during hard braking safe? | With the fallback: 0 collisions in 100 runs, smallest gap 18.38 m centre to centre. Without it: 4 collisions in 100 runs. |
| How likely is a rare failure? | 0 collisions in 3 million surrogate runs for each of the two time-gap policies: at most about 1 in a million, with 95 % confidence, in the surrogate model. |
| Do disturbances grow along the platoon? | With the string-stable law, no vehicle pair amplified a disturbance (0 of 200 pairs, in each of three variants). |
| Does it work on curved roads? | Six vehicles stayed within 0.73 m of their path on S-curves and hairpins, including one run with a 3 s blackout. |
| Do the manoeuvres work with every controller? | Eight scenarios × six controllers: all 48 passed (election, rejoin, traffic, cascading faults and others). |

<p align="center">
  <img src="docs/assets/chrono-join-traffic.gif" alt="A vehicle joining the platoon in the middle of simulated highway traffic" width="560">
  <br><sub>Joining the platoon in highway traffic, in Project Chrono (sped up).</sub>
</p>

Code, stored results and figure scripts: [`simulation/`](simulation/README.md).

## Hardware

| Item | Detail |
|---|---|
| Robots | 3 × Waveshare 6-wheel UGV rover |
| Computer | Raspberry Pi 5 (4 GB) on every rover, 10 Hz control loop |
| Motor controller | ESP32, with its own watchdog that cuts the motors about 3 s after commands stop |
| Sensors | 360° 2D LiDAR (STL-19P / LD19), 6-axis IMU, wheel encoders |
| V2V link | UDP messages at 10 Hz over a local Wi-Fi access point |
| Operating point | 0.22 m/s cruise, 0.90 m standstill gap plus a 0.5 s time gap |

Automated tests confirm that the rover code gives the same outputs as the simulation code before it runs on the robots.

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/assets/chart-blackout-dark.svg">
    <img src="docs/assets/chart-blackout-light.svg" alt="Two stacked line charts from one rover run. The age of the V2V message climbs to 2.5 s during a blackout while the clear gap to the rover ahead stays between 0.88 m and 1.04 m, well above the 0.35 m stop limit. The rover changes from CACC to LiDAR ACC and back." width="640">
  </picture>
  <br><sub>One real run (<code>p8_fbon_bo25_s1</code>, first follower): V2V goes silent for 2.5 s, the rover switches to its LiDAR (shaded), and the gap holds.</sub>
</p>

| Test | Result on the rovers |
|---|---|
| **V2V blackout** (20 runs) | With the LiDAR fallback, 10 of 10 runs finished. Without it, all 10 stopped on the V2V timeout. |
| **False V2V data** (6 runs) | A false position or speed from the leader was detected in 0.21–0.36 s. |
| **String stability** (5 paired runs) | The string-stable law passed on less of the leader's speed dip than the baseline in all 5 pairs. |
| **Leader election** (9 runs) | 12 of 12 takeovers went to the front-most surviving rover. None of the 18 short link dropouts caused a false election. |
| **Joining** (6 runs) | A third rover was admitted at the rear in all 6 runs, on good and degraded links. |
| **Road rules** (6 runs) | With the rules on, the platoon stopped 2.4–2.9 cm before the line and 0.72–0.73 m from an obstacle (target 0.75 m). |
| **Lift fault** | A rover lifted by hand was detected in 6 of 8 attempts. This one still needs work. |

<details>
<summary><b>More hardware measurements</b></summary>

| Capability | Result |
|---|---|
| Stale-sensor watchdogs | A frozen LiDAR stream stopped the rover in 465–504 ms (limit 500 ms). A silent V2V link stopped the follower in 612 ± 8 ms (limit 600 ms). The ESP32 watchdog cut the motors 2.99–3.07 s after commands stopped. |
| V2V link quality | 0 % packet loss and ±7.8 ms jitter between two stationary rovers. |
| Distance-keeping platoon | Over 3 m with the first distance controller: final gap errors −1.3 cm (R2) and +5.2 cm (R3) against a 1.00 m target. |
| Baseline CACC | Over 3 m: RMS gap error 5.4 cm (R2) and 6.3 cm (R3), with no collisions, serial errors or V2V timeouts. The offline simulation of the same run gave 1.3 cm. |
| Event-triggered V2V | About 45 % fewer transmissions on a good link, in one early run. On a degraded link (100 ms delay, 5 % loss) the message age crossed the 0.6 s limit and the platoon stopped in every attempt. |
| Link-aware envelope | Under a delay ramp from 0 to 0.3 s, the leader slowed from 0.231 to 0.158–0.178 m/s and recovered; the time gap went 0.5 → 1.2 → 0.5 s. |
| Adaptive gap + prediction | Kept 7–13 cm more distance when the leader slowed down. |
| Real Wi-Fi outages | Network-wide outages of 0.76–1.0 s occurred about 3.6 times per hour of driving. |

</details>

Rover software, campaigns and analysed results: [`lab_kit/`](lab_kit/README.md). Validation and calibration reports: [`reports/`](reports).

## Quick start

```bash
git clone https://github.com/madhureddy25/ros2-adaptive-platooning.git
cd ros2-adaptive-platooning
```

**Try the simulation code.** No simulator needed:

```bash
cd simulation
pip install numpy scipy matplotlib pandas
python parse_suite.py                      # rebuilds the scenario results from the stored logs
python test_fallback3.py                   # tests the sensor fallback
```

New Chrono runs need PyChrono 10.0.0; see [`simulation/README.md`](simulation/README.md).

**Test the rover code.** No robots needed, only the Python standard library. From the repository root:

```bash
cd lab_kit
python tests/test_equivalence.py           # rover control laws give the same outputs as the simulation code
python tests/test_rover_closed_loop.py     # three rovers, every strategy, normal link and blackout
python tests/test_topology.py              # leader election
python tests/test_lab_sil.py               # real rover program against simulated rovers (slower)
```

**Drive the rovers.** Follow [`lab_kit/LAB_RUNBOOK.md`](lab_kit/LAB_RUNBOOK.md).

> [!WARNING]
> This code drives real motors. Start with the wheels off the ground, then one follower, then all three rovers, and keep the emergency stop within reach.

## Repository structure

```text
├── simulation/          Project Chrono simulation, surrogate model, tests, results, figure scripts
├── lab_kit/             current rover software and lab tools (start here for hardware)
│   ├── platoonx_ctrl/     control laws, adaptive gap, envelope, fallback, V2V link
│   ├── rover_lab/         drivers, safety, leader election, joining, road rules
│   ├── laptop/            operator tools, test campaigns, analysis
│   ├── sil/               software-in-the-loop platoon
│   ├── hw_tests/          pre-flight, link, LiDAR and compute checks
│   ├── tests/             unit, equivalence, closed-loop and software-in-the-loop tests
│   └── lab_results/       analysed results of each campaign
├── reports/             validation and calibration reports, rover specification
├── logs/                milestone logs
├── docs/assets/         images used on this page
└── rover/  gui/  platoonx_ctrl/  tests/     first-generation code, kept for the early milestones
```

<details>
<summary><b>Logins for the first-generation GUIs</b></summary>

The GUIs in `gui/` also need `paramiko` and `websocket-client`. Rover logins are not stored in the current code. Copy `gui/rover_secrets.example.json` to `gui/rover_secrets.json` (ignored by git) and fill it in, or set `PLATOONX_SSH_USER`, `PLATOONX_SSH_PASS` and `PLATOONX_R3_TOKEN`.

</details>

## Known limits

- **Scale.** Rover runs are indoors, a few metres long, at 0.22 m/s. They validate the control logic and its timing, not full-size vehicle dynamics.
- **One access point.** All rover messages pass through one Wi-Fi access point. In software-in-the-loop, a network-wide outage during an election produced two leaders. Each rover still kept its distance by LiDAR, but cooperation was lost. A fix is designed, not yet built.
- **No lateral control.** Rovers can drift sideways, by up to 27 cm while a rover was joining, towards the edge of the LiDAR's forward view.
- **Lift detection.** Two of eight hand lifts were missed.
- **Event-triggered V2V.** It has no margin for lost messages under the 0.6 s limit unless the longest silence is kept to 0.15 s.

**Next:** the leader-election fix, direct rover-to-rover radio, lateral control, and longer and faster runs.

## Citation

The article is submitted to *Control Engineering Practice*. Until it is published, please cite the archived code and data. The DOI is reserved and becomes active when the Zenodo record is published.

```bibtex
@misc{platoonx2026,
  author    = {Reddy, B. Madhu Sudhana and Srinivaas, A. and Raju, Gunasunderi and Sakthivel, N. R.},
  title     = {{PLATOON-X}: code, results and rover logs for information-age-aware cooperative platooning under {V2V} degradation},
  year      = {2026},
  publisher = {Zenodo},
  doi       = {10.5281/zenodo.25756570}
}
```

**Licence.** The `simulation/` folder: MIT for code, CC BY 4.0 for data and documents ([details](simulation/LICENSE.txt)). No licence has been set for the rest of the repository yet.

**Author.** [@madhureddy25](https://github.com/madhureddy25), M.Tech research on cooperative vehicle platooning, Amrita Vishwa Vidyapeetham, Coimbatore.
