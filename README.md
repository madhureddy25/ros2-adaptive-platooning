# PLATOON-X: Multi-UGV Autonomous Platooning

Validated hardware controllers, simulation-equivalent longitudinal control stack, operator E-Stop GUI, validation reports, and milestone run logs for the 3-rover PLATOON-X fleet (**R1**, **R2**, **R3**).

## Repository Layout

```text
platoonx_repo/
├── platoonx_ctrl/   # Pure-Python simulation-equivalent CACC/DMPC/Consensus/FTC/MARL/ACC stack
├── rover/           # On-rover hardware nodes (p4_distance_platoon.py, p5_platoon_controller.py, rover_ai_layer.py, lidar_module.py)
├── gui/             # Desktop Control & UDP Emergency Stop GUI (p4_estop_gui.py)
├── tests/           # Offline closed-loop & equivalence verification tests
├── reports/         # Phase validation reports (P3, P4)
└── logs/            # Curated milestone validation logs
```

## Quick Verification

```bash
python rover/p4_distance_platoon.py test
python rover/p5_platoon_controller.py test
python tests/test_rover_closed_loop.py
```

