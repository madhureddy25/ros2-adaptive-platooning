# PLATOON-X Phase 2 — the platoon on real, curved roads (six identical HMMWVs)

Phase 1 (straight road, longitudinal only) is **kept as it is**: no Phase-1 file is modified. Phase 2
imports the frozen pieces read-only (`src/` CACC + V2V, `strategy_adapter`, `acc_fallback`,
`range_sensor`) and adds the road and the steering. **The platoon is six identical HMMWVs** (the Phase-1
vehicle); `--n` changes the count.

## Run it (VS Code terminal, `chrono_env`, project root)

```powershell
python phase2/check_fleet_chrono.py                                  # FIRST: does the HMMWV model drive in your Chrono?
python phase2/tests/test_phase2.py                                   # self-test (32 checks), ~2 min, no Chrono
python chrono_p2_road.py --kinematic --road full_route               # fast twin + figure (seconds)
python chrono_p2_road.py --watch --road s_curves                     # Project Chrono, 3-D window
python chrono_p2_road.py --watch --road s_curves --duration 120      # shorter Chrono run
python chrono_p2_road.py --watch --road hairpins --view top          # bird's-eye view of the whole platoon
python chrono_p2_road.py --watch --road s_curves --strategy sscacc   # the string-stable CACC
python chrono_p2_road.py --watch --road s_curves --n 4               # four HMMWVs instead of six
python chrono_p2_road.py --list-roads                                # all built-in roads
```

A Chrono run prints a progress line every 10 s of simulated time (Chrono is slower than real time). **Ctrl+C**
stops the run and still prints the summary, the string-stability monitor and writes the CSV/JSON (verdict marked
"partial run"). After every run the **string-stability monitor** prints the car-to-car gain of each pair
(`p2_road_<road>_ss_monitor.json`). In Chrono runs the **M3 RAG advisor** answers (print-only) when the leader
enters a tight curve, a car's lateral error exceeds 0.5 m, a V2V blackout starts, ACC fallback engages, or the
monitor finds a pair amplifying (`--no-advisory` to switch off; `--advise` adds them to a `--kinematic` run).

Real roads:

```powershell
# OpenDRIVE (sample file shipped: two linked roads, every geometry type)
python chrono_p2_road.py --watch --xodr phase2/roads/sample_curvy.xodr
# OpenStreetMap: openstreetmap.org -> Export -> map.osm, then pick the road by name
python chrono_p2_road.py --list-roads --osm-file map.osm
python chrono_p2_road.py --watch --osm-file map.osm --osm-name "Mettupalayam Road" --traffic left
# ...or let it download a small area (SOUTH,WEST,NORTH,EAST in degrees; internet needed)
python chrono_p2_road.py --watch --osm-bbox 11.30,76.78,11.36,76.86 --osm-name "NH 181" --traffic left
```
(The bbox numbers above are only a format example — use the corners of the area you exported.)

## What drives the cars

| Layer | What it does |
|---|---|
| Road (`road.py`, `road_osm.py`, `road_xodr.py`) | reference line, lanes, curvature, curve speed limits, 3-D road mesh |
| Leader | follows the road's curve speed profile; in **train** mode it also respects the curves under every follower (with identical vehicles the 80 %-of-the-weakest rule is simply 80 % of the HMMWV limits) |
| Followers, longitudinal | frozen Phase-1 CACC on **arc length** (gap = bumper to bumper along the road), CHRONO-6 adaptive time gap (floor `h_min` = 0.5 s), CHRONO-6B delay compensation, predecessor feed-forward, ACC fallback on the range sensor when V2V is dark > 0.5 s, curve speed cap. With `--strategy sscacc`: string-stable CACC, every car broadcasts its commanded acceleration, proven floor (0 for identical cars, so the 0.5 s class floor applies), no delay compensation |
| Everyone, lateral | pure pursuit on the rear axle (`--lateral stanley` for Stanley); look-ahead grows with speed; steering gain calibrated online from the measured wheel angle |
| Platoon (`fleet.py`) | N identical HMMWVs (`HMMWV_Full`), default 6, `--n` to change |

## PASS criteria printed after each run
no collision · min bumper gap ≥ 2 m · max lateral error ≤ 0.75 m (≤ 1.2 m on roads with R < 40 m) ·
max lateral acceleration ≤ 2.6 m/s². Outputs: `p2_road_<road>.csv`, `_summary.json` (and a `.png` for `--kinematic`).

## Safety nets (added 2026-11-28 after the first sscacc Chrono run)
- **Vehicle setup**: the HMMWV gets the SHAFTS engine / automatic-shafts transmission / AWD / Pitman-arm settings
  (the proven Phase-1 configuration) and is checked for a powertrain before the platoon is built.
- **Stuck-vehicle check**: a car asked to accelerate for 3 s that stays below 0.2 m/s with room ahead stops the
  run with a clear message (verdict FAIL: "every vehicle can drive").
- **Collision guard** (all strategies): on the range sensor, never accelerate towards a car closer than 3 m and
  brake hard enough to stop any closing 1 m before contact. Inactive in normal following.
- **sscacc predecessor check**: the commanded acceleration a car broadcasts is compared with what it achieves;
  a persistent shortfall limits the positive feed-forward to what it really does.

## Limits
- Terrain is flat: no elevation, banking or grade (OpenDRIVE elevation is ignored).
- The range sensor reads the along-road distance to the car ahead; no field-of-view loss in tight bends, no occlusion.
- An OSM/OpenDRIVE route is one road; no intersections, traffic lights or other traffic yet.
- OSM roads are polylines; they are smoothed (10 m) before driving — check the route summary.
- String stability (PLATOON-X_String_Stability.md): the default follower law (frozen CACC, predecessor feed-forward,
  delay compensation) is NOT strictly string stable - it amplifies at 1-1.5 rad/s (kinematic twin: worst pair
  1.08-1.23). `--strategy sscacc` is provably string stable in the linear model (worst pair <= 0.99 in the twin);
  with identical cars its proven floor is 0 (Theorem 3a), so the HMMWV class floor 0.5 s applies on every pair.
- The HMMWV `h_min` (0.5 s) and the class lag `tau` (0.25 s, kinematic twin) are engineering assumptions, not identified from Chrono.
- The kinematic twin is for quick checks only; the Chrono run is the result.
