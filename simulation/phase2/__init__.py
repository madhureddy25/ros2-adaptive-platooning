# -*- coding: utf-8 -*-
"""
PLATOON-X Phase 2 - the platoon on real, curved roads (ADDITIVE).

The Phase-1 longitudinal stack (frozen src/ CACC + V2V, strategy_adapter, the adaptive time-gap law,
ACC fallback, scenarios A..12B, EMV) is used AS-IS and never modified. Phase 2 adds:
  road.py       road geometry: built-in curved roads (clothoid design), resampling, projection,
                lanes, curvature speed limits, 3-D road meshes
  road_osm.py   any real road from OpenStreetMap (.osm file or download by bounding box)
  road_xodr.py  OpenDRIVE (.xodr) road files (line / arc / spiral / poly3 / paramPoly3)
  fleet.py      the platoon: N identical HMMWVs (size, limits, Chrono model)
  control.py    lateral control (pure pursuit / Stanley), arc-length CACC, adaptive gap, curve speed cap
  kinematic.py  fast twin (bicycle model + actuator lags) - same controllers, runs anywhere
Runner: chrono_p2_road.py (project root).
"""
__version__ = "2.0.0"
