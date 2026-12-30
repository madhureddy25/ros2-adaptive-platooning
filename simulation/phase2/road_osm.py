# -*- coding: utf-8 -*-
"""
phase2/road_osm.py  --  drive ANY real road from OpenStreetMap.

Two ways to get the data (both on your machine):
  1. openstreetmap.org -> zoom to the road -> "Export" -> "Manually select a different area" -> Export
     -> saves map.osm.  Then:   --osm-file map.osm --osm-name "NH 181"
  2. Let this module download the bounding box through the public Overpass API (needs internet):
        --osm-bbox SOUTH,WEST,NORTH,EAST --osm-name "Mettupalayam Road"
     (decimal degrees; keep the box small, a few km, for a fast download)

What it does: reads the ways tagged highway=*, picks the road you name (name= or ref= tag, or a way id,
or the longest road in the file), CHAINS its pieces end-to-end into one continuous route, converts
latitude/longitude to local metres (east, north) around the first point, and smooths the polyline
(OSM roads are straight segments with sharp corners; real roads are smooth) before building a RoadPath.
"""
from __future__ import annotations

import math
import os
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET

import numpy as np

from .road import RoadPath

EARTH_R = 6371008.8
DRIVABLE = ("motorway", "motorway_link", "trunk", "trunk_link", "primary", "primary_link", "secondary",
            "secondary_link", "tertiary", "tertiary_link", "unclassified", "residential", "living_street",
            "service", "road")
OVERPASS_URL = "https://overpass-api.de/api/interpreter"


def parse_osm(path):
    """Parse an .osm XML file -> {"nodes": {id: (lat, lon)}, "ways": {id: {"nodes": [...], "tags": {...}}}}."""
    root = ET.parse(path).getroot()
    nodes, ways = {}, {}
    for el in root:
        if el.tag == "node":
            try:
                nodes[int(el.get("id"))] = (float(el.get("lat")), float(el.get("lon")))
            except (TypeError, ValueError):
                pass
        elif el.tag == "way":
            nds = [int(nd.get("ref")) for nd in el.findall("nd")]
            tags = {t.get("k"): t.get("v") for t in el.findall("tag")}
            ways[int(el.get("id"))] = {"nodes": nds, "tags": tags}
    return {"nodes": nodes, "ways": ways}


def fetch_overpass(bbox, out_path, timeout=90, url=OVERPASS_URL):
    """Download all drivable roads in bbox=(south, west, north, east) to out_path (.osm). Internet needed."""
    s, w, n, e = [float(v) for v in bbox]
    if not (s < n and w < e):
        raise ValueError("bbox must be SOUTH,WEST,NORTH,EAST with south<north and west<east")
    if (n - s) * (e - w) > 0.05:
        raise ValueError("bbox too large (> ~25 km x 25 km); choose a smaller area around the road")
    hw = "|".join(DRIVABLE)
    q = (f'[out:xml][timeout:{int(timeout)}];'
         f'(way["highway"~"^({hw})$"]({s},{w},{n},{e}););(._;>;);out body;')
    data = urllib.parse.urlencode({"data": q}).encode("utf-8")
    req = urllib.request.Request(url, data=data, headers={"User-Agent": "PLATOON-X-thesis/2.0"})
    with urllib.request.urlopen(req, timeout=timeout + 30) as r:
        body = r.read()
    if b"<osm" not in body[:2000]:
        raise RuntimeError("Overpass did not return OSM XML (server busy?) - try again or use --osm-file")
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    with open(out_path, "wb") as f:
        f.write(body)
    return out_path


def latlon_to_xy(lat, lon, lat0, lon0):
    """Local east/north metres around (lat0, lon0) (equirectangular; error < 0.1 % over a few km)."""
    x = math.radians(lon - lon0) * EARTH_R * math.cos(math.radians(lat0))
    y = math.radians(lat - lat0) * EARTH_R
    return x, y


def _ways_for(osm, way_id=None, name=None, highway=None):
    W = osm["ways"]
    if way_id is not None:
        ids = [int(w) for w in (way_id if isinstance(way_id, (list, tuple)) else [way_id])]
        missing = [i for i in ids if i not in W]
        if missing:
            raise KeyError(f"way id(s) {missing} not in the file")
        return ids
    cand = []
    for wid, w in W.items():
        hw = w["tags"].get("highway")
        if hw is None or (highway and hw not in highway) or (not highway and hw not in DRIVABLE):
            continue
        if name:
            key = name.strip().lower()
            if not any(key in (w["tags"].get(t) or "").lower() for t in ("name", "ref", "name:en", "official_name")):
                continue
        cand.append(wid)
    if not cand:
        raise KeyError(f"no drivable way matches name='{name}'" if name else "no drivable ways in the file")
    return cand


def _way_len(osm, wid):
    N = osm["nodes"]
    pts = [N[n] for n in osm["ways"][wid]["nodes"] if n in N]
    return sum(_hav(pts[i], pts[i + 1]) for i in range(len(pts) - 1))


def _hav(a, b):
    la1, lo1, la2, lo2 = map(math.radians, (a[0], a[1], b[0], b[1]))
    h = math.sin((la2 - la1) / 2) ** 2 + math.cos(la1) * math.cos(la2) * math.sin((lo2 - lo1) / 2) ** 2
    return 2 * EARTH_R * math.asin(min(1.0, math.sqrt(h)))


def chain_ways(osm, wids):
    """Join ways that share end nodes into the LONGEST continuous node sequence."""
    W = osm["ways"]
    ends = {}
    for wid in wids:
        nds = W[wid]["nodes"]
        if len(nds) < 2:
            continue
        ends.setdefault(nds[0], []).append(wid)
        ends.setdefault(nds[-1], []).append(wid)
    best = []
    wlen = {w: _way_len(osm, w) for w in wids}
    starts = [n for n, ws in ends.items() if len(ws) == 1] or list(ends)
    for start in starts[:200]:
        used, seq, node = set(), [start], start
        while True:
            nxt = [w for w in ends.get(node, []) if w not in used]
            if not nxt:
                break
            w = max(nxt, key=lambda k: wlen.get(k, 0.0))
            used.add(w)
            nds = W[w]["nodes"]
            nds = nds if nds[0] == node else nds[::-1]
            seq.extend(nds[1:])
            node = nds[-1]
            if node == start:
                break
        if len(seq) > len(best):
            best = seq
    return best


def route_from_osm(osm_or_path, way_id=None, name=None, highway=None, ds=1.0, smooth_m=10.0,
                   traffic="right", lane_width=None):
    """Build a RoadPath for a real road. Returns (RoadPath, info dict)."""
    osm = parse_osm(osm_or_path) if isinstance(osm_or_path, str) else osm_or_path
    wids = _ways_for(osm, way_id, name, highway)
    if way_id is None and name is None:              # no name: take the longest single way, then extend it
        wids = sorted(wids, key=lambda w: _way_len(osm, w), reverse=True)[:1]
        tag = osm["ways"][wids[0]]["tags"]
        same = tag.get("name") or tag.get("ref")
        if same:
            wids = _ways_for(osm, name=same)
    seq = chain_ways(osm, wids)
    N = osm["nodes"]
    pts_ll = [N[n] for n in seq if n in N]
    if len(pts_ll) < 2:
        raise ValueError("the selected road has fewer than 2 known nodes")
    lat0, lon0 = pts_ll[0]
    xy = np.array([latlon_to_xy(la, lo, lat0, lon0) for la, lo in pts_ll])
    tags = osm["ways"][wids[0]]["tags"]
    lanes = 2
    try:
        lanes = max(1, int(str(tags.get("lanes", "2")).split(";")[0]))
    except ValueError:
        pass
    oneway = tags.get("oneway", "no") in ("yes", "1", "true")
    lw = lane_width
    if lw is None:
        try:
            lw = float(str(tags.get("width")).split()[0]) / lanes
        except (TypeError, ValueError, IndexError):
            lw = 3.5
        lw = min(4.5, max(2.75, lw))
    vlim = None
    ms = tags.get("maxspeed")
    if ms:
        try:
            v = float(ms.split()[0])
            vlim = v * (0.44704 if "mph" in ms else 1 / 3.6)
        except ValueError:
            pass
    closed = len(seq) > 3 and seq[0] == seq[-1]
    if closed:
        xy = xy[:-1]
    label = tags.get("name") or tags.get("ref") or f"way {wids[0]}"
    lanes_left = 0 if oneway else max(1, lanes // 2)
    lanes_right = lanes if oneway else max(1, lanes - lanes_left)
    if oneway:
        traffic = "right"                             # one-way: drive the first lane on the right edge
    road = RoadPath(xy, ds=ds, closed=closed, name=f"OSM: {label}", smooth_m=smooth_m, lane_width=lw,
                    lanes_left=lanes_left, lanes_right=lanes_right, traffic=traffic, speed_limit=vlim,
                    source="osm", meta={"ways": wids, "nodes": len(seq), "origin_latlon": (lat0, lon0),
                                        "highway": tags.get("highway"), "oneway": oneway})
    info = {"ways": len(wids), "nodes": len(seq), "length_m": round(road.length, 1), "name": label,
            "origin": (round(lat0, 6), round(lon0, 6)), "lanes": lanes, "lane_width": round(lw, 2),
            "maxspeed_mps": None if vlim is None else round(vlim, 2), "oneway": oneway}
    return road, info


def list_roads(osm_or_path, top=25):
    """Named drivable roads in a file, longest first: [(name, ways, length_m, highway)]."""
    osm = parse_osm(osm_or_path) if isinstance(osm_or_path, str) else osm_or_path
    agg = {}
    for wid, w in osm["ways"].items():
        hw = w["tags"].get("highway")
        if hw not in DRIVABLE:
            continue
        nm = w["tags"].get("name") or w["tags"].get("ref") or f"(unnamed way {wid})"
        a = agg.setdefault(nm, [0, 0.0, hw])
        a[0] += 1
        a[1] += _way_len(osm, wid)
    rows = sorted(((k, v[0], round(v[1], 1), v[2]) for k, v in agg.items()), key=lambda r: -r[2])
    return rows[:top]
