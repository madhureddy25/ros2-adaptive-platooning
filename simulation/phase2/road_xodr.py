# -*- coding: utf-8 -*-
"""
phase2/road_xodr.py  --  OpenDRIVE (.xodr) roads, the automotive standard used by CARLA, esmini, VTD.

Reads the plan view of each road (geometry types: line, arc, spiral = clothoid, poly3, paramPoly3),
the lane widths of the first lane section, the lane offset, the traffic rule (RHT/LHT) and the
road-to-road links, then builds ONE continuous RoadPath for the route you choose:
    --xodr file.xodr                       longest road, following its successor links
    --xodr file.xodr --xodr-road 1,2,5     these roads in this order
Elevation / superelevation are not used (the Chrono terrain is flat); junction connecting roads are
followed only when you list them explicitly.

write_sample(path) creates phase2/roads/sample_curvy.xodr (two linked roads, all five geometry types)
so the parser can be tested without downloading anything.
"""
from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET

import numpy as np

from .road import RoadPath


def _f(el, k, d=0.0):
    try:
        return float(el.get(k, d))
    except (TypeError, ValueError):
        return d


def parse_xodr(path):
    root = ET.parse(path).getroot()
    roads = {}
    for r in root.findall("road"):
        rid = r.get("id")
        pv = r.find("planView")
        geoms = []
        for g in (pv.findall("geometry") if pv is not None else []):
            kids = list(g)
            if not kids:
                continue
            c = kids[0]
            geoms.append({"s": _f(g, "s"), "x": _f(g, "x"), "y": _f(g, "y"), "hdg": _f(g, "hdg"),
                          "length": _f(g, "length"), "type": c.tag,
                          "p": {k: (v if k == "pRange" else _f(c, k)) for k, v in c.attrib.items()}})
        lanes = {"left": [], "right": [], "offset": 0.0}
        ln = r.find("lanes")
        if ln is not None:
            lo = ln.find("laneOffset")
            if lo is not None:
                lanes["offset"] = _f(lo, "a")
            sec = ln.find("laneSection")
            if sec is not None:
                for side in ("left", "right"):
                    el = sec.find(side)
                    if el is None:
                        continue
                    for lane in el.findall("lane"):
                        w = lane.find("width")
                        lanes[side].append((int(lane.get("id")), lane.get("type", "driving"),
                                            _f(w, "a", 3.5) if w is not None else 3.5))
        link = {}
        lk = r.find("link")
        if lk is not None:
            for kind in ("predecessor", "successor"):
                e = lk.find(kind)
                if e is not None:
                    link[kind] = (e.get("elementType"), e.get("elementId"), e.get("contactPoint", "start"))
        vmax = None
        ty = r.find("type")
        if ty is not None and ty.find("speed") is not None:
            sp = ty.find("speed")
            try:
                v = float(sp.get("max"))
                unit = sp.get("unit", "m/s")
                vmax = v / 3.6 if unit == "km/h" else (v * 0.44704 if unit == "mph" else v)
            except (TypeError, ValueError):
                vmax = None
        roads[rid] = {"id": rid, "length": _f(r, "length"), "junction": r.get("junction", "-1"),
                      "rule": (r.get("rule") or "RHT").upper(), "geoms": geoms, "lanes": lanes,
                      "link": link, "vmax": vmax, "name": r.get("name") or f"road {rid}"}
    return {"roads": roads}


def _sample_geom(g, ds=0.5):
    """Points (x, y) along one plan-view geometry, start and end included."""
    t, x0, y0, h0, L = g["type"], g["x"], g["y"], g["hdg"], max(g["length"], 1e-9)
    p = g["p"]
    n = max(2, int(math.ceil(L / ds)) + 1)
    if t == "line" or (t == "arc" and abs(p.get("curvature", 0.0)) < 1e-12):
        s = np.linspace(0.0, L, n)
        return np.c_[x0 + s * math.cos(h0), y0 + s * math.sin(h0)]
    if t == "arc":
        k = p["curvature"]
        s = np.linspace(0.0, L, n)
        return np.c_[x0 + (np.sin(h0 + k * s) - math.sin(h0)) / k, y0 - (np.cos(h0 + k * s) - math.cos(h0)) / k]
    if t == "spiral":
        c0, c1 = p.get("curvStart", 0.0), p.get("curvEnd", 0.0)
        m = max(50, int(L / 0.02))
        h = L / m
        xs, ys, x, y = [x0], [y0], x0, y0
        for j in range(m):
            sm = (j + 0.5) * h
            th = h0 + c0 * sm + (c1 - c0) * sm * sm / (2.0 * L)
            x += h * math.cos(th)
            y += h * math.sin(th)
            xs.append(x)
            ys.append(y)
        idx = np.linspace(0, m, n).round().astype(int)
        return np.c_[np.array(xs)[idx], np.array(ys)[idx]]
    if t in ("poly3", "paramPoly3"):
        if t == "poly3":
            a, b, c, d = (p.get(k, 0.0) for k in ("a", "b", "c", "d"))

            def uv(q):
                return q, a + b * q + c * q * q + d * q ** 3
            # local u such that the curve length equals L
            us = np.linspace(0.0, L * 1.5, 3000)
            u, v = uv(us)
            arc = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(u), np.diff(v)))])
            qmax = float(np.interp(L, arc, us))
            q = np.linspace(0.0, qmax, n)
        else:
            aU, bU, cU, dU = (p.get(k, 0.0) for k in ("aU", "bU", "cU", "dU"))
            aV, bV, cV, dV = (p.get(k, 0.0) for k in ("aV", "bV", "cV", "dV"))
            pr = str(p.get("pRange", "normalized"))
            qmax = L if pr == "arcLength" else 1.0

            def uv(q):
                return (aU + bU * q + cU * q * q + dU * q ** 3, aV + bV * q + cV * q * q + dV * q ** 3)
            q = np.linspace(0.0, qmax, n)
        u, v = uv(q)
        ch, sh = math.cos(h0), math.sin(h0)
        return np.c_[x0 + u * ch - v * sh, y0 + u * sh + v * ch]
    raise ValueError(f"unsupported geometry type '{t}'")


def road_points(rd, ds=0.5):
    pts = []
    for g in sorted(rd["geoms"], key=lambda g: g["s"]):
        P = _sample_geom(g, ds)
        if pts and np.hypot(*(P[0] - pts[-1][-1])) < 1e-3:
            P = P[1:]
        pts.append(P)
    return np.vstack(pts) if pts else np.zeros((0, 2))


def _route_ids(xd, road_ids=None, follow_links=True):
    R = xd["roads"]
    if road_ids:
        ids = [str(i) for i in road_ids]
        bad = [i for i in ids if i not in R]
        if bad:
            raise KeyError(f"road id(s) {bad} not in the file (have {sorted(R)[:20]})")
        return [(i, False) for i in ids]
    cand = [r for r in R.values() if r["junction"] in ("-1", None)] or list(R.values())
    first = max(cand, key=lambda r: r["length"])
    route, seen, rid, rev = [(first["id"], False)], {first["id"]}, first["id"], False
    while follow_links:
        lk = R[rid]["link"].get("predecessor" if rev else "successor")
        if not lk or lk[0] != "road" or lk[1] not in R or lk[1] in seen:
            break
        rid, rev = lk[1], (lk[2] == "end")
        route.append((rid, rev))
        seen.add(rid)
    return route


def route_from_xodr(path_or_xd, road_ids=None, follow_links=True, ds=0.5, traffic=None):
    """Build the RoadPath (reference line shifted by the lane offset). Returns (RoadPath, info)."""
    xd = parse_xodr(path_or_xd) if isinstance(path_or_xd, str) else path_or_xd
    R = xd["roads"]
    route = _route_ids(xd, road_ids, follow_links)
    pieces = []
    for rid, rev in route:
        P = road_points(R[rid], ds=min(ds, 0.5))
        off = R[rid]["lanes"]["offset"]
        if abs(off) > 1e-9 and len(P) > 1:            # constant lane offset: shift the centre lane
            d = np.gradient(P, axis=0)
            nrm = np.c_[-d[:, 1], d[:, 0]] / np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-9)[:, None]
            P = P + off * nrm
        if rev:
            P = P[::-1]
        if pieces:
            gap = float(np.hypot(*(P[0] - pieces[-1][-1])))
            if gap > 2.0 and float(np.hypot(*(P[-1] - pieces[-1][-1]))) < gap:
                P = P[::-1]                           # listed road runs the other way: flip it
            P = P[1:] if float(np.hypot(*(P[0] - pieces[-1][-1]))) < 1e-3 else P
        pieces.append(P)
    xy = np.vstack(pieces)
    r0 = R[route[0][0]]
    rule = r0["rule"]
    tr = traffic or ("left" if rule == "LHT" else "right")
    drive_side = "left" if tr == "left" else "right"
    lanes_drv = [w for (lid, typ, w) in r0["lanes"][drive_side] if typ == "driving"]
    lw = lanes_drv[0] if lanes_drv else 3.5
    nl = max(1, len([1 for (_, typ, _) in r0["lanes"]["left"] if typ == "driving"]))
    nr = max(1, len([1 for (_, typ, _) in r0["lanes"]["right"] if typ == "driving"]))
    closed = len(route) > 1 and float(np.hypot(*(xy[-1] - xy[0]))) < 1.0
    road = RoadPath(xy, ds=ds, closed=closed, name=f"OpenDRIVE: {r0['name']}", lane_width=lw,
                    lanes_left=nl, lanes_right=nr, traffic=tr, speed_limit=r0["vmax"], source="opendrive",
                    meta={"route": route, "rule": rule})
    info = {"roads": [r for r, _ in route], "length_m": round(road.length, 1), "rule": rule,
            "lane_width": lw, "lanes": f"{nl}+{nr}", "vmax_mps": r0["vmax"]}
    return road, info


# ------------------------------------------------------------------------- sample file

def _end_pose(g):
    P = _sample_geom(g, ds=0.05)
    d = P[-1] - P[-2]
    return float(P[-1, 0]), float(P[-1, 1]), math.atan2(d[1], d[0])


def write_sample(path):
    """Two linked roads using every geometry type (line, spiral, arc, paramPoly3, poly3)."""
    prog1 = [("line", 120.0, {}), ("spiral", 40.0, {"curvStart": 0.0, "curvEnd": 1 / 120.0}),
             ("arc", 110.0, {"curvature": 1 / 120.0}), ("spiral", 40.0, {"curvStart": 1 / 120.0, "curvEnd": 0.0}),
             ("line", 80.0, {}),
             ("paramPoly3", 60.0, {"aU": 0.0, "bU": 60.0, "cU": 0.0, "dU": 0.0,
                                   "aV": 0.0, "bV": 0.0, "cV": 9.0, "dV": -6.0, "pRange": "normalized"})]
    prog2 = [("spiral", 30.0, {"curvStart": 0.0, "curvEnd": -1 / 60.0}), ("arc", 70.0, {"curvature": -1 / 60.0}),
             ("spiral", 30.0, {"curvStart": -1 / 60.0, "curvEnd": 0.0}), ("line", 150.0, {}),
             ("poly3", 80.0, {"a": 0.0, "b": 0.0, "c": 0.0006, "d": -0.000005})]

    def build(prog, x, y, h):
        out, s = [], 0.0
        for typ, L, prm in prog:
            g = {"s": s, "x": x, "y": y, "hdg": h, "length": L, "type": typ, "p": dict(prm)}
            out.append(g)
            x, y, h = _end_pose(g)
            s += L
        return out, (x, y, h), s

    g1, end1, L1 = build(prog1, 0.0, 0.0, 0.0)
    g2, _, L2 = build(prog2, *end1)

    def geom_xml(g):
        attrs = " ".join(f'{k}="{v:.10g}"' if not isinstance(v, str) else f'{k}="{v}"' for k, v in g["p"].items())
        return (f'      <geometry s="{g["s"]:.6f}" x="{g["x"]:.6f}" y="{g["y"]:.6f}" hdg="{g["hdg"]:.9f}" '
                f'length="{g["length"]:.6f}">\n        <{g["type"]} {attrs}/>\n      </geometry>\n')

    lanes = ('    <lanes>\n      <laneSection s="0">\n'
             '        <left><lane id="2" type="shoulder" level="false"><width sOffset="0" a="1.0" b="0" c="0" d="0"/></lane>\n'
             '              <lane id="1" type="driving" level="false"><width sOffset="0" a="3.5" b="0" c="0" d="0"/></lane></left>\n'
             '        <center><lane id="0" type="none" level="false"/></center>\n'
             '        <right><lane id="-1" type="driving" level="false"><width sOffset="0" a="3.5" b="0" c="0" d="0"/></lane>\n'
             '               <lane id="-2" type="shoulder" level="false"><width sOffset="0" a="1.0" b="0" c="0" d="0"/></lane></right>\n'
             '      </laneSection>\n    </lanes>\n')
    txt = ['<?xml version="1.0" encoding="UTF-8"?>\n<OpenDRIVE>\n'
           '  <header revMajor="1" revMinor="6" name="PLATOON-X sample" version="1.0" date="2026-11-28"/>\n',
           f'  <road name="Ridge Road" length="{L1:.6f}" id="1" junction="-1" rule="RHT">\n'
           '    <link><successor elementType="road" elementId="2" contactPoint="start"/></link>\n'
           '    <type s="0" type="rural"><speed max="60" unit="km/h"/></type>\n    <planView>\n',
           *[geom_xml(g) for g in g1], '    </planView>\n', lanes, '  </road>\n',
           f'  <road name="Valley Road" length="{L2:.6f}" id="2" junction="-1" rule="RHT">\n'
           '    <link><predecessor elementType="road" elementId="1" contactPoint="end"/></link>\n'
           '    <type s="0" type="rural"><speed max="60" unit="km/h"/></type>\n    <planView>\n',
           *[geom_xml(g) for g in g2], '    </planView>\n', lanes, '  </road>\n</OpenDRIVE>\n']
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write("".join(txt))
    return path
