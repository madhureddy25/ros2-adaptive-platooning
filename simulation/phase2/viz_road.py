# -*- coding: utf-8 -*-
"""
phase2/viz_road.py  --  3-D look of a CURVED road in Chrono (render-only; never touches physics).

The physics ground is one flat RigidTerrain patch. On top of it (1-3 cm) we lay:
  * the asphalt road surface: an OBJ ribbon that follows the road's reference line (UV-mapped, tiled
    asphalt texture), lanes + 0.5 m shoulders;
  * lane markings: solid white edge lines, dashed centre line between the directions (+ dashed lane
    dividers on multi-lane roads);
  * trees and kilometre-style posts along both sides, kept clear of every part of the road (so a
    hairpin or loop never gets a tree on the asphalt).
OBJ files are written to phase2/_runtime/ (regenerated each run, safe to delete).
"""
from __future__ import annotations

import math
import os
import random

import numpy as np

RUNTIME = os.path.join(os.path.dirname(os.path.abspath(__file__)), "_runtime")


def _first(mod, *names):
    for n in names:
        if hasattr(mod, n):
            return getattr(mod, n)
    return None


class RoadScenery:
    def __init__(self, chrono, system, road, texture=None, trees=True, seed=11, tag="road"):
        self.ch, self.system, self.road = chrono, system, road
        self.Vec = _first(chrono, "ChVector3d", "ChVectorD")
        self.Frame = _first(chrono, "ChFramed", "ChFrameD")
        self.Color = _first(chrono, "ChColor")
        self.Mat = _first(chrono, "ChVisualMaterial")
        self.n_shapes = 0
        self.ok = False
        self.tag = tag
        try:
            self.body = self._fixed_body()
            self._surface(texture)
            self._markings()
            if trees:
                self._trees(seed)
            self.ok = True
            print(f"[road-viz] {road.name}: surface + markings + {self.n_shapes} shapes")
        except Exception as e:
            print("[road-viz] off:", e)

    # ------------------------------------------------------------------ helpers
    def _fixed_body(self):
        b = self.ch.ChBody()
        b.SetFixed(True)
        try:
            b.EnableCollision(False)
        except Exception:
            pass
        self.system.AddBody(b)
        return b

    def _mat(self, col, texture=None, emissive=False):
        if self.Mat is None or self.Color is None:
            return None
        m = self.Mat()
        try:
            m.SetDiffuseColor(self.Color(*col))
            m.SetAmbientColor(self.Color(col[0] * 0.7, col[1] * 0.7, col[2] * 0.7))
            if emissive and hasattr(m, "SetEmissiveColor"):
                m.SetEmissiveColor(self.Color(col[0] * 0.25, col[1] * 0.25, col[2] * 0.25))
            if texture:
                m.SetKdTexture(texture)
        except Exception:
            pass
        return m

    def _mesh(self, obj_path, col, texture=None, emissive=False):
        Tri = _first(self.ch, "ChTriangleMeshConnected")
        try:
            mesh = Tri.CreateFromWavefrontFile(obj_path, True, True)
        except Exception:
            mesh = Tri()
            mesh.LoadWavefrontMesh(obj_path, True, True)
        shp = self.ch.ChVisualShapeTriangleMesh()
        try:
            shp.SetMesh(mesh, False)
        except Exception:
            shp.SetMesh(mesh)
        try:
            shp.SetMutable(False)
        except Exception:
            pass
        m = self._mat(col, texture, emissive)
        if m is not None:
            shp.AddMaterial(m)
        self.body.AddVisualShape(shp, self.Frame(self.Vec(0, 0, 0)))
        self.n_shapes += 1

    def _add(self, shape, x, y, z, col):
        m = self._mat(col)
        if m is not None:
            shape.AddMaterial(m)
        self.body.AddVisualShape(shape, self.Frame(self.Vec(x, y, z)))
        self.n_shapes += 1

    # ------------------------------------------------------------------ parts
    def _surface(self, texture):
        r = self.road
        left = r.lanes_left * r.lane_width + 0.5
        right = -(r.lanes_right * r.lane_width + 0.5)
        f = r.ribbon_obj(os.path.join(RUNTIME, f"{self.tag}_surface.obj"), left, right, step=2.0, z=0.015,
                         uv_tile=6.0)
        self._mesh(f, (0.95, 0.95, 0.95) if texture else (0.30, 0.30, 0.32), texture)

    def _markings(self):
        r = self.road
        white = (0.96, 0.96, 0.94)
        lw = r.lane_width
        edges = [r.lanes_left * lw, -r.lanes_right * lw]
        for k, off in enumerate(edges):
            self._mesh(r.dashed_obj(os.path.join(RUNTIME, f"{self.tag}_edge{k}.obj"), off, width=0.15,
                                    z=0.025, solid=True), white, emissive=True)
        if r.lanes_left > 0 and r.lanes_right > 0:      # centre line between the two directions
            self._mesh(r.dashed_obj(os.path.join(RUNTIME, f"{self.tag}_centre.obj"), 0.0, width=0.15,
                                    dash=4.0, gap=8.0, z=0.025), white, emissive=True)
        for k in range(1, r.lanes_right):               # lane dividers, own direction
            self._mesh(r.dashed_obj(os.path.join(RUNTIME, f"{self.tag}_r{k}.obj"), -k * lw, z=0.025), white, True)
        for k in range(1, r.lanes_left):
            self._mesh(r.dashed_obj(os.path.join(RUNTIME, f"{self.tag}_l{k}.obj"), k * lw, z=0.025), white, True)

    def _trees(self, seed):
        r = self.road
        rng = random.Random(seed)
        Cyl = _first(self.ch, "ChVisualShapeCylinder")
        Sph = _first(self.ch, "ChVisualShapeSphere")
        Box = _first(self.ch, "ChVisualShapeBox")
        if Cyl is None or Sph is None:
            return
        half = max(r.lanes_left, r.lanes_right) * r.lane_width + 0.5
        pts = r.xy[::4]
        greens = [(0.18, 0.42, 0.16), (0.22, 0.48, 0.18), (0.15, 0.36, 0.14), (0.26, 0.50, 0.20)]
        s = 10.0
        while s < r.length - 5.0:
            x, y, h = r.pose(s)
            nx, ny = -math.sin(h), math.cos(h)
            for side in (1.0, -1.0):
                d = half + rng.uniform(5.0, 14.0)
                tx, ty = x + side * d * nx, y + side * d * ny
                if float(np.min(np.hypot(pts[:, 0] - tx, pts[:, 1] - ty))) < half + 4.0:
                    continue                             # would stand on another part of the road
                ht = rng.uniform(3.0, 6.5)
                try:
                    self._add(Cyl(0.18, ht), tx, ty, ht / 2.0, (0.36, 0.25, 0.16))
                    self._add(Sph(rng.uniform(1.6, 2.6)), tx, ty, ht + 0.6, rng.choice(greens))
                except Exception:
                    return
            if Box is not None and int(s) % 100 < 22:    # white roadside post (helps read speed on screen)
                px, py = x - (half + 0.9) * nx, y - (half + 0.9) * ny
                try:
                    self._add(Box(0.12, 0.12, 1.0), px, py, 0.5, (0.95, 0.95, 0.95))
                except Exception:
                    pass
            s += rng.uniform(18.0, 30.0)
