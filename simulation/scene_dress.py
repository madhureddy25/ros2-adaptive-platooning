#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scene_dress.py (v2) - WATCH-ONLY / RENDER-ONLY graphics layer for the PLATOON-X Chrono scenarios.

What it gives the headed runs (everything below was checked against the Project Chrono 9.0.1
sources: ChVisualSystemIrrlicht, ChVehicleVisualSystemIrrlicht, the PyChrono SWIG interface,
and the Chrono::Sensor OptiX engine):

  IRRLICHT (live window, --watch)
  * prepare_vis()  before Initialize(): anti-aliasing on, Chrono's engine/gear stats panel off
  * light_vis()    after Initialize(): custom sky box (textures/sky_platoonx: clouds + distant hills),
                   a directional SUN + a cool directional FILL light and a scene ambient.
                   Directional lights have no distance fall-off, so the whole 1.8 km road stays
                   lit. (Chrono's AddTypicalLights() = two point lights at (30,+-30,80) with a 280 m
                   radius -> the platoon drove out of the light after ~300 m: the "dim" look.)
  * scenery        3-lane road markings, paved + gravel shoulders, guard rails, street lights,
                   ~300 trees (cylinder trunk + sphere canopies), all on ONE fixed, non-colliding body
  * live markers   V2V link dots between vehicles (green NORMAL / amber WARNING / red CRITICAL,
                   blinking red when the link is dark), status beacons above vehicles
  * labels         floating 3-D text above each vehicle (ISceneManager.addTextSceneNode; PyChrono
                   does not wrap IGUIElement, so GUI text boxes cannot be updated from Python)
  * caption        live status line in the window title bar (IrrlichtDevice.setWindowCaption)
  * FrameRecorder  JPG frames (q=95) + captions.tsv + meta.json -> make_mp4.py builds the MP4

  CHRONO::SENSOR (ray-traced cinematic, --cinematic)
  * CinemaCam      OptiX path-traced camera (real shadows, PBR materials, anti-aliasing via
                   super-sampling, optional global illumination + fog) on an invisible rig whose
                   pose is driven by a smoothed "director" (drone / side / chase / front / orbit).
                   Frames are pulled with ChFilterRGBA8Access, flipped (OpenGL bottom-up buffer)
                   and saved as JPG only inside the requested time window.

PURELY VISUAL, by construction: every body added here is fixed and non-colliding; nothing here
reads or writes controller state (the scenario PASSES display values in); everything is created
only for headed / cinematic runs, so headless and Monte-Carlo results are unchanged.
Defensive across Chrono versions: every call is guarded and degrades silently.
This module never imports pychrono itself (the scenario hands over its modules), except
pychrono.irrlicht / pychrono.sensor inside the features that need them.
"""
import json
import math
import os
import random

NORMAL, WARNING, CRITICAL = "NORMAL", "WARNING", "CRITICAL"

HERE = os.path.dirname(os.path.abspath(__file__))
TEX = os.path.join(HERE, "textures")

# colour keys -> RGB (0..1)
_COL = {
    "green": (0.10, 0.85, 0.25),
    "amber": (1.00, 0.72, 0.05),
    "red":   (0.95, 0.12, 0.10),
    "blue":  (0.15, 0.45, 1.00),
    "gold":  (1.00, 0.84, 0.00),
    "white": (0.95, 0.95, 0.95),
}
# label text colours (0..255): bright, readable over road / grass
_LBL = {
    "green": (120, 255, 150), "amber": (255, 214, 70), "red": (255, 105, 95),
    "blue": (130, 185, 255), "gold": (255, 230, 90), "white": (245, 245, 245),
}
_BAND2KEY = {NORMAL: "green", WARNING: "amber", CRITICAL: "red"}
_MODE2KEY = {"CACC": "green", "BLEND": "amber", "ACC": "red",
             "GOLD": "gold", "FAULT": "red", "YIELD": "amber"}

_HIDE_Z = -80.0          # parked height for hidden marker bodies
_DOT_Z = 1.55            # height of the V2V link dots
_BEACON_Z = 2.45         # height of the status beacons (kept BELOW the ~3.0 m chase camera: at 3.1 m the
                         # camera flew inside the beacon of the car behind -> a full-screen green window)
_BEACON_SIZE = 0.36      # beacon cube edge (m)
_CAM_CLEAR = {"beacon": 1.2, "dot": 0.7}   # hide a marker when the camera is closer than this (m)
_LABEL_Z = 4.4           # height of the floating labels
_LABEL_ID0 = 91700       # Irrlicht scene-node ids used for labels


def _first(mod, *names):
    for n in names:
        if mod is not None and hasattr(mod, n):
            return getattr(mod, n)
    return None


def _qz(a):
    return (math.cos(a / 2), 0.0, 0.0, math.sin(a / 2))


def _qx(a):
    return (math.cos(a / 2), math.sin(a / 2), 0.0, 0.0)


def _qy(a):
    return (math.cos(a / 2), 0.0, math.sin(a / 2), 0.0)


def _qmul(a, b):
    a0, a1, a2, a3 = a
    b0, b1, b2, b3 = b
    return (a0 * b0 - a1 * b1 - a2 * b2 - a3 * b3,
            a0 * b1 + a1 * b0 + a2 * b3 - a3 * b2,
            a0 * b2 - a1 * b3 + a2 * b0 + a3 * b1,
            a0 * b3 + a1 * b2 - a2 * b1 + a3 * b0)


def band_key(band, age=None):
    """Colour key for a link band (or, if band is None, classified from the information age)."""
    if band in _BAND2KEY:
        return _BAND2KEY[band]
    if age is None:
        return "green"
    return "green" if age < 0.12 else ("amber" if age < 0.25 else "red")


# --------------------------------------------------------------------------------------
# terrain textures
# --------------------------------------------------------------------------------------
_PREFER = {
    "road":   ["asphalt_hq.jpg", "asphalt.bmp"],
    "ground": ["grass_hq.jpg", "grass.bmp"],
    "gravel": ["gravel_hq.jpg"],
}
_KEYWORDS = {
    "road":   ["asphalt", "concrete", "pave", "tarmac"],
    "ground": ["grass", "rock", "sand", "dirt", "desert", "soil", "gravel"],
    "gravel": ["gravel", "rock", "sand"],
}
_FALLBACK = {"road": (0.30, 0.30, 0.32), "ground": (0.36, 0.52, 0.24), "gravel": (0.50, 0.47, 0.42)}


def texture_file(kind):
    """Best texture file for 'road' / 'ground' / 'gravel' (project HQ textures first)."""
    for fn in _PREFER.get(kind, []):
        p = os.path.join(TEX, fn)
        if os.path.isfile(p):
            return p
    return None


def texture_patch(chrono, patch, kind, sx, sy):
    """Texture a RigidTerrain patch. kind: 'road' | 'ground' | 'gravel'. Returns the file used."""
    cands = []
    p = texture_file(kind)
    if p:
        cands.append(p)
    bases = []
    try:
        bases = [chrono.GetChronoDataFile("terrain/textures/"),
                 chrono.GetChronoDataFile("textures/"),
                 chrono.GetChronoDataFile("vehicle/terrain/textures/")]
    except Exception:
        pass
    for base in bases:
        if os.path.isdir(base):
            imgs = [f for f in os.listdir(base) if f.lower().endswith((".jpg", ".jpeg", ".png", ".bmp"))]
            pick = next((f for kw in _KEYWORDS.get(kind, []) for f in imgs if kw in f.lower()), None)
            if pick:
                cands.append(os.path.join(base, pick))
    for path in cands:
        try:
            patch.SetTexture(path, sx, sy)
            return os.path.basename(path)
        except Exception:
            pass
    try:
        patch.SetColor(chrono.ChColor(*_FALLBACK.get(kind, (0.5, 0.5, 0.5))))
    except Exception:
        pass
    return None


# --------------------------------------------------------------------------------------
class SceneDress:
    """Scenery + live markers. Create INSIDE the watch/cinematic branch, after the vehicles exist
    and BEFORE the Irrlicht vis / sensor manager are created.

    Irrlicht order:  prepare_vis(vis) -> vis.Initialize() -> light_vis(vis) -> AttachVehicle/BindAll
                     -> attach_vis(vis) -> per render frame: update(...)
    """

    def __init__(self, chrono, system, x0, x1, road_width=16.0, n_vehicles=3, n_links=2,
                 dots_per_link=9, scenery=True, lane_lines=(-2.0, 2.0), edge_lines=(-6.0, 6.0),
                 seed=7, buffer=None, side_start=None, markings=True, visual_ground=False):
        self.ok = False
        self._chrono = chrono
        self._labels = {}
        self._labels_ok = True
        self._smgr = self._font = self._irr = self._dev = None
        self._cap_last = None
        self._cap_t = -1e9
        self._vis = None
        self._cam_api = None
        self._want_shadows = False
        self.n_shapes = 0
        try:
            self.Vec = _first(chrono, 'ChVector3d', 'ChVectorD')
            self.Quat = _first(chrono, 'ChQuaterniond', 'ChQuaternionD')
            self.Frame = _first(chrono, 'ChFramed', 'ChFrameD')
            self.Box = _first(chrono, 'ChVisualShapeBox', 'ChBoxShape')
            self.Cyl = _first(chrono, 'ChVisualShapeCylinder', 'ChCylinderShape')
            self.Sph = _first(chrono, 'ChVisualShapeSphere', 'ChSphereShape')
            self.Color = _first(chrono, 'ChColor')
            self.Mat = _first(chrono, 'ChVisualMaterial')
            if None in (self.Vec, self.Frame, self.Box):
                raise RuntimeError("chrono visual API not found")
            self.system = system
            self.ndots = int(dots_per_link)
            self.x0, self.x1, self.W = float(x0), float(x1), float(road_width)
            self._rng = random.Random(seed)
            # where the roadside (gravel, rails, lights, trees) begins on the +y / -y side
            self.side_start = {1.0: self.W / 2.0, -1.0: self.W / 2.0}
            if side_start:
                self.side_start.update({float(k): float(v) for k, v in side_start.items()})
            deco = self._fixed_body()
            if visual_ground:                              # render-only grass plain (no terrain patch)
                L = self.x1 - self.x0
                gtex = texture_file("ground")
                self._box_on(deco, L, 1200.0, 0.02, 0.5 * (self.x0 + self.x1), 0.0, -0.045,
                             (0.95, 0.95, 0.95) if gtex else _FALLBACK["ground"], texture=gtex,
                             tex_scale=(L / 6.0, 200.0))
            if scenery:
                if markings:
                    self._markings(deco, lane_lines, edge_lines)
                if buffer:
                    self._buffer(deco, buffer[0], buffer[1])
                self._shoulders_and_rails(deco)
                self._streetlights(deco)
                self._trees(deco)
            # dynamic markers: link dots + beacons (pre-coloured sets, moved per frame)
            self._dots = []
            for _ in range(int(n_links)):
                self._dots.append({k: [self._marker(0.24, k, emissive=True) for _ in range(self.ndots)]
                                   for k in ("green", "amber", "red", "blue")})
            self._beacons = []
            for _ in range(int(n_vehicles)):
                self._beacons.append({k: self._marker(_BEACON_SIZE, k, emissive=True)
                                      for k in ("green", "amber", "red", "gold")})
            self.ok = True
            print("[dress] scenery shapes: %d" % self.n_shapes)
        except Exception as e:
            print("[scene_dress] disabled:", e)

    # ---------- body / shape helpers ----------
    def _fixed_body(self):
        b = self._chrono.ChBody()
        for n in ('SetFixed', 'SetBodyFixed'):
            if hasattr(b, n):
                getattr(b, n)(True)
                break
        for n in ('EnableCollision', 'SetCollide'):
            if hasattr(b, n):
                try:
                    getattr(b, n)(False)
                    break
                except Exception:
                    pass
        (self.system.AddBody if hasattr(self.system, 'AddBody') else self.system.Add)(b)
        return b

    def _mat(self, col, emissive=False, ambient=0.6, spec=None, texture=None, tex_scale=None):
        if self.Mat is None or self.Color is None:
            return None
        try:
            m = self.Mat()
            if hasattr(m, 'SetDiffuseColor'):
                m.SetDiffuseColor(self.Color(*col))
            if hasattr(m, 'SetAmbientColor'):
                m.SetAmbientColor(self.Color(col[0] * ambient, col[1] * ambient, col[2] * ambient))
            if spec is not None and hasattr(m, 'SetSpecularColor'):
                m.SetSpecularColor(self.Color(spec, spec, spec))
            if emissive and hasattr(m, 'SetEmissiveColor'):
                m.SetEmissiveColor(self.Color(*col))
            if texture and hasattr(m, 'SetKdTexture'):
                m.SetKdTexture(texture)
                if tex_scale and hasattr(m, 'SetTextureScale'):
                    try:
                        m.SetTextureScale(float(tex_scale[0]), float(tex_scale[1]))
                    except Exception:
                        pass
            return m
        except Exception:
            return None

    def _add(self, body, shape, px, py, pz, col, emissive=False, rot=None, **mk):
        m = self._mat(col, emissive, **mk) if col is not None else None
        try:
            if m is not None and hasattr(shape, 'AddMaterial'):
                shape.AddMaterial(m)
            elif col is not None and self.Color is not None and hasattr(shape, 'SetColor'):
                shape.SetColor(self.Color(*col))
        except Exception:
            pass
        try:
            if rot is None:
                body.AddVisualShape(shape, self.Frame(self.Vec(px, py, pz)))
            else:
                body.AddVisualShape(shape, self.Frame(self.Vec(px, py, pz), self.Quat(*rot)))
        except Exception:
            try:
                body.AddVisualShape(shape, self.Frame(self.Vec(px, py, pz), self.Quat(*(rot or (1, 0, 0, 0)))))
            except Exception:
                return
        self.n_shapes += 1

    def _box_on(self, body, lx, ly, lz, px, py, pz, col, emissive=False, rot=None, **mk):
        try:
            try:
                b = self.Box(lx, ly, lz)
            except Exception:
                b = self.Box()
                b.GetBoxGeometry().Size = self.Vec(lx / 2.0, ly / 2.0, lz / 2.0)
        except Exception:
            return
        self._add(body, b, px, py, pz, col, emissive, rot=rot, **mk)

    def _cyl_on(self, body, r, h, px, py, pz, col, rot=None, **mk):
        """Cylinder (Chrono 9: axis = Z, centred; rot turns it). Falls back to a box."""
        if self.Cyl is not None:
            try:
                self._add(body, self.Cyl(r, h), px, py, pz, col, rot=rot, **mk)
                return
            except Exception:
                pass
        self._box_on(body, 2 * r, 2 * r, h, px, py, pz, col, rot=rot, **mk)

    def _sph_on(self, body, r, px, py, pz, col, **mk):
        if self.Sph is not None:
            try:
                self._add(body, self.Sph(r), px, py, pz, col, **mk)
                return
            except Exception:
                pass
        self._box_on(body, 1.6 * r, 1.6 * r, 1.6 * r, px, py, pz, col, **mk)

    def _marker(self, size, colour_key, emissive=False):
        b = self._fixed_body()
        self._box_on(b, size, size, size, 0, 0, 0, _COL[colour_key], emissive)
        try:
            b.SetPos(self.Vec(0.0, 0.0, _HIDE_Z))
        except Exception:
            pass
        return b

    def _marker_sized(self, dims, col, emissive=True):
        """A free (fixed, non-colliding) body with one box of the given size/colour, parked hidden."""
        b = self._fixed_body()
        self._box_on(b, dims[0], dims[1], dims[2], 0, 0, 0, col, emissive)
        try:
            b.SetPos(self.Vec(0.0, 0.0, _HIDE_Z))
        except Exception:
            pass
        return b

    def park(self, body):
        try:
            body.SetPos(self.Vec(0.0, 0.0, _HIDE_Z))
        except Exception:
            pass

    # ---------- static scenery ----------
    def _markings(self, deco, lane_lines, edge_lines):
        L = max(10.0, self.x1 - self.x0)
        cx = 0.5 * (self.x0 + self.x1)
        white = (0.93, 0.93, 0.92)
        for ys in edge_lines:                              # solid edge lines
            self._box_on(deco, L, 0.20, 0.012, cx, ys, 0.020, white, ambient=0.8)
        pitch = 12.0                                       # 3 m dash + 9 m gap
        n = int(L / pitch)
        for ys in lane_lines:                              # dashed lane lines
            for k in range(n):
                self._box_on(deco, 3.0, 0.16, 0.012, self.x0 + (k + 0.5) * pitch, ys, 0.020, white, ambient=0.8)

    def _buffer(self, deco, y0, y1):
        """Painted buffer between the platoon lanes and general traffic: double solid lines + chevrons."""
        L = max(10.0, self.x1 - self.x0)
        cx = 0.5 * (self.x0 + self.x1)
        white = (0.93, 0.93, 0.92)
        for ys in (y0 + 0.12, y0 + 0.40, y1 - 0.40, y1 - 0.12):
            self._box_on(deco, L, 0.14, 0.012, cx, ys, 0.020, white, ambient=0.8)
        w = abs(y1 - y0) - 0.8
        ang = math.radians(35.0)
        q = _qz(ang)
        for k in range(int(L / 24.0)):
            x = self.x0 + 12.0 + k * 24.0
            self._box_on(deco, w / math.sin(ang) * 0.95, 0.30, 0.012, x, 0.5 * (y0 + y1), 0.020, white,
                         rot=q, ambient=0.8)

    def add_gantries(self, lane_centers, platoon_lane=None, closed=(), every=400.0, first=150.0,
                     y_min=None, y_max=None, vms=True):
        """Overhead lane-control gantries: green arrow over open lanes, red X over closed ones, a
        white diamond over the platoon (managed) lane and an amber LED message sign."""
        if not self.ok:
            return
        deco = self._fixed_body()
        y_min = (min(lane_centers) - 3.5) if y_min is None else y_min
        y_max = (max(lane_centers) + 3.5) if y_max is None else y_max
        steel = (0.62, 0.64, 0.67)
        dark = (0.06, 0.06, 0.07)
        green = (0.15, 1.0, 0.35)
        red = (1.0, 0.12, 0.10)
        q45, qm45 = _qx(math.radians(45.0)), _qx(math.radians(-45.0))
        x = self.x0 + first
        n = 0
        while x < self.x1 - 50.0:
            for ys in (y_min - 1.2, y_max + 1.2):            # posts
                self._box_on(deco, 0.45, 0.45, 7.6, x, ys, 3.8, steel, spec=0.5)
            span = (y_max + 1.2) - (y_min - 1.2)
            yc = 0.5 * (y_max + y_min)
            self._box_on(deco, 0.50, span, 0.45, x, yc, 7.05, steel, spec=0.5)      # main beam
            self._box_on(deco, 0.25, span, 0.20, x, yc, 7.60, steel, spec=0.5)      # top chord
            for yl in lane_centers:                            # lane-control signal heads (face -X)
                fx = x - 0.35
                zh = 4.95
                self._box_on(deco, 0.10, 0.10, 1.55, x - 0.2, yl, 6.05, steel)      # hanger
                self._box_on(deco, 0.18, 1.15, 1.15, x - 0.2, yl, zh, dark)
                if yl in closed:
                    self._box_on(deco, 0.04, 0.12, 0.95, fx, yl, zh, red, emissive=True, rot=q45)
                    self._box_on(deco, 0.04, 0.12, 0.95, fx, yl, zh, red, emissive=True, rot=qm45)
                else:
                    self._box_on(deco, 0.04, 0.12, 0.62, fx, yl, zh + 0.15, green, emissive=True)
                    self._box_on(deco, 0.04, 0.10, 0.42, fx, yl - 0.13, zh - 0.23, green, emissive=True, rot=q45)
                    self._box_on(deco, 0.04, 0.10, 0.42, fx, yl + 0.13, zh - 0.23, green, emissive=True, rot=qm45)
                if platoon_lane is not None and abs(yl - platoon_lane) < 0.01:     # managed-lane diamond
                    yd = yl - 1.40
                    self._box_on(deco, 0.18, 1.0, 1.0, x - 0.2, yd, zh, dark)
                    self._box_on(deco, 0.04, 0.55, 0.55, fx, yd, zh, (0.96, 0.96, 0.96), emissive=True, rot=q45)
                    self._box_on(deco, 0.05, 0.36, 0.36, fx - 0.01, yd, zh, dark, rot=q45)
            if vms:                                            # LED message sign above the heads
                yv = yc if platoon_lane is None else platoon_lane
                self._box_on(deco, 0.25, 4.8, 1.15, x - 0.2, yv, 6.20, dark)
                self._decal_vms(deco, x - 0.34, yv, 6.20)
            x += every
            n += 1
        return n

    def _decal_vms(self, deco, x, y, z):
        """Amber LED message on the gantry sign (textured quad facing -X)."""
        tex = os.path.join(TEX, "vms_platoon.png")
        if not os.path.isfile(tex):
            return
        w, h = 4.5, 0.95
        quad = [(x, y + w / 2, z - h / 2), (x, y - w / 2, z - h / 2), (x, y - w / 2, z + h / 2), (x, y + w / 2, z + h / 2)]
        self.add_decal(deco, quad, tex, (-1.0, 0.0, 0.0), "vms")

    def add_decal(self, body, quad, texture, normal, name):
        """Textured quad (4 corners in the body frame, counter-clockwise seen from the front:
        bottom-left, bottom-right, top-right, top-left of the image). Uses a tiny OBJ so the UVs are
        exact in both Irrlicht and Chrono::Sensor."""
        try:
            os.makedirs(os.path.join(TEX, "_runtime"), exist_ok=True)
            path = os.path.join(TEX, "_runtime", "decal_%s_%d.obj" % (name, self.n_shapes))
            nx, ny, nz = normal
            with open(path, "w") as f:
                for (vx, vy, vz) in quad:
                    f.write("v %.5f %.5f %.5f\n" % (vx, vy, vz))
                for (u, v) in ((0, 0), (1, 0), (1, 1), (0, 1)):
                    f.write("vt %d %d\n" % (u, v))
                f.write("vn %.4f %.4f %.4f\n" % (nx, ny, nz))
                f.write("f 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n")
            ch = self._chrono
            mesh = None
            Tri = _first(ch, 'ChTriangleMeshConnected')
            try:
                mesh = Tri.CreateFromWavefrontFile(path, True, True)
            except Exception:
                mesh = Tri()
                mesh.LoadWavefrontMesh(path, True, True)
            shp = ch.ChVisualShapeTriangleMesh()
            try:
                shp.SetMesh(mesh, False)
            except Exception:
                shp.SetMesh(mesh)
            try:
                shp.SetMutable(False)
            except Exception:
                pass
            m = self._mat((1.0, 1.0, 1.0), False, ambient=0.75, texture=texture)
            if m is not None:
                shp.AddMaterial(m)
            body.AddVisualShape(shp, self.Frame(self.Vec(0, 0, 0)))
            self.n_shapes += 1
            return True
        except Exception as e:
            if not getattr(self, "_decal_warned", False):
                print("[dress] decals unavailable on this build:", e)
                self._decal_warned = True
            return False

    def _shoulders_and_rails(self, deco):
        L = max(10.0, self.x1 - self.x0)
        cx = 0.5 * (self.x0 + self.x1)
        half = self.W / 2.0
        gtex = texture_file("gravel")
        gcol = (0.95, 0.95, 0.95) if gtex else (0.62, 0.58, 0.52)   # texture carries the colour
        for s in (1.0, -1.0):                              # gravel shoulders beyond the paved road
            half = self.side_start[s]
            self._box_on(deco, L, 2.6, 0.02, cx, s * (half + 1.3), -0.015, gcol,
                         texture=gtex, tex_scale=(L / 3.0, 1.0))
        steel = (0.70, 0.72, 0.74)
        seg = 96.0
        for s in (1.0, -1.0):                              # W-beam guard rails on posts
            rail_y = self.side_start[s] + 3.0
            for k in range(int(L / seg) + 1):
                x = self.x0 + (k + 0.5) * seg
                self._box_on(deco, seg, 0.08, 0.32, x, s * rail_y, 0.62, steel, spec=0.6)
            for k in range(int(L / 12.0) + 1):
                x = self.x0 + k * 12.0
                self._box_on(deco, 0.15, 0.15, 0.80, x, s * (rail_y + 0.08), 0.40, (0.55, 0.57, 0.60))

    def _streetlights(self, deco):
        L = max(10.0, self.x1 - self.x0)
        y = self.side_start[1.0] + 4.2
        for k in range(int(L / 60.0) + 1):
            x = self.x0 + 30.0 + k * 60.0
            self._cyl_on(deco, 0.12, 9.0, x, y, 4.5, (0.52, 0.54, 0.56), spec=0.4)
            self._box_on(deco, 0.16, 2.4, 0.14, x, y - 1.15, 8.92, (0.52, 0.54, 0.56))
            self._box_on(deco, 0.55, 0.85, 0.20, x, y - 2.25, 8.82, (1.0, 0.93, 0.78), emissive=True)

    def _trees(self, deco):
        rng = self._rng
        greens = [(0.16, 0.38, 0.12), (0.20, 0.44, 0.14), (0.24, 0.42, 0.16),
                  (0.13, 0.33, 0.13), (0.28, 0.46, 0.18)]
        bark = (0.36, 0.26, 0.17)
        for band, (ymin0, ymax0, step) in enumerate(((9.0, 20.0, 19.0), (28.0, 70.0, 26.0))):
            for s in (1.0, -1.0):
                ymin, ymax = self.side_start[s] + ymin0, self.side_start[s] + ymax0
                x = self.x0 + rng.uniform(0, step)
                while x < self.x1:
                    y = s * rng.uniform(ymin, ymax)
                    sc = rng.uniform(0.8, 1.35) * (1.0 if band == 0 else 1.15)
                    g = greens[rng.randrange(len(greens))]
                    trunk_h = 2.6 * sc
                    self._cyl_on(deco, 0.22 * sc, trunk_h, x, y, trunk_h / 2.0, bark)
                    if rng.random() < 0.3:                 # conifer: stacked spheres
                        for j, (rr, zz) in enumerate(((1.9, 3.0), (1.45, 4.5), (0.95, 5.8))):
                            self._sph_on(deco, rr * sc, x, y, zz * sc, (g[0] * 0.8, g[1] * 0.85, g[2] * 0.8))
                    else:                                  # broadleaf: 3 overlapping blobs
                        r0 = 2.2 * sc
                        self._sph_on(deco, r0, x, y, trunk_h + r0 * 0.75, g)
                        self._sph_on(deco, r0 * 0.75, x + 0.9 * sc, y + 0.6 * sc, trunk_h + r0 * 1.15,
                                     (g[0] * 1.1, g[1] * 1.08, g[2] * 1.1))
                        self._sph_on(deco, r0 * 0.7, x - 0.8 * sc, y - 0.5 * sc, trunk_h + r0 * 0.9,
                                     (g[0] * 0.9, g[1] * 0.92, g[2] * 0.9))
                    x += step * rng.uniform(0.7, 1.3)

    # ---------- Irrlicht setup ----------
    def prepare_vis(self, vis, stats=False):
        """Call BEFORE vis.Initialize()."""
        for name, arg in (('SetAntialias', True), ('EnableStats', bool(stats))):
            try:
                getattr(vis, name)(arg)
            except Exception:
                pass

    def light_vis(self, vis, shadows=False, sun_elev=48.0, sun_az=35.0):
        """Call AFTER vis.Initialize(); replaces AddSkyBox() + AddTypicalLights()."""
        C = self.Color
        sky = os.path.join(TEX, "sky_platoonx")
        try:
            if os.path.isfile(os.path.join(sky, "sky_lf.jpg")):
                vis.AddSkyBox(sky + os.sep)
            else:
                vis.AddSkyBox()
        except Exception:
            try:
                vis.AddSkyBox()
            except Exception:
                pass
        try:   # sun: warm, from behind-left of the travel direction (lights rear + left faces)
            vis.AddLightDirectional(sun_elev, sun_az, C(0.30, 0.30, 0.33), C(0.35, 0.35, 0.33), C(1.0, 0.96, 0.88))
        except Exception as e:
            print("[dress] sun light failed (%s) - using typical lights" % e)
            try:
                vis.AddTypicalLights()
            except Exception:
                pass
        try:   # fill: cool sky bounce from the opposite side, no specular
            vis.AddLightDirectional(16.0, (sun_az + 180.0) % 360.0, C(0, 0, 0), C(0, 0, 0), C(0.36, 0.40, 0.48))
        except Exception:
            pass
        try:
            import pychrono.irrlicht as irr
            vis.GetSceneManager().setAmbientLight(irr.SColorf(0.33, 0.35, 0.39, 1.0))
        except Exception:
            pass
        if shadows:   # experimental: XEffects shadow map from one high light covering the whole road
            try:
                cx = 0.5 * (self.x0 + self.x1)
                L = max(10.0, self.x1 - self.x0)
                Vec = self.Vec
                px, py, pz = cx - 0.35 * L, -0.45 * L, 0.55 * L
                dist = math.sqrt((cx - px) ** 2 + py ** 2 + pz ** 2)
                # Irrlicht point-light attenuation = radius/d -> radius ~1.6*dist keeps this extra light mild
                vis.AddLightWithShadow(Vec(px, py, pz), Vec(cx, 0, 0), 1.6 * dist, 0.45 * dist, 2.0 * dist,
                                       95.0, 4096, C(0.20, 0.20, 0.20))
                self._want_shadows = True
            except Exception as e:
                print("[dress] shadows unavailable:", e)

    def attach_vis(self, vis):
        """Call AFTER AttachVehicle()/BindAll()."""
        self._vis = vis
        try:
            import pychrono.irrlicht as irr
            self._irr = irr
        except Exception:
            self._irr = None
        try:
            self._smgr = vis.GetSceneManager()
        except Exception:
            self._smgr = None
        self._font = None
        try:
            self._font = vis.GetMonospaceFont()
        except Exception:
            pass
        if self._font is None:
            try:
                self._font = vis.GetGUIEnvironment().getBuiltInFont()
            except Exception:
                self._font = None
        try:
            self._dev = vis.GetDevice()
        except Exception:
            self._dev = None
        if self._want_shadows:
            try:
                vis.EnableShadows()
            except Exception as e:
                print("[dress] EnableShadows failed:", e)

    # ---------- per-frame update ----------
    def _cam_pos(self):
        """Camera position (x, y, z) if this PyChrono exposes it, else None (then nothing is hidden)."""
        if self._cam_api is False:
            return None
        if self._cam_api in (None, "chase"):
            try:
                p = self._vis.GetChaseCamera().GetCameraPos()
                self._cam_api = "chase"
                return (float(p.x), float(p.y), float(p.z))
            except Exception:
                pass
        if self._cam_api in (None, "irr"):
            try:
                c = self._smgr.getActiveCamera().getAbsolutePosition()
                self._cam_api = "irr"
                return (float(c.X), float(c.Y), float(c.Z))
            except Exception:
                pass
        self._cam_api = False
        return None

    @staticmethod
    def _near(cam, x, y, z, r):
        return cam is not None and (cam[0] - x) ** 2 + (cam[1] - y) ** 2 + (cam[2] - z) ** 2 < r * r

    def _hide(self, bodies):
        for b in bodies:
            try:
                b.SetPos(self.Vec(0.0, 0.0, _HIDE_Z))
            except Exception:
                pass

    def _label(self, i, text, xyz, key):
        if not self._labels_ok or self._smgr is None or self._font is None or self._irr is None:
            return
        irr = self._irr
        nid = _LABEL_ID0 + i
        try:
            node = self._smgr.getSceneNodeFromId(nid)
            rec = self._labels.get(i)
            if node is None or rec != (text, key):
                if node is not None:
                    node.remove()
                if text:
                    r, g, b = _LBL.get(key, _LBL["white"])
                    self._smgr.addTextSceneNode(self._font, text, irr.SColor(255, r, g, b), None,
                                                irr.vector3df(*xyz), nid)
                self._labels[i] = (text, key)
            else:
                node.setPosition(irr.vector3df(*xyz))
        except Exception as e:
            self._labels_ok = False
            print("[dress] 3-D labels unavailable on this build:", e)

    def update(self, t, veh_xy, links=None, beacons=None, labels=None, caption=None, hud_text=None):
        """t: sim time.  veh_xy: [(x, y), ...] per vehicle index.
        links:   [(i_from, i_to, band_or_None, age_s, dark_bool) or None, ...]
                 band NORMAL/WARNING/CRITICAL (None -> classified from age); 'blue' = EMV beacon line
        beacons: [(veh_index, 'CACC'|'BLEND'|'ACC'|'GOLD'|'FAULT'|'YIELD'|None), ...]
        labels:  [(veh_index, text, colour_key), ...]   floating text (Irrlicht only)
        caption: status line for the window title bar (Irrlicht only; throttled)."""
        if not self.ok:
            return
        if caption is None and hud_text is not None:          # v1 compatibility
            caption = " | ".join(s.strip() for s in str(hud_text).splitlines()[:3])
        cam = self._cam_pos() if self._vis is not None else None
        try:
            if links is not None:
                for li, sets in enumerate(self._dots):
                    if li >= len(links) or links[li] is None:
                        for k in sets:
                            self._hide(sets[k])
                        continue
                    ia, ib, band, age, dark = links[li]
                    key = "blue" if band == "blue" else band_key(band, age)
                    show = True
                    if dark:
                        key = "red"
                        show = (int(t * 3.3) % 2 == 0)      # blink while the link is dark
                    xa, ya = veh_xy[ia]
                    xb, yb = veh_xy[ib]
                    sgn = 1.0 if xa >= xb else -1.0
                    pa = (xa - sgn * 2.7, ya)               # rear of the front vehicle
                    pb = (xb + sgn * 2.4, yb)               # nose of the rear vehicle
                    for k in sets:
                        if k != key or not show:
                            self._hide(sets[k])
                    if show:
                        n = self.ndots
                        for d, b in enumerate(sets[key]):
                            s = (d + 0.5) / n
                            px, py = pa[0] + s * (pb[0] - pa[0]), pa[1] + s * (pb[1] - pa[1])
                            hid = self._near(cam, px, py, _DOT_Z, _CAM_CLEAR["dot"])
                            b.SetPos(self.Vec(px, py, _HIDE_Z if hid else _DOT_Z))
            if beacons is not None:
                for vi, mode in beacons:
                    if vi >= len(self._beacons):
                        continue
                    sets = self._beacons[vi]
                    key = _MODE2KEY.get(mode)
                    for k, b in sets.items():
                        if key is None or k != key:
                            try:
                                b.SetPos(self.Vec(0.0, 0.0, _HIDE_Z))
                            except Exception:
                                pass
                    if key is not None:
                        x, y = veh_xy[vi]
                        blink = (mode == "FAULT") and (int(t * 3.3) % 2 == 1)
                        hid = blink or self._near(cam, x, y, _BEACON_Z, _CAM_CLEAR["beacon"])
                        sets[key].SetPos(self.Vec(x, y, _HIDE_Z if hid else _BEACON_Z))
        except Exception:
            pass
        if labels is not None:
            for vi, text, key in labels:
                if vi < len(veh_xy):
                    x, y = veh_xy[vi]
                    self._label(vi, text, (x, y, _LABEL_Z), key)
        if caption is not None and self._dev is not None and caption != self._cap_last and t - self._cap_t >= 0.25:
            try:
                self._dev.setWindowCaption(caption)
                self._cap_last, self._cap_t = caption, t
            except Exception:
                self._dev = None


# --------------------------------------------------------------------------------------
def _write_panel_config(outdir, cfg):
    with open(os.path.join(outdir, "telemetry_config.json"), "w", encoding="utf-8") as f:
        json.dump(dict(cfg, type="config"), f)


def fmt(v, unit="", nd=2, signed=False, dash="-"):
    """Format a reading for the sensor table ('-' for missing / NaN)."""
    try:
        if v is None or v != v or v in (float("inf"), float("-inf")):
            return dash
        return ("%+.*f" if signed else "%.*f") % (nd, v) + ((" " + unit) if unit else "")
    except Exception:
        return dash


def level_from_age(age):
    """ok / warn / crit from a V2V information age (s), using the envelope band edges."""
    if age is None or age != age:
        return ""
    return "ok" if age < 0.12 else ("warn" if age < 0.25 else "crit")


class TelemetryLink:
    """Streams telemetry to the pop-up window (sensor_panel.py, separate process) over a pipe.
    Never blocks the simulation for long and never raises: if the window is closed, sending stops."""

    def __init__(self, config, live=True):
        self.p = None
        self.config = dict(config or {}, type="config")
        if not live:
            return
        try:
            import subprocess
            import sys as _sys
            script = os.path.join(HERE, "sensor_panel.py")
            flags = 0
            self.p = subprocess.Popen([_sys.executable, "-u", script], stdin=subprocess.PIPE,
                                      creationflags=flags)
            self._send(self.config)
            print("[panel] sensor & V2V telemetry pop-up started")
        except Exception as e:
            print("[panel] off:", e)
            self.p = None

    def _send(self, msg):
        if self.p is None:
            return
        try:
            self.p.stdin.write((json.dumps(msg, separators=(",", ":")) + "\n").encode("utf-8"))
            self.p.stdin.flush()
        except Exception:
            self.p = None                  # the panel was closed - keep simulating

    def send(self, msg):
        if msg:
            self._send(dict(msg, type="data"))

    def close(self):
        if self.p is None:
            return
        try:
            self._send({"type": "end"})
            self.p.stdin.close()
        except Exception:
            pass
        self.p = None


# --------------------------------------------------------------------------------------
class FrameRecorder:
    """Irrlicht frames -> JPG (q=95) + captions.tsv + meta.json. Call grab(t, caption) right after
    vis.EndScene(); finish() after the run.  Then: python make_mp4.py <dir> <out.mp4>"""

    def __init__(self, vis, outdir, every=1, fps=None, quality=95, panel_config=None):
        self.vis = vis
        self.dir = outdir
        self.every = max(1, int(every))
        self.n_render = 0
        self.n_saved = 0
        self.ok = hasattr(vis, 'WriteImageToFile')
        self._cap = None
        self._tel = None
        try:
            os.makedirs(outdir, exist_ok=True)
            self._cap = open(os.path.join(outdir, "captions.tsv"), "w", encoding="utf-8")
            with open(os.path.join(outdir, "meta.json"), "w") as f:
                json.dump({"fps": (fps / self.every) if fps else None, "source": "irrlicht"}, f)
            if panel_config:
                _write_panel_config(outdir, panel_config)
                self._tel = open(os.path.join(outdir, "telemetry.jsonl"), "w", encoding="utf-8")
        except Exception:
            self.ok = False
        try:
            vis.SetJPEGQuality(int(quality))
        except Exception:
            pass
        if not self.ok:
            print("[rec] WriteImageToFile not available in this Chrono build - recording off")

    def grab(self, t=None, caption="", telemetry=None):
        if not self.ok:
            return
        self.n_render += 1
        if (self.n_render - 1) % self.every:
            return
        name = "frame_%05d.jpg" % self.n_saved
        try:
            self.vis.WriteImageToFile(os.path.join(self.dir, name))
            if self._cap is not None:
                self._cap.write("%s\t%.3f\t%s\n" % (name, t if t is not None else -1.0,
                                                    str(caption).replace("\t", " ").replace("\n", " | ")))
            if self._tel is not None and telemetry:
                self._tel.write(json.dumps(dict(telemetry, frame=name), separators=(",", ":")) + "\n")
            self.n_saved += 1
        except Exception:
            self.ok = False
            print("[rec] frame write failed - recording off")

    def finish(self):
        for f in (self._cap, self._tel):
            try:
                if f is not None:
                    f.close()
            except Exception:
                pass
        if self.n_saved:
            print("[rec] %d frames -> %s" % (self.n_saved, self.dir))
            print("      make the video:  python make_mp4.py %s %s.mp4" % (self.dir, self.dir.rstrip("/\\")))


# --------------------------------------------------------------------------------------
def look_quat(px, py, pz, tx, ty, tz):
    """Quaternion (e0,e1,e2,e3) that turns +X (Chrono::Sensor camera axis, Z up) towards the target."""
    dx, dy, dz = tx - px, ty - py, tz - pz
    n = math.sqrt(dx * dx + dy * dy + dz * dz) or 1.0
    dx, dy, dz = dx / n, dy / n, dz / n
    yaw = math.atan2(dy, dx)
    pitch = -math.asin(max(-1.0, min(1.0, dz)))           # +pitch = nose down (rotation about +Y)
    c1, s1 = math.cos(yaw / 2), math.sin(yaw / 2)
    c2, s2 = math.cos(pitch / 2), math.sin(pitch / 2)
    return (c1 * c2, -s1 * s2, c1 * s2, s1 * c2)           # q = Qz(yaw) * Qy(pitch)


class Director:
    """Smoothed camera director. shot(t) -> view name; pose(view, t, veh_xy) -> (pos, target)."""
    VIEWS = ("drone", "side", "chase", "front", "orbit", "top")

    def __init__(self, view="director", events=None, tau_pos=0.8, tau_tgt=0.4):
        self.view = view
        self.events = events or {}
        self.tp, self.tt = tau_pos, tau_tgt
        self.p = None
        self.q = None
        self.t_last = None

    def shot(self, t):
        if self.view != "director":
            return self.view
        bo = self.events.get("blackout")
        if bo:
            t0 = float(bo[0])
            for (a, b, v) in ((-1e9, t0 - 6.0, "drone"), (t0 - 6.0, t0 + 1.5, "side"),
                              (t0 + 1.5, t0 + 7.0, "chase"), (t0 + 7.0, t0 + 13.0, "front")):
                if a <= t < b:
                    return v
            return "orbit"
        cyc = (("drone", 9.0), ("side", 7.0), ("chase", 7.0), ("front", 6.0), ("orbit", 9.0))
        tt = t % sum(d for _, d in cyc)
        for v, d in cyc:
            if tt < d:
                return v
            tt -= d
        return "drone"

    @staticmethod
    def pose(view, t, veh_xy, focus=None):
        pts = veh_xy if focus is None else [veh_xy[i] for i in focus if i < len(veh_xy)]
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)
        lead = max(pts, key=lambda p: p[0])
        tail = min(pts, key=lambda p: p[0])
        if view == "side":
            return (cx + 2.0, cy - 17.0, 2.6), (cx, cy, 1.2)
        if view == "chase":
            return (tail[0] - 16.0, tail[1] - 2.5, 4.2), (cx + 12.0, cy, 1.2)
        if view == "front":
            return (lead[0] + 24.0, lead[1] + 7.0, 3.0), (cx, cy, 1.0)
        if view == "orbit":
            th = 0.12 * t
            return (cx - 34.0 * math.cos(th), cy - 34.0 * math.sin(th), 11.0), (cx, cy, 1.0)
        if view == "top":
            return (cx - 6.0, cy - 0.5, 55.0), (cx, cy, 0.0)
        return (cx - 30.0, cy - 20.0, 13.0), (cx + 8.0, cy, 0.5)   # drone

    def step(self, t, veh_xy, focus=None):
        p_des, q_des = self.pose(self.shot(t), t, veh_xy, focus)
        if self.p is None:
            self.p, self.q = list(p_des), list(q_des)
        else:
            dt = max(0.0, t - (self.t_last if self.t_last is not None else t))
            ap = 1.0 - math.exp(-dt / self.tp)
            at = 1.0 - math.exp(-dt / self.tt)
            for k in range(3):
                self.p[k] += ap * (p_des[k] - self.p[k])
                self.q[k] += at * (q_des[k] - self.q[k])
        self.t_last = t
        return tuple(self.p), tuple(self.q)


class CinemaCam:
    """Ray-traced (Chrono::Sensor / OptiX) cinematic camera. Construct after all scenery and
    vehicles exist; call step(t, veh_xy, caption) once per physics step (after DoStepDynamics)."""

    def __init__(self, chrono, system, outdir, width=1280, height=720, fps=30.0, hfov=1.10,
                 supersample=2, gi=False, fog=False, live=False, view="director", window=None,
                 events=None, focus=None, quality=92, panel_config=None):
        self.ok = False
        self._tel = None
        self._tel_last = None
        self.dir = outdir
        self.fps = float(fps)
        self.window = window
        self.focus = focus
        self.quality = int(quality)
        self.n_saved = 0
        self._last_ts = None
        self._cap = None
        self.director = Director(view, events)
        try:
            import numpy as np
            import pychrono.sensor as sens
            from PIL import Image
            self._np, self._Image, self.sens = np, Image, sens
        except Exception as e:
            print("[cinema] off - needs pychrono.sensor (NVIDIA OptiX), numpy and Pillow:", e)
            return
        try:
            self.Vec = _first(chrono, 'ChVector3d', 'ChVectorD')
            Vec3f = _first(chrono, 'ChVector3f', 'ChVectorF')
            self.Quat = _first(chrono, 'ChQuaterniond', 'ChQuaternionD')
            self.Frame = _first(chrono, 'ChFramed', 'ChFrameD')
            # invisible camera rig (fixed, no visual model, no collision)
            rig = chrono.ChBody()
            for n in ('SetFixed', 'SetBodyFixed'):
                if hasattr(rig, n):
                    getattr(rig, n)(True)
                    break
            for n in ('EnableCollision', 'SetCollide'):
                if hasattr(rig, n):
                    try:
                        getattr(rig, n)(False)
                        break
                    except Exception:
                        pass
            (system.AddBody if hasattr(system, 'AddBody') else system.Add)(rig)
            self.rig = rig
            mgr = sens.ChSensorManager(system)
            sc = mgr.scene
            # sun = far point light (10 km) with huge range -> parallel rays, sharp soft-edged shadows
            sc.AddPointLight(Vec3f(-4200.0, -5600.0, 7800.0), chrono.ChColor(1.0, 0.95, 0.86), 1.0e5)
            try:
                sc.SetAmbientLight(Vec3f(0.10, 0.115, 0.14))
            except Exception:
                pass
            if fog:
                try:
                    sc.SetFogColor(Vec3f(0.62, 0.70, 0.80))
                    sc.SetFogScatteringFromDistance(6000.0)
                except Exception:
                    pass
            try:
                bg = sens.Background()
                mode = _first(sens, 'BackgroundMode_GRADIENT')
                if mode is not None:
                    bg.mode = mode
                bg.color_zenith = Vec3f(0.10, 0.24, 0.62)
                bg.color_horizon = Vec3f(0.62, 0.70, 0.80)
                sc.SetBackground(bg)
            except Exception:
                pass
            pose = self.Frame(self.Vec(0, 0, 0), self.Quat(1, 0, 0, 0))
            lens = _first(sens, 'PINHOLE', 'CameraLensModelType_PINHOLE')
            cam = None
            tries = []
            if lens is not None:
                tries.append((rig, float(fps), pose, int(width), int(height), float(hfov), int(supersample), lens, bool(gi)))
            tries.append((rig, float(fps), pose, int(width), int(height), float(hfov), int(supersample)))
            tries.append((rig, float(fps), pose, int(width), int(height), float(hfov)))
            for args in tries:
                try:
                    cam = sens.ChCameraSensor(*args)
                    break
                except Exception:
                    cam = None
            if cam is None:
                raise RuntimeError("ChCameraSensor constructor not supported")
            try:
                cam.SetName("platoonx_cinema")
            except Exception:
                pass
            if live:
                try:
                    cam.PushFilter(sens.ChFilterVisualize(int(width), int(height),
                                                          "PLATOON-X  |  Chrono::Sensor ray-traced"))
                except Exception:
                    print("[cinema] live window unavailable")
            cam.PushFilter(sens.ChFilterRGBA8Access())
            mgr.AddSensor(cam)
            self.mgr, self.cam = mgr, cam
            os.makedirs(outdir, exist_ok=True)
            self._cap = open(os.path.join(outdir, "captions.tsv"), "w", encoding="utf-8")
            if panel_config:
                _write_panel_config(outdir, panel_config)
                self._tel = open(os.path.join(outdir, "telemetry.jsonl"), "w", encoding="utf-8")
            with open(os.path.join(outdir, "meta.json"), "w") as f:
                json.dump({"fps": float(fps), "source": "chrono_sensor", "width": int(width),
                           "height": int(height), "supersample": int(supersample), "gi": bool(gi)}, f)
            self.ok = True
            print("[cinema] ray-traced camera ready: %dx%d @ %.0f fps, ss=%d, gi=%s, view=%s -> %s"
                  % (width, height, fps, supersample, gi, view, outdir))
        except Exception as e:
            print("[cinema] off:", e)

    def step(self, t, veh_xy, caption="", telemetry=None):
        if not self.ok:
            return
        if telemetry:
            self._tel_last = telemetry
        try:
            p, tg = self.director.step(t, veh_xy, self.focus)
            q = look_quat(p[0], p[1], p[2], tg[0], tg[1], tg[2])
            self.cam.SetOffsetPose(self.Frame(self.Vec(*p), self.Quat(*q)))
            self.mgr.Update()
            buf = self.cam.GetMostRecentRGBA8Buffer()
            if buf.HasData():
                ts = getattr(buf, "TimeStamp", None)
                if ts is None:                       # no time stamp exposed: at most one frame per period
                    ts = t if (self._last_ts is None or t - self._last_ts >= 0.999 / self.fps) else self._last_ts
                ts = float(ts)
                if ts != self._last_ts:
                    self._last_ts = ts
                    if self.window is None or (self.window[0] <= ts <= self.window[1]):
                        img = self._np.flipud(buf.GetRGBA8Data())[:, :, :3]   # OpenGL bottom-up buffer
                        name = "frame_%05d.jpg" % self.n_saved
                        self._Image.fromarray(self._np.ascontiguousarray(img)).save(
                            os.path.join(self.dir, name), quality=self.quality)
                        if self._cap is not None:
                            self._cap.write("%s\t%.3f\t%s\n" % (name, ts, str(caption).replace("\t", " ")))
                        if self._tel is not None and self._tel_last:
                            self._tel.write(json.dumps(dict(self._tel_last, frame=name), separators=(",", ":")) + "\n")
                        self.n_saved += 1
        except Exception as e:
            self.ok = False
            print("[cinema] stopped:", e)

    def finish(self):
        for f in (self._cap, self._tel):
            try:
                if f is not None:
                    f.close()
            except Exception:
                pass
        if self.n_saved:
            print("[cinema] %d ray-traced frames -> %s" % (self.n_saved, self.dir))
            print("         make the video:  python make_mp4.py %s %s.mp4" % (self.dir, self.dir.rstrip("/\\")))


# ======================================================================================
#  VEHICLE SIGNALS: tail / brake lights, turn indicators, hazard flashers
# ======================================================================================
_PRESET = {   # kind: (front overhang beyond front axle, rear overhang behind rear axle, lamp height) [m]
    "HMMWV": (0.85, 0.80, 0.95), "Sedan": (0.95, 1.05, 0.80), "CityBus": (2.55, 3.10, 1.00),
    "UAZBUS": (1.00, 1.10, 0.95), "AMBULANCE": (1.15, 1.40, 1.00),
}


def _spindle_geom(v, veh):
    """Front/rear axle centres (world x,y), forward unit vector and body half-width from the
    vehicle's spindle positions -> fits any Chrono wheeled model without hard-coded sizes."""
    try:
        L = getattr(veh, "LEFT", 0)
        R = getattr(veh, "RIGHT", 1)
        na = v.GetNumberAxles() if hasattr(v, "GetNumberAxles") else 2
        fl, fr = v.GetSpindlePos(0, L), v.GetSpindlePos(0, R)
        rl, rr = v.GetSpindlePos(na - 1, L), v.GetSpindlePos(na - 1, R)
        front = ((fl.x + fr.x) / 2.0, (fl.y + fr.y) / 2.0)
        rear = ((rl.x + rr.x) / 2.0, (rl.y + rr.y) / 2.0)
        dx, dy = front[0] - rear[0], front[1] - rear[1]
        n = math.hypot(dx, dy) or 1.0
        hw = 0.5 * math.hypot(fl.x - fr.x, fl.y - fr.y) + 0.14
        return front, rear, (dx / n, dy / n), hw
    except Exception:
        return None


class VehicleLights:
    """Render-only lamps for every vehicle: dim tail lights always on, bright brake lights while braking,
    amber turn indicators (explicit, or automatic from lateral motion) and hazard flashers.
    Create BEFORE vis.BindAll(); call update() every render frame."""

    def __init__(self, dress, vehicles, veh, kinds=None):
        self.d = dress
        self.veh = veh
        self.items = []
        self.t_prev = None
        if not getattr(dress, "ok", False):
            return
        for i, v in enumerate(vehicles):
            kind = (kinds[i] if kinds and i < len(kinds) else "HMMWV") or "HMMWV"
            mk = dress._marker_sized
            self.items.append(dict(
                v=v, kind=kind, y=None, hold=0.0, turn=0,
                tail=[mk((0.05, 0.30, 0.15), (0.42, 0.02, 0.02), False) for _ in range(2)],
                brake=[mk((0.07, 0.32, 0.17), (1.0, 0.06, 0.04), True) for _ in range(2)],
                ind=[mk((0.08, 0.15, 0.11), (1.0, 0.60, 0.04), True) for _ in range(4)]))

    def update(self, t, signals=None):
        """signals[i] = dict(brake=bool|None, accel=float|None, turn=-1|0|+1|None, hazard=bool)."""
        if not self.items:
            return
        d = self.d
        Vec = d.Vec
        dt = (t - self.t_prev) if self.t_prev is not None else 0.0
        self.t_prev = t
        blink = (int(t * 2.6) % 2 == 0)                         # ~1.3 Hz flasher
        for i, it in enumerate(self.items):
            g = _spindle_geom(it["v"], self.veh)
            lamps = it["tail"] + it["brake"] + it["ind"]
            if g is None:
                for b in lamps:
                    d.park(b)
                continue
            front, rear, (fx, fy), hw = g
            lx, ly = -fy, fx
            ovf, ovr, hz = _PRESET.get(it["kind"], _PRESET["HMMWV"])
            rx, ry = rear[0] - fx * ovr, rear[1] - fy * ovr
            fxp, fyp = front[0] + fx * ovf, front[1] + fy * ovf
            sig = (signals[i] if signals and i < len(signals) and signals[i] else {})
            yc = 0.5 * (front[1] + rear[1])
            vy = (yc - it["y"]) / dt if (it["y"] is not None and dt > 1e-6) else 0.0
            it["y"] = yc
            turn = sig.get("turn")
            if turn is None:                                    # automatic: lateral motion, held 1 s
                if abs(vy) > 0.30:
                    it["turn"], it["hold"] = (1 if vy > 0 else -1), t + 1.0
                elif t > it["hold"]:
                    it["turn"] = 0
                turn = it["turn"]
            hazard = bool(sig.get("hazard"))
            br = sig.get("brake")
            if br is None:
                a = sig.get("accel")
                br = (a is not None and a == a and a < -0.8)
            for k, sd in enumerate((1.0, -1.0)):
                px, py = rx + lx * sd * (hw - 0.20), ry + ly * sd * (hw - 0.20)
                try:
                    it["tail"][k].SetPos(Vec(px - fx * 0.03, py - fy * 0.03, hz))
                    if br:
                        it["brake"][k].SetPos(Vec(px - fx * 0.06, py - fy * 0.06, hz))
                    else:
                        d.park(it["brake"][k])
                except Exception:
                    pass
            corners = ((fxp, fyp, 1.0), (fxp, fyp, -1.0), (rx, ry, 1.0), (rx, ry, -1.0))   # FL FR RL RR
            for k, (cx, cy, sd) in enumerate(corners):
                on = blink and (hazard or (turn == 1 and sd > 0) or (turn == -1 and sd < 0))
                if on:
                    out = 0.05 if k < 2 else -0.05
                    try:
                        it["ind"][k].SetPos(Vec(cx + lx * sd * (hw - 0.05) + fx * out,
                                                cy + ly * sd * (hw - 0.05) + fy * out, hz + 0.08))
                    except Exception:
                        pass
                else:
                    d.park(it["ind"][k])


# ======================================================================================
#  ONCOMING TRAFFIC (visual only): opposite carriageway + kinematic cars, vans, trucks, buses
# ======================================================================================
_PAINT = [(0.92, 0.92, 0.93), (0.70, 0.72, 0.75), (0.07, 0.07, 0.08), (0.62, 0.06, 0.07),
          (0.09, 0.20, 0.52), (0.33, 0.34, 0.36), (0.07, 0.28, 0.14), (0.85, 0.66, 0.05)]


class GhostTraffic:
    """Busy-road context for the traffic scenarios: an opposite carriageway with oncoming vehicles
    moving kinematically (fixed, non-colliding bodies). They are NOT part of the scenario logic."""

    def __init__(self, dress, lanes=(-24.0, -28.0, -32.0), n=16, seed=11, span=520.0, median_y=-18.0):
        self.d = dress
        self.cars = []
        self.t_prev = None
        self.span = span
        if not getattr(dress, "ok", False):
            return
        rng = random.Random(seed)
        L = dress.x1 - dress.x0
        cx = 0.5 * (dress.x0 + dress.x1)
        deco = dress._fixed_body()
        yc = 0.5 * (min(lanes) + max(lanes))
        width = (max(lanes) - min(lanes)) + 6.0
        atex = texture_file("road")
        dress._box_on(deco, L, width, 0.03, cx, yc, -0.02, (0.95, 0.95, 0.95) if atex else (0.30, 0.30, 0.32),
                      texture=atex, tex_scale=(L / 8.0, width / 8.0))
        white = (0.93, 0.93, 0.92)
        lane_w = abs(lanes[1] - lanes[0]) if len(lanes) > 1 else 4.0
        for k in range(1, len(lanes)):                       # dashed lines between oncoming lanes
            ym = 0.5 * (lanes[k - 1] + lanes[k])
            for j in range(int(L / 12.0)):
                dress._box_on(deco, 3.0, 0.16, 0.012, dress.x0 + (j + 0.5) * 12.0, ym, 0.012, white, ambient=0.8)
        for ye in (max(lanes) + lane_w / 2.0, min(lanes) - lane_w / 2.0):
            dress._box_on(deco, L, 0.20, 0.012, cx, ye, 0.012, white, ambient=0.8)
        conc = (0.78, 0.78, 0.76)                            # concrete median barrier
        dress._box_on(deco, L, 0.60, 0.18, cx, median_y, 0.09, conc)
        dress._box_on(deco, L, 0.22, 0.85, cx, median_y, 0.52, conc)
        for _ in range(n):
            kind = rng.choices(["sedan", "suv", "van", "truck", "bus"], weights=[6, 3, 2, 2, 1])[0]
            body = dress._fixed_body()
            self._build(body, kind, _PAINT[rng.randrange(len(_PAINT))])
            try:
                body.SetRot(dress.Quat(0.0, 0.0, 0.0, 1.0))     # facing -X (oncoming)
            except Exception:
                pass
            self.cars.append(dict(body=body, x=rng.uniform(-span / 2, span / 2), y=rng.choice(lanes),
                                  v=rng.uniform(21.0, 29.0) * (0.8 if kind in ("truck", "bus") else 1.0)))

    def _build(self, b, kind, paint):
        d = self.d
        glass = (0.08, 0.11, 0.14)
        tyre = (0.05, 0.05, 0.05)
        qw = _qx(math.pi / 2.0)
        dims = {"sedan": (4.6, 1.82, 0.62, 0.33), "suv": (4.8, 1.92, 0.78, 0.38),
                "van": (5.3, 2.0, 1.9, 0.36), "truck": (8.6, 2.45, 2.8, 0.50), "bus": (11.6, 2.5, 2.9, 0.50)}
        Lc, W, H, r = dims[kind]
        if kind in ("sedan", "suv"):
            d._box_on(b, Lc, W, H, 0, 0, r * 0.75 + H / 2, paint, spec=0.6)
            d._box_on(b, Lc * 0.50, W - 0.12, H * 0.82, -0.15, 0, r * 0.75 + H + H * 0.41, glass, spec=0.8)
            d._box_on(b, Lc * 0.42, W - 0.16, 0.06, -0.20, 0, r * 0.75 + H + H * 0.82, paint)
            axles = (Lc * 0.30, -Lc * 0.30)
        elif kind == "van":
            d._box_on(b, Lc, W, H, 0, 0, r + H / 2, paint, spec=0.5)
            d._box_on(b, 0.05, W - 0.2, 0.7, Lc / 2 + 0.01, 0, r + H * 0.72, glass)
            d._box_on(b, Lc * 0.55, 0.04, 0.55, Lc * 0.12, W / 2 + 0.005, r + H * 0.74, glass)
            d._box_on(b, Lc * 0.55, 0.04, 0.55, Lc * 0.12, -W / 2 - 0.005, r + H * 0.74, glass)
            axles = (Lc * 0.32, -Lc * 0.30)
        elif kind == "truck":
            d._box_on(b, 2.1, W, 2.4, Lc / 2 - 1.05, 0, r + 1.3, paint, spec=0.5)
            d._box_on(b, 0.05, W - 0.25, 0.9, Lc / 2 + 0.01, 0, r + 1.9, glass)
            d._box_on(b, Lc - 2.4, W + 0.05, H, -1.2, 0, r + 0.25 + H / 2, (0.93, 0.93, 0.93))
            axles = (Lc / 2 - 1.3, -Lc / 2 + 2.2, -Lc / 2 + 1.0)
        else:  # bus
            d._box_on(b, Lc, W, H, 0, 0, r + 0.15 + H / 2, paint, spec=0.5)
            d._box_on(b, Lc * 0.86, W + 0.02, 0.95, -0.3, 0, r + 0.15 + H * 0.66, glass)
            d._box_on(b, 0.05, W - 0.2, 1.3, Lc / 2 + 0.01, 0, r + 0.15 + H * 0.62, glass)
            axles = (Lc / 2 - 2.6, -Lc / 2 + 3.1)
        for ax in axles:
            for sd in (1.0, -1.0):
                d._cyl_on(b, r, 0.26, ax, sd * (W / 2 - 0.12), r, tyre, rot=qw)
        for sd in (1.0, -1.0):
            d._box_on(b, 0.05, 0.32, 0.14, Lc / 2 + 0.02, sd * (W / 2 - 0.30), r + 0.35, (1.0, 0.98, 0.9), emissive=True)
            d._box_on(b, 0.05, 0.30, 0.16, -Lc / 2 - 0.02, sd * (W / 2 - 0.25), r + 0.42, (0.9, 0.05, 0.04), emissive=True)

    def update(self, t, x_focus):
        if not self.cars:
            return
        dt = (t - self.t_prev) if self.t_prev is not None else 0.0
        self.t_prev = t
        half = self.span / 2.0
        for c in self.cars:
            c["x"] -= c["v"] * dt
            rel = c["x"] - x_focus
            if rel < -half:
                c["x"] += self.span
            elif rel > half:
                c["x"] -= self.span
            try:
                c["body"].SetPos(self.d.Vec(c["x"], c["y"], 0.0))
            except Exception:
                pass


# ======================================================================================
#  AMBULANCE (visual only) on the EMV's HMMWV chassis
# ======================================================================================
class Ambulance:
    """Box-body ambulance (cab + patient module) with red stripes, 'AMBULANCE' decals (mirrored on
    the front), Star-of-Life, wheel arches, glass, mirrors and a flashing red/blue light bar.
    The HMMWV body mesh is hidden; wheels/tyres stay. Mass, collision and dynamics are unchanged.
    Create BEFORE vis.BindAll(); call update(t) every render frame (flashing lights)."""

    def __init__(self, dress, chrono, veh, hv):
        self.ok = False
        self.d = dress
        self.flash = []
        if not getattr(dress, "ok", False):
            return
        try:
            v = hv.GetVehicle()
            body = v.GetChassisBody()
            self.body = body
        except Exception as e:
            print("[ambulance] off:", e)
            return
        # ---- wheel geometry in the chassis REF frame (defaults = Chrono HMMWV) ----
        xf, xr, yw, zw, r = -0.04, -3.44, 0.91, -0.03, 0.47
        try:
            ref = body.GetFrameRefToAbs()
            to_local = getattr(ref, "TransformPointParentToLocal", None) or getattr(ref, "TransformParentToLocal")
            Lft, Rgt = getattr(veh, "LEFT", 0), getattr(veh, "RIGHT", 1)
            na = v.GetNumberAxles() if hasattr(v, "GetNumberAxles") else 2
            P = [to_local(v.GetSpindlePos(a, sd)) for a in (0, na - 1) for sd in (Lft, Rgt)]
            xf, xr = (P[0].x + P[1].x) / 2, (P[2].x + P[3].x) / 2
            yw = abs(P[0].y - P[1].y) / 2
            zw = sum(p.z for p in P) / 4
            try:
                r = float(v.GetTire(0, Lft).GetRadius())
            except Exception:
                pass
        except Exception:
            pass
        self.geom = (xf, xr, yw, zw, r)
        # ---- hide the HMMWV body (keep wheels / tyres) ----
        none = _first(chrono, 'VisualizationType_NONE')          # NB: enum value may be 0 -> no 'or'
        if none is None:
            none = _first(veh, 'VisualizationType_NONE')
        if none is not None:
            for fn in ("SetChassisVisualizationType", "SetSuspensionVisualizationType", "SetSteeringVisualizationType"):
                try:
                    getattr(hv, fn)(none)
                except Exception:
                    pass
        zg = zw - r                                   # ground level in the REF frame
        white = (0.95, 0.95, 0.96)
        red = (0.80, 0.05, 0.06)
        glass = (0.07, 0.10, 0.13)
        black = (0.05, 0.05, 0.05)
        grey = (0.25, 0.26, 0.28)
        B = lambda *a, **k: dress._box_on(body, *a, **k)      # noqa: E731
        hw_m, hw_c = 1.15, 1.03                     # module / cab half-widths
        xm0, xm1 = xr - 1.40, xf - 1.50             # module rear / front
        zm0, zm1 = zw + 0.05, zg + 2.75             # module bottom / top
        zc1 = zg + 2.25                             # cab roof
        # chassis, bumpers, hood, cab, module
        B(xf - xr + 2.2, 1.5, 0.30, (xf + xr) / 2 + 0.1, 0, zw - 0.03, grey)
        B(0.22, 2.02, 0.30, xf + 1.08, 0, zg + 0.50, black)
        B(1.20, 2.00, zg + 1.20 - (zw + 0.15), xf + 0.42, 0, (zg + 1.20 + zw + 0.15) / 2, white, spec=0.55)
        B(1.30, 2 * hw_c, zc1 - (zw + 0.15), xf - 0.80, 0, (zc1 + zw + 0.15) / 2, white, spec=0.55)
        B(xm1 - xm0, 2 * hw_m, zm1 - zm0, (xm0 + xm1) / 2, 0, (zm0 + zm1) / 2, white, spec=0.55)
        B(0.30, 2 * hw_m + 0.02, 0.10, xm0 - 0.12, 0, zg + 0.55, black)                   # rear step
        # grille, headlights, windscreen, side glass, mirrors
        B(0.04, 1.20, 0.42, xf + 1.025, 0, zg + 0.88, black)
        for sd in (1.0, -1.0):
            B(0.04, 0.30, 0.16, xf + 1.025, sd * 0.78, zg + 0.98, (1.0, 0.98, 0.90), emissive=True)
            B(0.04, 0.12, 0.10, xf + 1.025, sd * 0.97, zg + 0.80, (1.0, 0.62, 0.05), emissive=True)
            B(1.00, 0.03, 0.62, xf - 0.88, sd * (hw_c + 0.01), zg + 1.74, glass, spec=0.9)    # cab door glass
            B(0.10, 0.22, 0.30, xf - 0.30, sd * (hw_c + 0.20), zg + 1.72, black)            # mirrors
        B(0.05, 1.90, 0.80, xf - 0.22, 0, zg + 1.75, glass, spec=0.9, rot=_qy(math.radians(-22.0)))
        # livery: red belt + thin pin stripe, wheel arches, module windows, rear doors
        for sd in (1.0, -1.0):
            B(xm1 - xm0, 0.012, 0.24, (xm0 + xm1) / 2, sd * (hw_m + 0.006), zg + 1.20, red)
            B(xm1 - xm0, 0.012, 0.06, (xm0 + xm1) / 2, sd * (hw_m + 0.006), zg + 0.98, red)
            B(1.30, 0.012, 0.24, xf - 0.80, sd * (hw_c + 0.006), zg + 1.20, red)
            B(1.20, 0.012, 0.18, xf + 0.42, sd * 1.006, zg + 1.02, red)
            for xa, half in ((xr, hw_m), (xf, 1.0)):                                   # wheel-arch flares
                B(2 * r + 0.30, 0.05, 0.30, xa, sd * (half + 0.02), zw + r + 0.02, black)
            B(0.80, 0.02, 0.45, xm1 - 0.70, sd * (hw_m + 0.012), zg + 2.25, glass, spec=0.9)
        B(0.02, 0.06, zm1 - zg - 0.75, xm0 - 0.012, 0, (zm1 + zg + 0.75) / 2, black)           # door seam
        for sd in (1.0, -1.0):
            B(0.02, 0.70, 0.45, xm0 - 0.012, sd * 0.48, zg + 2.20, glass, spec=0.9)
            B(0.03, 0.16, 0.30, xm0 - 0.015, sd * (hw_m - 0.14), zg + 0.85, (0.95, 0.05, 0.04), emissive=True)
            B(0.03, 0.14, 0.10, xm0 - 0.015, sd * (hw_m - 0.14), zg + 0.62, (1.0, 0.60, 0.04), emissive=True)
        # light bar on the cab roof + module corner lamps (dim lenses; bright flashing markers below)
        B(0.36, 1.70, 0.10, xf - 0.75, 0, zc1 + 0.07, black)
        B(0.30, 0.78, 0.10, xf - 0.75, 0.40, zc1 + 0.16, (0.45, 0.04, 0.04))
        B(0.30, 0.78, 0.10, xf - 0.75, -0.40, zc1 + 0.16, (0.04, 0.10, 0.45))
        for xx in (xm1 - 0.12, xm0 + 0.12):
            for sd in (1.0, -1.0):
                B(0.14, 0.14, 0.12, xx, sd * (hw_m - 0.10), zm1 + 0.06, (0.45, 0.04, 0.04))
        # decals: AMBULANCE (sides, mirrored on the module front, rear), Star of Life (sides, roof)
        tx = lambda n: os.path.join(TEX, n)   # noqa: E731
        zt0, zt1 = zg + 1.44, zg + 1.82
        x_txt0, x_txt1 = xm1 - 0.25, xm1 - 2.15                       # front -> rear along the module
        if os.path.isfile(tx("amb_text.png")):
            yl = hw_m + 0.014
            dress.add_decal(body, [(x_txt0, yl, zt0), (x_txt1, yl, zt0), (x_txt1, yl, zt1), (x_txt0, yl, zt1)],
                            tx("amb_text.png"), (0, 1, 0), "amb_l")
            dress.add_decal(body, [(x_txt1, -yl, zt0), (x_txt0, -yl, zt0), (x_txt0, -yl, zt1), (x_txt1, -yl, zt1)],
                            tx("amb_text.png"), (0, -1, 0), "amb_r")
            zr0, zr1 = zg + 2.42, zg + 2.68
            xb = xm0 - 0.016
            dress.add_decal(body, [(xb, 0.95, zr0), (xb, -0.95, zr0), (xb, -0.95, zr1), (xb, 0.95, zr1)],
                            tx("amb_text.png"), (-1, 0, 0), "amb_back")
        if os.path.isfile(tx("amb_text_mirror.png")):
            xfm = xm1 + 0.012                                     # above the light bar, true aspect
            zf0, zf1 = zc1 + 0.26, zm1 - 0.03
            dress.add_decal(body, [(xfm, -0.62, zf0), (xfm, 0.62, zf0), (xfm, 0.62, zf1), (xfm, -0.62, zf1)],
                            tx("amb_text_mirror.png"), (1, 0, 0), "amb_front")
        if os.path.isfile(tx("amb_star.png")):
            s0, s1 = xm0 + 0.25, xm0 + 1.05
            zs0, zs1 = zg + 1.42, zg + 2.22
            yl = hw_m + 0.014
            dress.add_decal(body, [(s1, yl, zs0), (s0, yl, zs0), (s0, yl, zs1), (s1, yl, zs1)],
                            tx("amb_star.png"), (0, 1, 0), "star_l")
            dress.add_decal(body, [(s0, -yl, zs0), (s1, -yl, zs0), (s1, -yl, zs1), (s0, -yl, zs1)],
                            tx("amb_star.png"), (0, -1, 0), "star_r")
            zr = zm1 + 0.006
            xc = (xm0 + xm1) / 2
            dress.add_decal(body, [(xc - 0.6, -0.6, zr), (xc + 0.6, -0.6, zr), (xc + 0.6, 0.6, zr), (xc - 0.6, 0.6, zr)],
                            tx("amb_star.png"), (0, 0, 1), "star_roof")
        if os.path.isfile(tx("amb_chevron.png")):
            xb = xm0 - 0.017
            dress.add_decal(body, [(xb, hw_m - 0.05, zg + 0.70), (xb, -hw_m + 0.05, zg + 0.70),
                                   (xb, -hw_m + 0.05, zg + 1.30), (xb, hw_m - 0.05, zg + 1.30)],
                            tx("amb_chevron.png"), (-1, 0, 0), "chevron")
        # flashing markers: (local position, colour, phase)
        R_, B_ = (1.0, 0.06, 0.05), (0.15, 0.35, 1.0)
        spots = [((xf - 0.75, 0.40, zc1 + 0.23), R_, 0), ((xf - 0.75, -0.40, zc1 + 0.23), B_, 1),
                 ((xm1 - 0.12, hw_m - 0.10, zm1 + 0.14), R_, 1), ((xm1 - 0.12, -hw_m + 0.10, zm1 + 0.14), R_, 0),
                 ((xm0 + 0.12, hw_m - 0.10, zm1 + 0.14), R_, 0), ((xm0 + 0.12, -hw_m + 0.10, zm1 + 0.14), R_, 1),
                 ((xf + 1.03, 0.55, zg + 0.98), (1.0, 1.0, 1.0), 1), ((xf + 1.03, -0.55, zg + 0.98), (1.0, 1.0, 1.0), 0)]
        for (p, col, ph) in spots:
            dims = (0.32, 0.36, 0.13) if p[2] > zc1 else (0.06, 0.20, 0.14)
            self.flash.append((p, ph, dress._marker_sized(dims, col, True)))
        self.ok = True
        print("[ambulance] body built on the EMV chassis (wheelbase %.2f m, track %.2f m)" % (xf - xr, 2 * yw))

    def update(self, t):
        if not self.ok:
            return
        try:
            ref = self.body.GetFrameRefToAbs()
            to_world = getattr(ref, "TransformPointLocalToParent", None) or getattr(ref, "TransformLocalToParent")
        except Exception:
            return
        phase = int(t * 6.0) % 2                     # ~3 Hz alternating red / blue
        for (p, ph, mk) in self.flash:
            if ph == phase:
                try:
                    mk.SetPos(to_world(self.d.Vec(*p)))
                except Exception:
                    self.d.park(mk)
            else:
                self.d.park(mk)


# ======================================================================================
#  GENERIC SCENARIO GRAPHICS (used by 9D, 11, A, B, C, 12A/12B join + traffic)
# ======================================================================================
class _Null:
    """Stand-in when graphics are off: every method is a no-op."""
    ok = False

    def __getattr__(self, name):
        return lambda *a, **k: None


class GenericViz:
    """Full graphics upgrade for a scenario script in ~6 inserted lines:
        viz = GenericViz(chrono, veh, system, args, watch, "CHRONO-9D rejoin", ROAD_LEN, 16.0,
                         hmmwvs=hmmwvs, traffics=traffics, ground=desert, road=road)
        viz.prepare(vis)  (before vis.Initialize)   viz.lights_on(vis)  (after)   viz.attach(vis, RENDER_EVERY, STEP)
        viz.frame(t, states, inputs, held, traffics)  (before the render)   viz.post(t)  (after EndScene)
    Disabled (all no-ops) for headless runs and with --plain."""

    def __init__(self, chrono, veh, system, args, watch, name, road_len, road_width, x0=-100.0,
                 hmmwvs=(), traffics=(), ground=None, road=None, markings=True, visual_ground=False, gantries=True):
        self.ok = bool(watch) and not getattr(args, "plain", False)
        self.args, self.name = args, name
        self.dress = self.lights = self.ghosts = None
        self.rec = self.panel = None
        self.cap, self.tel = "", None
        self.n = len(hmmwvs)
        self.traffics = list(traffics or [])
        if not self.ok:
            return
        try:
            traffic = road_width >= 30.0
            if road is not None:
                print("[viz] HQ road=", texture_patch(chrono, road, "road", road_len / 8.0, road_width / 8.0))
            if ground is not None:
                print("[viz] HQ ground=", texture_patch(chrono, ground, "ground", road_len / 6.0, 200.0))
            if traffic:      # 2 lanes (-8,-4) + platoon lane 0 | buffer 2..4 | 2 lanes (6,10) ; oncoming beyond
                kw = dict(lane_lines=(-6.0, -2.0, 8.0), edge_lines=(-10.0, 12.0), buffer=(2.0, 4.0),
                          side_start={1.0: road_width / 2.0, -1.0: 36.0})
            else:
                kw = {}
            self.dress = SceneDress(chrono, system, x0, x0 + road_len, road_width, n_vehicles=self.n,
                                    n_links=max(1, self.n - 1), markings=markings, visual_ground=visual_ground, **kw)
            if traffic:
                self.dress.add_gantries((-8.0, -4.0, 0.0, 6.0, 10.0), platoon_lane=0.0, every=420.0, first=160.0,
                                        y_min=-11.0, y_max=13.0)
                self.ghosts = GhostTraffic(self.dress)
            elif gantries:
                self.dress.add_gantries((-4.0, 0.0, 4.0), platoon_lane=0.0, every=420.0, first=160.0)
            vehicles = [hv.GetVehicle() for hv in hmmwvs] + [tr["v"].GetVehicle() for tr in self.traffics]
            kinds = ["HMMWV"] * self.n + [tr.get("kind", "HMMWV") for tr in self.traffics]
            self.lights = VehicleLights(self.dress, vehicles, veh, kinds)
        except Exception as e:
            print("[viz] graphics off:", e)
            self.ok = False

    # ---------- Irrlicht hooks ----------
    def prepare(self, vis):
        if self.ok:
            self.dress.prepare_vis(vis, stats=getattr(self.args, "stats", False))

    def lights_on(self, vis):
        if self.ok:
            self.dress.light_vis(vis, shadows=getattr(self.args, "shadows", False))
        return self.ok

    def config(self):
        cols = ["V%d" % (i + 1) for i in range(self.n)]
        return {"title": self.name, "subtitle": "%d HMMWVs%s  |  Project Chrono" % (
                    self.n, (" + %d traffic" % len(self.traffics)) if self.traffics else ""),
                "window": 20.0, "columns": cols,
                "footnote": "speeds / gaps = Chrono ground truth  |  V2V age = receiver time - message time stamp",
                "charts": [
                    {"title": "Speed", "unit": "m/s",
                     "series": [["v%d" % (i + 1), "V%d" % (i + 1), c, "line"]
                                for i, c in zip(range(self.n), ("#e0e0e0", "#4fc3f7", "#ffb74d", "#ce93d8"))]},
                    {"title": "Gap to the vehicle ahead (bumper to bumper)", "unit": "m",
                     "series": [["g%d" % (i + 1), "V%d" % (i + 1), c, "line"]
                                for i, c in zip(range(1, self.n), ("#4fc3f7", "#ffb74d", "#ce93d8"))]},
                    {"title": "V2V information age of each broadcaster", "unit": "ms",
                     "series": [["a%d" % (i + 1), "from V%d" % (i + 1), c, "line"]
                                for i, c in zip(range(self.n), ("#e0e0e0", "#4fc3f7", "#ffb74d"))],
                     "hlines": [[120, "#ffbe2e", "WARN"], [250, "#ff6156", "CRIT"]], "ymin": 0, "ymax_min": 400,
                     "ymax_cap": 3000}]}

    def attach(self, vis, render_every=15, step=2e-3):
        if not self.ok:
            return
        import atexit
        self.dress.attach_vis(vis)
        cfg = self.config()
        if getattr(self.args, "record", None):
            self.rec = FrameRecorder(vis, self.args.record, every=max(1, getattr(self.args, "record_every", 1)),
                                     fps=1.0 / (render_every * step), panel_config=cfg)
        if not getattr(self.args, "no_panel", False):
            self.panel = TelemetryLink(cfg)
        atexit.register(self.close)

    # ---------- per render frame ----------
    def frame(self, t, states, inputs=None, held=None, traffics=None, labels=None, caption=None, signals=None,
              status=None, level=None):
        if not self.ok:
            return
        try:
            n = self.n
            trs = [tr for tr in (traffics if traffics is not None else self.traffics) if tr.get("st") is not None]
            xy = [(s.x, s.y) for s in states[:n]] + [(tr["st"].x, tr["st"].y) for tr in trs]
            order = sorted(range(n), key=lambda i: -states[i].x)          # front -> back
            ages = {}
            for i in range(n):
                m = (held or {}).get(i + 1)
                if m is not None:
                    ages[i] = max(0.0, t - float(m.sim_time))
            links = []
            for a, b in zip(order, order[1:]):
                if abs(states[a].y - states[b].y) < 2.0:
                    age = ages.get(a)
                    links.append((a, b, None, age if age is not None else 0.0, age is not None and age > 0.45))
                else:
                    links.append(None)
            gaps = {}
            for a, b in zip(order, order[1:]):
                gaps[b] = (states[a].x - states[b].x) - 4.6
            if labels is None:
                labels = []
                for i in range(n):
                    tag = "LEAD" if i == order[0] else ("gap %.1fm" % gaps[i] if i in gaps else "")
                    labels.append((i, "V%d  %4.1f m/s  %s" % (i + 1, states[i].vx, tag),
                                   "white" if i == order[0] else band_key(None, ages.get(order[max(0, order.index(i) - 1)]))))
                for k, tr in enumerate(trs):
                    labels.append((n + k, "%s  %4.1f m/s" % (tr.get("kind", "car"), tr["st"].vx), "blue"))
            if caption is None:
                caption = ("PLATOON-X  %s  t=%5.1fs  |  " % (self.name, t)
                           + "  ".join("V%d %4.1f m/s" % (i + 1, states[i].vx) for i in range(n))
                           + "  |  gaps " + " / ".join("%.1f m" % gaps[i] for i in order[1:]))
            self.cap = caption
            self.dress.update(t, xy, links=links, labels=labels, caption=caption)
            if signals is None:
                signals = []
            sig = list(signals) + [None] * (n + len(trs) - len(signals))
            for i in range(n):
                base = {"accel": getattr(states[i], "accel", getattr(states[i], "acceleration", None))}
                try:
                    base["brake"] = float(inputs[i].m_braking) > 0.05 if inputs and inputs[i] is not None else None
                except Exception:
                    pass
                if sig[i]:
                    base.update(sig[i])
                sig[i] = base
            for k, tr in enumerate(trs):
                j = n + k
                base = {"accel": tr.get("acc")}
                if sig[j]:
                    base.update(sig[j])
                sig[j] = base
            if self.lights is not None:
                self.lights.update(t, sig)
            if self.ghosts is not None:
                self.ghosts.update(t, sum(s.x for s in states[:n]) / max(1, n))
            # ---- telemetry for the pop-up / video panel ----
            worst = max(ages.values()) if ages else 0.0
            lvl = level or level_from_age(worst) or "ok"
            rows = [["speed"] + [[fmt(states[i].vx, "m/s", 1), ""] for i in range(n)],
                    ["accel (Chrono)"] + [[fmt(getattr(states[i], "accel", getattr(states[i], "acceleration", None)), "m/s2", 2, True), ""] for i in range(n)],
                    ["gap to vehicle ahead"] + [[fmt(gaps.get(i), "m", 2), ""] for i in range(n)],
                    ["V2V age (as sender)"] + [[fmt(ages[i] * 1000 if i in ages else None, "ms", 0),
                                                level_from_age(ages.get(i))] for i in range(n)],
                    ["lane offset y"] + [[fmt(states[i].y, "m", 2, True), ""] for i in range(n)]]
            try:
                rows.append(["throttle / brake"] + [["%.2f / %.2f" % (inputs[i].m_throttle, inputs[i].m_braking), ""]
                                                    for i in range(n)])
            except Exception:
                pass
            series = {"v%d" % (i + 1): states[i].vx for i in range(n)}
            series.update({"g%d" % (i + 1): gaps[i] for i in gaps})
            series.update({"a%d" % (i + 1): ages[i] * 1000.0 for i in ages})
            self.tel = {"t": t, "status": status or ("V2V link degraded" if lvl in ("warn", "crit") else "V2V NORMAL"),
                        "level": lvl, "table": {"columns": ["V%d" % (i + 1) for i in range(n)], "rows": rows},
                        "series": series, "flags": {"shade": lvl == "crit"}}
            if self.panel is not None:
                self.panel.send(self.tel)
        except Exception as e:
            if not getattr(self, "_warned", False):
                print("[viz] frame overlay error (continuing):", e)
                self._warned = True

    def post(self, t):
        if self.ok and self.rec is not None:
            self.rec.grab(t, self.cap, self.tel)

    def close(self):
        if self.rec is not None:
            self.rec.finish()
            self.rec = None
        if self.panel is not None:
            self.panel.close()
            self.panel = None


def generic_viz(chrono, veh, system, args, watch, name, road_len, road_width, **kw):
    """Factory that never raises: returns a GenericViz or a no-op stand-in."""
    try:
        g = GenericViz(chrono, veh, system, args, watch, name, road_len, road_width, **kw)
        return g if g.ok else _Null()
    except Exception as e:
        print("[viz] graphics off:", e)
        return _Null()
