# -*- coding: utf-8 -*-
"""
phase2/fleet.py  --  the Phase-2 platoon: N identical HMMWVs (the Phase-1 vehicle).

The spec gives what the controllers need (length, wheelbase, steering limit, acceleration limits,
actuator lag for the kinematic twin, low-level throttle/brake references) and the minimum time gap
h_min. In Chrono the real axle positions are MEASURED at start-up (spindles) and the overhangs come
from scene_dress._PRESET, so gaps are bumper-to-bumper.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import Tuple


@dataclass(frozen=True)
class VehicleSpec:
    kind: str                       # display name / class
    chrono: Tuple[str, ...]         # pychrono.vehicle class names to try, in order
    length: float                   # bumper to bumper (m)  [kinematic twin; Chrono measures]
    wheelbase: float                # (m)
    front_overhang: float           # front bumper ahead of the front axle (m)
    rear_overhang: float            # rear bumper behind the rear axle (m)
    delta_max: float                # road-wheel angle at full steering input (rad), initial guess
    tau: float                      # actuator lag (s), kinematic twin
    a_max: float                    # max acceleration (m/s^2)
    a_min: float                    # max braking (m/s^2, negative)
    a_ref_acc: float = 2.5          # throttle 1.0 ~ this acceleration (low-level feed-forward)
    a_ref_brk: float = 5.0          # brake 1.0 ~ this deceleration
    ff_cruise: float = 0.50         # throttle needed to hold 20 m/s
    h_min: float = 0.5              # minimum CACC time gap for this vehicle (s)
    preset: str = "HMMWV"           # scene_dress._PRESET key (overhangs + lamps)
    label_color: str = "white"
    notes: str = field(default="", compare=False)


SPECS = {
    "HMMWV":   VehicleSpec("HMMWV", ("HMMWV_Full",), 5.03, 3.38, 0.85, 0.80, 0.52, 0.25, 2.5, -6.0,
                           2.5, 5.0, 0.50, 0.5, "HMMWV", "white", "4x4 utility vehicle (the Phase-1 vehicle)"),
}
DEFAULT_N = 6
DEFAULT_FLEET = ",".join(["HMMWV"] * DEFAULT_N)


def homogeneous(n=DEFAULT_N):
    """The platoon: n identical HMMWVs (first = leader)."""
    return ",".join(["HMMWV"] * int(n))


def parse_fleet(text=None):
    """'HMMWV,HMMWV,...' (default: DEFAULT_N of them) -> [VehicleSpec, ...], first = leader.
    The platoon is made of identical HMMWVs only."""
    out = []
    for tok in (text or DEFAULT_FLEET).split(","):
        t = tok.strip()
        if not t:
            continue
        if t.upper() != "HMMWV":
            raise ValueError(f"'{t}': the Phase-2 platoon is made of identical HMMWVs only - use --n N")
        out.append(SPECS["HMMWV"])
    if len(out) < 2:
        raise ValueError("a platoon needs at least 2 vehicles")
    return out


def with_geometry(spec, wheelbase=None, front_axle_ahead_of_ref=None):
    """Spec updated with a measured wheelbase (Chrono) -> new length."""
    if wheelbase is None:
        return spec
    L = spec.front_overhang + wheelbase + spec.rear_overhang
    return replace(spec, wheelbase=wheelbase, length=L)


# ------------------------------------------------------------------------- Chrono (optional)

# Powertrain / driveline of the HMMWV: the proven Phase-1 configuration. Before the platoon is built the model is
# checked once (scratch system) for a powertrain; a vehicle without one cannot move (the stuck check in
# control.py would stop the run).
HMMWV_MODELS = ("HMMWV_Full", "HMMWV_Reduced")
HMMWV_SETUP = (("SetEngineType", "EngineModelType_SHAFTS"),
               ("SetTransmissionType", "TransmissionModelType_AUTOMATIC_SHAFTS"),
               ("SetDriveType", "DrivelineTypeWV_AWD"),
               ("SetSteeringType", "SteeringTypeWV_PITMAN_ARM"),
               ("SetTireType", "TireModelType_TMEASY"))
_MODEL_OK = {}            # model name -> True/False/None (has a powertrain after Initialize; None = cannot tell)
_KEEP = []                # scratch systems/vehicles of the pre-check are kept alive (no teardown crashes)


def has_powertrain(v):
    """True/False when this PyChrono build can tell whether the vehicle got a powertrain, None if it cannot."""
    try:
        vv = v.GetVehicle()
    except Exception:
        return None
    for name in ("GetPowertrainAssembly", "GetPowertrain", "GetEngine"):
        f = getattr(vv, name, None)
        if f is None:
            continue
        try:
            return f() is not None
        except Exception:
            continue
    return None


def _configure(chrono, veh, v, used, pos, yaw, spawn_z):
    def guard(fn, *a):
        if hasattr(v, fn):
            try:
                getattr(v, fn)(*a)
            except Exception:
                pass
    Vec = getattr(chrono, "ChVector3d", None) or getattr(chrono, "ChVectorD")
    Coord = getattr(chrono, "ChCoordsysd", None) or getattr(chrono, "ChCoordsys")
    qz = getattr(chrono, "QuatFromAngleZ", None) or getattr(chrono, "Q_from_AngZ", None)
    q = qz(yaw) if qz else chrono.ChQuaterniond(1, 0, 0, 0)
    guard("SetContactMethod", chrono.ChContactMethod_NSC)
    cnone = getattr(veh, "CollisionType_NONE", None)
    if cnone is not None:
        guard("SetChassisCollisionType", cnone)
    guard("SetChassisFixed", False)
    guard("SetInitPosition", Coord(Vec(pos[0], pos[1], spawn_z), q))
    for fn, enum in HMMWV_SETUP:
        en = getattr(veh, enum, None)
        if en is not None:
            guard(fn, en)
    guard("SetTireStepSize", 1e-3)


def model_drives(chrono, veh, name):
    """Build the model once in a scratch system and check it gets a powertrain (cached)."""
    if name in _MODEL_OK:
        return _MODEL_OK[name]
    ok = None
    try:
        sys2 = chrono.ChSystemNSC()
        v = getattr(veh, name)(sys2)
        _configure(chrono, veh, v, name, (0.0, 0.0), 0.0, 1.0)
        v.Initialize()
        ok = has_powertrain(v)
        _KEEP.append((sys2, v))
    except Exception:
        ok = False
    _MODEL_OK[name] = ok
    return ok


def build_chrono_vehicle(chrono, veh, system, spec, pos, yaw, spawn_z=1.0):
    """Create + configure one Chrono HMMWV (NOT yet initialised). Returns (obj, model_used).
    Tries spec.chrono in order and skips a model that this Chrono build creates without a powertrain."""
    names = [n for n in spec.chrono if hasattr(veh, n)] + ["HMMWV_Full"]
    used = None
    for n in names:
        ok = model_drives(chrono, veh, n)
        if ok is False:
            print(f"[fleet] {spec.kind}: model {n} gets NO powertrain in this Chrono build - trying the next model")
            continue
        used = n
        break
    used = used or "HMMWV_Full"
    try:
        v = getattr(veh, used)(system)
    except Exception:
        v, used = veh.HMMWV_Full(system), "HMMWV_Full"
    _configure(chrono, veh, v, used, pos, yaw, spawn_z)
    return v, used
