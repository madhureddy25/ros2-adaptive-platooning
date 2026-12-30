# -*- coding: utf-8 -*-
"""
phase2/check_fleet_chrono.py  --  does the Phase-2 vehicle (the HMMWV) actually DRIVE in this PyChrono build?

Builds the HMMWV alone on flat ground with the same setup as chrono_p2_road.py, reports whether Chrono created
a powertrain, then holds 50 % throttle for 6 s and reports the speed reached. Takes a few seconds.

    python phase2/check_fleet_chrono.py
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=6.0)
    a = ap.parse_args()
    try:
        import pychrono as chrono
        import pychrono.vehicle as veh
    except Exception as e:
        print(f"[FAIL] pychrono import ({e}) - run this in chrono_env")
        return 1
    from phase2 import fleet as F
    Vec = getattr(chrono, "ChVector3d", None) or getattr(chrono, "ChVectorD")
    Quat = getattr(chrono, "ChQuaterniond", None) or getattr(chrono, "ChQuaternionD")
    Coord = getattr(chrono, "ChCoordsysd", None) or getattr(chrono, "ChCoordsys")
    names = list(F.SPECS["HMMWV"].chrono)
    step = 2e-3
    print(f"{'model':12s} {'in build':9s} {'powertrain':11s} {'speed after %.0f s @ 50%% throttle' % a.seconds}")
    worst = 0
    for n in names:
        if not hasattr(veh, n):
            print(f"{n:12s} {'no':9s}")
            worst += 1
            continue
        try:
            system = chrono.ChSystemNSC()
            try:
                system.SetGravitationalAcceleration(Vec(0, 0, -9.81))
            except Exception:
                system.Set_G_acc(Vec(0, 0, -9.81))
            v = getattr(veh, n)(system)
            F._configure(chrono, veh, v, n, (0.0, 0.0), 0.0, 0.6)
            v.Initialize()
            bt = getattr(getattr(chrono, "ChCollisionSystem", object), "Type_BULLET", None)
            if bt is not None and hasattr(system, "SetCollisionSystemType"):
                system.SetCollisionSystemType(bt)
            terrain = veh.RigidTerrain(system)
            mat = chrono.ChContactMaterialNSC()
            mat.SetFriction(0.9)
            terrain.AddPatch(mat, Coord(Vec(150, 0, 0), Quat(1, 0, 0, 0)), 400.0, 40.0)
            terrain.Initialize()
            pt = F.has_powertrain(v)
            DI = getattr(veh, "DriverInputs")
            di = DI()
            di.m_throttle, di.m_braking, di.m_steering = 0.5, 0.0, 0.0
            t = 0.0
            while t < a.seconds:
                terrain.Synchronize(t)
                v.Synchronize(t, di, terrain)
                v.Advance(step)
                terrain.Advance(step)
                system.DoStepDynamics(step)
                t += step
            body = v.GetVehicle().GetChassisBody()
            vel = body.GetPosDt() if hasattr(body, "GetPosDt") else body.GetPos_dt()
            spd = (vel.x ** 2 + vel.y ** 2) ** 0.5
            verdict = "OK" if spd > 1.0 else "CANNOT DRIVE"
            worst += spd <= 1.0
            print(f"{n:12s} {'yes':9s} {str(pt):11s} {spd:6.2f} m/s   {verdict}")
        except Exception as e:
            worst += 1
            print(f"{n:12s} {'yes':9s} {'?':11s} build/run error: {e}")
    print("\n" + ("the HMMWV drives - chrono_p2_road.py can run" if not worst else
                  "the HMMWV cannot drive in this Chrono build - check the PyChrono installation"))
    return 0 if not worst else 2


if __name__ == "__main__":
    sys.exit(main())
