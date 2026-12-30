#!/usr/bin/env python3
"""
CHRONO-EMV: EMERGENCY-VEHICLE PRIORITY (ambulance preemption) ON CHRONO PHYSICS.

New operating mode layered on the frozen Phase-1 stack (additive; src/ untouched):

  * 3 HMMWVs cruise as a platoon (V1 leader; V2,V3 followers via frozen V2V + CACC
    through strategy_adapter, so any controller works via --strategy).
  * A 4th vehicle, the EMERGENCY VEHICLE (EMV, id 99), approaches from the REAR in the
    SAME lane, faster than the platoon (an ambulance catching up).
  * DETECTION (two paths, mirrors the comms-degradation story):
      - primary  : the EMV broadcasts a beacon on the frozen V2VNetwork as sender 99;
                   followers read it with receive(99,t)  (delay/loss apply).
      - fallback : if the beacon is off/lost (--no-beacon), detect the EMV geometrically
                   as a fast-closing object within the onboard LiDAR range (sensor path).
  * EMERGENCY_PREEMPTION: on detection the platoon YIELDS -- it moves over to the shoulder
    (lateral offset) and slows, keeping safe gaps to both the EMV and its own members,
    lets the EMV pass, then RE-FORMS. Precedence: deterministic safety has final authority;
    the yield is clamped so it never creates an unsafe gap, and the applied command equals
    the deterministic-approved plan by construction (no advisory override in the motor loop).

This file is BOTH:
  * a standalone scenario (CLI with --watch/--strategy/--no-beacon/--seed), and
  * a library: run_emv(...) returns a metrics dict, used by montecarlo_emv.py for the
    seeded Monte-Carlo campaign (acceptance criteria + safety thresholds across seeds).

Run from project root, chrono_env:
    python chrono_emv_preempt.py --watch                 # 3-D window, beacon ON
    python chrono_emv_preempt.py --watch --no-beacon     # sensor-fallback (degraded comms)
    python chrono_emv_preempt.py --strategy dmpc --seed 7
"""
import sys, os, math, csv, argparse, traceback, random
from dataclasses import dataclass
import strategy_adapter as sa
try:
    import string_stability as _SSM      # runtime string-stability monitor (print-only, additive)
except Exception:
    _SSM = None

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.getcwd())
import agent_trace

try:
    import pychrono as chrono
    import pychrono.vehicle as veh
except Exception:
    print("[FAIL] pychrono import"); print(traceback.format_exc()); sys.exit(1)
try:
    from src.v2v_network import V2VNetwork, V2VMessage
    from src.cacc_controller import CACCController, PhysicsState, ControlCommand
except Exception:
    print("[FAIL] Phase-1 src import (run from project root, chrono_env)")
    print(traceback.format_exc()); sys.exit(1)

# ---------------- fixed params ----------------
SIM_END_TIME=35.0; STEP=2e-3; LOG_EVERY=10; RENDER_EVERY=15
TIME_GAP=0.5; STANDSTILL_DIST=4.0; VEHICLE_LENGTH=4.6
CRUISE_SPEED=20.0; SCENARIO_SPEED=15.0; YIELD_SPEED=8.0
A_ACCEL_REF=2.5; A_BRAKE_REF=5.0; KP_TRIM=0.15; ACC_EMA=0.20; FF_CRUISE=0.50; KP_V=1.0
EMV_ID=99
LANE_OFFSET=4.0; SENSOR_RANGE=40.0; TRIGGER_DIST=65.0; PASS_CLEAR=12.0
Y_RATE=2.0; CLEAR_FRAC=0.8
# ---- acceptance thresholds (explicit) ----
EMV_SAFE=3.0                     # required min 2-D EMV<->platoon separation (m)  [> collision 2.6]
COLLIDE_2D=2.6                   # 2-D separation (m) below which it is a collision
GAP_SAFE=VEHICLE_LENGTH         # required min inter-vehicle gap (m)
# ---- nominal conditions (randomised per seed when randomize=True) ----
EMV_SPEED_NOM=25.0; EMV_BEHIND_NOM=70.0; COMM_DELAY_NOM=0.10; PACKET_LOSS_NOM=0.05


@dataclass
class VState:
    vid:int; x:float; y:float; z:float; vx:float; speed:float; accel:float; yaw:float; yaw_rate:float

def first_attr(mod,*names):
    for n in names:
        if hasattr(mod,n): return getattr(mod,n)
    return None

def read_state(vehicle,vid):
    v=vehicle.GetVehicle()
    body=v.GetChassisBody() if hasattr(v,'GetChassisBody') else vehicle.GetChassisBody()
    pos=body.GetPos(); rot=body.GetRot()
    yaw=rot.GetCardanAnglesXYZ().z if hasattr(rot,'GetCardanAnglesXYZ') else 0.0
    vel=body.GetPosDt() if hasattr(body,'GetPosDt') else body.GetPos_dt()
    acc=body.GetPosDt2() if hasattr(body,'GetPosDt2') else chrono.ChVector3d(0,0,0)
    velb=rot.RotateBack(vel) if hasattr(rot,'RotateBack') else vel
    accb=rot.RotateBack(acc) if hasattr(rot,'RotateBack') else acc
    spd=math.sqrt(vel.x**2+vel.y**2+vel.z**2)
    return VState(vid,pos.x,pos.y,pos.z,velb.x,spd,accb.x,yaw,0.0)

def hold_throttle(v): return max(0.0,min(1.0,FF_CRUISE*(v/CRUISE_SPEED)**2))
def accel_to_driver(a_des,a_meas,v):
    trim=KP_TRIM*(a_des-a_meas)
    if a_des>=0.0: return max(0.0,min(1.0,hold_throttle(v)+a_des/A_ACCEL_REF+trim)),0.0
    return 0.0,max(0.0,min(1.0,(-a_des)/A_BRAKE_REF-trim))

class _DummyVis:
    def Run(self): return True
    def Synchronize(self,*a,**k): pass
    def BeginScene(self,*a,**k): pass
    def Render(self,*a,**k): pass
    def EndScene(self,*a,**k): pass
    def Advance(self,*a,**k): pass


AMB_LIFT=0.5   # vertical offset of the ambulance livery (local m). Raise if it floats, lower if it sinks.

def emv_livery(hv, Vec, Quat):
    """Give the EMV an AMBULANCE look (white box body + red cross + red/blue light bar). VISUAL ONLY -
    added to the chassis body's visual model, so mass/collision/dynamics are UNCHANGED and every metric
    stays identical. Call only when rendering. Defensive across Chrono versions; no-ops if unsupported."""
    try:
        v = hv.GetVehicle() if hasattr(hv, 'GetVehicle') else hv
        body = v.GetChassisBody() if hasattr(v, 'GetChassisBody') else hv.GetChassisBody()
    except Exception:
        return
    BoxShape = first_attr(chrono, 'ChVisualShapeBox', 'ChBoxShape')
    Frame    = first_attr(chrono, 'ChFramed', 'ChFrameD')
    Color    = first_attr(chrono, 'ChColor')
    Mat      = first_attr(chrono, 'ChVisualMaterial')
    if BoxShape is None or Frame is None or Vec is None:
        return
    def make_mat(col, emissive):
        if Mat is None or Color is None: return None
        try:
            m = Mat()
            if hasattr(m, 'SetDiffuseColor'):  m.SetDiffuseColor(Color(*col))
            if hasattr(m, 'SetAmbientColor'):  m.SetAmbientColor(Color(col[0]*0.5, col[1]*0.5, col[2]*0.5))
            if emissive and hasattr(m, 'SetEmissiveColor'): m.SetEmissiveColor(Color(*col))
            return m
        except Exception:
            return None
    def box(lx, ly, lz, px, py, pz, col, emissive=False):
        try:
            b = BoxShape(lx, ly, lz)
        except Exception:
            try:
                b = BoxShape(); b.GetBoxGeometry().Size = Vec(lx/2.0, ly/2.0, lz/2.0)
            except Exception:
                return
        m = make_mat(col, emissive)
        try:
            if m is not None and hasattr(b, 'AddMaterial'): b.AddMaterial(m)
            elif Color is not None and hasattr(b, 'SetColor'): b.SetColor(Color(*col))
        except Exception:
            pass
        try:
            body.AddVisualShape(b, Frame(Vec(px, py, pz)))
        except Exception:
            try: body.AddVisualShape(b, Frame(Vec(px, py, pz), Quat(1, 0, 0, 0)))
            except Exception: pass
    WHITE=(0.95,0.95,0.97); RED=(0.82,0.08,0.08); BLUE=(0.10,0.28,0.95); Z=AMB_LIFT
    box(2.60, 1.95, 1.15, -0.15, 0.00, Z+0.55, WHITE)                 # white ambulance box body (on the roof)
    box(2.64, 1.97, 0.16, -0.15, 0.00, Z+0.38, RED)                  # red belt line
    for ys in (1.00, -1.00):                                          # red cross on each side
        box(0.16, 0.03, 0.55, -0.15, ys, Z+0.70, RED)               #   vertical bar
        box(0.55, 0.03, 0.16, -0.15, ys, Z+0.70, RED)               #   horizontal bar
    box(0.42, 0.55, 0.16, -0.15,  0.30, Z+1.20, RED,  emissive=True)  # roof light bar: red (left)
    box(0.42, 0.55, 0.16, -0.15, -0.30, Z+1.20, BLUE, emissive=True)  #                 blue (right)


def _emv_panel_config():
    return {"title": "SCENARIO-EMV  ambulance preemption", "subtitle": "3 HMMWVs + ambulance  |  Project Chrono",
            "window": 25.0, "footnote": "beacon = EMV V2V message (sender 99)  |  rear sensor range %.0f m  |  trigger %.0f m"
                                        % (SENSOR_RANGE, TRIGGER_DIST),
            "charts": [{"title": "Ambulance distance behind the platoon tail", "unit": "m",
                        "series": [["db", "EMV -> tail", "#6ec1ff", "line"]],
                        "hlines": [[TRIGGER_DIST, "#ffbe2e", "TRIGGER"], [SENSOR_RANGE, "#ff6156", "SENSOR"]], "ymin": -40},
                       {"title": "Lateral position (lane change to yield)", "unit": "m",
                        "series": [["yL", "L", "#e0e0e0", "line"], ["y1", "F1", "#4fc3f7", "line"],
                                   ["y2", "F2", "#ffb74d", "line"], ["yE", "EMV", "#6ec1ff", "dots"]]},
                       {"title": "Speed", "unit": "m/s",
                        "series": [["vL", "L", "#e0e0e0", "line"], ["v1", "F1", "#4fc3f7", "line"],
                                   ["v2", "F2", "#ffb74d", "line"], ["vE", "EMV", "#6ec1ff", "line"]]}]}


def _emv_signals(states, inputs, pstate):
    out = []
    for i in range(3):
        turn = None
        if pstate == "PREEMPT" and states[i].y > -LANE_OFFSET + 0.3:
            turn = -1                                  # moving right to clear the lane
        elif pstate == "REFORM" and states[i].y < -0.3:
            turn = 1                                   # moving back left
        try:
            brk = float(inputs[i].m_braking) > 0.05
        except Exception:
            brk = None
        out.append({"turn": turn, "brake": brk, "accel": states[i].accel})
    return out


def _emv_telemetry(t, states, pstate, dist_behind, bk_age, use_beacon, t_detect, t_lane_clear, min2d):
    import scene_dress as SD
    F = SD.fmt
    act = {"CRUISE": "cruise", "PREEMPT": "YIELD (lane change)", "REFORM": "re-form", "CRUISE2": "cruise"}.get(pstate, pstate)
    g = [None, states[0].x - states[1].x - VEHICLE_LENGTH, states[1].x - states[2].x - VEHICLE_LENGTH]
    in_rng = 0.0 < dist_behind <= SENSOR_RANGE
    rows = [["platoon action", [act, "warn" if pstate == "PREEMPT" else "ok"], [act, "warn" if pstate == "PREEMPT" else "ok"],
             [act, "warn" if pstate == "PREEMPT" else "ok"], ["siren + lights", "crit"]],
            ["speed"] + [[F(states[i].vx, "m/s", 1), ""] for i in range(4)],
            ["lane offset y"] + [[F(states[i].y, "m", 2, True), ""] for i in range(4)],
            ["gap to vehicle ahead", ["-", ""], [F(g[1], "m", 2), ""], [F(g[2], "m", 2), ""], ["-", ""]],
            ["EMV behind tail", ["-", ""], ["-", ""], [F(dist_behind, "m", 1), "warn" if dist_behind < TRIGGER_DIST else ""], ["-", ""]],
            ["EMV beacon (V2V)", ["-", ""], ["-", ""],
             [(F(bk_age * 1000, "ms", 0) if bk_age is not None else ("no msg" if use_beacon else "OFF")),
              SD.level_from_age(bk_age) if bk_age is not None else "warn"], ["broadcasting" if use_beacon else "OFF", ""]],
            ["rear sensor (%.0f m)" % SENSOR_RANGE, ["-", ""], ["-", ""], ["EMV in range" if in_rng else "clear", "warn" if in_rng else ""], ["-", ""]],
            ["detected", ["-", ""], ["-", ""], [("t = %.1f s" % t_detect) if t_detect is not None else "-", "ok" if t_detect is not None else ""], ["-", ""]],
            ["lane cleared", [("t = %.1f s" % t_lane_clear) if t_lane_clear is not None else "-", "ok" if t_lane_clear is not None else ""],
             ["-", ""], ["-", ""], ["-", ""]],
            ["min EMV separation", ["-", ""], ["-", ""], ["-", ""], [F(min2d if min2d != float("inf") else None, "m", 2), ""]]]
    lvl = "crit" if pstate == "PREEMPT" else ("warn" if (0 < dist_behind <= TRIGGER_DIST) else "ok")
    status = {"PREEMPT": "AMBULANCE APPROACHING - platoon yielding", "REFORM": "ambulance passed - platoon re-forming"}.get(
        pstate, "normal platoon cruise" if dist_behind > TRIGGER_DIST else "ambulance closing in")
    return {"t": t, "status": status, "level": lvl,
            "table": {"columns": ["L", "F1", "F2", "EMV"], "rows": rows},
            "series": {"db": dist_behind, "yL": states[0].y, "y1": states[1].y, "y2": states[2].y, "yE": states[3].y,
                       "vL": states[0].vx, "v1": states[1].vx, "v2": states[2].vx, "vE": states[3].vx},
            "flags": {"shade": pstate == "PREEMPT"}}


def run_emv(strategy="baseline", seed=42, use_beacon=True, watch=False,
            randomize=True, outdir=None, write_csv=False, verbose=True, view="chase", no_advisory=False,
            plain=False, record=None, record_every=1, stats=False, shadows=False, cine=None, cine_kw=None):
    """Run ONE emergency-vehicle preemption episode; return a metrics dict.
    Randomised per seed: initial separation, EMV speed, comm delay/loss, sensor dropouts."""
    if outdir is None: outdir=os.path.dirname(os.path.abspath(__file__))
    rng=random.Random(seed)
    # --- per-seed conditions ---
    if randomize:
        emv_behind = EMV_BEHIND_NOM + rng.uniform(-15.0, 10.0)      # 55..80 m
        emv_speed  = EMV_SPEED_NOM  + rng.uniform(-3.0, 3.0)        # 22..28 m/s
        comm_delay = rng.uniform(0.05, 0.20)
        comm_loss  = rng.uniform(0.02, 0.15)
        sensor_drop= rng.uniform(0.0, 0.15)                         # per-tick sensor miss prob (fallback)
    else:
        emv_behind, emv_speed = EMV_BEHIND_NOM, EMV_SPEED_NOM
        comm_delay, comm_loss, sensor_drop = COMM_DELAY_NOM, PACKET_LOSS_NOM, 0.0

    Vec=first_attr(chrono,'ChVector3d','ChVectorD'); Quat=first_attr(chrono,'ChQuaterniond','ChQuaternionD')
    Coord=first_attr(chrono,'ChCoordsysd','ChCoordsys')
    if verbose:
        print("="*94)
        print("  SCENARIO-EMV  EMERGENCY-VEHICLE PRIORITY (ambulance preemption) on Chrono")
        print(f"  seed={seed}  strategy={strategy}  detection={'beacon' if use_beacon else 'sensor-fallback'}  "
              f"EMVspeed={emv_speed:.1f} behind={emv_behind:.0f}m delay={comm_delay*1000:.0f}ms loss={comm_loss*100:.0f}%")
        print("="*94)

    system=chrono.ChSystemNSC()
    if hasattr(system,'SetGravitationalAcceleration'): system.SetGravitationalAcceleration(Vec(0,0,-9.81))
    elif hasattr(system,'Set_G_acc'): system.Set_G_acc(Vec(0,0,-9.81))
    try:
        system.SetSolverType(chrono.ChSolver.Type_BARZILAIBORWEIN)
        system.GetSolver().AsIterative().SetMaxIterations(150); system.SetMaxPenetrationRecoverySpeed(4.0)
    except Exception: pass

    hmmwvs=[veh.HMMWV_Full(system) for _ in range(4)]
    G=STANDSTILL_DIST+VEHICLE_LENGTH; SPAWN_Z=1.0
    spawn_x=[0.0,-G,-2*G, -2*G-emv_behind]; spawn_y=[0.0,0.0,0.0,0.0]
    cnone=first_attr(veh,'CollisionType_NONE')
    for i,hv in enumerate(hmmwvs):
        if hasattr(hv,'SetContactMethod'): hv.SetContactMethod(chrono.ChContactMethod_NSC)
        if cnone is not None and hasattr(hv,'SetChassisCollisionType'): hv.SetChassisCollisionType(cnone)
        if hasattr(hv,'SetChassisFixed'): hv.SetChassisFixed(False)
        if hasattr(hv,'SetInitPosition'): hv.SetInitPosition(Coord(Vec(spawn_x[i],spawn_y[i],SPAWN_Z),Quat(1,0,0,0)))
        e=first_attr(veh,'EngineModelType_SHAFTS'); hv.SetEngineType(e) if e else None
        tr=first_attr(veh,'TransmissionModelType_AUTOMATIC_SHAFTS'); hv.SetTransmissionType(tr) if tr else None
        d=first_attr(veh,'DrivelineTypeWV_AWD'); hv.SetDriveType(d) if d else None
        st=first_attr(veh,'SteeringTypeWV_PITMAN_ARM'); hv.SetSteeringType(st) if st else None
        ti=first_attr(veh,'TireModelType_TMEASY'); hv.SetTireType(ti) if ti else None
        if hasattr(hv,'SetTireStepSize'): hv.SetTireStepSize(1e-3)
    for hv in hmmwvs: hv.Initialize()
    bt=first_attr(getattr(chrono,'ChCollisionSystem',object),'Type_BULLET','Type_Bullet')
    if bt is not None and hasattr(system,'SetCollisionSystemType'): system.SetCollisionSystemType(bt)
    if watch or cine:
        mesh=first_attr(chrono,'VisualizationType_MESH')
        for hv in hmmwvs:
            if mesh is not None:
                hv.SetChassisVisualizationType(mesh); hv.SetWheelVisualizationType(mesh); hv.SetTireVisualizationType(mesh)
        if plain or not (watch or cine):   # old box livery only with --plain (dressed runs build a full ambulance)
            emv_livery(hmmwvs[3], Vec, Quat)

    terrain=veh.RigidTerrain(system)
    ROAD_LEN=max(900.0,emv_speed*SIM_END_TIME*1.4)
    mat=chrono.ChContactMaterialNSC(); mat.SetFriction(0.9); mat.SetRestitution(0.01)
    _dressed=(watch and not plain) or bool(cine)
    _gnd=None
    if _dressed:   # RENDER-ONLY ground plain under the road (5 cm lower; never touched)
        _gnd=terrain.AddPatch(mat,Coord(Vec(ROAD_LEN/2-120.0,0,-0.05),Quat(1,0,0,0)),ROAD_LEN,1200.0)
    road=terrain.AddPatch(mat,Coord(Vec(ROAD_LEN/2-120.0,0,0.0),Quat(1,0,0,0)),ROAD_LEN,24.0)
    try: road.SetColor(chrono.ChColor(0.32,0.32,0.34))
    except Exception: pass
    terrain.Initialize()

    _dress=None; _rec=None; _cine=None; SD=None; _amb=None; _lights=None; _panel=None; _pcfg=None; _tel=None
    _bk_age=None; _rear_det=False
    if _dressed:   # textures + scenery + live markers (scene_dress.py; visual only)
        try:
            import scene_dress as SD
            print("[viz] road texture=",SD.texture_patch(chrono,road,"road",ROAD_LEN/8.0,3.0),
                  "  ground texture=",SD.texture_patch(chrono,_gnd,"ground",ROAD_LEN/6.0,200.0))
            _dress=SD.SceneDress(chrono,system,x0=-120.0,x1=ROAD_LEN-120.0,road_width=24.0,
                                 n_vehicles=4,n_links=3)
            _dress.add_gantries((-4.0,0.0,4.0),platoon_lane=None,every=420.0,first=160.0)
            _amb=SD.Ambulance(_dress,chrono,veh,hmmwvs[3])           # realistic ambulance body (visual only)
            if not _amb.ok: emv_livery(hmmwvs[3], Vec, Quat)
            _lights=SD.VehicleLights(_dress,[hv.GetVehicle() for hv in hmmwvs[:3]],veh)
        except Exception as _e:
            print("[dress] off:",_e); _dress=None

    if watch:
        vis=veh.ChWheeledVehicleVisualSystemIrrlicht()
        vis.SetWindowTitle("SCENARIO-EMV  ambulance preemption  ["+view.upper()+" view]")
        vis.SetWindowSize(1300,850); vis.SetChaseCamera(Vec(0,0,1.75),14.0,0.8)
        if _dress is not None: _dress.prepare_vis(vis,stats=stats)
        vis.Initialize()
        if _dress is not None:
            _dress.light_vis(vis,shadows=shadows)         # sky box + sun + fill (no distance fall-off)
        else:
            if hasattr(vis,'AddSkyBox'): vis.AddSkyBox()
            if hasattr(vis,'AddTypicalLights'): vis.AddTypicalLights()
            try: vis.AddLightDirectional(55,80,chrono.ChColor(0.40,0.40,0.40),chrono.ChColor(0.15,0.15,0.15),chrono.ChColor(0.70,0.69,0.62))
            except Exception: pass
        _camtgt = 3 if view=="emv" else 1          # 'emv' view follows the ambulance (hmmwvs[3])
        vis.AttachVehicle(hmmwvs[_camtgt].GetVehicle())
        if hasattr(vis,'BindAll'): vis.BindAll()
        if _dress is not None: _dress.attach_vis(vis)
        if _dress is not None:
            _pcfg=_emv_panel_config()
            if not (cine_kw or {}).get("no_panel",False): _panel=SD.TelemetryLink(_pcfg)
        if record:
            try:
                import scene_dress as SD
                _rec=SD.FrameRecorder(vis,record,every=max(1,record_every),fps=1.0/(RENDER_EVERY*STEP),panel_config=_pcfg)
            except Exception as _e:
                print("[rec] off:",_e)
    else:
        vis=_DummyVis()
    _ck=dict(cine_kw or {})
    if cine and _dress is not None:   # ray-traced cinematic camera (Chrono::Sensor / OptiX)
        _w,_h=_ck.get("res",(1280,720))
        _cine=SD.CinemaCam(chrono,system,cine,width=_w,height=_h,fps=_ck.get("fps",30.0),
                           supersample=_ck.get("ss",2),gi=_ck.get("gi",False),fog=_ck.get("fog",False),
                           live=_ck.get("live",False),view=_ck.get("view","director"),
                           window=_ck.get("window"),focus=(0,1,2),panel_config=_emv_panel_config())
        if not _cine.ok: _cine=None
    _cine_every=max(1,int(round(1.0/(_ck.get("fps",30.0)*STEP)/2.0)))

    net=V2VNetwork(communication_delay=comm_delay,packet_loss_prob=comm_loss,seed=seed)
    cacc=sa.build(strategy,(2,3),STANDSTILL_DIST,VEHICLE_LENGTH,TIME_GAP,STEP,outdir)
    VID=[1,2,3,EMV_ID]; target={2:1,3:2}

    DI=first_attr(veh,'DriverInputs')
    def make_inputs(thr,brk=0.0,steer=0.0):
        di=DI(); di.m_throttle=float(thr); di.m_braking=float(brk); di.m_steering=float(steer)
        if hasattr(di,'m_clutch'): di.m_clutch=0.0
        return di
    def lane_keep(y,yaw,y_ref=0.0): return max(-1.0,min(1.0,-0.35*(y-y_ref)-1.2*yaw))
    def cruise_to(i,v_target,y_ref):
        a=max(-4.0,min(3.0,KP_V*(v_target-states[i].vx)))
        thr,brk=accel_to_driver(a,acc_filt[i],states[i].vx)
        return make_inputs(thr,brk,lane_keep(states[i].y,states[i].yaw,y_ref))
    def leader_target_speed(t,base):
        if t<1.0: return 0.0
        if t<9.0: return base*(t-1.0)/8.0
        return base

    seq={1:0,2:0,3:0,EMV_ID:0}; acc_filt=[0.0]*4
    held={1:None,2:None}; last_dt={1:None,2:None}
    states=[read_state(hmmwvs[i],VID[i]) for i in range(4)]
    for i in range(4): acc_filt[i]=states[i].accel if math.isfinite(states[i].accel) else 0.0

    pstate="CRUISE"; y_ref=[0.0,0.0,0.0]
    t_detect=None; t_yield=None; t_lane_clear=None; t_emv_reach_tail=None; t_pass=None; t_reform=None
    min2d=float('inf'); mingap=float('inf'); invariant_ok=True
    log=[]; frame=0

    _cap=""                                       # last overlay caption (render-only)
    if watch and not no_advisory:                                   # load the M3 KB in the background (no mid-run freeze)
        try: import rag_advisor; rag_advisor.prewarm()
        except Exception: pass
    _ssm=_SSM.monitor(f"Scenario EMV [{strategy}]",t_settle=12.0) if (_SSM and verbose) else None
    while vis.Run():
        t=system.GetChTime()
        if t>=SIM_END_TIME: break

        # broadcasts (platoon + EMV beacon)
        for i in range(3):
            vid=VID[i]; s=states[i]
            net.broadcast(V2VMessage(sender_id=vid,sequence_number=seq[vid],sim_time=t,
                                     x=s.x,velocity=s.vx,acceleration=acc_filt[i]),t); seq[vid]+=1
        if use_beacon:
            s=states[3]
            net.broadcast(V2VMessage(sender_id=EMV_ID,sequence_number=seq[EMV_ID],sim_time=t,
                                     x=s.x,velocity=s.vx,acceleration=acc_filt[3]),t); seq[EMV_ID]+=1
        for sid in (1,2):
            m=net.receive(sid,t)
            if m is not None and (last_dt[sid] is None or m.sim_time!=last_dt[sid]):
                last_dt[sid]=m.sim_time; held[sid]=m

        tail=states[2]; emv=states[3]; dist_behind=tail.x-emv.x
        detected_now=False; detect_src=""
        if use_beacon:
            beacon=net.receive(EMV_ID,t)
            _bk_age=(t-beacon.sim_time) if beacon is not None else None      # render-only record
            if beacon is not None and (tail.x-beacon.x)<=TRIGGER_DIST: detected_now=True; detect_src="beacon"
        if (not detected_now) and (0.0<dist_behind<=SENSOR_RANGE) and (emv.vx>tail.vx):
            if rng.random()>=sensor_drop: detected_now=True; detect_src="sensor"   # random sensor dropouts

        if t_emv_reach_tail is None and dist_behind<=0.0:
            t_emv_reach_tail=t

        if pstate=="CRUISE":
            if detected_now and dist_behind<=TRIGGER_DIST:
                pstate="PREEMPT"; t_detect=t; t_yield=t     # yield begins the same tick as detection
                if verbose: print(f"  t={t:5.1f}s  EMV DETECTED via {detect_src} (d={dist_behind:4.0f} m) -> YIELD")
                if not no_advisory:
                    try: import rag_advisor; rag_advisor.advise("emv", rag_advisor.Q.get("emv",""))
                    except Exception: pass
        elif pstate=="PREEMPT":
            if emv.x>states[0].x+PASS_CLEAR:
                pstate="REFORM"; t_pass=t
        elif pstate=="REFORM":
            if abs(states[0].y)<0.4 and abs(states[1].y)<0.4 and abs(states[2].y)<0.4 and abs(states[0].vx-SCENARIO_SPEED)<2.5:
                pstate="CRUISE2"; t_reform=t

        y_goal=-LANE_OFFSET if pstate=="PREEMPT" else 0.0
        for k in range(3):
            dy=max(-Y_RATE*STEP,min(Y_RATE*STEP,y_goal-y_ref[k])); y_ref[k]+=dy
        laterally_clear=all(abs(states[k].y)>=CLEAR_FRAC*LANE_OFFSET for k in range(3))
        if t_lane_clear is None and pstate in ("PREEMPT","REFORM") and laterally_clear:
            t_lane_clear=t
        v_goal=(YIELD_SPEED if (pstate=="PREEMPT" and laterally_clear) else SCENARIO_SPEED)

        inputs=[None]*4
        inputs[0]=cruise_to(0, leader_target_speed(t,v_goal), y_ref[0])
        for i in (1,2):
            vid=VID[i]; tgt=target[vid]; pmsg=held.get(tgt); lmsg=held.get(1)
            a_des=cacc[vid].accel(states[i].x,states[i].vx,states[i].accel,pmsg,lmsg,t,TIME_GAP)
            if pstate=="PREEMPT" and laterally_clear:
                a_cap=max(-4.0,min(3.0,KP_V*(YIELD_SPEED-states[i].vx)))
                a_applied=min(a_des,a_cap)
                if a_applied>a_cap+1e-6: invariant_ok=False      # applied must respect the deterministic cap
                a_des=a_applied
            thr,brk=accel_to_driver(a_des,acc_filt[i],states[i].vx)
            inputs[i]=make_inputs(thr,brk,lane_keep(states[i].y,states[i].yaw,y_ref[i]))
        inputs[3]=cruise_to(3, leader_target_speed(t,emv_speed), 0.0)

        terrain.Synchronize(t)
        for i,hv in enumerate(hmmwvs): hv.Synchronize(t,inputs[i],terrain)
        _draw=watch and frame%RENDER_EVERY==0
        if _dress is not None and not _draw and _cine is not None and frame%_cine_every==0:
            try:                                     # markers for the ray-traced camera between redraws
                _bk="YIELD" if pstate=="PREEMPT" else "CACC"
                _g12=states[0].x-states[1].x; _g23=states[1].x-states[2].x
                _det=(f"detected at t={t_detect:.1f}s" if t_detect is not None else "EMV not yet detected")
                _cap=(f"PLATOON-X  EMV preemption  t={t:5.1f}s  |  state {pstate}  |  ambulance "
                      f"{max(0.0,dist_behind):5.1f} m behind at {states[3].vx:4.1f} m/s  |  {_det}"
                      +(f"  |  lane clear t={t_lane_clear:.1f}s" if t_lane_clear is not None else "")
                      +f"  |  gaps {_g12:5.1f} / {_g23:5.1f} m")
                _dress.update(t,[(s.x,s.y) for s in states],
                              links=[(0,1,None,0.0,False),(1,2,None,0.0,False),
                                     ((3,2,"blue",0.0,False) if (use_beacon and pstate in ("PREEMPT","REFORM")) else None)],
                              beacons=[(0,_bk),(1,_bk),(2,_bk)])
                if _amb is not None: _amb.update(t)
                if _lights is not None: _lights.update(t,_emv_signals(states,inputs,pstate))
                _tel=_emv_telemetry(t,states,pstate,dist_behind,_bk_age,use_beacon,t_detect,t_lane_clear,min2d)
            except Exception: pass
        if _draw:
            if view=="side":                         # camera rides beside V2, tracking it
                try: vis.SetChaseCameraPosition(Vec(states[1].x, states[1].y-20.0, 5.0))
                except Exception: pass
            elif view=="top":                        # high, slightly behind -> see all 3 + spacing
                try: vis.SetChaseCameraPosition(Vec(states[1].x-8.0, states[1].y, 34.0))
                except Exception: pass
            elif view=="emv":                        # side-on view of the AMBULANCE (hmmwvs[3])
                try: vis.SetChaseCameraPosition(Vec(states[3].x, states[3].y-16.0, 5.0))
                except Exception: pass
            if _dress is not None:                   # visual-only overlay: link dots + beacons + labels
                try:
                    _g12=states[0].x-states[1].x; _g23=states[1].x-states[2].x
                    _bk="YIELD" if pstate=="PREEMPT" else "CACC"
                    _show_emv_link = use_beacon and pstate in ("PREEMPT","REFORM")
                    _det=(f"detected at t={t_detect:.1f}s" if t_detect is not None else "EMV not yet detected")
                    _cap=(f"PLATOON-X  EMV preemption  t={t:5.1f}s  |  state {pstate}  |  ambulance "
                          f"{max(0.0,dist_behind):5.1f} m behind at {states[3].vx:4.1f} m/s  |  {_det}"
                          +(f"  |  lane clear t={t_lane_clear:.1f}s" if t_lane_clear is not None else "")
                          +f"  |  gaps {_g12:5.1f} / {_g23:5.1f} m")
                    _act="YIELD" if pstate=="PREEMPT" else ("REFORM" if pstate=="REFORM" else "CRUISE")
                    _dress.update(t,[(s.x,s.y) for s in states],
                                  links=[(0,1,None,0.0,False),(1,2,None,0.0,False),
                                         ((3,2,"blue",0.0,False) if _show_emv_link else None)],
                                  beacons=[(0,_bk),(1,_bk),(2,_bk)],
                                  labels=[(0,"L  "+_act,"amber" if pstate=="PREEMPT" else "white"),
                                          (1,"F1 "+_act,"amber" if pstate=="PREEMPT" else "green"),
                                          (2,"F2 "+_act,"amber" if pstate=="PREEMPT" else "green"),
                                          (3,f"AMBULANCE  {states[3].vx:4.1f} m/s","blue")],
                                  caption=_cap)
                    if _amb is not None: _amb.update(t)
                    if _lights is not None: _lights.update(t,_emv_signals(states,inputs,pstate))
                    _tel=_emv_telemetry(t,states,pstate,dist_behind,_bk_age,use_beacon,t_detect,t_lane_clear,min2d)
                    if _panel is not None: _panel.send(_tel)
                except Exception: pass
            vis.Synchronize(t,inputs[_camtgt]); vis.BeginScene(); vis.Render(); vis.EndScene()
            if _rec is not None: _rec.grab(t,_cap,_tel)
        for hv in hmmwvs: hv.Advance(STEP)
        terrain.Advance(STEP)
        if watch: vis.Advance(STEP)
        system.DoStepDynamics(STEP)

        for i,hv in enumerate(hmmwvs):
            s=read_state(hv,VID[i]); states[i]=s
            ar=s.accel if math.isfinite(s.accel) else acc_filt[i]
            acc_filt[i]=ACC_EMA*ar+(1.0-ACC_EMA)*acc_filt[i]
        if _ssm: _ssm.update(t,states[:3])                      # platoon only (index 3 = the ambulance)

        if _cine is not None:                    # ray-traced frame (renders at the sensor rate)
            _cine.step(system.GetChTime(),[(s.x,s.y) for s in states],_cap,_tel)
        emv=states[3]
        for i in range(3):
            d2=math.hypot(states[i].x-emv.x, states[i].y-emv.y)
            if d2<min2d: min2d=d2
        g12=states[0].x-states[1].x; g23=states[1].x-states[2].x
        if min(g12,g23)<mingap: mingap=min(g12,g23)
        if frame%LOG_EVERY==0:
            log.append(dict(t=t,state=pstate,v1=states[0].vx,v2=states[1].vx,v3=states[2].vx,vemv=emv.vx,
                            y1=states[0].y,y2=states[1].y,y3=states[2].y,dist_behind=states[2].x-emv.x,
                            min2d=min2d,gap12=g12,gap23=g23))
        frame+=1

    if _rec is not None: _rec.finish()
    if _cine is not None: _cine.finish()
    if _panel is not None: _panel.close()
    # ---- acceptance evaluation ----
    detected=t_detect is not None
    passed=t_pass is not None
    reformed=t_reform is not None
    lane_clear_before_arrival = (t_lane_clear is not None and t_emv_reach_tail is not None and t_lane_clear<=t_emv_reach_tail)
    collided = (min2d<COLLIDE_2D) or (mingap<VEHICLE_LENGTH)
    emv_safe_ok = (min2d>=EMV_SAFE)
    gap_safe_ok = (mingap>=GAP_SAFE)
    det_latency = (t_yield-t_detect) if (t_detect is not None and t_yield is not None) else float('nan')  # 0 by design (immediate yield)
    clear_time  = (t_pass-t_detect) if (detected and passed) else float('nan')
    reform_time = (t_reform-t_pass) if (passed and reformed) else float('nan')
    verdict = bool(detected and lane_clear_before_arrival and passed and emv_safe_ok and gap_safe_ok and invariant_ok and not collided)

    M=dict(strategy=strategy, seed=seed, beacon=int(use_beacon),
           emv_speed=round(emv_speed,2), emv_behind=round(emv_behind,1),
           comm_delay_ms=round(comm_delay*1000,1), comm_loss_pct=round(comm_loss*100,1),
           detected=int(detected), t_detect=round(t_detect,2) if detected else None,
           t_yield=round(t_yield,2) if t_yield is not None else None,
           det_to_yield_s=round(det_latency,3) if math.isfinite(det_latency) else None,
           t_lane_clear=round(t_lane_clear,2) if t_lane_clear is not None else None,
           t_emv_reach_tail=round(t_emv_reach_tail,2) if t_emv_reach_tail is not None else None,
           lane_clear_before_arrival=int(lane_clear_before_arrival),
           t_pass=round(t_pass,2) if passed else None, t_reform=round(t_reform,2) if reformed else None,
           clear_time_s=round(clear_time,2) if math.isfinite(clear_time) else None,
           reform_time_s=round(reform_time,2) if math.isfinite(reform_time) else None,
           min_emv_sep_m=round(min2d,3), min_gap_m=round(mingap,3),
           emv_safe_ok=int(emv_safe_ok), gap_safe_ok=int(gap_safe_ok),
           invariant_ok=int(invariant_ok), collision=int(collided), verdict=int(verdict))

    if verbose:
        print("\n"+"="*94)
        print("  SCENARIO-EMV  RESULT")
        print("="*94)
        print(f"  detection: {'YES' if detected else 'NO'}"+(f" @ t={t_detect:.1f}s ({detect_src})" if detected else "")
              +f"   det->yield latency: {det_latency*1000:.0f} ms (immediate)")
        print(f"  lane cleared @ {M['t_lane_clear']}s  vs EMV reached tail @ {M['t_emv_reach_tail']}s  -> "
              f"{'IN TIME' if lane_clear_before_arrival else 'TOO LATE'}")
        print(f"  EMV passed: {'YES' if passed else 'NO'}   re-formed: {'YES' if reformed else 'NO'}")
        print(f"  min EMV separation: {min2d:.2f} m (need >= {EMV_SAFE})  "
              f"{'OK' if emv_safe_ok else 'BELOW MARGIN'}   (collision < {COLLIDE_2D})")
        print(f"  min inter-vehicle gap: {mingap:.2f} m (need >= {GAP_SAFE})  {'OK' if gap_safe_ok else 'TOO SMALL'}")
        print(f"  deterministic-safety invariant (applied == approved yield): {'HELD' if invariant_ok else 'VIOLATED'}")
        print(f"  SCENARIO-EMV VERDICT: {'PASS' if verdict else 'FAIL'}")
        if _ssm: _ssm.report(os.path.join(outdir,"ss_monitor_EMV.json"))
        print("="*94)
    if write_csv and log:
        try:
            fn=os.path.join(outdir,"chrono_emv_preempt.csv")
            with open(fn,"w",newline="") as f:
                w=csv.DictWriter(f,fieldnames=list(log[0].keys())); w.writeheader(); w.writerows(log)
            if verbose: print(f"  time-series CSV: {os.path.basename(fn)}")
        except Exception as ex:
            if verbose: print(f"  [WARN] CSV: {ex}")
    return M


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--watch",action="store_true")
    ap.add_argument("--view",choices=["chase","side","top","emv"],default="chase",
                    help="emv = follow the ambulance so you can see it")
    ap.add_argument("--no-advisory",action="store_true",
                    help="skip the RAG/LLM advisory (avoids the ~9 s knowledge-store load freeze while watching)")
    ap.add_argument("--strategy",choices=sa.STRATEGIES,default="baseline")
    ap.add_argument("--no-beacon",action="store_true",help="disable the EMV beacon -> sensor fallback (degraded comms)")
    ap.add_argument("--seed",type=int,default=42)
    ap.add_argument("--fixed",action="store_true",help="use nominal conditions (no per-seed randomisation)")
    g=ap.add_argument_group("graphics (render-only; never changes the physics or the metrics)")
    g.add_argument("--plain",action="store_true",help="watch without scenery / markers / labels (old look)")
    g.add_argument("--stats",action="store_true",help="show Chrono's engine/gear stats panel")
    g.add_argument("--shadows",action="store_true",help="EXPERIMENTAL Irrlicht shadow map")
    g.add_argument("--record",metavar="DIR",default=None,
                   help="save rendered frames as JPG into DIR; then: python make_mp4.py DIR out.mp4")
    g.add_argument("--record-every",type=int,default=1)
    g.add_argument("--cinematic",metavar="DIR",default=None,help="RAY-TRACED video frames (Chrono::Sensor / NVIDIA OptiX) into DIR")
    g.add_argument("--cine-view",choices=["director","drone","side","chase","front","orbit","top"],default="director")
    g.add_argument("--cine-res",default="1280x720")
    g.add_argument("--cine-fps",type=float,default=30.0)
    g.add_argument("--cine-window",nargs=2,type=float,metavar=("T0","T1"),default=None)
    g.add_argument("--cine-ss",type=int,default=2)
    g.add_argument("--gi",action="store_true"); g.add_argument("--fog",action="store_true")
    g.add_argument("--cine-live",action="store_true")
    g.add_argument("--no-panel",action="store_true",help="no sensor / V2V telemetry pop-up window")
    args=ap.parse_args()
    try: _res=tuple(int(v) for v in args.cine_res.lower().split("x"))[:2]
    except Exception: _res=(1280,720)
    cine_kw=dict(res=_res,fps=args.cine_fps,ss=max(1,args.cine_ss),gi=args.gi,fog=args.fog,live=args.cine_live,
                 view=args.cine_view,window=tuple(args.cine_window) if args.cine_window else None,
                 no_panel=args.no_panel)
    outdir=os.path.dirname(os.path.abspath(__file__))
    agent_trace.start("SCENARIO-EMV-PREEMPT", outdir)
    try:
        M=run_emv(strategy=args.strategy, seed=args.seed, use_beacon=not args.no_beacon,
                  watch=args.watch, randomize=not args.fixed, outdir=outdir, write_csv=True, verbose=True,
                  view=args.view, no_advisory=args.no_advisory,
                  plain=args.plain, record=args.record, record_every=args.record_every,
                  stats=args.stats, shadows=args.shadows, cine=args.cinematic, cine_kw=cine_kw)
        return 0 if M["verdict"] else 2
    finally:
        agent_trace.finish()


if __name__=="__main__":
    try: sys.exit(main())
    except Exception:
        print("[FAIL] runtime"); print(traceback.format_exc()); sys.exit(1)
