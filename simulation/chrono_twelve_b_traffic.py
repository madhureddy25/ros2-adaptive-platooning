#!/usr/bin/env python3
"""
CHRONO-12B: JOIN-IN-MIDDLE -- a candidate inserts BETWEEN two platoon members.

Extends 12A. An existing 2-vehicle platoon (V1 leader, V3 following V1 via frozen CACC)
is running. Candidate V2 approaches in the ADJACENT lane and asks to insert into the slot
between V1 and V3, giving final order V1 -> V2 -> V3. Additive supervisor only; frozen
V2V + CACC untouched.

Maneuver sequence (V2V join handshake + gap-opening + lane change):
  * V2 (adjacent lane) pulls alongside the target slot and sends a V2V JOIN REQUEST.
  * Leader runs the multi-criteria ADMISSION ASSESSMENT (token, capacity, safe gap,
    relative speed, comms quality). Comms-gated: GOOD -> normal gap, DEGRADED -> wider gap.
  * On accept: GAP-OPENING -- the rear member V3 temporarily widens its time-gap so a slot
    opens behind V1. When the slot is large enough, V2 executes a LANE-CHANGE INSERTION
    into it and engages the frozen CACC on V1.
  * V3 then re-targets V2 (CACC on V2) at its normal gap. Handshake completes with an ack.

Verdict: V2 admitted + inserted, order V1->V2->V3, platoon stable, no collision during the
gap-opening / lane-change. Terminology: Admission Criteria + V2V Join Handshake +
Gap-Opening + Join-in-Middle Maneuver.

Run from project root, chrono_env:   python chrono_twelve_b_joinmid.py   [--watch] [--view side|top]
"""
import sys, os, math, csv, argparse, traceback
from dataclasses import dataclass

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.getcwd())
import agent_trace   # non-invasive agent tracing (LangSmith + local JSONL/HTML); must precede src.agents

try:
    import pychrono as chrono
    import pychrono.vehicle as veh
except Exception:
    print("[FAIL] pychrono import"); print(traceback.format_exc()); sys.exit(1)
try:
    from src.v2v_network import V2VNetwork, V2VMessage
    from src.cacc_controller import CACCController, PhysicsState, ControlCommand
    from src.agents.topology import TopologySupervisor, VehicleHeartbeat, TopologyPlan
except Exception:
    print("[FAIL] Phase-1 src import (run from project root, chrono_env)")
    print(traceback.format_exc()); sys.exit(1)

# ---------------- params ----------------
SIM_END_TIME=60.0; STEP=2e-3; LOG_EVERY=10; RENDER_EVERY=15
TIME_GAP=0.5; STANDSTILL_DIST=4.0; VEHICLE_LENGTH=4.6
CRUISE_SPEED=20.0                 # actuator FF reference
SCENARIO_SPEED=15.0               # platoon cruise for this scenario
COMM_DELAY=0.10; PACKET_LOSS=0.05
A_ACCEL_REF=2.5; A_BRAKE_REF=5.0; KP_TRIM=0.15; ACC_EMA=0.20; FF_CRUISE=0.50; KP_V=1.0
HB_PERIOD=0.05                     # heartbeat period (matches M5 default)
# ---- CHRONO-12B join-in-middle params (additive layer; frozen src untouched) ----
MAX_PLATOON=3
LANE_OFFSET=-4.0                   # adjacent-lane lateral position for the candidate (m)
CATCHUP_SPEED=16.8                 # candidate pulls alongside the slot a bit faster (m/s)
SLOT_ALONGSIDE=6.0                 # request when candidate x is within this of the slot centre (m)
MIN_SAFE_GAP=8.0                   # admission: available longitudinal room check (m)
MAX_REL_SPEED=4.0                  # admission: |candidate-slot| speed under this (m/s)
ASSESS_DUR=0.15                    # leader admission-assessment time (s)
CONFIRM_DUR=0.15                   # confirm + acknowledge time (s)
PLATOON_KEY="PLTN-2025"            # simulated shared membership token (NOT a real credential)
CAND_TOKEN={2:"PLTN-2025"}         # V2 is the only join-in-middle candidate
COMMS_GOOD=0.12; COMMS_DEGRADED=0.25         # info-age gates: <=GOOD normal, <=DEGRADED wider, else defer
H_NORMAL=0.5; H_MARGIN=0.8         # admitted CACC time-gap: good vs degraded comms
H_GAPOPEN=1.6                      # rear member V3 widens to this time-gap to open the slot
SLOT_READY=30.0                    # V1-V3 gap needed before the lane-change insertion may start (m)
INSERT_DUR=3.0                     # lane-change insertion duration (s) for the lateral move
DEGRADE_WINDOW=(0.0,0.0); DEGRADE_DELAY=0.10   # (kept for compatibility; V2 joins under GOOD comms here)
REQUEST_EARLIEST=5.0               # let the platoon settle before the join request
# --- interactive traffic: several DIFFERENT vehicle models in neighbouring lanes ---
MERGE_CLEAR=20.0                   # candidate holds the lane-change while adjacent-lane traffic is within +/- this (m)
LANE_CHECK_BAND=6.0                # only traffic within this lateral distance of the candidate counts as "adjacent"
TRAFFIC_CLEAR_T=22.0               # the blocker then accelerates and clears the merge zone (s)
TRAFFIC_FAST=18.5                  # blocker post-clear speed (m/s)
# each row: (model preference, lane y, start x, cruise speed m/s, is the merge-zone blocker?)
TRAFFIC_SPECS=[
 ("Sedan",  -8.0,  -9.0,  15.0, True),    # car in the lane beside candidate (-4) -> V2 must yield to it
 ("CityBus", 6.0,  35.0, 12.5, False),    # slower bus, right lane on the road (background)
 ("Sedan",  10.0, -55.0, 17.5, False),    # faster car overtaking in the far right lane
 ("UAZBUS",  6.0,-130.0, 14.0, False),    # van further back, right lane
]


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
    yr=0.0
    if hasattr(body,'GetAngVelLocal'):
        try: yr=body.GetAngVelLocal().z
        except Exception: pass
    return VState(vid,pos.x,pos.y,pos.z,velb.x,spd,accb.x,yaw,yr)

def hold_throttle(v): return max(0.0,min(1.0,FF_CRUISE*(v/CRUISE_SPEED)**2))
def accel_to_driver(a_des,a_meas,v):
    trim=KP_TRIM*(a_des-a_meas)
    if a_des>=0.0: return max(0.0,min(1.0,hold_throttle(v)+a_des/A_ACCEL_REF+trim)),0.0
    return 0.0,max(0.0,min(1.0,(-a_des)/A_BRAKE_REF-trim))
def leader_target_speed(t):
    if t<1.0: return 0.0
    if t<9.0: return SCENARIO_SPEED*(t-1.0)/8.0
    return SCENARIO_SPEED

class _DummyVis:
    def Run(self): return True
    def Synchronize(self,*a,**k): pass
    def BeginScene(self,*a,**k): pass
    def Render(self,*a,**k): pass
    def EndScene(self,*a,**k): pass
    def Advance(self,*a,**k): pass


import strategy_adapter as sa         # pluggable 6-strategy controller switch (additive)
try:
    import string_stability as _SSM      # runtime string-stability monitor (print-only, additive)
except Exception:
    _SSM = None

def main():
    ap=argparse.ArgumentParser(); ap.add_argument("--watch",action="store_true")
    ap.add_argument("--view",choices=["chase","side","top"],default="chase")
    ap.add_argument("--plain",action="store_true",help="watch without the new scenery / markers / labels")
    ap.add_argument("--stats",action="store_true",help="show Chrono's engine/gear stats panel")
    ap.add_argument("--shadows",action="store_true",help="EXPERIMENTAL Irrlicht shadow map")
    ap.add_argument("--no-panel",action="store_true",help="no sensor / V2V telemetry pop-up window")
    ap.add_argument("--record",metavar="DIR",default=None,help="save frames + telemetry for make_mp4.py")
    ap.add_argument("--record-every",type=int,default=1)
    ap.add_argument("--strategy",choices=sa.STRATEGIES,default="baseline",
                    help="control strategy for the followers (default baseline CACC)")
    args=ap.parse_args()
    outdir=os.path.dirname(os.path.abspath(__file__)); watch=args.watch
    agent_trace.start("CHRONO-12B-TRAFFIC", outdir)
    Vec=first_attr(chrono,'ChVector3d','ChVectorD'); Quat=first_attr(chrono,'ChQuaterniond','ChQuaternionD')
    Coord=first_attr(chrono,'ChCoordsysd','ChCoordsys')
    print("="*94)
    print("  CHRONO-12B+TRAFFIC  JOIN-IN-MIDDLE with adjacent-lane traffic (merge-gap / lane-clear gate)")
    print("="*94)

    system=chrono.ChSystemNSC()
    if hasattr(system,'SetGravitationalAcceleration'): system.SetGravitationalAcceleration(Vec(0,0,-9.81))
    elif hasattr(system,'Set_G_acc'): system.Set_G_acc(Vec(0,0,-9.81))
    try:
        system.SetSolverType(chrono.ChSolver.Type_BARZILAIBORWEIN)
        system.GetSolver().AsIterative().SetMaxIterations(150); system.SetMaxPenetrationRecoverySpeed(4.0)
    except Exception: pass

    hmmwvs=[veh.HMMWV_Full(system) for _ in range(3)]
    spawn_x=[0.0,-26.0,-18.0]; spawn_y=[0.0,LANE_OFFSET,0.0]; SPAWN_Z=1.0   # V1 lead, V3 follows(member), V2 in adjacent lane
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
    # ---- interactive traffic: several DIFFERENT vehicle models (Sedan / CityBus / UAZBUS ...) ----
    def build_traffic(kind,x,y):
        cls=first_attr(veh,kind,'HMMWV_Full')          # fall back to HMMWV if the model isn't in this build
        try: v=cls(system)
        except Exception: v=veh.HMMWV_Full(system)
        def guard(fn,*a):
            if hasattr(v,fn):
                try: getattr(v,fn)(*a)
                except Exception: pass
        guard('SetContactMethod',chrono.ChContactMethod_NSC)
        if cnone is not None: guard('SetChassisCollisionType',cnone)
        guard('SetChassisFixed',False)
        guard('SetInitPosition',Coord(Vec(x,y,SPAWN_Z),Quat(1,0,0,0)))
        for fn,enum in [('SetEngineType','EngineModelType_SHAFTS'),
                        ('SetTransmissionType','TransmissionModelType_AUTOMATIC_SHAFTS'),
                        ('SetDriveType','DrivelineTypeWV_AWD'),
                        ('SetSteeringType','SteeringTypeWV_PITMAN_ARM'),
                        ('SetTireType','TireModelType_TMEASY')]:
            en=first_attr(veh,enum)
            if en is not None: guard(fn,en)
        guard('SetTireStepSize',1e-3)
        return v
    traffics=[]
    for kind,ly,x0,spd,blk in TRAFFIC_SPECS:
        traffics.append(dict(v=build_traffic(kind,x0,ly),kind=kind,lane=ly,spd=spd,blk=blk,acc=0.0,yaw=0.0,st=None))
    for hv in hmmwvs: hv.Initialize()
    for tr in traffics:
        try: tr['v'].Initialize()
        except Exception as e: print(f"[traffic] {tr['kind']} init failed ({e}) -> skipping"); tr['v']=None
    traffics=[tr for tr in traffics if tr['v'] is not None]
    print(f"[traffic] spawned: {', '.join(tr['kind'] for tr in traffics)}")
    bt=first_attr(getattr(chrono,'ChCollisionSystem',object),'Type_BULLET','Type_Bullet')
    if bt is not None and hasattr(system,'SetCollisionSystemType'): system.SetCollisionSystemType(bt)
    if watch:
        mesh=first_attr(chrono,'VisualizationType_MESH')
        for hv in list(hmmwvs)+[tr['v'] for tr in traffics]:
            if mesh is not None:
                try: hv.SetChassisVisualizationType(mesh); hv.SetWheelVisualizationType(mesh); hv.SetTireVisualizationType(mesh)
                except Exception: pass

    terrain=veh.RigidTerrain(system)
    ROAD_LEN=max(800.0,SCENARIO_SPEED*SIM_END_TIME*1.4)
    mat=chrono.ChContactMaterialNSC(); mat.SetFriction(0.9); mat.SetRestitution(0.01)
    # --- desert environment: wide sand plain + the road strip raised on top ---
    def _tex(patch,keywords,sx,sy,fallback_rgb):
        # auto-discover a texture image from whatever this Chrono install ships
        bases=[chrono.GetChronoDataFile("terrain/textures/"),
               chrono.GetChronoDataFile("textures/"),
               chrono.GetChronoDataFile("vehicle/terrain/textures/")]
        for base in bases:
            if not os.path.isdir(base): continue
            imgs=[f for f in os.listdir(base) if f.lower().endswith((".jpg",".jpeg",".png",".bmp"))]
            pick=next((f for kw in keywords for f in imgs if kw in f.lower()), None)
            if pick:
                try: patch.SetTexture(os.path.join(base,pick),sx,sy); return pick
                except Exception: pass
        try: patch.SetColor(chrono.ChColor(*fallback_rgb))
        except Exception: pass
        return None
    desert=terrain.AddPatch(mat,Coord(Vec(ROAD_LEN/2-100.0,0,-0.05),Quat(1,0,0,0)),ROAD_LEN,
                            1200.0 if (watch and not args.plain) else 400.0)   # wider plain only when dressed
    road  =terrain.AddPatch(mat,Coord(Vec(ROAD_LEN/2-100.0,0, 0.0),Quat(1,0,0,0)),ROAD_LEN,32.0)  # wide multi-lane highway
    dt=_tex(desert,["rock","sand","dirt","desert","soil","gravel"],80.0,40.0,(0.80,0.68,0.45))
    rt=_tex(road,  ["concrete","asphalt","pave","tarmac"],ROAD_LEN/8.0,4.0,(0.32,0.32,0.34))
    print(f"[viz] desert texture={dt}   road texture={rt}")
    terrain.Initialize()
    import scene_dress as SD                       # render-only graphics (no-op headless / --plain)
    _viz=SD.generic_viz(chrono,veh,system,args,watch,"CHRONO-12B  join in the middle + traffic",ROAD_LEN,32.0,
                        hmmwvs=hmmwvs,traffics=traffics,ground=desert,road=road)

    if watch:
        vis=veh.ChWheeledVehicleVisualSystemIrrlicht()
        vis.SetWindowTitle("CHRONO-12B + traffic  ["+args.view.upper()+" view]")
        vis.SetWindowSize(1300,850)
        vis.SetChaseCamera(Vec(0,0,1.75),12.0,0.7)   # chase(rear) default; side/top set per-frame in loop
        _viz.prepare(vis)
        vis.Initialize()
        if not _viz.lights_on(vis):                   # new sky box + sun + fill, else the old lights
            if hasattr(vis,'AddSkyBox'): vis.AddSkyBox()
            if hasattr(vis,'AddTypicalLights'): vis.AddTypicalLights()
            # directional "sun" light: no distance falloff -> whole road stays lit end to end
            try: vis.AddLightDirectional(55,80,chrono.ChColor(0.55,0.55,0.55),chrono.ChColor(0.2,0.2,0.2),chrono.ChColor(1.0,0.98,0.9))
            except Exception as e: print("[viz] directional light unavailable:", e)
        vis.AttachVehicle(hmmwvs[1].GetVehicle())    # watch V2 (the one promoted)
        if hasattr(vis,'BindAll'): vis.BindAll()
        _viz.attach(vis,RENDER_EVERY,STEP)
    else:
        vis=_DummyVis()

    # ---- frozen Phase-1 layers ----
    net=V2VNetwork(communication_delay=COMM_DELAY,packet_loss_prob=PACKET_LOSS,seed=42)
    cacc=sa.build(args.strategy,(2,3),STANDSTILL_DIST,VEHICLE_LENGTH,TIME_GAP,STEP,outdir)
    print(f"  controller strategy: {args.strategy}")
    topo=TopologySupervisor(period=HB_PERIOD)          # FROZEN M5
    VID=[1,2,3]; IDX0={1:0,2:1,3:2}

    DI=first_attr(veh,'DriverInputs')
    def make_inputs(thr,brk=0.0,steer=0.0):
        di=DI(); di.m_throttle=float(thr); di.m_braking=float(brk); di.m_steering=float(steer)
        if hasattr(di,'m_clutch'): di.m_clutch=0.0
        return di
    def lane_keep(y,yaw): return max(-1.0,min(1.0,-0.35*y-1.2*yaw))
    def cruise_inputs(i):
        a=max(-4.0,min(3.0,KP_V*(SCENARIO_SPEED-states[i].vx)))
        thr,brk=accel_to_driver(a,acc_filt[i],states[i].vx)
        return make_inputs(thr,brk,lane_keep(last_y[i],last_yaw[i]))

    # ---- join-in-middle bookkeeping (additive layer; frozen src untouched) ----
    # Existing platoon: V1 leader, V3 following V1 (member). V2 = join-in-middle candidate.
    member={2:False,3:True}                    # V3 is already a platoon member
    target={2:1,3:1}                           # V2 will follow V1; V3 follows V1 now, V2 after insert
    jstate={2:"APPROACH"}                       # APPROACH->REQUESTED->ASSESSING->GAPOPEN->INSERT->MEMBER
    y_ref={1:0.0,2:LANE_OFFSET,3:0.0}          # V2 starts in the adjacent lane
    t_req=None; t_member=None; t_ph=None; insert_t0=None; t_accept=None
    admitted_h={2:H_NORMAL}; admit_rec={}
    cacc[3].time_gap=H_NORMAL                   # V3 already CACC-following V1 at the normal gap
    leader_id=1; comms_off=set()

    seq={1:0,2:0,3:0}; acc_filt=[0.0]*3; last_yaw=[0.0]*3
    held={1:None,2:None}; last_dt={1:None,2:None}; ia_pred={2:0.0}
    states=[read_state(hmmwvs[i],VID[i]) for i in range(3)]
    for i in range(3): acc_filt[i]=states[i].accel if math.isfinite(states[i].accel) else 0.0
    last_y=[states[i].y for i in range(3)]      # seed lateral with spawn lanes
    for k,tr in enumerate(traffics): tr['st']=read_state(tr['v'],90+k)
    wait_logged=False
    def lane_blocked(cx,cy):                       # any adjacent-lane traffic within the merge band?
        for tr in traffics:
            if abs(tr['st'].y-cy)<LANE_CHECK_BAND and abs(tr['st'].x-cx)<MERGE_CLEAR: return tr
        return None
    events=[]; log=[]; frame=0

    def catchup_inputs(i):                     # free candidate closes the gap at CATCHUP_SPEED
        a=max(-4.0,min(3.0,KP_V*(CATCHUP_SPEED-states[i].vx)))
        thr,brk=accel_to_driver(a,acc_filt[i],states[i].vx)
        return make_inputs(thr,brk,lane_keep(last_y[i],last_yaw[i]))

    def assess(vid, gap, rel_speed, info_age, token, size):
        checks={}
        checks["token"]     = (token==PLATOON_KEY)
        checks["capacity"]  = (size < MAX_PLATOON)
        checks["safe_gap"]  = (gap > MIN_SAFE_GAP)
        checks["rel_speed"] = (abs(rel_speed) < MAX_REL_SPEED)
        if   info_age <= COMMS_GOOD:     quality="GOOD";     h=H_NORMAL
        elif info_age <= COMMS_DEGRADED: quality="DEGRADED"; h=H_MARGIN
        else:                            quality="POOR";     h=None
        checks["comms"] = (quality!="POOR")
        ok = all(checks.values())
        decision = "ACCEPT" if ok else ("DEFER" if not checks["comms"] else "REJECT")
        return decision, quality, h, checks

    print(f"[INFO] Existing platoon V1->V3 cruises {SCENARIO_SPEED:.0f} m/s. Candidate V2 requests JOIN-IN-MIDDLE;")
    print(f"[INFO] leader admits, V3 gap-opens (h={H_GAPOPEN:.1f}s). REAL traffic (Sedan/CityBus/UAZBUS) runs in")
    print(f"[INFO] neighbouring lanes; V2 must WAIT for the adjacent lane to clear before the lane change.\n")

    if watch:                                   # load the M3 KB in the background (no mid-run freeze)
        try: import rag_advisor; rag_advisor.prewarm()
        except Exception: pass
    _ssm=_SSM.monitor(f"Scenario 12B+traffic [{args.strategy}]",t_settle=15.0) if _SSM else None
    while vis.Run():
        t=system.GetChTime()
        if t>=SIM_END_TIME: break

        # ---- (optional) channel degradation window ----
        net.communication_delay = DEGRADE_DELAY if (DEGRADE_WINDOW[0]<=t<DEGRADE_WINDOW[1]) else COMM_DELAY

        # ---- V2V broadcast + zero-order-hold receive ----
        for i in range(3):
            vid=VID[i]; s=states[i]
            net.broadcast(V2VMessage(sender_id=vid,sequence_number=seq[vid],sim_time=t,
                                     x=s.x,velocity=s.vx,acceleration=acc_filt[i]),t)
            seq[vid]+=1
        for sid in (1,2):
            m=net.receive(sid,t)
            if m is not None and (last_dt[sid] is None or m.sim_time!=last_dt[sid]):
                last_dt[sid]=m.sim_time; held[sid]=m

        # ---- V2V Join Handshake + gap-opening + lane-change insertion (V2 into the middle) ----
        slot_centre=(states[0].x+states[2].x)/2.0            # midpoint between V1 and V3
        gap_V1V3=states[0].x-states[2].x                     # current slot size
        if not member[2]:
            rel=states[1].vx-states[0].vx                    # V2 speed vs slot front (V1)
            pm=held.get(1); ia=(t-pm.sim_time) if pm is not None else 0.0; ia_pred[2]=ia
            st=jstate[2]
            if st=="APPROACH":
                if t>=REQUEST_EARLIEST and abs(states[1].x-slot_centre)<SLOT_ALONGSIDE:
                    jstate[2]="REQUESTED"; t_req=t; t_ph=t
                    events.append((t,"V2 JOIN-IN-MIDDLE REQUEST (alongside slot V1|V3)"))
                    print(f"  t={t:5.1f}  V2: --JOIN REQUEST (insert between V1,V3)-->  slot V1-V3={gap_V1V3:.1f}m infoAge={ia*1000:.0f}ms")
            elif st=="REQUESTED":
                jstate[2]="ASSESSING"; t_ph=t
            elif st=="ASSESSING":
                if t-t_ph>=ASSESS_DUR:
                    size=1+sum(1 for v in (2,3) if member[v])       # V1 + current members (V3) = 2
                    dec,q,h,checks=assess(2,gap_V1V3,rel,ia,CAND_TOKEN[2],size)
                    admit_rec[2]=dict(decision=dec,quality=q,gap=gap_V1V3,rel=rel,info_age=ia,checks=dict(checks),h=h)
                    tk=lambda b:"OK" if b else "NO"
                    print(f"  t={t:5.1f}  ADMISSION V2: token={tk(checks['token'])} capacity={tk(checks['capacity'])} "
                          f"safe_gap={tk(checks['safe_gap'])} rel_speed={tk(checks['rel_speed'])} comms={q}")
                    if dec=="ACCEPT":
                        admitted_h[2]=h; jstate[2]="GAPOPEN"; t_ph=t; t_accept=t
                        cacc[3].time_gap=H_GAPOPEN                    # rear member V3 opens the slot
                        print(f"           -> ACCEPT (h={h:.2f}s, {q}).  GAP-OPENING: V3 widens to h={H_GAPOPEN:.1f}s")
                        try: import rag_advisor; rag_advisor.advise("join", rag_advisor.Q.get("join",""))
                        except Exception: pass
                        events.append((t,f"V2 admission ACCEPT ({q}); V3 gap-opening"))
                    else:
                        jstate[2]="APPROACH"
                        print(f"           -> {dec} ({q} comms) - retry")
                        events.append((t,f"V2 admission {dec} ({q}) - retry"))
            elif st=="GAPOPEN":
                blk = lane_blocked(states[1].x, states[1].y)             # adjacent-lane traffic beside the candidate?
                if gap_V1V3>=SLOT_READY and blk is not None and not wait_logged:
                    wait_logged=True
                    print(f"  t={t:5.1f}  slot ready but ADJACENT LANE OCCUPIED by {blk['kind']} "
                          f"(dx={blk['st'].x-states[1].x:+.1f} m) -> HOLD merge")
                    events.append((t,f"slot ready; holding merge -> {blk['kind']} in adjacent lane"))
                if gap_V1V3>=SLOT_READY and blk is None:                  # slot open AND adjacent lane clear
                    jstate[2]="INSERT"; insert_t0=t
                    print(f"  t={t:5.1f}  adjacent lane CLEAR. V2: LANE-CHANGE INSERTION begins.")
                    events.append((t,f"lane clear -> V2 lane-change insertion (slot {gap_V1V3:.1f} m)"))
            elif st=="INSERT":
                if (t-insert_t0)>=INSERT_DUR and abs(states[1].y)<0.6:
                    member[2]=True; jstate[2]="MEMBER"; t_member=t
                    cacc[2].time_gap=admitted_h[2]                    # V2 CACC on V1 at admitted gap
                    target[3]=2; cacc[3].time_gap=H_NORMAL           # V3 now follows V2, gap restored
                    hs = (t_accept-t_req)+CONFIRM_DUR                 # pure V2V handshake (request->response->ack)
                    tot = t-t_req                                     # total join maneuver (handshake+gap-open+lane-change)
                    print(f"  t={t:5.1f}  V2: <--ACK-- INSERTED. order V1->V2->V3.  handshake={hs*1000:.0f}ms  total maneuver={tot:.1f}s. V3 re-targets V2.")
                    events.append((t,f"V2 JOINED (in middle), order V1->V2->V3 (handshake {hs*1000:.0f}ms, maneuver {tot:.1f}s)"))

        # ---- driver inputs: V1 cruise; V2 approach-in-lane -> CACC-into-slot + lane change; V3 CACC ----
        if jstate[2]=="INSERT":
            frac=min(1.0,(t-insert_t0)/INSERT_DUR); y_ref[2]=LANE_OFFSET*(1.0-frac)
        elif member[2]:
            y_ref[2]=0.0
        inputs=[None,None,None]
        for i in range(3):
            vid=VID[i]
            ykeep=lane_keep(last_y[i]-y_ref[vid], last_yaw[i])
            if vid==1:
                a=max(-4.0,min(3.0,KP_V*(SCENARIO_SPEED-states[i].vx)))
                thr,brk=accel_to_driver(a,acc_filt[i],states[i].vx); inputs[i]=make_inputs(thr,brk,ykeep)
            elif vid==2 and jstate[2] in ("APPROACH","REQUESTED","ASSESSING"):
                a=max(-4.0,min(3.0,KP_V*(CATCHUP_SPEED-states[i].vx)))   # pull alongside in adjacent lane
                thr,brk=accel_to_driver(a,acc_filt[i],states[i].vx); inputs[i]=make_inputs(thr,brk,ykeep)
            else:
                tgt=target[vid]; pmsg=held.get(tgt)
                cmd=cacc[vid].compute(PhysicsState(x=states[i].x,y=states[i].y,heading=states[i].yaw,
                                                   velocity=states[i].vx,acceleration=states[i].accel,
                                                   yaw_rate=states[i].yaw_rate,wheel_slip=0.0,is_lifted=False),
                                      pmsg, pmsg, t=t)
                thr,brk=accel_to_driver(float(cmd.desired_acceleration),acc_filt[i],states[i].vx)
                inputs[i]=make_inputs(thr,brk,ykeep)

        # traffic cruise: each in its own lane; the blocker accelerates past TRAFFIC_CLEAR_T to clear the zone
        for tr in traffics:
            ts=tr['st']; tgt = (TRAFFIC_FAST if (tr['blk'] and t>=TRAFFIC_CLEAR_T) else tr['spd'])
            ta=max(-4.0,min(3.0,KP_V*(tgt-ts.vx)))
            thr,brk=accel_to_driver(ta,tr['acc'],ts.vx)
            tr['v'].Synchronize(t,make_inputs(thr,brk,lane_keep(ts.y-tr['lane'],tr['yaw'])),terrain)

        terrain.Synchronize(t)
        for i,hv in enumerate(hmmwvs): hv.Synchronize(t,inputs[i],terrain)
        if watch and frame%RENDER_EVERY==0:
            if args.view=="side":                        # camera rides beside V2, tracking it
                try: vis.SetChaseCameraPosition(Vec(states[1].x, states[1].y-20.0, 5.0))
                except Exception: pass
            elif args.view=="top":                       # high, slightly behind -> see all 3 + spacing
                try: vis.SetChaseCameraPosition(Vec(states[1].x-8.0, states[1].y, 34.0))
                except Exception: pass
            _viz.frame(t,states,inputs,held,traffics,signals=[None,({"turn":1} if jstate[2] in ("GAPOPEN","INSERT") else None),None])
            vis.Synchronize(t,inputs[1]); vis.BeginScene(); vis.Render(); vis.EndScene()
            _viz.post(t)
        for hv in hmmwvs: hv.Advance(STEP)
        for tr in traffics: tr['v'].Advance(STEP)
        terrain.Advance(STEP)
        if watch: vis.Advance(STEP)
        system.DoStepDynamics(STEP)

        for i,hv in enumerate(hmmwvs):
            s=read_state(hv,VID[i]); states[i]=s; last_y[i]=s.y; last_yaw[i]=s.yaw
            ar=s.accel if math.isfinite(s.accel) else acc_filt[i]
            acc_filt[i]=ACC_EMA*ar+(1.0-ACC_EMA)*acc_filt[i]
        if _ssm: _ssm.update(t,states,active={3}|({2} if jstate[2] not in ("APPROACH","REQUESTED","ASSESSING") else set()))
        for k,tr in enumerate(traffics):
            ts=read_state(tr['v'],90+k); tr['st']=ts; tr['yaw']=ts.yaw
            tr['acc']=ACC_EMA*(ts.accel if math.isfinite(ts.accel) else tr['acc'])+(1.0-ACC_EMA)*tr['acc']

        g12=states[0].x-states[1].x; g23=states[1].x-states[2].x; gV1V3=states[0].x-states[2].x
        if frame%LOG_EVERY==0:
            log.append(dict(t=t,v1=states[0].vx,v2=states[1].vx,v3=states[2].vx,
                            x1=states[0].x,x2=states[1].x,x3=states[2].x,
                            gap12=g12,gap23=g23,gapV1V3=gV1V3,y2=states[1].y,
                            n_traffic=len(traffics),blocker_dx=(traffics[0]['st'].x-states[1].x if traffics else 0.0),
                            m2=int(member[2]),state=jstate[2],infoage2_ms=ia_pred[2]*1000.0))
        frame+=1

    # ---- report ----
    print("\n" + "="*94)
    print("  CHRONO-12B JOIN-IN-MIDDLE RESULT")
    print("="*94)
    v1f=log[-1]["v1"] if log else float('nan')
    v2f=log[-1]["v2"] if log else float('nan'); v3f=log[-1]["v3"] if log else float('nan')
    inserted = member[2]
    if t_member is not None:
        post=[r for r in log if r["t"]>=t_member]
        ming12=min((r["gap12"] for r in post),default=float('nan'))
        ming23=min((r["gap23"] for r in post),default=float('nan'))
    else:
        ming12=ming23=float('nan')
    # collision only meaningful when V2 is in the MAIN lane (|y2|<2); the catch-up pass is in the adjacent lane
    minmerge=min((min(r["gap12"],r["gap23"]) for r in log if r["t"]>=REQUEST_EARLIEST and abs(r.get("y2",0.0))<2.0),
                 default=float('nan'))
    max_slot=max((r["gapV1V3"] for r in log),default=float('nan'))
    collided = (minmerge==minmerge and minmerge<VEHICLE_LENGTH)
    order_ok = inserted and (states[0].x>states[1].x>states[2].x)   # V1 ahead of V2 ahead of V3
    stable = (abs(v1f-SCENARIO_SPEED)<3.5 and abs(v2f-SCENARIO_SPEED)<3.5 and abs(v3f-SCENARIO_SPEED)<3.5)
    print("  TIMELINE:")
    for tt,e in events: print(f"    t={tt:5.1f}s  {e}")
    print("  " + "-"*90)
    r=admit_rec.get(2)
    if r:
        hstr = f"{r['h']:.2f}s" if r['h'] is not None else "-"
        print(f"  admission V2: {r['decision']}  ({r['quality']} comms, h={hstr})")
    if inserted:
        hs=((t_accept-t_req)+CONFIRM_DUR)*1000.0    # pure V2V handshake (request->response->ack)
        tot=(t_member-t_req)                          # total join maneuver
        print(f"  V2 inserted between V1 and V3: YES")
        print(f"    V2V handshake latency : {hs:.0f} ms   (request -> assess -> response -> confirm/ack)")
        print(f"    total join maneuver   : {tot:.1f} s   (handshake + gap-opening + lane-change insertion)")
    else:
        print(f"  V2 inserted between V1 and V3: NO  (final state {jstate[2]})")
    print(f"  max slot opened (V1-V3): {max_slot:.1f} m  (needed >= {SLOT_READY:.0f} m for insertion)")
    print(f"  final order x: V1={states[0].x:.0f} > V2={states[1].x:.0f} > V3={states[2].x:.0f}  "
          f"-> {'V1->V2->V3 OK' if order_ok else 'ORDER WRONG'}")
    print(f"  final speeds: V1={v1f:.2f} V2={v2f:.2f} V3={v3f:.2f} m/s (target {SCENARIO_SPEED:.0f})")
    print(f"  post-insert gaps: V1-V2={ming12:.2f} m  V2-V3={ming23:.2f} m   "
          f"min gap during maneuver {minmerge:.2f} m (veh {VEHICLE_LENGTH} m)")
    verdict = "PASS" if (inserted and order_ok and stable and not collided) else "FAIL"
    print(f"  inserted: {'OK' if inserted else 'FAIL'}   order V1->V2->V3: {'OK' if order_ok else 'FAIL'}   "
          f"stable: {'OK' if stable else 'NO'}   no collision: {'OK' if not collided else 'COLLISION'}")
    print(f"  CHRONO-12B+TRAFFIC VERDICT: {verdict}")
    if _ssm: _ssm.report(os.path.join(outdir,"ss_monitor_12B_traffic.json"))
    print(f"  traffic: candidate {'HELD then merged after' if wait_logged else 'merged (lane was clear)'} the "
          f"adjacent-lane vehicle passed the merge zone (merge-gap acceptance).")
    print("  NOTE: V2 ran the V2V join handshake; on ACCEPT V3 gap-opened; V2 then WAITED for the adjacent")
    print("        lane to clear of traffic (lane-clear / merge-gap gate) before the lane-change insertion,")
    print("        engaged frozen CACC on V1, and V3 re-targeted V2. Additive layer; frozen CACC/V2V untouched.")
    print("="*94)
    try:
        fn=os.path.join(outdir,"chrono_twelve_b_traffic.csv")
        with open(fn,"w",newline="") as f:
            w=csv.DictWriter(f,fieldnames=list(log[0].keys())); w.writeheader(); w.writerows(log)
        print(f"  time-series CSV: {os.path.basename(fn)}")
    except Exception as e:
        print(f"  [WARN] CSV: {e}")
    return 0 if verdict=="PASS" else 2


if __name__=="__main__":
    try: sys.exit(main())
    except Exception:
        print("[FAIL] runtime"); print(traceback.format_exc()); sys.exit(1)
    finally:
        agent_trace.finish()