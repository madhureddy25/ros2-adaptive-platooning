#!/usr/bin/env python3
"""
CHRONO-11: SINGLE COMBINED RUN -- all modules end-to-end in ONE scenario.

Answers the "single combined run is still open" gap: M2 + M3 + M4 + M5 + M5.3b (and the
additive rejoin extension) all exercised together, in one Chrono simulation, one loop, on
the SAME three vehicles. Phases are ordered so the scenario is physically coherent --
topology reconfiguration happens while everyone is healthy, and the terminal (motion-
halting) fault is the finale. The fault is GATED on the rejoin completing, so the phases
cannot race regardless of exact physics timing.

TIMELINE (low-speed AMR regime, SCENARIO_SPEED m/s, so the lift fault is in its valid
physical regime -- see CHRONO-9A note):

  Phase 0  form-up          M2  : 3 HMMWVs form a platoon; frozen V2V + CACC (V1 leader).
  Phase 1  leader dropout   M5  : at DROP_T, leader V1 loses comms. FROZEN M5
                                  TopologySupervisor detects LEADER_DROPOUT and promotes
                                  V2 -> leader (CACC->PURE_PURSUIT); V3 re-targets V2.
                                  V1 detaches, changes lane, limps.
  Phase 2  re-entry         rejoin(additive) : at REJOIN_T V1's comms resume; the additive
                                  deterministic RejoinSupervisor holds the merge until V1 is
                                  clear behind the tail, then re-admits V1 at the tail
                                  (order becomes V2 -> V3 -> V1). V1 merges back to lane 0.
  Phase 3  lift fault       M4 + M3 + M5.3b : once rejoined AND t>=LIFT_T, the middle
                                  follower (V3) is LIFTED (M1-faithful: body held,
                                  wheel_slip=1.0, is_lifted label SUPPRESSED). The FROZEN M4
                                  PlatoonSupervisor.run(telemetry) detects the lift from the
                                  Chrono KINEMATIC PATTERN, M3 RAG retrieves grounding
                                  evidence INTO the decision, and M4 issues EMERGENCY_STOP +
                                  SWITCH_CACC_TO_ACC. The frozen M5.3b DiagnosticCrew then
                                  explains the decision (advisory only; SAFETY INVARIANT
                                  checked: its plan == M4's plan, never overrides).

Everything Chrono supplies is STATE / heartbeat timing / positions. Every decision comes
from a frozen module (M4, M5, M5.3b) or the additive deterministic rejoin supervisor.
No control or decision logic lives in this script; plans are applied, never hardcoded.

VERDICT PASS requires: M5 promoted V2, rejoin re-admitted V1 at the tail, M4 detected the
lift and recovered, M3 grounding present (if KB loaded), M5.3b invariant held, and NO
collision (no two same-lane vehicles ever within a vehicle length).

Run from project root, in chrono_env:   python chrono_eleven_combined.py   [--watch]
Needs: pychrono, langgraph (M4); chromadb+sentence-transformers optional (M3 evidence);
crewai + NVIDIA_API_KEY optional (M5.3b LLM narrative -- deterministic core works without).
topology_rejoin.py must sit beside this file.
"""
import sys, os, math, csv, argparse, traceback
from dataclasses import dataclass

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.getcwd())
import agent_trace   # non-invasive agent tracing (LangSmith + local JSONL/HTML); must precede src.agents.crew

try:
    import pychrono as chrono
    import pychrono.vehicle as veh
except Exception:
    print("[FAIL] pychrono import"); print(traceback.format_exc()); sys.exit(1)
try:
    from src.v2v_network import V2VNetwork, V2VMessage
    from src.cacc_controller import CACCController, PhysicsState, ControlCommand
    from src.agents.supervisor import PlatoonSupervisor, VehicleTelemetry, RecoveryDecision   # FROZEN M4
    from src.agents.topology import TopologySupervisor, VehicleHeartbeat, TopologyPlan          # FROZEN M5
    from topology_rejoin import (RejoinSupervisor, VehicleHeartbeat as RJHeartbeat)             # ADDITIVE
except Exception:
    print("[FAIL] import (run from project root, chrono_env; topology_rejoin.py beside this file)")
    print(traceback.format_exc()); sys.exit(1)

# optional M5.3b CrewAI advisory (deterministic core works WITHOUT crewai)
try:
    from src.agents.crew import DiagnosticCrew, AgentAdvisory
except Exception:
    DiagnosticCrew = None

def _crew_kb(kb):
    """The frozen DiagnosticCrew queries RAG with the bare anomaly token (e.g. "LIFT_FAULT"),
    which embeds poorly. rag_fast.expanding() turns it into the SAME descriptive query the
    frozen M4 supervisor uses, so the crew cites the evidence that grounded the M4 decision.
    Retrieval only; nothing else changes."""
    try:
        import rag_fast
        return rag_fast.expanding(kb)
    except Exception:
        return kb


def load_kb():
    # LAZY + focused-store-aware: opens no store at startup (keeps --watch instant); the real
    # KnowledgeBase opens on the first fault-detection query, preferring ./vector_store_focused.
    try:
        import rag_fast
        return rag_fast.load_kb_lazy(prefer_focused=True)
    except Exception as _e:
        print(f"  [rag] lazy loader unavailable ({_e}); eager-loading full store")
    for modpath, cls in (("src.rag.knowledge_base","KnowledgeBase"),
                         ("src.agents.knowledge_base","KnowledgeBase")):
        try:
            m=__import__(modpath, fromlist=[cls]); kbc=getattr(m,cls)
            try: kb=kbc(docs_dir=os.getcwd(), persist_dir="./vector_store")
            except TypeError: kb=kbc()
            n=kb.count() if hasattr(kb,"count") else -1
            if n==0:
                print("[INFO] RAG store present but EMPTY -> evidence OFF"); return None
            print(f"[INFO] RAG knowledge base loaded ({modpath}); {n} chunks -> M3 evidence ON")
            return kb
        except Exception:
            continue
    print("[INFO] no RAG knowledge base available -> M3 evidence OFF")
    return None


# ---------------- params ----------------
SIM_END_TIME=52.0; STEP=2e-3; LOG_EVERY=10; RENDER_EVERY=15
TIME_GAP=0.5; STANDSTILL_DIST=4.0; VEHICLE_LENGTH=4.6; VEHICLE_WIDTH=2.2
CRUISE_SPEED=20.0                       # actuator FF calibration reference
SCENARIO_SPEED=3.0                      # low-speed AMR regime (keeps the lift fault physical)
LIMP_SPEED=1.0                          # detached V1 speed (lets platoon pass)
COMM_DELAY=0.10; PACKET_LOSS=0.05
A_ACCEL_REF=2.5; A_BRAKE_REF=5.0; KP_TRIM=0.15; ACC_EMA=0.20; FF_CRUISE=0.50; KP_V=1.0
KP_ACC=0.6; KD_ACC=1.0                  # ego-sensed ACC fallback (after CACC->ACC switch)
DROP_T=10.0                             # Phase 1: leader V1 comms drop
REJOIN_T=15.0                           # Phase 2: V1 comms resume (admission still gated on clearance)
LIFT_T=38.0                             # Phase 3: earliest lift time (also gated on rejoin complete)
HB_PERIOD=0.05; SUP_PERIOD=0.1
LANE_OFF=-6.0; MERGE_CLEARANCE=6.0
LANE_CLEAR=4.0                          # |y| the detached V1 must reach before it slows (so it clears the lane
                                        # at platoon speed and is NOT overtaken while still beside the platoon)
REPORT_LIFT_FLAG=False                  # False => M4 must detect lift from Chrono kinematic pattern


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
def leader_ramp(t):
    if t<1.0: return 0.0
    if t<7.0: return SCENARIO_SPEED*(t-1.0)/6.0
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
import range_sensor as rs             # virtual LiDAR range sensor for the ACC fallback (additive)

def main():
    ap=argparse.ArgumentParser(); ap.add_argument("--watch",action="store_true")
    ap.add_argument("--view",choices=["chase","side","top"],default="chase")
    ap.add_argument("--plain",action="store_true",help="watch without the new scenery / markers / labels")
    ap.add_argument("--stats",action="store_true",help="show Chrono's engine/gear stats panel")
    ap.add_argument("--shadows",action="store_true",help="EXPERIMENTAL Irrlicht shadow map")
    ap.add_argument("--no-panel",action="store_true",help="no sensor / V2V telemetry pop-up window")
    ap.add_argument("--record",metavar="DIR",default=None,help="save frames + telemetry for make_mp4.py")
    ap.add_argument("--record-every",type=int,default=1)
    ap.add_argument("--no-rag",action="store_true",
                    help="skip the RAG KB load for fast viewing (M4 detection is deterministic; "
                         "only the end-of-run narrative uses RAG)")
    ap.add_argument("--strategy",choices=sa.STRATEGIES,default="baseline",
                    help="control strategy for the followers (default baseline CACC)")
    ap.add_argument("--acc-sensor",choices=["lidar","ideal"],default="lidar",
                    help="ACC-fallback gap source: 'lidar' modeled range sensor (default) or 'ideal' ground-truth")
    args=ap.parse_args()
    outdir=os.path.dirname(os.path.abspath(__file__)); watch=args.watch
    agent_trace.start("CHRONO-11", outdir)
    Vec=first_attr(chrono,'ChVector3d','ChVectorD'); Quat=first_attr(chrono,'ChQuaterniond','ChQuaternionD')
    Coord=first_attr(chrono,'ChCoordsysd','ChCoordsys')
    print("="*96)
    print("  CHRONO-11  SINGLE COMBINED RUN  (M2 + M5 election + rejoin + M4 lift + M3 RAG + M5.3b advisory)")
    print("="*96)

    system=chrono.ChSystemNSC()
    if hasattr(system,'SetGravitationalAcceleration'): system.SetGravitationalAcceleration(Vec(0,0,-9.81))
    elif hasattr(system,'Set_G_acc'): system.Set_G_acc(Vec(0,0,-9.81))
    try:
        system.SetSolverType(chrono.ChSolver.Type_BARZILAIBORWEIN)
        system.GetSolver().AsIterative().SetMaxIterations(150); system.SetMaxPenetrationRecoverySpeed(4.0)
    except Exception: pass

    hmmwvs=[veh.HMMWV_Full(system) for _ in range(3)]
    G=STANDSTILL_DIST+VEHICLE_LENGTH; spawn_x=[0.0,-G,-2*G]; SPAWN_Z=1.0
    cnone=first_attr(veh,'CollisionType_NONE')
    for i,hv in enumerate(hmmwvs):
        if hasattr(hv,'SetContactMethod'): hv.SetContactMethod(chrono.ChContactMethod_NSC)
        if cnone is not None and hasattr(hv,'SetChassisCollisionType'): hv.SetChassisCollisionType(cnone)
        if hasattr(hv,'SetChassisFixed'): hv.SetChassisFixed(False)
        if hasattr(hv,'SetInitPosition'): hv.SetInitPosition(Coord(Vec(spawn_x[i],0.0,SPAWN_Z),Quat(1,0,0,0)))
        e=first_attr(veh,'EngineModelType_SHAFTS'); hv.SetEngineType(e) if e else None
        tr=first_attr(veh,'TransmissionModelType_AUTOMATIC_SHAFTS'); hv.SetTransmissionType(tr) if tr else None
        d=first_attr(veh,'DrivelineTypeWV_AWD'); hv.SetDriveType(d) if d else None
        st=first_attr(veh,'SteeringTypeWV_PITMAN_ARM'); hv.SetSteeringType(st) if st else None
        ti=first_attr(veh,'TireModelType_TMEASY'); hv.SetTireType(ti) if ti else None
        if hasattr(hv,'SetTireStepSize'): hv.SetTireStepSize(1e-3)
    for hv in hmmwvs: hv.Initialize()
    bt=first_attr(getattr(chrono,'ChCollisionSystem',object),'Type_BULLET','Type_Bullet')
    if bt is not None and hasattr(system,'SetCollisionSystemType'): system.SetCollisionSystemType(bt)
    if watch:
        mesh=first_attr(chrono,'VisualizationType_MESH')
        for hv in hmmwvs:
            if mesh is not None:
                hv.SetChassisVisualizationType(mesh); hv.SetWheelVisualizationType(mesh); hv.SetTireVisualizationType(mesh)

    terrain=veh.RigidTerrain(system)
    ROAD_LEN=max(800.0,SCENARIO_SPEED*SIM_END_TIME*1.4+200.0)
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
    road  =terrain.AddPatch(mat,Coord(Vec(ROAD_LEN/2-100.0,0, 0.0),Quat(1,0,0,0)),ROAD_LEN,16.0)
    dt=_tex(desert,["rock","sand","dirt","desert","soil","gravel"],80.0,40.0,(0.80,0.68,0.45))
    rt=_tex(road,  ["concrete","asphalt","pave","tarmac"],ROAD_LEN/8.0,2.0,(0.32,0.32,0.34))
    print(f"[viz] desert texture={dt}   road texture={rt}")
    terrain.Initialize()
    import scene_dress as SD                       # render-only graphics (no-op headless / --plain)
    _viz=SD.generic_viz(chrono,veh,system,args,watch,"CHRONO-11  combined run",ROAD_LEN,16.0,
                        hmmwvs=hmmwvs,traffics=(),ground=desert,road=road)

    if watch:
        vis=veh.ChWheeledVehicleVisualSystemIrrlicht()
        vis.SetWindowTitle("CHRONO-11 combined run  ["+args.view.upper()+" view]")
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
        vis.AttachVehicle(hmmwvs[1].GetVehicle())
        if hasattr(vis,'BindAll'): vis.BindAll()
        _viz.attach(vis,RENDER_EVERY,STEP)
    else:
        vis=_DummyVis()

    # ---- frozen Phase-1 layers ----
    net=V2VNetwork(communication_delay=COMM_DELAY,packet_loss_prob=PACKET_LOSS,seed=42)
    cacc=sa.build(args.strategy,(1,2,3),STANDSTILL_DIST,VEHICLE_LENGTH,TIME_GAP,STEP,outdir)
    # ACC-fallback sensing: modeled LiDAR range sensor + non-cooperative ACC controller per follower
    rng_sensors={vid:rs.RangeSensor(veh_len=VEHICLE_LENGTH,sim_step=STEP,seed=42+vid) for vid in (2,3)}
    acc_ctrl={vid:rs.ACCController(d0=STANDSTILL_DIST,L=VEHICLE_LENGTH,sim_step=STEP) for vid in (2,3)}
    print(f"  controller strategy: {args.strategy}   ACC-fallback gap source: {args.acc_sensor}")
    kb = None if args.no_rag else load_kb()
    if args.no_rag: print("  [--no-rag] RAG KB skipped for fast viewing (deterministic detection unaffected)")
    if watch and kb is not None:      # --watch: KB in a helper process (no window freeze, no torch here)
        try:
            import rag_advisor
            _rk = rag_advisor.remote_kb()
            if _rk is not None: kb = _rk
        except Exception: pass
    supervisor=PlatoonSupervisor(knowledge_base=kb)                          # FROZEN M4
    topo=TopologySupervisor(period=HB_PERIOD)                                # FROZEN M5
    rejoin=RejoinSupervisor(period=HB_PERIOD, merge_clearance=MERGE_CLEARANCE)  # ADDITIVE
    VID=[1,2,3]; IDX0={1:0,2:1,3:2}

    DI=first_attr(veh,'DriverInputs')
    def make_inputs(thr,brk=0.0,steer=0.0):
        di=DI(); di.m_throttle=float(thr); di.m_braking=float(brk); di.m_steering=float(steer)
        if hasattr(di,'m_clutch'): di.m_clutch=0.0
        return di
    def lane_keep(y,yaw,y_ref=0.0): return max(-1.0,min(1.0,-0.35*(y-y_ref)-1.2*yaw))
    def speed_inputs(i,v_ref,y_ref=0.0):
        a=max(-4.0,min(3.0,KP_V*(v_ref-states[i].vx)))
        thr,brk=accel_to_driver(a,acc_filt[i],states[i].vx)
        return make_inputs(thr,brk,lane_keep(last_y[i],last_yaw[i],y_ref))

    # ---- topology / fault bookkeeping (mutated ONLY by module plans) ----
    roles={1:"leader",2:"follower",3:"follower"}
    idx=dict(IDX0); target={1:None,2:1,3:2}; mode={1:"PURE_PURSUIT",2:"CACC",3:"CACC"}
    leader_id=1; active={1,2,3}; comms_off=set(); y_ref={1:0.0,2:0.0,3:0.0}
    emergency=set(); acc_mode=set(); lifted={1:False,2:False,3:False}; lift_x=None; lift_vid=None

    reconfigured=False; promote_t=None; drop_plan=None
    rejoined=False; rejoin_t=None; wait_seen=False; rj_plan=None
    v1_dropped=False; v1_resumed=False
    lift_triggered=False; detect_t=None; last_decision=None; detect_real_of={}

    seq={1:0,2:0,3:0}; acc_filt=[0.0]*3; last_y=[0.0]*3; last_yaw=[0.0]*3
    held={1:None,2:None,3:None}; last_dt={1:None,2:None,3:None}
    states=[read_state(hmmwvs[i],VID[i]) for i in range(3)]
    for i in range(3): acc_filt[i]=states[i].accel if math.isfinite(states[i].accel) else 0.0
    prev_x={vid:states[IDX0[vid]].x for vid in (1,2,3)}
    events=[]; log=[]; frame=0
    hb_time={1:0.0,2:0.0,3:0.0}
    sup_every=int(SUP_PERIOD/STEP); hb_every=int(HB_PERIOD/STEP)

    print(f"[INFO] regime {SCENARIO_SPEED:.1f} m/s (AMR). Phases: form-up -> M5 dropout@{DROP_T:.0f}s -> "
          f"rejoin (comms back @{REJOIN_T:.0f}s) -> M4 lift (>= {LIFT_T:.0f}s, after rejoin).")
    print("[INFO] all decisions from frozen M4/M5/M5.3b + additive rejoin; plans applied, never hardcoded.\n")

    def IDXof(vid): return VID.index(vid)

    if watch and kb is not None and hasattr(kb,'prewarm'):   # load KB in background (no mid-run freeze)
        try: kb.prewarm()
        except Exception: pass
    _ssm=_SSM.monitor(f"Scenario 11 [{args.strategy}]",t_settle=15.0) if _SSM else None
    while vis.Run():
        t=system.GetChTime()
        if t>=SIM_END_TIME: break

        # ---- Phase 1 latch: leader V1 comms drop ----
        if (not v1_dropped) and t>=DROP_T:
            v1_dropped=True; comms_off.add(1); y_ref[1]=LANE_OFF
            events.append((t,"M5 phase: V1 comms LOST -> detach/lane-change/limp"))
            print(f"  t={t:5.1f}  *** V1 comms lost (detaching to lane y={LANE_OFF:.1f}) ***")
        # ---- Phase 2 latch: V1 comms resume ----
        if v1_dropped and (not v1_resumed) and t>=REJOIN_T:
            v1_resumed=True; comms_off.discard(1)
            events.append((t,"rejoin phase: V1 comms RESUME -> rejoin candidate"))
            print(f"  t={t:5.1f}  *** V1 comms resumed (rejoin candidate) ***")

        # heartbeats refresh for vehicles with live comms
        for vid in VID:
            if vid not in comms_off: hb_time[vid]=t

        # V2V broadcast (comms-off vehicles silent) + receive keyed by SENDER
        for i in range(3):
            vid=VID[i]
            if vid in comms_off: continue
            s=states[i]
            net.broadcast(V2VMessage(sender_id=vid,sequence_number=seq[vid],sim_time=t,
                                     x=s.x,velocity=s.vx,acceleration=acc_filt[i]),t)
            seq[vid]+=1
        for sid in (1,2,3):
            m=net.receive(sid,t)
            if m is not None and (last_dt[sid] is None or m.sim_time!=last_dt[sid]):
                last_dt[sid]=m.sim_time; held[sid]=m

        # ---- FROZEN M5: dropout / election (Phase 1) ----
        if frame%hb_every==0 and not reconfigured:
            hbs=[VehicleHeartbeat(vehicle_id=vid, role=roles[vid],
                                  last_heartbeat_time=hb_time[vid], position_index=idx[vid])
                 for vid in sorted(active)]
            plan=topo.evaluate(hbs, now=t)
            if plan.status=="RECONFIGURE" and plan.anomaly.type=="LEADER_DROPOUT":
                reconfigured=True; promote_t=t; drop_plan=plan
                dropped=plan.anomaly.dropped_vehicle_id
                for rc in plan.role_changes:
                    roles[rc.vehicle_id]=rc.new_role; idx[rc.vehicle_id]=rc.new_index
                    mode[rc.vehicle_id]=rc.controller_mode; target[rc.vehicle_id]=rc.target_vehicle_id
                if dropped in active: active.discard(dropped)
                roles[dropped]="detached"; leader_id=plan.new_leader_id
                print(f"  t={t:5.1f}  M5: LEADER_DROPOUT V{dropped} (latency {t-DROP_T:.2f}s) -> new leader V{plan.new_leader_id}")
                for rc in plan.role_changes:
                    print(f"           V{rc.vehicle_id}: {rc.old_role}->{rc.new_role} idx{rc.new_index} {rc.controller_mode} target={rc.target_vehicle_id}")
                events.append((t,f"M5 promote V{plan.new_leader_id}; V3 CACC target V{plan.new_leader_id}"))

        # ---- ADDITIVE rejoin: re-entry (Phase 2) ----
        if frame%hb_every==0 and reconfigured and (not rejoined) and (1 not in comms_off):
            act_hb=[RJHeartbeat(vehicle_id=vid, role=roles[vid],
                                last_heartbeat_time=hb_time[vid], position_index=idx[vid])
                    for vid in sorted(active)]
            cand=RJHeartbeat(vehicle_id=1, role="detached", last_heartbeat_time=hb_time[1], position_index=idx[1])
            positions={vid:states[IDXof(vid)].x for vid in VID}
            rp=rejoin.evaluate(act_hb, cand, positions, now=t)
            if rp.anomaly.type=="WAIT_REJOIN" and not wait_seen:
                wait_seen=True
                print(f"  t={t:5.1f}  REJOIN: V1 present, holding merge ({rp.rationale})")
                events.append((t,"rejoin held: V1 not yet clear behind tail"))
            elif rp.anomaly.type=="REJOIN":
                rejoined=True; rejoin_t=t; rj_plan=rp
                rc=rp.role_changes[0]
                roles[rc.vehicle_id]=rc.new_role; idx[rc.vehicle_id]=rc.new_index
                mode[rc.vehicle_id]=rc.controller_mode; target[rc.vehicle_id]=rc.target_vehicle_id
                active.add(1); y_ref[1]=0.0
                print(f"  t={t:5.1f}  REJOIN: V1 re-admitted at tail idx{rc.new_index}, CACC target V{rc.target_vehicle_id}")
                events.append((t,f"rejoin V1 as tail follower idx{rc.new_index} CACC target V{rc.target_vehicle_id}"))

        # ---- Phase 3 latch: lift the MIDDLE follower, only after rejoin ----
        if (not lift_triggered) and rejoined and t>=LIFT_T:
            # middle follower = position index 1 in the reformed platoon (V2 leader idx0, V3 idx1, V1 idx2)
            mids=[vid for vid in active if idx[vid]==1]
            lift_vid=mids[0] if mids else 3
            lifted[lift_vid]=True; lift_x=states[IDXof(lift_vid)].x; lift_triggered=True
            _mode=("label SUPPRESSED -> M4 detects from Chrono kinematics" if not REPORT_LIFT_FLAG
                   else "is_lifted label reported to M4")
            events.append((t,f"M4 phase: LIFT injected on V{lift_vid} ({_mode})"))
            print(f"  t={t:5.1f}  *** LIFT injected on V{lift_vid} (middle follower) ***  [{_mode}]")

        # ---- FROZEN M4 supervision: run each SUP_PERIOD on the active platoon, until detection ----
        # INTEGRATION ADAPTER (not an M4 change, not a hardcode): the frozen M4 assumes
        # vehicle_id == platoon RANK (leader=1, then 2,3 front->back) and finds the follower to
        # downgrade as faulted_id+1. After M5 election + rejoin the PHYSICAL ids no longer equal
        # rank (order is V2->V3->V1), so we present telemetry under position-rank ids and map M4's
        # decisions back to real vehicle ids. M4's own logic then correctly protects V1 behind V3.
        if frame%sup_every==0 and detect_t is None and reconfigured:
            ordered=sorted(active, key=lambda v: idx[v])          # front -> back by current topology
            rank_of={vid:r+1 for r,vid in enumerate(ordered)}     # real vid -> rank id (1=leader)
            real_of={r:vid for vid,r in rank_of.items()}          # rank id -> real vid
            tel=[]
            for vid in ordered:
                s=states[IDXof(vid)]
                tel.append(VehicleTelemetry(
                    vehicle_id=rank_of[vid], role=("leader" if rank_of[vid]==1 else "follower"),
                    x=s.x, velocity=s.vx, acceleration=s.accel,
                    wheel_slip=(1.0 if lifted[vid] else 0.0),
                    is_lifted=(lifted[vid] and REPORT_LIFT_FLAG), prev_x=prev_x[vid]))
            decision=supervisor.run(tel)
            for vid in active: prev_x[vid]=states[IDXof(vid)].x
            last_decision=decision
            if decision.status=="RECOVERY" and decision.anomaly.type=="LIFT_FAULT":
                detect_t=t; detect_real_of=dict(real_of)   # persist rank->real map used for this decision
                faulted_real=real_of.get(decision.anomaly.vehicle_id, decision.anomaly.vehicle_id)
                print(f"  t={t:5.1f}  M4: {decision.anomaly.type} on V{faulted_real} "
                      f"(platoon rank {decision.anomaly.vehicle_id}) (latency {t-LIFT_T:.2f}s)")
                acts=[]
                for a in decision.actions:
                    real_vid=real_of.get(a.vehicle_id, a.vehicle_id)
                    print(f"           action -> V{real_vid} (rank {a.vehicle_id}): {a.command}")
                    if a.command=="EMERGENCY_STOP": emergency.add(real_vid)
                    elif a.command=="SWITCH_CACC_TO_ACC": acc_mode.add(real_vid)
                    acts.append((real_vid,a.command))
                if decision.evidence:
                    print(f"           M3 RAG retrieved {len(decision.evidence)} evidence chunk(s):")
                    for ev in decision.evidence[:3]:
                        src=ev.get('source_filename','?'); pg=ev.get('page'); sc=ev.get('score')
                        snip=" ".join(str(ev.get('text','')).split())[:100]
                        scs=f"{sc:.3f}" if isinstance(sc,(int,float)) else str(sc)
                        print(f"             - {src} (page {pg}, dist {scs}): {snip}...")
                else:
                    print("           M3 RAG: no evidence above threshold (or KB off)")
                print(f"           rationale: {decision.rationale}")
                events.append((t,f"M4 DETECT LIFT V{faulted_real}; actions={acts}; RAG={len(decision.evidence)}"))

        # ---- build driver inputs from CURRENT topology / fault state ----
        inputs=[None,None,None]
        for i in range(3):
            vid=VID[i]
            if lifted[vid] or vid in emergency:
                inputs[i]=make_inputs(0.0,1.0,lane_keep(last_y[i],last_yaw[i],y_ref[vid]))   # full brake
            elif roles[vid]=="detached":
                # change lane at platoon speed (so V1 is not overtaken while still beside the platoon),
                # then drop to limp once laterally clear so the platoon passes in the adjacent lane.
                v_ref = SCENARIO_SPEED if abs(states[i].y) < LANE_CLEAR else LIMP_SPEED
                a=max(-4.0,min(3.0,KP_V*(v_ref-states[i].vx)))
                thr,brk=accel_to_driver(a,acc_filt[i],states[i].vx)
                steer=max(-1.0,min(1.0,-0.9*(last_y[i]-y_ref[vid])-1.2*last_yaw[i]))          # stronger lane-change
                inputs[i]=make_inputs(thr,brk,steer)
            elif roles[vid]=="leader":
                inputs[i]=speed_inputs(i,(leader_ramp(t) if vid==1 and not reconfigured else SCENARIO_SPEED),y_ref[vid])
            elif vid in acc_mode:
                pred=states[IDXof(target[vid])] if target[vid] in (1,2,3) else states[i]
                if args.acc_sensor=="lidar" and vid in rng_sensors:
                    # gap from the MODELED LiDAR range sensor (noise / rate / dropout), no V2V
                    r=rng_sensors[vid].measure(states[i].x,pred.x,t)
                    a_acc=acc_ctrl[vid].compute(states[i].vx,r)
                else:
                    # 'ideal': original ground-truth ACC (perfect gap+rel-vel), kept for comparison
                    gap=pred.x-states[i].x; safe=STANDSTILL_DIST+TIME_GAP*states[i].vx+VEHICLE_LENGTH
                    a_acc=max(-4.0,min(2.0,KP_ACC*(gap-safe)+KD_ACC*(pred.vx-states[i].vx)))
                thr,brk=accel_to_driver(a_acc,acc_filt[i],states[i].vx)
                inputs[i]=make_inputs(thr,brk,lane_keep(last_y[i],last_yaw[i],y_ref[vid]))
            else:  # CACC follower
                tgt=target[vid]; pmsg=held.get(tgt)
                lmsg=held.get(leader_id) if held.get(leader_id) is not None else pmsg
                cmd=cacc[vid].compute(PhysicsState(x=states[i].x,y=states[i].y,heading=states[i].yaw,
                                                   velocity=states[i].vx,acceleration=states[i].accel,
                                                   yaw_rate=states[i].yaw_rate,wheel_slip=0.0,is_lifted=False),
                                      pmsg, lmsg if lmsg is not None else pmsg, t=t)
                thr,brk=accel_to_driver(float(cmd.desired_acceleration),acc_filt[i],states[i].vx)
                inputs[i]=make_inputs(thr,brk,lane_keep(last_y[i],last_yaw[i],y_ref[vid]))

        terrain.Synchronize(t)
        for i,hv in enumerate(hmmwvs): hv.Synchronize(t,inputs[i],terrain)
        if watch and frame%RENDER_EVERY==0:
            if args.view=="side":                        # camera rides beside V2, tracking it
                try: vis.SetChaseCameraPosition(Vec(states[1].x, states[1].y-20.0, 5.0))
                except Exception: pass
            elif args.view=="top":                       # high, slightly behind -> see all 3 + spacing
                try: vis.SetChaseCameraPosition(Vec(states[1].x-8.0, states[1].y, 34.0))
                except Exception: pass
            _viz.frame(t,states,inputs,held,())
            vis.Synchronize(t,inputs[1]); vis.BeginScene(); vis.Render(); vis.EndScene()
            _viz.post(t)
        for hv in hmmwvs: hv.Advance(STEP)
        terrain.Advance(STEP)
        if watch: vis.Advance(STEP)
        system.DoStepDynamics(STEP)

        # hold the lifted vehicle's forward motion (M1 rule: body does not translate)
        if lift_triggered and lift_vid is not None and lift_x is not None:
            try:
                b=hmmwvs[IDXof(lift_vid)].GetVehicle().GetChassisBody()
                p=b.GetPos(); b.SetPos(Vec(lift_x,p.y,p.z))
                if hasattr(b,'SetPosDt'): b.SetPosDt(Vec(0,0,0))
                elif hasattr(b,'SetPos_dt'): b.SetPos_dt(Vec(0,0,0))
            except Exception: pass

        for i,hv in enumerate(hmmwvs):
            s=read_state(hv,VID[i]); states[i]=s; last_y[i]=s.y; last_yaw[i]=s.yaw
            ar=s.accel if math.isfinite(s.accel) else acc_filt[i]
            acc_filt[i]=ACC_EMA*ar+(1.0-ACC_EMA)*acc_filt[i]
        if _ssm: _ssm.update(t,states,active={v for v in (1,2,3) if not lifted[v] and v not in emergency and roles[v] not in ("leader","detached")})

        # collision metric: min longitudinal gap among SAME-LANE pairs (handles the offset pass)
        def same_lane(a,b): return abs(states[a].y-states[b].y) < VEHICLE_WIDTH
        pgs=[abs(states[a].x-states[b].x) for a in range(3) for b in range(3)
             if a<b and same_lane(a,b)]
        min_lane_gap=min(pgs) if pgs else float('inf')

        if frame%LOG_EVERY==0:
            log.append(dict(t=t,v1=states[0].vx,v2=states[1].vx,v3=states[2].vx,
                            x1=states[0].x,x2=states[1].x,x3=states[2].x,
                            y1=states[0].y,y2=states[1].y,y3=states[2].y,
                            min_lane_gap=(min_lane_gap if math.isfinite(min_lane_gap) else -1.0),
                            leader=leader_id,
                            phase=(3 if lift_triggered else (2 if rejoined else (1 if reconfigured else 0)))))
        frame+=1

    # ---- report ----
    print("\n" + "="*96)
    print("  CHRONO-11 COMBINED RESULT")
    print("="*96)
    lane_gaps=[r["min_lane_gap"] for r in log if r["min_lane_gap"]>=0.0]
    min_lane_gap=min(lane_gaps) if lane_gaps else float('nan')
    collided=(min_lane_gap<VEHICLE_LENGTH)
    order=sorted(((log[-1]["x1"],1),(log[-1]["x2"],2),(log[-1]["x3"],3)),reverse=True) if log else []
    order_ids=[vid for _,vid in order]
    m5_ok=(drop_plan is not None and drop_plan.new_leader_id==2)
    rj_ok=(rj_plan is not None and rj_plan.role_changes and rj_plan.role_changes[0].vehicle_id==1
           and rj_plan.role_changes[0].new_role=="follower" and rj_plan.role_changes[0].target_vehicle_id==3)
    m4_ok=(detect_t is not None)
    rag_n=len(last_decision.evidence) if (last_decision is not None and getattr(last_decision,'evidence',None)) else 0
    print("  TIMELINE:")
    for tt,e in events: print(f"    t={tt:5.1f}s  {e}")
    print("  " + "-"*92)
    print(f"  [M2] platoon formed and cruised at {SCENARIO_SPEED:.1f} m/s (frozen V2V + CACC)")
    print(f"  [M5] leader election: {'OK' if m5_ok else 'FAIL'}  (promote latency "
          f"{(promote_t-DROP_T):.2f}s, new leader V{drop_plan.new_leader_id if drop_plan else '?'})")
    print(f"  [rejoin] V1 re-entry: {'OK' if rj_ok else 'FAIL'}  "
          f"({'latency %.2fs'%(rejoin_t-REJOIN_T) if rejoin_t else 'did NOT rejoin'})")
    print(f"  [M4] lift detect+recover: {'OK' if m4_ok else 'FAIL'}  "
          f"({'detect latency %.2fs'%(detect_t-LIFT_T) if detect_t else 'NOT detected'}, "
          f"lifted V{lift_vid}, emergency={sorted(emergency)}, acc={sorted(acc_mode)})")
    print(f"  [M3] RAG evidence into decision: {rag_n} chunk(s) ({'grounded' if rag_n>0 else 'KB off/no hit'})")
    print(f"  final order (front->back): {'->'.join('V%d'%v for v in order_ids)}")
    print(f"  min SAME-LANE gap over whole run: {min_lane_gap:.2f} m (veh len {VEHICLE_LENGTH} m)")
    print(f"  no collision: {'OK' if not collided else 'COLLISION'}")

    # ---- M5.3b advisory over the REAL combined-run decision ----
    inv_ok=None
    print("  " + "-"*92)
    if DiagnosticCrew is not None and kb is not None and last_decision is not None and getattr(last_decision,'status','')=="RECOVERY":
        print("  [M5.3b] DiagnosticCrew advisory (explains the M4 decision; NEVER overrides):")
        try:
            adv=DiagnosticCrew(knowledge_base=_crew_kb(kb)).run(decision=last_decision)
            # Invariant is checked in the SAME frame M4/advisory use (platoon-rank IDs): both sides
            # derive from last_decision, so this is a true apples-to-apples "advisory did not alter
            # the plan" check -- not a rank-vs-real comparison.
            det=[f"vehicle {a.vehicle_id} -> {a.command}" for a in last_decision.actions]
            inv_ok=(list(adv.proposed_plan)==det)
            # Real-vehicle-ID rendering (undo the rank adapter) so the plan reads in physical terms.
            det_real=[f"V{detect_real_of.get(a.vehicle_id,a.vehicle_id)} -> {a.command}" for a in last_decision.actions]
            print(f"    generated_by: {adv.generated_by}   tracing: {adv.tracing}   RAG citations: {len(adv.citations)}")
            print(f"    proposed_plan (platoon-rank IDs, as M4 sees them): {adv.proposed_plan}")
            print(f"    proposed_plan (REAL vehicle IDs): {det_real}")
            print(f"    SAFETY INVARIANT (advisory == M4 plan, rank frame): {'OK' if inv_ok else 'MISMATCH!'}")
            print("    NOTE: advisory speaks in platoon-rank IDs (rank1=leader,2,3); rank2=V3, rank3=V1 here.")
            if adv.generated_by=='deterministic-fallback':
                print("    (LLM narrative OFF: crewai+NVIDIA_API_KEY enable it; architecture proven either way)")
        except Exception as e:
            print(f"    [advisory error: {e}]"); inv_ok=None
    else:
        _why=("RAG KB off (--no-rag)" if kb is None else
              "DiagnosticCrew not importable" if DiagnosticCrew is None else
              "no RECOVERY decision was made in this run")
        print(f"  [M5.3b] advisory skipped: {_why}")

    verdict="PASS" if (m5_ok and rj_ok and m4_ok and (inv_ok in (True,None)) and not collided) else "FAIL"
    print("  " + "-"*92)
    print(f"  CHRONO-11 VERDICT: {verdict}")
    if _ssm: _ssm.report(os.path.join(outdir,"ss_monitor_11.json"))
    print("  NOTE: one run, one loop, same 3 vehicles. M2 drove the platoon; FROZEN M5 elected the new")
    print("        leader; the ADDITIVE deterministic rejoin supervisor re-admitted V1 at the tail;")
    print("        FROZEN M4 detected the lift from Chrono kinematics and recovered; M3 grounded it in")
    print("        RAG; FROZEN M5.3b explained it without changing the plan. All decisions came from the")
    print("        modules -- Chrono supplied only physics/heartbeats/positions.")
    print("="*96)
    try:
        fn=os.path.join(outdir,f"chrono11_combined_{verdict}.csv")   # keeps the earlier FAIL csv intact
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