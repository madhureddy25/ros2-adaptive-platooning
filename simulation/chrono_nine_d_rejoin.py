#!/usr/bin/env python3
"""
CHRONO-9D: LEADER RE-ENTRY / REJOIN on Chrono physics (the "old master rejoins" scenario).

Completes the topology story. CHRONO-9B showed leader DROPOUT + election with the FROZEN M5
(src.agents.topology.TopologySupervisor). This run adds the inverse event -- a dropped leader
coming back and re-joining at the TAIL -- using the ADDITIVE deterministic RejoinSupervisor
(topology_rejoin.py). Frozen M5 is reused unchanged for the dropout; only the genuinely new
re-entry decision is new code, and it too is declarative (plan only, no LLM, deterministic).

SCENARIO (single-lane road, lateral offset used for the safe pass):
  0 - DROP_T      : platoon V1(leader)->V2->V3 cruises at SCENARIO_SPEED (frozen V2V + CACC).
  DROP_T          : V1 loses comms. Frozen M5 detects LEADER_DROPOUT, promotes V2->leader
                    (CACC->PURE_PURSUIT), V3 re-targets V2. V1 is now DETACHED.
  DROP_T -> pass  : detached V1 pulls into the adjacent lane (y = LANE_OFF) and slows to
                    LIMP_SPEED. The active platoon (V2,V3) overtakes it -- laterally separated,
                    so no collision. V1 keeps broadcasting nothing (comms still off).
  REJOIN_T        : V1 comms RESUME (heartbeat + V2V back on). Every heartbeat tick the
                    RejoinSupervisor.evaluate(active, candidate=V1, positions, now) is called.
                    While V1 is not yet clear behind the tail it returns WAIT_REJOIN. Once V1
                    is >= merge_clearance behind V3 it returns REJOIN: V1 -> follower, tail
                    index 2, CACC, target = V3.
  after REJOIN    : the loop APPLIES the plan (never hardcoded): V1 merges back to y=0 (it is
                    safely behind V3), speeds up to cruise and closes to the CACC gap behind V3.

VERDICT (PASS): frozen M5 promoted V2; RejoinSupervisor re-admitted V1 at the tail; final
formation is V2(leader)->V3->V1 all near cruise with V1 holding a CACC gap behind V3; and NO
collision occurs at any time (longitudinal gap respected whenever vehicles share a lane).

Chrono supplies physics + heartbeat timing + positions ONLY. All decisions come from the
frozen M5 (dropout) and the additive RejoinSupervisor (re-entry). No control logic here.

Run from project root, in chrono_env:   python chrono_nine_d_rejoin.py   [--watch]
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
    from src.agents.topology import TopologySupervisor, VehicleHeartbeat, TopologyPlan   # FROZEN M5
    from topology_rejoin import (RejoinSupervisor,
                                 VehicleHeartbeat as RJHeartbeat)                          # ADDITIVE
except Exception:
    print("[FAIL] import (run from project root, chrono_env; topology_rejoin.py beside this file)")
    print(traceback.format_exc()); sys.exit(1)

# ---------------- params ----------------
SIM_END_TIME=75.0; STEP=2e-3; LOG_EVERY=10; RENDER_EVERY=15
TIME_GAP=0.5; STANDSTILL_DIST=4.0; VEHICLE_LENGTH=4.6; VEHICLE_WIDTH=2.2
CRUISE_SPEED=20.0                 # actuator FF reference
SCENARIO_SPEED=15.0               # platoon cruise
LIMP_SPEED=7.0                    # detached V1 conservative speed (lets platoon pass)
COMM_DELAY=0.10; PACKET_LOSS=0.05
A_ACCEL_REF=2.5; A_BRAKE_REF=5.0; KP_TRIM=0.15; ACC_EMA=0.20; FF_CRUISE=0.50; KP_V=1.0
DROP_T=20.0                        # V1 loses comms
REJOIN_T=24.0                      # V1 comms resume (>= this); admission still gated on being clear behind tail
HB_PERIOD=0.05
LANE_OFF=-3.5                      # adjacent-lane lateral offset for the detached vehicle (m)
MERGE_CLEARANCE=8.0                # m V1 must be behind V3 before re-admission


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
    agent_trace.start("CHRONO-9D", outdir)
    Vec=first_attr(chrono,'ChVector3d','ChVectorD'); Quat=first_attr(chrono,'ChQuaterniond','ChQuaternionD')
    Coord=first_attr(chrono,'ChCoordsysd','ChCoordsys')
    print("="*94)
    print("  CHRONO-9D  LEADER RE-ENTRY / REJOIN on Chrono  (frozen M5 dropout + additive RejoinSupervisor)")
    print("="*94)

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
    ROAD_LEN=max(1400.0,SCENARIO_SPEED*SIM_END_TIME*1.4)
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
    _viz=SD.generic_viz(chrono,veh,system,args,watch,"CHRONO-9D  rejoin",ROAD_LEN,16.0,
                        hmmwvs=hmmwvs,traffics=(),ground=desert,road=road)

    if watch:
        vis=veh.ChWheeledVehicleVisualSystemIrrlicht()
        vis.SetWindowTitle("CHRONO-9D leader re-entry / rejoin  ["+args.view.upper()+" view]")
        vis.SetWindowSize(1300,850)
        vis.SetChaseCamera(Vec(0,0,1.75),14.0,0.7)   # chase(rear) default; side/top set per-frame in loop
        _viz.prepare(vis)
        vis.Initialize()
        if not _viz.lights_on(vis):                   # new sky box + sun + fill, else the old lights
            if hasattr(vis,'AddSkyBox'): vis.AddSkyBox()
            if hasattr(vis,'AddTypicalLights'): vis.AddTypicalLights()
            # directional "sun" light: no distance falloff -> whole road stays lit end to end
            try: vis.AddLightDirectional(55,80,chrono.ChColor(0.55,0.55,0.55),chrono.ChColor(0.2,0.2,0.2),chrono.ChColor(1.0,0.98,0.9))
            except Exception as e: print("[viz] directional light unavailable:", e)
        vis.AttachVehicle(hmmwvs[1].GetVehicle())    # watch V2 (new leader)
        if hasattr(vis,'BindAll'): vis.BindAll()
        _viz.attach(vis,RENDER_EVERY,STEP)
    else:
        vis=_DummyVis()

    # ---- frozen Phase-1 layers ----
    net=V2VNetwork(communication_delay=COMM_DELAY,packet_loss_prob=PACKET_LOSS,seed=42)
    cacc=sa.build(args.strategy,(1,2,3),STANDSTILL_DIST,VEHICLE_LENGTH,TIME_GAP,STEP,outdir)
    print(f"  controller strategy: {args.strategy}")
    topo=TopologySupervisor(period=HB_PERIOD)                        # FROZEN M5 (dropout/election)
    rejoin=RejoinSupervisor(period=HB_PERIOD, merge_clearance=MERGE_CLEARANCE)   # ADDITIVE (re-entry)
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

    # ---- topology bookkeeping (updated only from M5 / Rejoin plans) ----
    roles={1:"leader",2:"follower",3:"follower"}
    idx=dict(IDX0); target={1:None,2:1,3:2}; mode={1:"PURE_PURSUIT",2:"CACC",3:"CACC"}
    leader_id=1; active={1,2,3}; comms_off=set()
    hb_time={1:0.0,2:0.0,3:0.0}
    y_ref={1:0.0,2:0.0,3:0.0}
    reconfigured=False; promote_t=None; plan_applied=None            # dropout (M5)
    rejoined=False; rejoin_t=None; wait_seen=False; rj_plan=None      # re-entry (additive)
    v1_dropped=False; v1_resumed=False                               # one-shot comms latches

    seq={1:0,2:0,3:0}; acc_filt=[0.0]*3; last_y=[0.0]*3; last_yaw=[0.0]*3
    held={1:None,2:None,3:None}; last_dt={1:None,2:None,3:None}
    states=[read_state(hmmwvs[i],VID[i]) for i in range(3)]
    for i in range(3): acc_filt[i]=states[i].accel if math.isfinite(states[i].accel) else 0.0
    events=[]; log=[]; frame=0; sup_every=int(HB_PERIOD/STEP)

    print(f"[INFO] platoon cruise {SCENARIO_SPEED:.0f} m/s. V1 comms-drop @ t={DROP_T:.0f}s, "
          f"comms-resume @ t>={REJOIN_T:.0f}s (limp {LIMP_SPEED:.0f} m/s in lane y={LANE_OFF:.1f} m).")
    print(f"[INFO] frozen M5 handles dropout/election; additive RejoinSupervisor re-admits V1 "
          f"at the tail once it is >= {MERGE_CLEARANCE:.0f} m behind V3.\n")

    if watch:                                   # load the M3 KB in the background (no mid-run freeze)
        try: import rag_advisor; rag_advisor.prewarm()
        except Exception: pass
    _ssm=_SSM.monitor(f"Scenario 9D [{args.strategy}]",t_settle=15.0) if _SSM else None
    while vis.Run():
        t=system.GetChTime()
        if t>=SIM_END_TIME: break

        # ---- comms schedule for V1 (one-shot latches: drop once, resume once) ----
        if (not v1_dropped) and t>=DROP_T:
            v1_dropped=True; comms_off.add(1); y_ref[1]=LANE_OFF
            events.append((t,"V1 COMMS LOST -> detach, change lane, limp speed"))
            print(f"  t={t:5.1f}  *** V1 comms lost -> detaching to lane y={LANE_OFF:.1f} m ***")
        if v1_dropped and (not v1_resumed) and t>=REJOIN_T:
            v1_resumed=True; comms_off.discard(1)
            events.append((t,"V1 COMMS RESUME -> rejoin candidate"))
            print(f"  t={t:5.1f}  *** V1 comms resumed (rejoin candidate) ***")

        # heartbeats: any vehicle with live comms refreshes
        for vid in VID:
            if vid not in comms_off: hb_time[vid]=t

        # V2V broadcast (comms-off vehicles stay silent)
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

        # ---- frozen M5: dropout / election (until first reconfigure) ----
        if frame % sup_every == 0 and not reconfigured:
            hbs=[VehicleHeartbeat(vehicle_id=vid, role=roles[vid],
                                  last_heartbeat_time=hb_time[vid], position_index=idx[vid])
                 for vid in sorted(active)]
            plan=topo.evaluate(hbs, now=t)
            if plan.status=="RECONFIGURE" and plan.anomaly.type=="LEADER_DROPOUT":
                reconfigured=True; promote_t=t; plan_applied=plan
                dropped=plan.anomaly.dropped_vehicle_id
                for rc in plan.role_changes:
                    roles[rc.vehicle_id]=rc.new_role; idx[rc.vehicle_id]=rc.new_index
                    mode[rc.vehicle_id]=rc.controller_mode; target[rc.vehicle_id]=rc.target_vehicle_id
                if dropped in active: active.discard(dropped)
                roles[dropped]="detached"
                leader_id=plan.new_leader_id
                print(f"  t={t:5.1f}  M5: LEADER_DROPOUT V{dropped} (latency {t-DROP_T:.2f}s) -> new leader V{plan.new_leader_id}")
                for rc in plan.role_changes:
                    print(f"           V{rc.vehicle_id}: {rc.old_role}->{rc.new_role} idx{rc.new_index} {rc.controller_mode} target={rc.target_vehicle_id}")
                events.append((t,f"M5 PROMOTE V{plan.new_leader_id} leader; V3->CACC target V{plan.new_leader_id}"))

        # ---- additive RejoinSupervisor: re-entry (after dropout, before rejoin, once comms back) ----
        if frame % sup_every == 0 and reconfigured and (not rejoined) and (1 not in comms_off):
            act_hb=[RJHeartbeat(vehicle_id=vid, role=roles[vid],
                                last_heartbeat_time=hb_time[vid], position_index=idx[vid])
                    for vid in sorted(active)]
            cand=RJHeartbeat(vehicle_id=1, role="detached", last_heartbeat_time=hb_time[1], position_index=idx[1])
            positions={vid:states[VID.index(vid)].x for vid in VID}
            rp=rejoin.evaluate(act_hb, cand, positions, now=t)
            if rp.anomaly.type=="WAIT_REJOIN" and not wait_seen:
                wait_seen=True
                print(f"  t={t:5.1f}  REJOIN: V1 present, holding merge ({rp.rationale})")
                events.append((t,"Rejoin held: V1 not yet clear behind tail"))
            elif rp.anomaly.type=="REJOIN":
                rejoined=True; rejoin_t=t; rj_plan=rp
                rc=rp.role_changes[0]
                roles[rc.vehicle_id]=rc.new_role; idx[rc.vehicle_id]=rc.new_index
                mode[rc.vehicle_id]=rc.controller_mode; target[rc.vehicle_id]=rc.target_vehicle_id
                active.add(1); y_ref[1]=0.0
                print(f"  t={t:5.1f}  REJOIN: V1 re-admitted at tail idx{rc.new_index}, CACC target V{rc.target_vehicle_id}")
                try: import rag_advisor; rag_advisor.advise("rejoin", rag_advisor.Q.get("rejoin",""))
                except Exception: pass
                print(f"           rationale: {rp.rationale}")
                events.append((t,f"REJOIN V1 as tail follower (idx {rc.new_index}) CACC target V{rc.target_vehicle_id}"))

        # ---- build driver inputs from CURRENT topology ----
        inputs=[None,None,None]
        for i in range(3):
            vid=VID[i]
            if roles[vid]=="leader":
                inputs[i]=speed_inputs(i,SCENARIO_SPEED,y_ref[vid])          # PURE_PURSUIT == hold cruise
            elif roles[vid]=="detached":
                inputs[i]=speed_inputs(i,LIMP_SPEED,y_ref[vid])              # isolated V1: limp in adjacent lane
            else:  # follower (CACC)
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
            _viz.frame(t,states,inputs,held,(),signals=[({"hazard":True} if 1 in comms_off else None),None,None])
            vis.Synchronize(t,inputs[1]); vis.BeginScene(); vis.Render(); vis.EndScene()
            _viz.post(t)
        for hv in hmmwvs: hv.Advance(STEP)
        terrain.Advance(STEP)
        if watch: vis.Advance(STEP)
        system.DoStepDynamics(STEP)

        for i,hv in enumerate(hmmwvs):
            s=read_state(hv,VID[i]); states[i]=s; last_y[i]=s.y; last_yaw[i]=s.yaw
            ar=s.accel if math.isfinite(s.accel) else acc_filt[i]
            acc_filt[i]=ACC_EMA*ar+(1.0-ACC_EMA)*acc_filt[i]
        if _ssm: _ssm.update(t,states,active={v for v in (1,2,3) if roles[v] not in ("leader","detached")})

        # --- collision bookkeeping: only counts when two vehicles share a lane (|dy| < width) ---
        def same_lane(a,b): return abs(states[a].y-states[b].y) < VEHICLE_WIDTH
        # closest longitudinal gap between any same-lane pair
        pair_gaps=[]
        for a in range(3):
            for b in range(3):
                if a<b and same_lane(a,b):
                    pair_gaps.append(abs(states[a].x-states[b].x))
        min_lane_gap=min(pair_gaps) if pair_gaps else float('inf')

        if frame%LOG_EVERY==0:
            log.append(dict(t=t,v1=states[0].vx,v2=states[1].vx,v3=states[2].vx,
                            x1=states[0].x,x2=states[1].x,x3=states[2].x,
                            y1=states[0].y,y2=states[1].y,y3=states[2].y,
                            gap_v3_v1=states[1 if False else 2].x-states[0].x,  # (V3.x - V1.x): >0 while V1 behind V3
                            min_lane_gap=(min_lane_gap if math.isfinite(min_lane_gap) else -1.0),
                            leader=leader_id, phase=(2 if rejoined else (1 if reconfigured else 0))))
        frame+=1

    # ---- report ----
    print("\n" + "="*94)
    print("  CHRONO-9D RESULT")
    print("="*94)
    # min same-lane gap across whole run (the real collision metric)
    lane_gaps=[r["min_lane_gap"] for r in log if r["min_lane_gap"]>=0.0]
    min_lane_gap=min(lane_gaps) if lane_gaps else float('nan')
    collided = (min_lane_gap < VEHICLE_LENGTH)
    v1f=log[-1]["v1"] if log else float('nan'); v2f=log[-1]["v2"] if log else float('nan'); v3f=log[-1]["v3"] if log else float('nan')
    # final formation order by x (front to back)
    order=sorted(((log[-1]["x1"],1),(log[-1]["x2"],2),(log[-1]["x3"],3)),reverse=True) if log else []
    order_ids=[vid for _,vid in order]
    promoted_ok = (plan_applied is not None and plan_applied.new_leader_id==2)
    rejoin_ok = (rj_plan is not None and rj_plan.role_changes and
                 rj_plan.role_changes[0].vehicle_id==1 and
                 rj_plan.role_changes[0].new_role=="follower" and
                 rj_plan.role_changes[0].target_vehicle_id==3 and
                 rj_plan.role_changes[0].new_index==2)
    tail_is_v1 = (order_ids[-1]==1) if order_ids else False
    cruising = (abs(v1f-SCENARIO_SPEED)<3.5 and abs(v2f-SCENARIO_SPEED)<3.5 and abs(v3f-SCENARIO_SPEED)<3.5)
    print("  TIMELINE:")
    for tt,e in events: print(f"    t={tt:5.1f}s  {e}")
    print("  " + "-"*90)
    print(f"  dropout promote latency : {(promote_t-DROP_T):.2f} s   new leader V{plan_applied.new_leader_id if plan_applied else '?'}")
    print(f"  rejoin latency (resume->admit): {(rejoin_t-REJOIN_T):.2f} s" if rejoin_t else "  REJOIN did NOT occur (FAIL)")
    print(f"  final speeds: V1={v1f:.2f} V2={v2f:.2f} V3={v3f:.2f} m/s (target {SCENARIO_SPEED:.0f})")
    print(f"  final order (front->back): {'->'.join('V%d'%v for v in order_ids)}   tail is V1: {tail_is_v1}")
    print(f"  min SAME-LANE gap over run: {min_lane_gap:.2f} m (veh len {VEHICLE_LENGTH} m)")
    verdict = "PASS" if (promoted_ok and rejoin_ok and tail_is_v1 and cruising and not collided) else "FAIL"
    print(f"  M5 promotion: {'OK' if promoted_ok else 'FAIL'}   rejoin plan: {'OK' if rejoin_ok else 'FAIL'}   "
          f"no collision: {'OK' if not collided else 'COLLISION'}   platoon cruising: {'OK' if cruising else 'NO'}")
    print(f"  CHRONO-9D VERDICT: {verdict}")
    if _ssm: _ssm.report(os.path.join(outdir,"ss_monitor_9D.json"))
    print("  NOTE: frozen M5 (src.agents.topology) handled DROPOUT/ELECTION unchanged. RE-ENTRY is the")
    print("        ADDITIVE deterministic RejoinSupervisor (topology_rejoin.py): declarative plan only,")
    print("        no LLM, no vehicle mutation. The safe pass uses an adjacent lane; V1 merges back to")
    print("        the tail only AFTER it is clear behind V3, so no same-lane gap ever drops below a car.")
    print("="*94)
    try:
        fn=os.path.join(outdir,"chrono9d_rejoin.csv")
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