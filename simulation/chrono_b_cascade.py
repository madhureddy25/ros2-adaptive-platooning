#!/usr/bin/env python3
"""
CHRONO-9B: leader-election / promotion ON CHRONO PHYSICS (integration gap #2).

Wires the FROZEN M5 topology logic (src.agents.topology.TopologySupervisor) into the
Chrono loop, exactly like 9A did for M4. Scenario = LEADER COMMUNICATION DROPOUT:

  * 3 HMMWVs cruise as a platoon (V1 leader; V2,V3 followers via frozen V2V + CACC).
  * At DROP_T the leader V1 loses comms: it stops emitting heartbeats AND V2V packets,
    but its vehicle KEEPS MOVING (a comms fault, not a physical stop -- the case M5 is
    designed for, and collision-free by construction). Matches the dashboard DROP-MASTER.
  * Each heartbeat tick the real TopologySupervisor.evaluate(heartbeats, now) is called.
    After V1 misses >= 3 beats (>= 0.15 s) it returns RECONFIGURE / LEADER_DROPOUT with a
    TopologyPlan: promote V2 -> leader (index 0, PURE_PURSUIT), V3 -> follower/CACC re-
    targeting V2.
  * The loop APPLIES the plan (never hardcoded): V2 switches from CACC-on-V1 to autonomous
    leader cruise; V3 keeps CACC on V2. The dropped V1 continues on its own.

Verdict: correct promotion (new_leader_id, modes, targets), platoon continues under the
new leader, and NO collision. Chrono supplies state + heartbeat timing; frozen M5 decides.
PURE_PURSUIT on a straight road == maintain platoon cruise speed (path/velocity control).

Run from project root, chrono_env:   python chrono_nine_b_election.py   [--watch]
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
SIM_END_TIME=55.0; STEP=2e-3; LOG_EVERY=10; RENDER_EVERY=15
TIME_GAP=0.5; STANDSTILL_DIST=4.0; VEHICLE_LENGTH=4.6
CRUISE_SPEED=20.0                 # actuator FF reference
SCENARIO_SPEED=15.0               # platoon cruise for this scenario
COMM_DELAY=0.10; PACKET_LOSS=0.05
A_ACCEL_REF=2.5; A_BRAKE_REF=5.0; KP_TRIM=0.15; ACC_EMA=0.20; FF_CRUISE=0.50; KP_V=1.0
DROP_T=15.0                        # leader V1 loses comms at t=15 s  -> M5 promotes V2
DROP_T2=34.0                       # new leader V2 ALSO loses comms   -> M5 promotes V3
HB_PERIOD=0.05                     # heartbeat period (matches M5 default)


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
    agent_trace.start("SCENARIO-B-CASCADE", outdir)
    Vec=first_attr(chrono,'ChVector3d','ChVectorD'); Quat=first_attr(chrono,'ChQuaterniond','ChQuaternionD')
    Coord=first_attr(chrono,'ChCoordsysd','ChCoordsys')
    print("="*94)
    print("  SCENARIO-B  CASCADING LEADER LOSS on Chrono (frozen M5 TopologySupervisor, re-election)")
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
    road  =terrain.AddPatch(mat,Coord(Vec(ROAD_LEN/2-100.0,0, 0.0),Quat(1,0,0,0)),ROAD_LEN,16.0)
    dt=_tex(desert,["rock","sand","dirt","desert","soil","gravel"],80.0,40.0,(0.80,0.68,0.45))
    rt=_tex(road,  ["concrete","asphalt","pave","tarmac"],ROAD_LEN/8.0,2.0,(0.32,0.32,0.34))
    print(f"[viz] desert texture={dt}   road texture={rt}")
    terrain.Initialize()
    import scene_dress as SD                       # render-only graphics (no-op headless / --plain)
    _viz=SD.generic_viz(chrono,veh,system,args,watch,"SCENARIO-B  cascade",ROAD_LEN,16.0,
                        hmmwvs=hmmwvs,traffics=(),ground=desert,road=road)

    if watch:
        vis=veh.ChWheeledVehicleVisualSystemIrrlicht()
        vis.SetWindowTitle("SCENARIO-B cascading leader loss  ["+args.view.upper()+" view]")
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

    # ---- topology bookkeeping (updated only from M5 TopologyPlan) ----
    roles={1:"leader",2:"follower",3:"follower"}
    idx=dict(IDX0); target={1:None,2:1,3:2}; mode={1:"PURE_PURSUIT",2:"CACC",3:"CACC"}
    leader_id=1; active={1,2,3}; comms_off=set()
    hb_time={1:0.0,2:0.0,3:0.0}
    reconfigured=False; promote_t=None; plan_applied=None
    promotions=[]; drop_times={1:DROP_T,2:DROP_T2}

    seq={1:0,2:0,3:0}; acc_filt=[0.0]*3; last_y=[0.0]*3; last_yaw=[0.0]*3
    held={1:None,2:None}; last_dt={1:None,2:None}
    states=[read_state(hmmwvs[i],VID[i]) for i in range(3)]
    for i in range(3): acc_filt[i]=states[i].accel if math.isfinite(states[i].accel) else 0.0
    events=[]; log=[]; frame=0; sup_every=int(HB_PERIOD/STEP)

    print(f"[INFO] platoon cruise {SCENARIO_SPEED:.0f} m/s. V1 comms-drops at t={DROP_T:.0f}s (->promote V2), "
          f"then V2 comms-drops at t={DROP_T2:.0f}s (->promote V3). Dropped vehicles keep moving.")
    print(f"[INFO] frozen M5 TopologySupervisor.evaluate() @ {1/HB_PERIOD:.0f} Hz; dropout after "
          f">=3 missed beats ({3*HB_PERIOD:.2f}s). RE-ELECTION enabled (multi-fault).\n")

    if watch:                                   # load the M3 KB in the background (no mid-run freeze)
        try: import rag_advisor; rag_advisor.prewarm()
        except Exception: pass
    _ssm=_SSM.monitor(f"Scenario B [{args.strategy}]",t_settle=15.0) if _SSM else None
    while vis.Run():
        t=system.GetChTime()
        if t>=SIM_END_TIME: break

        # cascading comms dropouts: V1 at DROP_T, then the promoted leader V2 at DROP_T2
        if (1 not in comms_off) and t>=DROP_T:
            comms_off.add(1)
            events.append((t,"Leader V1 COMMS LOST (heartbeat + V2V frozen; vehicle continues)"))
            print(f"  t={t:5.1f}  *** V1 comms lost -> expect promotion to V2 ***")
        if (2 not in comms_off) and t>=DROP_T2 and leader_id==2:
            comms_off.add(2)
            events.append((t,"New leader V2 COMMS LOST (heartbeat + V2V frozen; vehicle continues)"))
            print(f"  t={t:5.1f}  *** V2 (new leader) comms lost -> expect promotion to V3 ***")

        # heartbeats: live (non-comms-off) active vehicles refresh; dropped stays frozen
        for vid in active:
            if vid not in comms_off: hb_time[vid]=t

        # V2V broadcast (dropped V1 stops broadcasting)
        for i in range(3):
            vid=VID[i]
            if vid in comms_off: continue
            s=states[i]
            net.broadcast(V2VMessage(sender_id=vid,sequence_number=seq[vid],sim_time=t,
                                     x=s.x,velocity=s.vx,acceleration=acc_filt[i]),t)
            seq[vid]+=1
        for sid in (1,2):
            m=net.receive(sid,t)
            if m is not None and (last_dt[sid] is None or m.sim_time!=last_dt[sid]):
                last_dt[sid]=m.sim_time; held[sid]=m

        # ---- frozen M5 topology evaluation @ heartbeat rate ----
        if frame % sup_every == 0 and len(active)>1:          # re-evaluate every tick while >1 active (re-election)
            hbs=[VehicleHeartbeat(vehicle_id=vid, role=roles[vid],
                                  last_heartbeat_time=hb_time[vid], position_index=idx[vid])
                 for vid in sorted(active)]
            plan=topo.evaluate(hbs, now=t)
            if plan.status=="RECONFIGURE" and plan.anomaly.type=="LEADER_DROPOUT":
                reconfigured=True; promote_t=t; plan_applied=plan
                dropped=plan.anomaly.dropped_vehicle_id
                # apply the plan (never hardcoded)
                for rc in plan.role_changes:
                    roles[rc.vehicle_id]=rc.new_role; idx[rc.vehicle_id]=rc.new_index
                    mode[rc.vehicle_id]=rc.controller_mode; target[rc.vehicle_id]=rc.target_vehicle_id
                if dropped in active: active.discard(dropped)
                leader_id=plan.new_leader_id
                lat=t-drop_times.get(dropped,t)
                promotions.append((dropped,plan.new_leader_id,lat))
                print(f"  t={t:5.1f}  M5: LEADER_DROPOUT V{dropped} (missed >=3 beats, latency {lat:.2f}s)")
                print(f"           -> new leader V{plan.new_leader_id}")
                try: import rag_advisor; rag_advisor.advise("cascade", rag_advisor.Q.get("cascade",""))
                except Exception: pass
                for rc in plan.role_changes:
                    print(f"           V{rc.vehicle_id}: {rc.old_role}->{rc.new_role}  idx{rc.new_index}  "
                          f"{rc.controller_mode}  target={rc.target_vehicle_id}")
                print(f"           rationale: {plan.rationale}")
                events.append((t,f"PROMOTE V{plan.new_leader_id} to leader"))

        # ---- build driver inputs from CURRENT topology ----
        inputs=[None,None,None]
        for i in range(3):
            vid=VID[i]
            if vid in comms_off:
                inputs[i]=cruise_inputs(i)                       # any comms-lost vehicle keeps moving (cruiser)
            elif roles[vid]=="leader":
                inputs[i]=cruise_inputs(i)                       # promoted V2: PURE_PURSUIT == maintain cruise
            else:
                tgt=target[vid]; pmsg=held.get(tgt); lmsg=held.get(leader_id if leader_id in held else tgt)
                cmd=cacc[vid].compute(PhysicsState(x=states[i].x,y=states[i].y,heading=states[i].yaw,
                                                   velocity=states[i].vx,acceleration=states[i].accel,
                                                   yaw_rate=states[i].yaw_rate,wheel_slip=0.0,is_lifted=False),
                                      pmsg, lmsg if lmsg is not None else pmsg, t=t)
                thr,brk=accel_to_driver(float(cmd.desired_acceleration),acc_filt[i],states[i].vx)
                inputs[i]=make_inputs(thr,brk,lane_keep(last_y[i],last_yaw[i]))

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

        for i,hv in enumerate(hmmwvs):
            s=read_state(hv,VID[i]); states[i]=s; last_y[i]=s.y; last_yaw[i]=s.yaw
            ar=s.accel if math.isfinite(s.accel) else acc_filt[i]
            acc_filt[i]=ACC_EMA*ar+(1.0-ACC_EMA)*acc_filt[i]
        if _ssm: _ssm.update(t,states,active={v for v in (1,2,3) if v not in comms_off and roles[v]!="leader"})

        g12=states[0].x-states[1].x; g23=states[1].x-states[2].x
        if frame%LOG_EVERY==0:
            log.append(dict(t=t,v1=states[0].vx,v2=states[1].vx,v3=states[2].vx,
                            x1=states[0].x,x2=states[1].x,x3=states[2].x,gap12=g12,gap23=g23,
                            leader=leader_id,v2_mode=(0 if mode[2]=="CACC" else 1)))
        frame+=1

    # ---- report ----
    print("\n" + "="*94)
    print("  SCENARIO-B CASCADING LEADER LOSS RESULT")
    print("="*94)
    T=[r["t"] for r in log]; post=[k for k,tt in enumerate(T) if tt>=DROP_T]
    ming23=min((log[k]["gap23"] for k in post),default=float('nan'))
    ming12=min((log[k]["gap12"] for k in post),default=float('nan'))
    mingap=min(ming12,ming23)
    v1f=log[-1]["v1"] if log else float('nan')
    v2f=log[-1]["v2"] if log else float('nan'); v3f=log[-1]["v3"] if log else float('nan')
    collided = mingap<VEHICLE_LENGTH
    two_elections = (len(promotions)>=2 and promotions[0][1]==2 and promotions[1][1]==3)
    continues = (abs(v3f-SCENARIO_SPEED)<3.5 and abs(v2f-SCENARIO_SPEED)<3.5 and abs(v1f-SCENARIO_SPEED)<3.5)
    print("  TIMELINE:")
    for tt,e in events: print(f"    t={tt:5.1f}s  {e}")
    print("  " + "-"*90)
    print(f"  elections observed: {len(promotions)}")
    for dv,nl,lat in promotions:
        print(f"    V{dv} dropped -> promoted V{nl}   (latency {lat:.2f} s)")
    print(f"  final leader: V{leader_id}   final speeds: V1={v1f:.2f} V2={v2f:.2f} V3={v3f:.2f} m/s "
          f"(target {SCENARIO_SPEED:.0f})")
    print(f"  min inter-vehicle gap after first drop: {mingap:.2f} m  (veh len {VEHICLE_LENGTH} m)")
    verdict = "PASS" if (two_elections and continues and not collided) else "FAIL"
    print(f"  two correct re-elections (V2 then V3): {'OK' if two_elections else 'FAIL'}   "
          f"platoon continues: {'OK' if continues else 'NO'}   no collision: {'OK' if not collided else 'COLLISION'}")
    print(f"  SCENARIO-B VERDICT: {verdict}")
    if _ssm: _ssm.report(os.path.join(outdir,"ss_monitor_B.json"))
    print("  NOTE: frozen M5 TopologySupervisor was re-invoked every tick and handled TWO successive")
    print("        leader dropouts (V1->V2, then V2->V3). Plans applied, never hardcoded. Dropped")
    print("        leaders keep moving (comms fault) -> collision-free by construction, as in 9B.")
    print("="*94)
    try:
        fn=os.path.join(outdir,"chrono_b_cascade.csv")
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