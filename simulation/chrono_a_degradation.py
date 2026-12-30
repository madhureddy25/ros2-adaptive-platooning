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
from collections import deque
import strategy_adapter as sa   # controller switch: baseline/dmpc/consensus/event/ftc/marl
try:
    import string_stability as _SSM      # runtime string-stability monitor (print-only, additive)
except Exception:
    _SSM = None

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
SIM_END_TIME=45.0; STEP=2e-3; LOG_EVERY=10; RENDER_EVERY=15
TIME_GAP=0.5; STANDSTILL_DIST=4.0; VEHICLE_LENGTH=4.6
CRUISE_SPEED=20.0                 # actuator FF reference
SCENARIO_SPEED=15.0               # platoon cruise for this scenario
COMM_DELAY=0.10; PACKET_LOSS=0.05
A_ACCEL_REF=2.5; A_BRAKE_REF=5.0; KP_TRIM=0.15; ACC_EMA=0.20; FF_CRUISE=0.50; KP_V=1.0
HB_PERIOD=0.05                     # heartbeat period (matches M5 default)
# ---- adaptive time-gap law (same as chrono_six_adaptive; KGAIN frozen at 7) ----
H0=0.5; HMAX=1.2; S0=0.10; KGAIN=7.0
PEAK_THRESH=0.25                   # info-age peak (s) -> safety override to HMAX
HDOT_MAX=0.5                       # max time-gap rate of change (s per s) -> no gap jumps
IA_EMA_TAU=1.0                     # EMA time-constant for mean info-age (s)
# ---- channel degradation ramp: comms get progressively worse over the run ----
DEG_START=8.0; DEG_END=38.0
DELAY_LO=0.05; DELAY_HI=0.35       # one-way latency ramps 50 ms -> 350 ms
LOSS_LO=0.02; LOSS_HI=0.45         # packet loss ramps 2% -> 45%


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


def main():
    ap=argparse.ArgumentParser(); ap.add_argument("--watch",action="store_true")
    ap.add_argument("--view",choices=["chase","side","top"],default="chase")
    ap.add_argument("--plain",action="store_true",help="watch without the new scenery / markers / labels")
    ap.add_argument("--stats",action="store_true",help="show Chrono's engine/gear stats panel")
    ap.add_argument("--shadows",action="store_true",help="EXPERIMENTAL Irrlicht shadow map")
    ap.add_argument("--no-panel",action="store_true",help="no sensor / V2V telemetry pop-up window")
    ap.add_argument("--record",metavar="DIR",default=None,help="save frames + telemetry for make_mp4.py")
    ap.add_argument("--record-every",type=int,default=1)
    ap.add_argument("--strategy",choices=sa.STRATEGIES,default="baseline",help="control strategy to run")
    args=ap.parse_args()
    outdir=os.path.dirname(os.path.abspath(__file__)); watch=args.watch
    agent_trace.start("SCENARIO-A-DEGRADATION", outdir)
    Vec=first_attr(chrono,'ChVector3d','ChVectorD'); Quat=first_attr(chrono,'ChQuaterniond','ChQuaternionD')
    Coord=first_attr(chrono,'ChCoordsysd','ChCoordsys')
    print("="*94)
    print("  SCENARIO-A  LIVE DEGRADATION SWEEP on Chrono (adaptive time-gap vs rising info-age)")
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
    _viz=SD.generic_viz(chrono,veh,system,args,watch,"SCENARIO-A  communication degradation",ROAD_LEN,16.0,
                        hmmwvs=hmmwvs,traffics=(),ground=desert,road=road)

    if watch:
        vis=veh.ChWheeledVehicleVisualSystemIrrlicht()
        vis.SetWindowTitle("SCENARIO-A live degradation sweep  ["+args.view.upper()+" view]")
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
    print(f"  [strategy] {args.strategy}")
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

    seq={1:0,2:0,3:0}; acc_filt=[0.0]*3; last_y=[0.0]*3; last_yaw=[0.0]*3
    held={1:None,2:None}; last_dt={1:None,2:None}
    states=[read_state(hmmwvs[i],VID[i]) for i in range(3)]
    for i in range(3): acc_filt[i]=states[i].accel if math.isfinite(states[i].accel) else 0.0
    events=[]; log=[]; frame=0; sup_every=int(HB_PERIOD/STEP)
    # adaptive-h supervisor state (per follower)
    PEAK_WIN=int(1.0/STEP)
    ia_ema={2:None,3:None}; ia_win={2:deque(),3:deque()}; h_cur={2:H0,3:H0}; ia_now={2:0.0,3:0.0}
    h_max={2:H0,3:H0}; ia_seen_max=0.0

    print(f"[INFO] platoon cruise {SCENARIO_SPEED:.0f} m/s. Channel DEGRADES t={DEG_START:.0f}->{DEG_END:.0f}s: "
          f"delay {DELAY_LO*1000:.0f}->{DELAY_HI*1000:.0f}ms, loss {LOSS_LO*100:.0f}->{LOSS_HI*100:.0f}%.")
    print(f"[INFO] adaptive law h=clip(H0+{KGAIN:.0f}*(infoAge-{S0*1000:.0f}ms),[{H0},{HMAX}]s) on FROZEN CACC; "
          f"peak-override@{PEAK_THRESH*1000:.0f}ms. Watch h grow as info-age rises.\n")

    if watch:                                   # load the M3 KB in the background (no mid-run freeze)
        try: import rag_advisor; rag_advisor.prewarm()
        except Exception: pass
    _ssm=_SSM.monitor(f"Scenario A [{args.strategy}]",t_settle=15.0) if _SSM else None
    while vis.Run():
        t=system.GetChTime()
        if t>=SIM_END_TIME: break

        # ---- channel degradation ramp (comms worsen over time) ----
        frac = 0.0 if t<DEG_START else min(1.0,(t-DEG_START)/(DEG_END-DEG_START))
        net.communication_delay = DELAY_LO+(DELAY_HI-DELAY_LO)*frac
        net.packet_loss_prob    = LOSS_LO+(LOSS_HI-LOSS_LO)*frac

        # (no leader dropout in this scenario; the M3 'degradation' advisory fires below,
        #  when the adaptive supervisor first widens the time gap)
        if False:
            comms_off.add(1)
            events.append((t,"Leader V1 COMMS LOST (heartbeat + V2V frozen; vehicle continues)"))
            print(f"  t={t:5.1f}  *** V1 comms lost (heartbeat + V2V off) ***")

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

        # ---- adaptive supervisor: set live time_gap h on the FROZEN CACC from info-age ----
        for vid in (2,3):
            tgt=target[vid]; hm=held.get(tgt)
            ia=(t-hm.sim_time) if hm is not None else 0.0        # predecessor info-age (freshness)
            ia_now[vid]=ia
            if ia>ia_seen_max: ia_seen_max=ia
            ia_ema[vid]=ia if ia_ema[vid] is None else ia_ema[vid]+(STEP/IA_EMA_TAU)*(ia-ia_ema[vid])
            ia_win[vid].append(ia)
            if len(ia_win[vid])>PEAK_WIN: ia_win[vid].popleft()
            ia_peak=max(ia_win[vid]) if ia_win[vid] else 0.0
            h_t=max(H0,min(HMAX,H0+KGAIN*(ia_ema[vid]-S0)))      # mean drives the gap
            if ia_peak>PEAK_THRESH: h_t=HMAX                      # peak safety override
            dh=max(-HDOT_MAX*STEP,min(HDOT_MAX*STEP,h_t-h_cur[vid]))
            h_cur[vid]+=dh
            # h_cur[vid] is passed to the controller's accel() below (adapter applies it)
            if h_cur[vid]>h_max[vid]: h_max[vid]=h_cur[vid]
            if h_cur[vid]>H0+0.05:                              # M3 advisory (print-only, fires once)
                try:
                    import rag_advisor
                    rag_advisor.advise("degradation", rag_advisor.Q.get("degradation",""),
                                       why=f"t={t:.1f}s adaptive gap widening on V{vid}: h={h_cur[vid]:.2f}s "
                                           f"(info-age {ia*1000:.0f} ms)")
                except Exception: pass
        if frame % int(5.0/STEP) == 0 and t>=DEG_START:
            print(f"  t={t:5.1f}s  delay={net.communication_delay*1000:5.0f}ms loss={net.packet_loss_prob*100:4.0f}%  "
                  f"infoAge V2={ia_now[2]*1000:4.0f}ms V3={ia_now[3]*1000:4.0f}ms  ->  h2={h_cur[2]:.2f}s h3={h_cur[3]:.2f}s")

        # ---- build driver inputs from CURRENT topology ----
        inputs=[None,None,None]
        for i in range(3):
            vid=VID[i]
            if vid==1:
                inputs[i]=cruise_inputs(i)                       # V1: leader, then comms-dropped cruiser (keeps moving)
            elif roles[vid]=="leader":
                inputs[i]=cruise_inputs(i)                       # promoted V2: PURE_PURSUIT == maintain cruise
            else:
                tgt=target[vid]; pmsg=held.get(tgt); lmsg=held.get(leader_id if leader_id in held else tgt)
                a_des=cacc[vid].accel(states[i].x,states[i].vx,states[i].accel,pmsg,lmsg,t,h_cur[vid])
                thr,brk=accel_to_driver(a_des,acc_filt[i],states[i].vx)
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
        if _ssm: _ssm.update(t,states)

        g12=states[0].x-states[1].x; g23=states[1].x-states[2].x
        if frame%LOG_EVERY==0:
            log.append(dict(t=t,v1=states[0].vx,v2=states[1].vx,v3=states[2].vx,
                            x1=states[0].x,x2=states[1].x,x3=states[2].x,gap12=g12,gap23=g23,
                            delay_ms=net.communication_delay*1000.0,loss_pct=net.packet_loss_prob*100.0,
                            infoage2_ms=ia_now[2]*1000.0,infoage3_ms=ia_now[3]*1000.0,
                            h2=h_cur[2],h3=h_cur[3]))
        frame+=1

    # ---- report ----
    print("\n" + "="*94)
    print("  SCENARIO-A LIVE DEGRADATION SWEEP RESULT")
    print("="*94)
    ming23=min((r["gap23"] for r in log),default=float('nan'))
    ming12=min((r["gap12"] for r in log),default=float('nan'))
    mingap=min(ming12,ming23)
    v2f=log[-1]["v2"] if log else float('nan'); v3f=log[-1]["v3"] if log else float('nan')
    h3_start=log[0]["h3"] if log else H0; h3_end=log[-1]["h3"] if log else H0
    collided = mingap<VEHICLE_LENGTH
    h_grew = (h_max[2]>H0+0.05 or h_max[3]>H0+0.05)             # gap widened in response to degradation
    stable = (abs(v2f-SCENARIO_SPEED)<3.5 and abs(v3f-SCENARIO_SPEED)<3.5)
    print("  " + "-"*90)
    print(f"  channel ramp: delay {DELAY_LO*1000:.0f}->{DELAY_HI*1000:.0f} ms, loss {LOSS_LO*100:.0f}->{LOSS_HI*100:.0f}%  "
          f"(t={DEG_START:.0f}->{DEG_END:.0f}s)")
    print(f"  peak info-age seen: {ia_seen_max*1000:.0f} ms")
    print(f"  time-gap h2: start {H0:.2f}s -> max {h_max[2]:.2f}s   |   h3: start {H0:.2f}s -> max {h_max[3]:.2f}s   "
          f"(cap {HMAX:.2f}s)")
    print(f"  final speeds: V2={v2f:.2f} m/s, V3={v3f:.2f} m/s (target {SCENARIO_SPEED:.0f})")
    print(f"  min inter-vehicle gap over run: {mingap:.2f} m  (veh len {VEHICLE_LENGTH} m)")
    verdict = "PASS" if (h_grew and stable and not collided) else "FAIL"
    print(f"  adaptive gap grew with info-age: {'OK' if h_grew else 'FAIL'}   platoon stable: {'OK' if stable else 'NO'}   "
          f"no collision: {'OK' if not collided else 'COLLISION'}")
    print(f"  SCENARIO-A VERDICT: {verdict}")
    print("  NOTE: as the channel degrades, information age rises; the adaptive supervisor widens the")
    print("        FROZEN CACC time-gap h (up to the HMAX cap) so spacing stays safe. KGAIN=7 unchanged.")
    print("        This is the core Phase-1 contribution shown live, not a new result.")
    if _ssm: _ssm.report(os.path.join(outdir,"ss_monitor_A.json"))
    print("="*94)
    try:
        fn=os.path.join(outdir,"chrono_a_degradation.csv")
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