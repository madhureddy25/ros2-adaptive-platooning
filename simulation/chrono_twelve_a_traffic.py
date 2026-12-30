#!/usr/bin/env python3
"""
CHRONO-12A: REAR-JOIN -- V2V Platoon Join Handshake with multi-criteria admission.

A NEW scenario (admission INTO a running platoon, not failure recovery). It adds an
additive "join supervisor" ON TOP of the frozen modules (M2 V2V, CACC) -- no src edits.

  * Leader V1 cruises alone. Candidates V2, then V3, approach from the REAR.
  * When a candidate is within REQUEST_RANGE it sends a V2V JOIN REQUEST to the leader.
  * The leader runs a multi-criteria ADMISSION ASSESSMENT (admission criteria):
        - membership token (simulated shared platoon key -- NOT a real credential)
        - platoon capacity (< MAX_PLATOON)
        - safe gap (> MIN_SAFE_GAP) and relative speed (< MAX_REL_SPEED)
        - COMMS QUALITY from measured predecessor info-age:
            GOOD -> accept at normal time-gap; DEGRADED -> accept at a WIDER gap;
            POOR -> defer/reject (retry later).
  * On accept, a V2V JOIN HANDSHAKE completes (request -> assess -> response ->
    confirm -> acknowledge); the candidate then engages the FROZEN CACC at the admitted
    time-gap and becomes a platoon member. V3 joins the tail behind V2 the same way.

Verdict: both candidates admitted via handshake, platoon stable, no collision during the
merge. Terminology: Admission Criteria + V2V Join Handshake + Join Maneuver.

Run from project root, chrono_env:   python chrono_twelve_a_join.py   [--watch] [--view side|top]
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
# ---- CHRONO-12A rear-join / admission params (additive layer; frozen src untouched) ----
MAX_PLATOON=3
CATCHUP_SPEED=16.5                 # candidate closes the gap slightly faster than cruise (m/s)
REQUEST_RANGE=26.0                 # candidate sends JOIN REQUEST when gap to predecessor < this (m)
MIN_SAFE_GAP=8.0                   # admission: predecessor gap must exceed this to merge (m)
MAX_REL_SPEED=4.0                  # admission: |candidate-predecessor| speed under this (m/s)
ASSESS_DUR=0.15                    # leader admission-assessment time (s)
CONFIRM_DUR=0.15                   # confirm + acknowledge time (s)
PLATOON_KEY="PLTN-2025"            # simulated shared membership token (NOT a real credential)
CAND_TOKEN={2:"PLTN-2025",3:"PLTN-2025"}     # both candidates present a valid token
COMMS_GOOD=0.12; COMMS_DEGRADED=0.25         # info-age gates: <=GOOD normal, <=DEGRADED wider, else defer
H_NORMAL=0.5; H_MARGIN=0.8         # admitted CACC time-gap: good vs degraded comms
# to exercise the DEGRADED-comms branch, worsen the channel during V3's approach
V3_DEGRADE_WINDOW=(18.0,55.0); V3_DEGRADE_DELAY=0.18
REQUEST_EARLIEST=5.0               # let the run settle before any join request
# --- interactive traffic: several DIFFERENT vehicle models in neighbouring lanes ---
MERGE_CLEAR=12.0                   # leader defers admission while adjacent-lane traffic is within +/- this (m)
LANE_CHECK_BAND=6.0                # only traffic within this lateral distance of the candidate counts as "adjacent"
TRAFFIC_CLEAR_T=13.0               # the blocker then accelerates and clears the merge zone (s)
TRAFFIC_FAST=19.0                  # blocker post-clear speed (m/s)
# each row: (model preference, lane y, start x, cruise speed m/s, is the merge-zone blocker?)
TRAFFIC_SPECS=[
 ("Sedan",  -4.0, -30.0, 16.5, True),    # car in the lane beside candidate V2 -> admission holds until it clears
 ("CityBus", 6.0,  30.0, 12.0, False),   # slower bus, right lane on the road (background)
 ("UAZBUS", 10.0, -70.0, 17.0, False),   # van overtaking in the far right lane (background)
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
    agent_trace.start("CHRONO-12A-TRAFFIC", outdir)
    Vec=first_attr(chrono,'ChVector3d','ChVectorD'); Quat=first_attr(chrono,'ChQuaterniond','ChQuaternionD')
    Coord=first_attr(chrono,'ChCoordsysd','ChCoordsys')
    print("="*94)
    print("  CHRONO-12A+TRAFFIC  REAR-JOIN with adjacent-lane traffic (merge-gap / lane-clear gate)")
    print("="*94)

    system=chrono.ChSystemNSC()
    if hasattr(system,'SetGravitationalAcceleration'): system.SetGravitationalAcceleration(Vec(0,0,-9.81))
    elif hasattr(system,'Set_G_acc'): system.Set_G_acc(Vec(0,0,-9.81))
    try:
        system.SetSolverType(chrono.ChSolver.Type_BARZILAIBORWEIN)
        system.GetSolver().AsIterative().SetMaxIterations(150); system.SetMaxPenetrationRecoverySpeed(4.0)
    except Exception: pass

    hmmwvs=[veh.HMMWV_Full(system) for _ in range(3)]
    spawn_x=[0.0,-30.0,-62.0]; SPAWN_Z=1.0    # candidates start well behind -> they approach & request to join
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
    _viz=SD.generic_viz(chrono,veh,system,args,watch,"CHRONO-12A  rear join + traffic",ROAD_LEN,32.0,
                        hmmwvs=hmmwvs,traffics=traffics,ground=desert,road=road)

    if watch:
        vis=veh.ChWheeledVehicleVisualSystemIrrlicht()
        vis.SetWindowTitle("CHRONO-12A + traffic  ["+args.view.upper()+" view]")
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

    # ---- join/admission bookkeeping (additive layer; frozen src untouched) ----
    target={2:1,3:2}                          # each candidate follows its predecessor once admitted
    member={2:False,3:False}                  # admitted into the platoon yet?
    jstate={2:"APPROACH",3:"APPROACH"}        # APPROACH->REQUESTED->ASSESSING->HANDSHAKE->MEMBER
    t_req={2:None,3:None}; t_member={2:None,3:None}; t_ph={2:None,3:None}
    admitted_h={2:H_NORMAL,3:H_NORMAL}; admit_rec={}
    leader_id=1; comms_off=set()              # comms_off kept empty (broadcast-loop compatibility)

    seq={1:0,2:0,3:0}; acc_filt=[0.0]*3; last_y=[0.0]*3; last_yaw=[0.0]*3
    held={1:None,2:None}; last_dt={1:None,2:None}; ia_pred={2:0.0,3:0.0}
    states=[read_state(hmmwvs[i],VID[i]) for i in range(3)]
    for i in range(3): acc_filt[i]=states[i].accel if math.isfinite(states[i].accel) else 0.0
    for k,tr in enumerate(traffics): tr['st']=read_state(tr['v'],90+k)
    wait_logged={2:False,3:False}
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

    print(f"[INFO] Leader V1 cruises {SCENARIO_SPEED:.0f} m/s. Candidates V2,V3 approach and request to join;")
    print(f"[INFO] admission is comms-gated + safety + a LANE-CLEAR check. REAL traffic (Sedan/CityBus/UAZBUS) runs")
    print(f"[INFO] in neighbouring lanes; V2 is HELD until the adjacent lane clears, then the handshake completes.\n")

    if watch:                                   # load the M3 KB in the background (no mid-run freeze)
        try: import rag_advisor; rag_advisor.prewarm()
        except Exception: pass
    _ssm=_SSM.monitor(f"Scenario 12A+traffic [{args.strategy}]",t_settle=15.0) if _SSM else None
    while vis.Run():
        t=system.GetChTime()
        if t>=SIM_END_TIME: break

        # ---- V3-approach channel degradation (exercises the DEGRADED-comms admission branch) ----
        net.communication_delay = V3_DEGRADE_DELAY if (V3_DEGRADE_WINDOW[0]<=t<V3_DEGRADE_WINDOW[1]) else COMM_DELAY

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

        # ---- V2V Platoon Join Handshake + multi-criteria admission (additive supervisor) ----
        for vid in (2,3):
            i=VID.index(vid); tgt=target[vid]; ti=VID.index(tgt)
            gap = states[ti].x - states[i].x                  # gap to predecessor (m)
            rel = states[i].vx - states[ti].vx                # relative speed (m/s)
            pm  = held.get(tgt)
            ia  = (t-pm.sim_time) if pm is not None else 0.0  # predecessor info-age (freshness)
            ia_pred[vid]=ia
            if member[vid]:
                continue
            st=jstate[vid]
            if st=="APPROACH":
                pred_ready = (tgt==1) or member.get(tgt,False)
                if t>=REQUEST_EARLIEST and pred_ready and gap<REQUEST_RANGE:
                    jstate[vid]="REQUESTED"; t_req[vid]=t; t_ph[vid]=t
                    events.append((t,f"V{vid} JOIN REQUEST (gap {gap:.1f} m)"))
                    print(f"  t={t:5.1f}  V{vid}: --JOIN REQUEST--> leader   gap={gap:.1f}m rel={rel:+.2f}m/s infoAge={ia*1000:.0f}ms")
            elif st=="REQUESTED":
                jstate[vid]="ASSESSING"; t_ph[vid]=t          # leader received request -> begin assessment
            elif st=="ASSESSING":
                if t-t_ph[vid] >= ASSESS_DUR:
                    size = 1 + sum(1 for v in (2,3) if member[v])
                    dec,q,h,checks = assess(vid,gap,rel,ia,CAND_TOKEN[vid],size)
                    admit_rec[vid]=dict(decision=dec,quality=q,gap=gap,rel=rel,info_age=ia,checks=dict(checks),h=h)
                    tk=lambda b:"OK" if b else "NO"
                    print(f"  t={t:5.1f}  ADMISSION V{vid}: token={tk(checks['token'])} capacity={tk(checks['capacity'])} "
                          f"safe_gap={tk(checks['safe_gap'])} rel_speed={tk(checks['rel_speed'])} comms={q}")
                    if dec=="ACCEPT":
                        admitted_h[vid]=h
                        blk = lane_blocked(states[i].x, states[i].y)
                        if blk is None:
                            jstate[vid]="HANDSHAKE"; t_ph[vid]=t
                            print(f"           -> JOIN RESPONSE: ACCEPT  (time-gap h={h:.2f}s, {q} comms)")
                            try: import rag_advisor; rag_advisor.advise("join", rag_advisor.Q.get("join",""))
                            except Exception: pass
                            events.append((t,f"V{vid} admission ACCEPT ({q} comms, h={h:.2f}s)"))
                        else:
                            jstate[vid]="WAITTRAFFIC"; wait_logged[vid]=True
                            print(f"           -> ACCEPT (h={h:.2f}s, {q}) but ADJACENT LANE OCCUPIED by {blk['kind']} "
                                  f"(dx={blk['st'].x-states[i].x:+.1f} m) -> HOLD")
                            try:                      # M3 advisory also when the merge is held for traffic
                                import rag_advisor
                                rag_advisor.advise("join", rag_advisor.Q.get("join",""),
                                                   why=f"t={t:.1f}s V{vid} ACCEPT, held for {blk['kind']} in adjacent lane")
                            except Exception: pass
                            events.append((t,f"V{vid} admitted; holding for {blk['kind']} in adjacent lane"))
                    else:
                        jstate[vid]="APPROACH"                # defer/reject -> keep approaching, retry later
                        print(f"           -> JOIN RESPONSE: {dec} (retry) -- {q} comms")
                        events.append((t,f"V{vid} admission {dec} ({q} comms) - retry"))
            elif st=="WAITTRAFFIC":
                if lane_blocked(states[i].x, states[i].y) is None:        # adjacent lane cleared
                    jstate[vid]="HANDSHAKE"; t_ph[vid]=t
                    print(f"  t={t:5.1f}  V{vid}: adjacent lane CLEAR -> proceed with handshake")
                    events.append((t,f"V{vid} lane clear -> handshake"))
            elif st=="HANDSHAKE":
                if t-t_ph[vid] >= CONFIRM_DUR:                # confirm + acknowledge complete
                    member[vid]=True; jstate[vid]="MEMBER"; t_member[vid]=t
                    cacc[vid].time_gap=admitted_h[vid]        # engage CACC at the admitted gap (frozen controller)
                    lat=t-t_req[vid]
                    print(f"  t={t:5.1f}  V{vid}: <--ACK-- handshake COMPLETE ({lat*1000:.0f}ms). CACC engaged -> platoon member.")
                    events.append((t,f"V{vid} JOINED platoon (handshake {lat*1000:.0f}ms, h={admitted_h[vid]:.2f}s)"))

        # ---- build driver inputs: leader cruises; candidate catches up, then CACC-follows once admitted ----
        inputs=[None,None,None]
        for i in range(3):
            vid=VID[i]
            if vid==1:
                inputs[i]=cruise_inputs(i)                        # leader
            elif not member[vid]:
                inputs[i]=catchup_inputs(i)                       # free candidate approaching from rear
            else:
                tgt=target[vid]; pmsg=held.get(tgt)
                cmd=cacc[vid].compute(PhysicsState(x=states[i].x,y=states[i].y,heading=states[i].yaw,
                                                   velocity=states[i].vx,acceleration=states[i].accel,
                                                   yaw_rate=states[i].yaw_rate,wheel_slip=0.0,is_lifted=False),
                                      pmsg, pmsg, t=t)
                thr,brk=accel_to_driver(float(cmd.desired_acceleration),acc_filt[i],states[i].vx)
                inputs[i]=make_inputs(thr,brk,lane_keep(last_y[i],last_yaw[i]))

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
            _viz.frame(t,states,inputs,held,traffics)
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
        if _ssm: _ssm.update(t,states,active={v for v in (2,3) if member[v]})
        for k,tr in enumerate(traffics):
            ts=read_state(tr['v'],90+k); tr['st']=ts; tr['yaw']=ts.yaw
            tr['acc']=ACC_EMA*(ts.accel if math.isfinite(ts.accel) else tr['acc'])+(1.0-ACC_EMA)*tr['acc']

        g12=states[0].x-states[1].x; g23=states[1].x-states[2].x
        if frame%LOG_EVERY==0:
            log.append(dict(t=t,v1=states[0].vx,v2=states[1].vx,v3=states[2].vx,
                            x1=states[0].x,x2=states[1].x,x3=states[2].x,gap12=g12,gap23=g23,
                            n_traffic=len(traffics),
                            m2=int(member[2]),m3=int(member[3]),
                            infoage2_ms=ia_pred[2]*1000.0,infoage3_ms=ia_pred[3]*1000.0))
        frame+=1

    # ---- report ----
    print("\n" + "="*94)
    print("  CHRONO-12A+TRAFFIC REAR-JOIN RESULT")
    print("="*94)
    # min gap to predecessor AFTER each candidate becomes a member (merge safety)
    def min_gap_after(gapkey,vid):
        tm=t_member.get(vid)
        if tm is None: return float('nan')
        vals=[r[gapkey] for r in log if r["t"]>=tm]
        return min(vals) if vals else float('nan')
    ming12=min_gap_after("gap12",2)    # V2 gap to V1 after V2 joined
    ming23=min_gap_after("gap23",3)    # V3 gap to V2 after V3 joined
    joined=[v for v in (2,3) if member[v]]
    v2f=log[-1]["v2"] if log else float('nan'); v3f=log[-1]["v3"] if log else float('nan')
    gaps_after=[g for g in (ming12,ming23) if g==g]     # drop NaNs
    collided = any(g<VEHICLE_LENGTH for g in gaps_after)
    both_joined = member[2] and member[3]
    stable = (abs(v2f-SCENARIO_SPEED)<3.5 and abs(v3f-SCENARIO_SPEED)<3.5)
    print("  TIMELINE:")
    for tt,e in events: print(f"    t={tt:5.1f}s  {e}")
    print("  " + "-"*90)
    for vid in (2,3):
        r=admit_rec.get(vid)
        if r and member[vid]:
            lat=(t_member[vid]-t_req[vid])*1000.0
            print(f"  V{vid}: ADMITTED  ({r['quality']} comms, h={r['h']:.2f}s)  handshake latency {lat:.0f} ms")
        elif r:
            print(f"  V{vid}: last decision {r['decision']} ({r['quality']} comms) - not a member")
        else:
            print(f"  V{vid}: never requested / not admitted")
    print(f"  final speeds: V2={v2f:.2f} m/s, V3={v3f:.2f} m/s (target {SCENARIO_SPEED:.0f})")
    print(f"  min gap after merge: V2-V1={ming12:.2f} m   V3-V2={ming23:.2f} m   (veh len {VEHICLE_LENGTH} m)")
    verdict = "PASS" if (both_joined and stable and not collided) else "FAIL"
    print(f"  both candidates joined: {'OK' if both_joined else 'FAIL'}   platoon stable: {'OK' if stable else 'NO'}   "
          f"no collision during merge: {'OK' if not collided else 'COLLISION'}")
    print(f"  CHRONO-12A+TRAFFIC VERDICT: {verdict}")
    if _ssm: _ssm.report(os.path.join(outdir,"ss_monitor_12A_traffic.json"))
    print(f"  traffic: V2 {'was HELD then admitted after' if wait_logged[2] else 'admitted (lane clear when'} "
          f"the adjacent-lane vehicle {'cleared' if wait_logged[2] else 'was already clear)'} the merge zone.")
    print("  NOTE: admission adds a LANE-CLEAR / merge-gap criterion on top of token, capacity, safe gap,")
    print("        relative speed and comms quality; the candidate holds while adjacent traffic is beside it,")
    print("        then completes the V2V handshake. Additive supervisor; frozen CACC/V2V untouched.")
    print("="*94)
    try:
        fn=os.path.join(outdir,"chrono_twelve_a_traffic.csv")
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