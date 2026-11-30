#!/usr/bin/env python3
"""
CHRONO-6: communication-aware ADAPTIVE CACC (+ CHRONO-7 fixed-vs-adaptive compare).

Motivated by CHRONO-5/5C: the platoon responds to INFORMATION AGE (network delay +
zero-order hold), and as info-age rises the spacing regulation degrades. So we add a
supervisory layer that ESTIMATES information age and adapts the CACC time-gap h to
keep spacing well regulated -- while the CACCController itself stays FROZEN (we only
set its live `time_gap` attribute; no src/ edits, no gain changes).

Adaptation law (blend: mean drives, peak overrides), per follower, on the age of the
predecessor packet it actually uses:

    ia_mean = EMA(info_age)                       # sustained channel condition
    ia_peak = max(info_age over last WIN s)       # worst recent hold
    h_target = clamp(H0 + KGAIN*(ia_mean - S0), H0, HMAX)
    if ia_peak > PEAK_THRESH:  h_target = HMAX     # safety override -> widest gap
    h = rate_limit(h_target, HDOT_MAX)             # no gap jumps -> no a_des spikes
    cacc[vid].time_gap = h                          # live, on the FROZEN controller

This script runs the SAME scenario (same disturbance, degraded link, seed) in BOTH
modes -- 'fixed' (h=H0 always) and 'adaptive' -- and prints a side-by-side comparison,
writes per-mode time-series CSV (including h(t) and info-age(t)), and a comparison plot.
That is CHRONO-6 (adaptive works) and CHRONO-7 (does it help?) in one run.

Headless by default; add --watch for the 3D window (slower). Chrono supplies STATE only.
Run from project root in chrono_env:
    python chrono_six_adaptive.py                 # default degraded link, both modes
    python chrono_six_adaptive.py --delay 200 --rate 500 --loss 5
    python chrono_six_adaptive.py --rate 10       # low-rate degraded link
"""
import sys, os, math, csv, argparse, traceback, random
from collections import deque
from dataclasses import dataclass

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.getcwd())

try:
    import pychrono as chrono
    import pychrono.vehicle as veh
except Exception:
    print("[FAIL] pychrono import"); print(traceback.format_exc()); sys.exit(1)
try:
    from src.v2v_network import V2VNetwork, V2VMessage
    from src.cacc_controller import CACCController, PhysicsState, ControlCommand
except Exception:
    print("[FAIL] Phase-1 src import (run from project root, in chrono_env)")
    print(traceback.format_exc()); sys.exit(1)


# ===================== shared parameters (as validated) =====================
SIM_END_TIME=64.0; LOG_EVERY_STEPS=10; STEP=2e-3; RENDER_EVERY=15   # windowed draw throttle
TIME_GAP=0.5; STANDSTILL_DIST=4.0; VEHICLE_LENGTH=4.6; CRUISE_SPEED=20.0
DIST_START=34.0; DIST_DUR=6.0; DIST_DEPTH=5.0; DIST_END=DIST_START+DIST_DUR; KP_V=1.0
A_ACCEL_REF=2.5; A_BRAKE_REF=5.0; KP_TRIM=0.15; ACC_EMA=0.20; FF_CRUISE=0.50
DES_GAP=STANDSTILL_DIST+TIME_GAP*CRUISE_SPEED+VEHICLE_LENGTH

# ---- adaptive supervisor parameters ----
H0=0.5; HMAX=1.2; S0=0.10           # nominal / max time-gap; info-age threshold (s)
KGAIN=7.0                            # h rise per s of info-age above S0
PEAK_THRESH=0.25                     # info-age peak (s) -> safety override to HMAX
HDOT_MAX=0.20                        # max |dh/dt| (s per s) -> smooth, no gap jumps
IA_EMA_TAU=1.0                       # EMA time-constant for mean info-age (s)
PEAK_WIN=int(1.0/STEP)               # 1.0 s window for peak info-age

# ---- default degraded link (override via CLI) ----
# Worst CLEANLY-CHARACTERIZED case from CHRONO-5C: info-age ~150 ms (max ~204),
# RMS gap error 3.49 m, 97% of settle-time bad -> the adaptive layer has something
# meaningful to fix, and it's a condition we already measured, not a tuned one.
DEF_DELAY=0.10; DEF_LOSS=0.05; DEF_RATE=10.0

# ---- CHRONO-7 condition matrix (fixed vs adaptive must hold across conditions,
#      not one tuned point) -- reuses the CHRONO-5 operating points ----
CHRONO7_CASES = [
    ("baseline",   0.10, 0.05, 500.0),
    ("moderate",   0.10, 0.05,  50.0),
    ("degraded",   0.10, 0.05,  20.0),
    ("severe",     0.10, 0.05,  10.0),
    ("high-delay", 0.20, 0.05,  10.0),
]


@dataclass
class VehicleState:
    vehicle_id:int; role:str; t:float
    x:float; y:float; z:float; vx:float; vy:float; vz:float
    speed:float; acceleration:float; roll:float; pitch:float; yaw:float
    yaw_rate:float; wheel_speed:float; throttle:float; braking:float; steering:float

def first_attr(mod,*names):
    for n in names:
        if hasattr(mod,n): return getattr(mod,n)
    return None

def read_state(vehicle,vid,role,t,inputs):
    v=vehicle.GetVehicle()
    body=v.GetChassisBody() if hasattr(v,'GetChassisBody') else vehicle.GetChassisBody()
    pos=body.GetPos(); rot=body.GetRot()
    if hasattr(rot,'GetCardanAnglesXYZ'):
        a=rot.GetCardanAnglesXYZ(); roll,pitch,yaw=a.x,a.y,a.z
    else: roll=pitch=yaw=float('nan')
    vel=body.GetPosDt() if hasattr(body,'GetPosDt') else body.GetPos_dt()
    if hasattr(body,'GetPosDt2'): acc=body.GetPosDt2()
    elif hasattr(body,'GetPos_dtdt'): acc=body.GetPos_dtdt()
    else: acc=chrono.ChVector3d(0,0,0)
    if hasattr(rot,'RotateBack'): velb=rot.RotateBack(vel); accb=rot.RotateBack(acc)
    else: velb=vel; accb=acc
    spd=math.sqrt(vel.x**2+vel.y**2+vel.z**2)
    yr=float('nan')
    if hasattr(body,'GetAngVelLocal'):
        try: yr=body.GetAngVelLocal().z
        except Exception: pass
    ws=float('nan')
    try:
        LEFT=getattr(veh,'LEFT',0)
        if hasattr(v,'GetSpindleOmega'): ws=float(v.GetSpindleOmega(0,LEFT))
    except Exception: pass
    thr=float(inputs.m_throttle) if hasattr(inputs,'m_throttle') else 0.0
    brk=float(inputs.m_braking) if hasattr(inputs,'m_braking') else 0.0
    ste=float(inputs.m_steering) if hasattr(inputs,'m_steering') else 0.0
    return VehicleState(vid,role,t,pos.x,pos.y,pos.z,velb.x,velb.y,velb.z,
                        spd,accb.x,roll,pitch,yaw,yr,ws,thr,brk,ste)

def state_to_physics(s):
    return PhysicsState(x=s.x,y=s.y,heading=s.yaw,velocity=s.vx,acceleration=s.acceleration,
                        yaw_rate=(0.0 if math.isnan(s.yaw_rate) else s.yaw_rate),
                        wheel_slip=0.0,is_lifted=False)

def hold_throttle(v): return max(0.0,min(1.0,FF_CRUISE*(v/CRUISE_SPEED)**2))

def accel_to_driver(a_des,a_meas,v):
    trim=KP_TRIM*(a_des-a_meas)
    if a_des>=0.0: return max(0.0,min(1.0,hold_throttle(v)+a_des/A_ACCEL_REF+trim)),0.0
    return 0.0,max(0.0,min(1.0,(-a_des)/A_BRAKE_REF-trim))

A_COAST=0.30   # m/s^2: small decelerations are made by easing the throttle, not by cutting it
# ---- onboard range-sensor fallback (modes ending '+acc') ----
FB_ON=0.50     # s: predecessor message age above this -> V2V considered dark -> ACC on the range sensor
FB_OFF=0.25    # s: age must drop below this ...
FB_HOLD=0.50   # s: ... for this long before handing back to CACC
ACC_H0=0.90    # s: ACC headway (range_sensor.ACCController default); never tighter than the CACC gap in force
FB_BLEND=0.50  # s: hand-back ACC -> CACC is blended over this time (switch INTO ACC is immediate)
# ---- robustness-test options (defaults = nominal sensor, as in 9A/11) ----
SENSOR_KW={}            # RangeSensor overrides: noise_std, dropout_prob, max_range, update_rate
SENSOR_BURST_RATE=0.0   # sensor blind bursts per second (0 = off)
SENSOR_BURST_DUR=0.5    # s per blind burst
CONTROLLERS=("cacc","dmpc","consensus","ftc","marl")   # follower control law under the layers

_MISSING=object()
def _apply_overrides(ov):
    """Temporarily override module parameters for one run, e.g. {'LE.V_CAP_FRAC.CRITICAL':0.65,
    'C6.FB_ON':0.3, 'AF.ALPHA':0.5, 'C6.SENSOR_KW.noise_std':0.15}. Returns an undo list."""
    if not ov: return []
    mods={"LE":LE,"AF":AF,"C6":sys.modules[__name__]}
    undo=[]
    for key,val in ov.items():
        parts=key.split("."); mod=mods[parts[0]]
        if len(parts)==2:
            if not hasattr(mod,parts[1]): raise KeyError(f"unknown override {key}")
            undo.append(("attr",mod,parts[1],getattr(mod,parts[1]))); setattr(mod,parts[1],val)
        elif len(parts)==3:
            d=getattr(mod,parts[1]); undo.append(("item",d,parts[2],d.get(parts[2],_MISSING))); d[parts[2]]=val
        else: raise KeyError(f"bad override key {key}")
    return undo

def _undo_overrides(undo):
    for kind,obj,k,old in reversed(undo):
        if kind=="attr": setattr(obj,k,old)
        elif old is _MISSING: obj.pop(k,None)
        else: obj[k]=old
def accel_to_driver_smooth(a_des,a_meas,v):
    """Optional continuous actuation map (used only when smooth_act=True, for BOTH modes in a study).
    accel_to_driver jumps from hold-throttle (~0.4) to throttle 0 when a_des crosses zero, so a vehicle
    that holds a reachable speed flips the engine on/off. Here throttle eases off linearly over
    0 > a_des > -A_COAST; below that the ORIGINAL brake mapping is used, so braking authority is unchanged."""
    if a_des>=0.0 or a_des<=-A_COAST:
        return accel_to_driver(a_des,a_meas,v)
    trim=KP_TRIM*(a_des-a_meas)
    return max(0.0,min(1.0,hold_throttle(v)*(1.0+a_des/A_COAST)+trim)),0.0

def leader_target_speed(t):
    if t<1.0: return 0.0
    if t<19.0: return CRUISE_SPEED*(t-1.0)/18.0
    if t<DIST_START: return CRUISE_SPEED
    if t<DIST_END:
        ph=(t-DIST_START)/DIST_DUR
        return CRUISE_SPEED-0.5*DIST_DEPTH*(1.0-math.cos(2.0*math.pi*ph))
    return CRUISE_SPEED


# experiment modes -> (adapt time-gap?, delay-compensate messages?)
# fixed+dc = prediction-only baseline (fixed headway, prediction ON) -- isolates AoI headway adaptation
MODES = {"fixed":(False,False), "adaptive":(True,False), "adaptive+dc":(True,True),
         "fixed+dc":(False,True),
         "adaptive+dc+env":(True,True),   # + link-aware speed/accel envelope (link_envelope.py)
         "adaptive+dc+acc":(True,True),   # + onboard range-sensor fallback (CACC -> ACC on LiDAR when V2V is dark)
         "adaptive+dc+env+acc":(True,True)}   # both
import link_envelope as LE
import range_sensor as rs             # existing virtual LiDAR (used in 9A/11); additive use here
import acc_fallback as AF            # alpha-beta range tracker + same ACC law (range_sensor.py untouched)
import jitter_channel as JC          # per-packet jitter channel, used ONLY when jitter > 0 (frozen model otherwise)

def compensate(m, t):
    """DELAY COMPENSATION (CHRONO-6B): extrapolate a stale packet forward to 'now'.
    The predecessor's reported x is (info-age) seconds old; predict its current
    position from its reported velocity (+ 0.5 a dt^2). This cancels the v*infoAge
    spacing offset. It corrects the INPUT to the frozen CACC -- not the controller."""
    if m is None: return None
    ia = t - m.sim_time
    x_corr = m.x + m.velocity*ia + 0.5*m.acceleration*ia*ia
    v_corr = m.velocity + m.acceleration*ia
    return V2VMessage(sender_id=m.sender_id, sequence_number=m.sequence_number,
                      sim_time=m.sim_time, x=x_corr, velocity=v_corr, acceleration=m.acceleration)


class _DummyVis:
    def Run(self): return True
    def Synchronize(self,*a,**k): pass
    def BeginScene(self,*a,**k): pass
    def Render(self,*a,**k): pass
    def EndScene(self,*a,**k): pass
    def Advance(self,*a,**k): pass


# ===================== one scenario run (fixed or adaptive) =====================
def run_scenario(mode, delay, loss, rate, seed, outdir, watch=False, write_csv=True, blackout=None,
                 brake_offset=None, smooth_act=False, controller="cacc", jitter=0.0, overrides=None,
                 brake_depth=8.0):
    """controller: follower law under the adaptive-h / envelope / fallback layers (cacc = frozen CACC).
    jitter: per-packet delay spread in s (0 = frozen V2VNetwork). overrides: see _apply_overrides."""
    if controller not in CONTROLLERS: raise ValueError(f"controller must be one of {CONTROLLERS}")
    undo=_apply_overrides(overrides)
    try:
        return _run_scenario_impl(mode, delay, loss, rate, seed, outdir, watch, write_csv, blackout,
                                  brake_offset, smooth_act, controller, jitter, brake_depth)
    finally:
        _undo_overrides(undo)


def _run_scenario_impl(mode, delay, loss, rate, seed, outdir, watch, write_csv, blackout,
                       brake_offset, smooth_act, controller, jitter, brake_depth=8.0):
    adapt, comp = MODES[mode]     # adapt time-gap? / delay-compensate messages?
    _parts = mode.split("+")
    env = "env" in _parts         # link-aware speed & acceleration envelope ON?
    fb  = "acc" in _parts         # onboard range-sensor ACC fallback ON?
    a2d = accel_to_driver_smooth if smooth_act else accel_to_driver   # same map for every vehicle
    # blackout=(start_s, dur_s): NO vehicle transmits in that window (true full blackout)
    broadcast_every=max(1,int(round((1.0/rate)/STEP)))

    # ---- per-seed stochastic scenario (real Monte-Carlo coverage) ----------------------
    # The frozen channel varies by seed but its effect on integrated metrics is tiny, so
    # seeds alone give ~0 variance. We additionally randomise the OPERATING SCENARIO per
    # seed -- leader disturbance schedule + initial spacing -- so each seed is a genuinely
    # different realisation. Conditions (delay/loss/rate) and the 3 controller modes are
    # UNCHANGED; for a given seed ALL modes see the SAME scenario, so paired stats are valid.
    rng = random.Random(20250915 + 1000*seed)
    _dists = [(rng.uniform(24.0, 54.0), rng.uniform(4.0, 9.0), rng.uniform(3.0, 7.0))
              for _ in range(rng.randint(2, 4))]           # 2-4 cosine speed dips (start,dur,depth)
    _spawn_jit = [0.0, rng.uniform(-1.5, 1.5), rng.uniform(-1.5, 1.5)]   # initial spacing offsets (m)
    if blackout is not None and brake_offset is not None:   # stress: leader hard brake (dip, 4 s)
        _dists.append((blackout[0]+brake_offset, 4.0, brake_depth)) # dip depth = brake_depth m/s
    def leader_prof(t):
        if t < 19.0: return CRUISE_SPEED*(t-1.0)/18.0      # identical ramp-up for every seed
        v = CRUISE_SPEED
        for (ds, du, dp) in _dists:
            if ds <= t < ds+du:
                ph = (t-ds)/du
                v -= 0.5*dp*(1.0-math.cos(2.0*math.pi*ph))
        return max(0.0, v)

    Vec=first_attr(chrono,'ChVector3d','ChVectorD'); Quat=first_attr(chrono,'ChQuaterniond','ChQuaternionD')
    Coord=first_attr(chrono,'ChCoordsysd','ChCoordsys')
    system=chrono.ChSystemNSC()
    if hasattr(system,'SetGravitationalAcceleration'): system.SetGravitationalAcceleration(Vec(0,0,-9.81))
    elif hasattr(system,'Set_G_acc'): system.Set_G_acc(Vec(0,0,-9.81))
    try:
        system.SetSolverType(chrono.ChSolver.Type_BARZILAIBORWEIN)
        system.GetSolver().AsIterative().SetMaxIterations(150); system.SetMaxPenetrationRecoverySpeed(4.0)
    except Exception: pass

    hmmwvs=[veh.HMMWV_Full(system) for _ in range(3)]
    G=STANDSTILL_DIST+VEHICLE_LENGTH; spawn_x=[0.0,-G+_spawn_jit[1],-2.0*G+_spawn_jit[2]]; SPAWN_Z=1.0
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
    ROAD_LEN=max(800.0,CRUISE_SPEED*SIM_END_TIME*1.4)
    mat=chrono.ChContactMaterialNSC(); mat.SetFriction(0.9); mat.SetRestitution(0.01)
    terrain.AddPatch(mat,Coord(Vec(ROAD_LEN/2-100.0,0.0,0.0),Quat(1,0,0,0)),ROAD_LEN,16.0)
    terrain.Initialize()

    if watch:
        vis=veh.ChWheeledVehicleVisualSystemIrrlicht()
        vis.SetWindowTitle(f"CHRONO-6 {mode.upper()}"); vis.SetWindowSize(1300,850)
        vis.SetChaseCamera(Vec(0,0,1.75),12.0,0.7); vis.Initialize()
        if hasattr(vis,'AddSkyBox'): vis.AddSkyBox()
        if hasattr(vis,'AddTypicalLights'): vis.AddTypicalLights()
        vis.AttachVehicle(hmmwvs[0].GetVehicle())
        if hasattr(vis,'BindAll'): vis.BindAll()
    else:
        vis=_DummyVis()

    # ---- frozen Phase-1 layer ----
    if jitter>0.0:   # per-packet jitter (objective 1); frozen fixed-delay model otherwise
        net=JC.JitterV2VNetwork(communication_delay=delay,packet_loss_prob=loss,jitter=jitter,seed=seed)
    else:
        net=V2VNetwork(communication_delay=delay,packet_loss_prob=loss,seed=seed)
    cacc={2:CACCController(time_gap=TIME_GAP,standstill_distance=STANDSTILL_DIST,vehicle_length=VEHICLE_LENGTH),
          3:CACCController(time_gap=TIME_GAP,standstill_distance=STANDSTILL_DIST,vehicle_length=VEHICLE_LENGTH)}
    TOPOLOGY={2:(1,1),3:(2,1)}; VID=[1,2,3]; IDX={1:0,2:1,3:2}
    strat=None
    if controller!="cacc":   # other control laws (they delay-compensate internally -> get RAW messages)
        import strategy_adapter as sa
        strat={v:sa.make(controller,STANDSTILL_DIST,VEHICLE_LENGTH,TIME_GAP,STEP,outdir) for v in (2,3)}

    DI=first_attr(veh,'DriverInputs')
    def make_inputs(thr,brk=0.0,steer=0.0):
        di=DI(); di.m_throttle=float(thr); di.m_braking=float(brk); di.m_steering=float(steer)
        if hasattr(di,'m_clutch'): di.m_clutch=0.0
        return di
    KY,KYAW=0.35,1.2
    def lane_keep(y,yaw): return max(-1.0,min(1.0,-KY*y-KYAW*yaw))

    last_y=[0.0]*3; last_yaw=[0.0]*3; seq={1:0,2:0,3:0}; acc_filt=[0.0]*3; a_des_log={2:0.0,3:0.0}
    states=[read_state(hmmwvs[i],VID[i],"leader" if i==0 else "follower",0.0,make_inputs(0,0,0)) for i in range(3)]
    for i in range(3): acc_filt[i]=states[i].acceleration if math.isfinite(states[i].acceleration) else 0.0

    held={1:None,2:None}; last_dt={1:None,2:None}; last_fresh_t={1:0.0,2:0.0}
    # per-follower adaptive-supervisor state (keyed on predecessor sender)
    ia_mean={2:0.0,3:0.0}; ia_win={2:deque(maxlen=PEAK_WIN),3:deque(maxlen=PEAK_WIN)}
    h_cur={2:H0,3:H0}
    info_age_sum=0.0; info_age_n=0; info_age_max=0.0
    collision=False; LOG=[]; frame=0
    # ---- link-aware envelope state (only used when env) ----
    est={v:LE.LinkReliabilityEstimator(STEP) for v in (1,2,3)}      # each vehicle grades its own link
    cap={v:LE.SpeedCap(CRUISE_SPEED,STEP) for v in (1,2,3)}
    envl={v:LE.LinkAwareEnvelope(STEP) for v in (2,3)}
    KFF0={v:cacc[v].k_ff for v in (2,3)}
    band={1:LE.NORMAL,2:LE.NORMAL,3:LE.NORMAL}; vcap={1:CRUISE_SPEED,2:CRUISE_SPEED,3:CRUISE_SPEED}
    band_time={LE.NORMAL:0.0,LE.WARNING:0.0,LE.CRITICAL:0.0}; limited_steps=0; ctrl_steps=0
    a_in_log={2:0.0,3:0.0}; lim_log={2:0,3:0}; LIMCODE={'none':0,'speed':1,'accel':2,'jerk':3}
    # ---- range-sensor fallback state. The sensor is READ EVERY STEP IN EVERY MODE so its noise /
    #      dropout random stream is identical across modes for a given seed (paired comparison). ----
    rsens={v:rs.RangeSensor(veh_len=VEHICLE_LENGTH,sim_step=STEP,seed=1000*seed+v,**SENSOR_KW) for v in (2,3)}
    if SENSOR_BURST_RATE>0.0:
        rsens={v:AF.BurstOutage(rsens[v],SENSOR_BURST_RATE,SENSOR_BURST_DUR,STEP,seed=1000*seed+v) for v in (2,3)}
    trk={v:AF.RangeTracker(STEP) for v in (2,3)}           # runs every step in every mode (converged at switch)
    sacc={v:AF.SensorACC(STANDSTILL_DIST) for v in (2,3)}
    fb_on={2:False,3:False}; fb_ok_since={2:None,3:None}; fb_log={2:0,3:0}; fb_blend_from={2:None,3:None}
    fb_steps=0; fb_total=0; fb_switches=0

    while vis.Run():
        t=system.GetChTime()
        if t>=SIM_END_TIME: break
        in_blackout = blackout is not None and blackout[0] <= t < blackout[0]+blackout[1]
        if frame%broadcast_every==0 and not in_blackout:
            for i in range(3):
                s=states[i]
                net.broadcast(V2VMessage(sender_id=VID[i],sequence_number=seq[VID[i]],sim_time=t,
                                         x=s.x,velocity=s.vx,acceleration=acc_filt[i]),t)
                seq[VID[i]]+=1
        v_tgt=leader_prof(t)
        if env:                                   # leader respects its own link-quality speed cap
            v_tgt=min(v_tgt,vcap[1])
        a0=max(-4.0,min(3.0,KP_V*(v_tgt-states[0].vx)))
        thr0,brk0=a2d(a0,acc_filt[0],states[0].vx)
        inputs_list=[make_inputs(thr0,brk0,lane_keep(last_y[0],last_yaw[0])),None,None]

        # zero-order-hold receive + info-age per sender
        ia_now={1:0.0,2:0.0}
        for sid in (1,2):
            m=net.receive(sid,t)
            if m is not None and (last_dt[sid] is None or m.sim_time!=last_dt[sid]):
                last_dt[sid]=m.sim_time; held[sid]=m; last_fresh_t[sid]=t
            if held[sid] is not None:
                ia=t-held[sid].sim_time; ia_now[sid]=ia
                if t>1.0:
                    info_age_sum+=ia; info_age_n+=1
                    if ia>info_age_max: info_age_max=ia

        # ---- LINK-AWARE ENVELOPE: grade link, update speed caps, feed-forward trust ----
        if env:
            # leader grades the age of what it hears from F1; followers grade their predecessor
            for v,age in ((1,ia_now[2]),(2,ia_now[1]),(3,ia_now[2])):
                band[v]=est[v].update(age,t); vcap[v]=cap[v].update(band[v],freeze=(v==1 and age>LE.T_BLACKOUT))
            if t>20.0: band_time[LE.worst([band[2],band[3]])]+=STEP

        # ---- ADAPTIVE supervisor: set live time_gap on the FROZEN CACC ----
        h_log={2:H0,3:H0}
        for vid in (2,3):
            pred_id=TOPOLOGY[vid][0]
            ia=ia_now[pred_id]
            # EMA mean + windowed peak of predecessor info-age
            a=STEP/IA_EMA_TAU; ia_mean[vid]=(1-a)*ia_mean[vid]+a*ia
            ia_win[vid].append(ia); ia_peak=max(ia_win[vid]) if ia_win[vid] else ia
            if adapt:
                h_t=max(H0,min(HMAX,H0+KGAIN*(ia_mean[vid]-S0)))
                if ia_peak>PEAK_THRESH: h_t=HMAX          # safety override (target only)
                dh=max(-HDOT_MAX*STEP,min(HDOT_MAX*STEP,h_t-h_cur[vid]))
                h_cur[vid]+=dh
            else:
                h_cur[vid]=H0
            cacc[vid].time_gap=h_cur[vid]                 # live, frozen controller
            h_log[vid]=h_cur[vid]

        for vid in (2,3):
            i=IDX[vid]; pred_id,lead_id=TOPOLOGY[vid]
            pmsg=held.get(pred_id); lmsg=held.get(lead_id)
            if comp and strat is None:                # CHRONO-6B: delay-compensate inputs (frozen CACC path)
                pmsg=compensate(pmsg,t); lmsg=compensate(lmsg,t)
            if env and lmsg is not None:              # envelope: fade stale positive leader feed-forward
                # uses the 1-s PEAK link age (steady between packets, rises at once in a blackout),
                # not the per-packet sawtooth, so the feed-forward weight does not wobble
                lmsg=V2VMessage(sender_id=lmsg.sender_id,sequence_number=lmsg.sequence_number,
                                sim_time=lmsg.sim_time,x=lmsg.x,velocity=lmsg.velocity,
                                acceleration=LE.ff_accel(lmsg.acceleration,LE.ff_age(est[vid])))
            if strat is None:
                cmd=cacc[vid].compute(state_to_physics(states[i]),pmsg,lmsg)
                a_des=float(cmd.desired_acceleration)
            else:
                a_des=float(strat[vid].accel(states[i].x,states[i].vx,acc_filt[i],pmsg,lmsg,t,h_cur[vid]))
            rd=rsens[vid].measure(states[i].x, states[IDX[pred_id]].x, t)   # always read (paired RNG)
            trk_state=trk[vid].update(rd, t)
            if fb:                                    # CACC -> ACC on the range sensor while V2V is dark
                age_p=ia_now[pred_id]
                if not fb_on[vid]:
                    if age_p>FB_ON:
                        fb_on[vid]=True; fb_ok_since[vid]=None; fb_switches+=1; fb_blend_from[vid]=None
                elif age_p<FB_OFF:
                    if fb_ok_since[vid] is None: fb_ok_since[vid]=t
                    elif t-fb_ok_since[vid]>=FB_HOLD: fb_on[vid]=False; fb_blend_from[vid]=t
                else:
                    fb_ok_since[vid]=None
                a_acc=sacc[vid].command(states[i].vx, trk_state, max(ACC_H0,h_cur[vid]))
                if fb_on[vid]:
                    a_des=a_acc
                elif fb_blend_from[vid] is not None and t-fb_blend_from[vid]<FB_BLEND:
                    w=(t-fb_blend_from[vid])/FB_BLEND        # bumpless hand-back; never less braking than CACC asks
                    a_des=min(w*a_des+(1.0-w)*a_acc, a_des)
                fb_log[vid]=1 if fb_on[vid] else 0
                if t>20.0:
                    fb_total+=1
                    if fb_on[vid]: fb_steps+=1
            a_in_log[vid]=a_des
            if env:                               # envelope sits between controller and actuation
                a_des=envl[vid].apply(a_des,states[i].vx,band[vid],vcap[vid])
                lim_log[vid]=LIMCODE[envl[vid].last['limited_by']]
                if t>20.0:
                    ctrl_steps+=1
                    if envl[vid].last["limited_by"]!="none": limited_steps+=1
            a_des_log[vid]=a_des
            thr,brk=a2d(a_des,acc_filt[i],states[i].vx)
            inputs_list[i]=make_inputs(thr,brk,lane_keep(last_y[i],last_yaw[i]))

        terrain.Synchronize(t)
        for i,hv in enumerate(hmmwvs): hv.Synchronize(t,inputs_list[i],terrain)
        if watch and frame%RENDER_EVERY==0:   # throttle redraw so the window is watchable
            vis.Synchronize(t,inputs_list[0]); vis.BeginScene(); vis.Render(); vis.EndScene()
        for hv in hmmwvs: hv.Advance(STEP)
        terrain.Advance(STEP)
        if watch: vis.Advance(STEP)
        system.DoStepDynamics(STEP)

        for i,hv in enumerate(hmmwvs):
            s=read_state(hv,VID[i],"leader" if i==0 else "follower",t,inputs_list[i])
            states[i]=s; last_y[i]=s.y; last_yaw[i]=s.yaw
            ar=s.acceleration if math.isfinite(s.acceleration) else acc_filt[i]
            acc_filt[i]=ACC_EMA*ar+(1.0-ACC_EMA)*acc_filt[i]

        g12=states[0].x-states[1].x; g23=states[1].x-states[2].x
        if g12<VEHICLE_LENGTH or g23<VEHICLE_LENGTH: collision=True
        # gap error vs the ACTIVE target h(t) -- the controller's own regulation goal
        des2=STANDSTILL_DIST+h_log[2]*states[1].vx+VEHICLE_LENGTH
        des3=STANDSTILL_DIST+h_log[3]*states[2].vx+VEHICLE_LENGTH
        # deviation vs the fixed 0.5 s NOMINAL target -- shows compactness cost of widening h
        des2fx=STANDSTILL_DIST+TIME_GAP*states[1].vx+VEHICLE_LENGTH
        des3fx=STANDSTILL_DIST+TIME_GAP*states[2].vx+VEHICLE_LENGTH
        if frame%LOG_EVERY_STEPS==0:
            LOG.append(dict(t=t,v_tgt=v_tgt,v1=states[0].vx,v2=states[1].vx,v3=states[2].vx,
                            gap12=g12,gap23=g23,gaperr2=g12-des2,gaperr3=g23-des3,
                            gaperr2fx=g12-des2fx,gaperr3fx=g23-des3fx,
                            ades2=a_des_log[2],ades3=a_des_log[3],
                            h2=h_log[2],h3=h_log[3],
                            band2=LE._RANK[band[2]],band3=LE._RANK[band[3]],
                            vcap1=vcap[1],vcap3=vcap[3],
                            kff3=cacc[3].k_ff,ain3=a_in_log[3],lim3=lim_log[3],fb3=fb_log[3],
                            infoage1_ms=ia_now[1]*1000.0,infoage2_ms=ia_now[2]*1000.0))
        frame+=1

    # ---- metrics ----
    def col(n): return [r[n] for r in LOG]
    T=col("t"); V={1:col("v1"),2:col("v2"),3:col("v3")}; GE={2:col("gaperr2"),3:col("gaperr3")}
    base_idx=[k for k,tt in enumerate(T) if DIST_START-4.0<=tt<=DIST_START-0.5]
    mean=lambda xs: sum(xs)/len(xs) if xs else 0.0
    base_v={vid:mean([V[vid][k] for k in base_idx]) for vid in (1,2,3)}
    base_ge={vid:mean([GE[vid][k] for k in base_idx]) for vid in (2,3)}
    dist_idx=[k for k,tt in enumerate(T) if tt>=DIST_START]
    settle_idx=[k for k,tt in enumerate(T) if tt>=20.0]
    peak_dv={vid:max((abs(V[vid][k]-base_v[vid]) for k in dist_idx),default=0.0) for vid in (1,2,3)}
    Av21=peak_dv[2]/peak_dv[1] if peak_dv[1]>1e-6 else float('nan')
    Av32=peak_dv[3]/peak_dv[2] if peak_dv[2]>1e-6 else float('nan')
    def sp(vid):
        xs=[abs(GE[vid][k]) for k in settle_idx]
        return (mean(xs),math.sqrt(mean([x*x for x in xs])) if xs else 0.0,max(xs) if xs else 0.0)
    mae3,rms3,pk3=sp(3); mae2,rms2,pk2=sp(2)
    frac_bad3=(sum(1 for k in settle_idx if abs(GE[3][k])>2.0)/len(settle_idx)) if settle_idx else 0.0
    # deviation vs the fixed 0.5 s NOMINAL target (compactness cost of adaptation)
    GEfx={2:col("gaperr2fx"),3:col("gaperr3fx")}
    def spfx(vid):
        xs=[abs(GEfx[vid][k]) for k in settle_idx]
        return (mean(xs),math.sqrt(mean([x*x for x in xs])) if xs else 0.0,max(xs) if xs else 0.0)
    mae3fx,rms3fx,pk3fx=spfx(3)
    min_gap23=min((LOG[k]["gap23"] for k in dist_idx),default=float('nan'))
    max_gap23=max((LOG[k]["gap23"] for k in dist_idx),default=float('nan'))
    EPS_V=0.25; EPS_G=0.5; SUS=1.0; end_t=T[-1] if T else 0.0
    def rec(vid):
        for k in dist_idx:
            if T[k]<DIST_END: continue
            if T[k]+SUS>end_t: return None
            ok=True; j=k
            while j<len(T) and T[j]<=T[k]+SUS:
                if abs(V[vid][j]-base_v[vid])>EPS_V or (vid in (2,3) and abs(GE[vid][j]-base_ge[vid])>EPS_G):
                    ok=False; break
                j+=1
            if ok: return max(0.0,T[k]-DIST_END)
        return None
    def rms_ades(vid):
        xs=[LOG[k]["ades%d"%vid] for k in dist_idx]; return math.sqrt(mean([a*a for a in xs])) if xs else 0.0
    h3_mean=mean([LOG[k]["h3"] for k in settle_idx]); h3_max=max((LOG[k]["h3"] for k in dist_idx),default=H0)
    info_age_ms=1000.0*info_age_sum/info_age_n if info_age_n else 0.0
    # ---- extra safety / comfort / cost metrics (used by the envelope study) ----
    def ttc_min(vid):
        best=float('inf'); gk="gap12" if vid==2 else "gap23"; pv="v1" if vid==2 else "v2"; ev="v%d"%vid
        for k in dist_idx:
            closing=LOG[k][ev]-LOG[k][pv]
            if closing>0.05: best=min(best,(LOG[k][gk]-VEHICLE_LENGTH)/closing)
        return best
    def rms_jerk(vid):
        js=[(LOG[k]["ades%d"%vid]-LOG[k-1]["ades%d"%vid])/(T[k]-T[k-1]) for k in dist_idx if k>0 and T[k]>T[k-1]]
        return math.sqrt(mean([j*j for j in js])) if js else 0.0
    mean_v1=mean([LOG[k]["v1"] for k in settle_idx])
    min_gap12=min((LOG[k]["gap12"] for k in dist_idx),default=float('nan'))
    tot_bt=sum(band_time.values()) or 1.0

    pfx=f"chrono6_{mode.replace('+','_')}_{int(delay*1000)}ms_{int(round(rate))}hz_{int(loss*100)}pct"
    if blackout: pfx+=f"_bo{blackout[0]:.0f}s{blackout[1]:.0f}s"
    if controller!="cacc": pfx+=f"_{controller}"
    if jitter>0.0: pfx+=f"_jit{int(jitter*1000)}ms"
    fn=os.path.join(outdir,pfx+".csv")
    if write_csv:
        try:
            with open(fn,"w",newline="") as f:
                w=csv.DictWriter(f,fieldnames=list(LOG[0].keys())); w.writeheader(); w.writerows(LOG)
        except Exception as e:
            print(f"   [WARN] CSV not written: {e}")

    return dict(mode=mode,delay_ms=delay*1000,rate_hz=rate,loss_pct=loss*100,
                amp_v32=Av32,rms_ge3=rms3,peak_ge3=pk3,mean_ge3=mae3,frac_bad3=frac_bad3,
                rms_ge3_fx=rms3fx,peak_ge3_fx=pk3fx,mean_ge3_fx=mae3fx,
                min_gap23=min_gap23,max_gap23=max_gap23,rec_v3=rec(3),rms_ades3=rms_ades(3),
                info_age_ms=info_age_ms,info_age_max_ms=1000.0*info_age_max,
                h3_mean=h3_mean,h3_max=h3_max,collision=collision,csv=os.path.basename(fn),
                min_gap12=min_gap12,min_ttc=min(ttc_min(2),ttc_min(3)),rms_jerk3=rms_jerk(3),mean_v1=mean_v1,
                frac_warn=band_time[LE.WARNING]/tot_bt,frac_crit=band_time[LE.CRITICAL]/tot_bt,
                frac_limited=(limited_steps/ctrl_steps if ctrl_steps else 0.0),
                frac_fb=(fb_steps/fb_total if fb_total else 0.0),fb_switches=fb_switches,
                blackout=blackout,controller=controller,jitter_ms=jitter*1000.0,
                pkt_out_of_order=getattr(net,'packets_out_of_order',0))


def fmt(x,nd=2):
    if x is None: return " n/a"
    if isinstance(x,float) and math.isnan(x): return " nan"
    return f"{x:.{nd}f}"


MODE_ORDER = ["fixed","adaptive","adaptive+dc"]
MODE_COL   = {"fixed":"#1f77b4","adaptive":"#ff7f0e","adaptive+dc":"#d62728"}

def compare_one(delay, loss, rate, seed, outdir, watch=False, verbose=True, make_plot=True,
                modes=MODE_ORDER):
    """Run the SAME scenario for each mode (fixed / adaptive-h / adaptive-h+delay-comp);
    return {mode: metrics}. verbose -> detailed table; make_plot -> overlay figure."""
    res={}
    for mode in modes:
        if verbose: print(f"   {mode:12s} ...",end="",flush=True)
        r=run_scenario(mode,delay,loss,rate,seed,outdir,watch=watch)
        res[mode]=r
        if verbose:
            print(f" aV3/V2 {fmt(r['amp_v32'])}  gapErr(actH) {fmt(r['rms_ge3'])}m  "
                  f"minG23 {fmt(r['min_gap23'])}  h3~{fmt(r['h3_mean'])}s  "
                  f"{'SAFE' if not r['collision'] else 'COLLISION'}")
    if verbose:
        cols=list(modes)
        w=13
        print("\n  CHRONO-7 COMPARISON  (identical scenario; frozen CACC in every mode)")
        print("  %-30s" % "metric" + "".join(f"{c:>{w}s}" for c in cols))
        print("  " + "-"*(30+w*len(cols)))
        for name,k in [("velocity amp V3/V2","amp_v32"),
                       ("RMS gap err vs ACTIVE h (m)","rms_ge3"),
                       ("peak gap err vs ACTIVE h (m)","peak_ge3"),
                       ("RMS dev vs 0.5s nominal (m)","rms_ge3_fx"),
                       ("frac time |gapErr3|>2m","frac_bad3"),
                       ("min gap V2-V3 (m)","min_gap23"),("max gap V2-V3 (m)","max_gap23"),
                       ("recovery V3 (s)","rec_v3"),("RMS a_des V3 (m/s2)","rms_ades3"),
                       ("mean time-gap h3 (s)","h3_mean")]:
            print("  %-30s" % name + "".join(f"{fmt(res[c][k]):>{w}s}" for c in cols))
        print("  " + "-"*(30+w*len(cols)))
        f_=res["fixed"]
        print(f"  info age mean/max: {fmt(f_['info_age_ms'],0)}/{fmt(f_['info_age_max_ms'],0)} ms (same link)"
              f"   collisions: " + ", ".join(f"{c}={res[c]['collision']}" for c in cols))
        print("  READ: 'gap err vs ACTIVE h' = delay offset ~v*infoAge. adaptive-h alone does NOT")
        print("  reduce it (shifts target+gap together) but adds safety margin + velocity stability.")
        print("  adaptive+dc EXTRAPOLATES the stale predecessor forward -> cancels the offset, so its")
        print("  ACTIVE-h gap error should drop sharply. Together: safety + string stability + spacing.")
    if make_plot:
        try:
            import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
            def load(fn):
                rows=[]
                with open(os.path.join(outdir,fn)) as fh:
                    for r in csv.DictReader(fh): rows.append({k:float(v) for k,v in r.items()})
                return rows
            L={m:load(res[m]["csv"]) for m in modes}
            fig,axs=plt.subplots(1,3,figsize=(15,4.3))
            a=axs[0]
            for m in modes:
                a.plot([r["t"] for r in L[m]],[r["gaperr3"] for r in L[m]],label=m,color=MODE_COL[m])
            a.axvspan(DIST_START,DIST_END,color="0.9"); a.set_xlabel("t (s)"); a.set_ylabel("V3 gap err vs active h (m)")
            a.set_title("Spacing error (vs active target)"); a.grid(alpha=0.3); a.legend(fontsize=8)
            a=axs[1]
            for m in modes:
                if MODES[m][0]:
                    a.plot([r["t"] for r in L[m]],[r["h3"] for r in L[m]],label=f"{m} h3",color=MODE_COL[m])
            a.plot([r["t"] for r in L["adaptive"]],[r["infoage2_ms"]/1000.0 for r in L["adaptive"]],
                   color="#8c564b",ls="--",label="info age (s)")
            a.axhline(H0,color="#1f77b4",ls=":",label="fixed h=0.5")
            a.axvspan(DIST_START,DIST_END,color="0.9"); a.set_xlabel("t (s)"); a.set_ylabel("h (s) / age (s)")
            a.set_title("Time-gap vs info-age"); a.grid(alpha=0.3); a.legend(fontsize=8)
            a=axs[2]
            for m in modes:
                a.plot([r["t"] for r in L[m]],[r["gap23"] for r in L[m]],label=m,color=MODE_COL[m])
            a.axhline(VEHICLE_LENGTH,color="k",ls=":",label="veh len")
            a.axvspan(DIST_START,DIST_END,color="0.9"); a.set_xlabel("t (s)"); a.set_ylabel("gap V2-V3 (m)")
            a.set_title("Inter-vehicle gap"); a.grid(alpha=0.3); a.legend(fontsize=8)
            fig.suptitle(f"CHRONO-6/7: fixed vs adaptive-h vs adaptive-h+delay-comp  |  "
                         f"delay {delay*1000:.0f}ms rate {rate:.0f}Hz",fontsize=12)
            fig.tight_layout(rect=[0,0,1,0.95])
            fn=os.path.join(outdir,f"fig_chrono6_{int(delay*1000)}ms_{int(round(rate))}hz.png")
            fig.savefig(fn,dpi=150); plt.close(fig)
            if verbose: print(f"  figure: {os.path.basename(fn)}")
        except Exception as e:
            if verbose: print(f"  [note] plot skipped (matplotlib?): {e}  -- CSVs written")
    return res


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--delay",type=float,default=DEF_DELAY*1000,help="ms")
    ap.add_argument("--loss",type=float,default=DEF_LOSS*100,help="%%")
    ap.add_argument("--rate",type=float,default=DEF_RATE,help="Hz")
    ap.add_argument("--seed",type=int,default=42)
    ap.add_argument("--watch",action="store_true")
    ap.add_argument("--sweep",action="store_true",help="CHRONO-7: 3 modes across the condition matrix")
    args=ap.parse_args()
    outdir=os.path.dirname(os.path.abspath(__file__))

    print("="*100)
    print("  CHRONO-6/6B/7  FIXED vs ADAPTIVE-h vs ADAPTIVE-h+DELAY-COMP  (CACC frozen in all modes)")
    print("="*100)
    print(f"  adaptive law: h in [{H0},{HMAX}] s @gain {KGAIN} from {S0*1000:.0f}ms, peak-override@"
          f"{PEAK_THRESH*1000:.0f}ms, rate-lim {HDOT_MAX}/s   |   delay-comp: x_pred += v*infoAge")

    if not args.sweep:
        delay=args.delay/1000.0; loss=args.loss/100.0; rate=args.rate
        print(f"  single condition: delay {delay*1000:.0f} ms, loss {loss*100:.0f}%, rate {rate:.0f} Hz")
        print("  running 3 modes ...")
        compare_one(delay,loss,rate,args.seed,outdir,watch=args.watch,verbose=True)
        print("="*100)
        print("  Full matrix result:  python", os.path.basename(__file__), "--sweep")
        print("="*100)
        return 0

    # ---- CHRONO-7 sweep: 3 modes across the condition matrix ----
    print(f"  CHRONO-7 matrix ({len(CHRONO7_CASES)} conditions x 3 modes). F=fixed A=adaptive-h D=adaptive+dc")
    print("  " + "-"*96)
    print("  %-10s %-11s | %-17s | %-17s | %-17s" % (
        "case","link","RMS gapErr(actH)","min gap V2-V3","vel amp V3/V2"))
    print("  %-10s %-11s | %5s %5s %5s | %5s %5s %5s | %5s %5s %5s" % (
        "","","F","A","D","F","A","D","F","A","D"))
    print("  " + "-"*96)
    rows=[]
    for (name,delay,loss,rate) in CHRONO7_CASES:
        res=compare_one(delay,loss,rate,args.seed,outdir,watch=False,verbose=False,make_plot=True)
        F,A,D=res["fixed"],res["adaptive"],res["adaptive+dc"]
        link=f"{delay*1000:.0f}ms/{rate:.0f}Hz"
        print("  %-10s %-11s | %5s %5s %5s | %5s %5s %5s | %5s %5s %5s" % (
            name, link,
            fmt(F["rms_ge3"]),fmt(A["rms_ge3"]),fmt(D["rms_ge3"]),
            fmt(F["min_gap23"]),fmt(A["min_gap23"]),fmt(D["min_gap23"]),
            fmt(F["amp_v32"]),fmt(A["amp_v32"]),fmt(D["amp_v32"])))
        row=dict(case=name,delay_ms=delay*1000,rate_hz=rate,loss_pct=loss*100,infoage_ms=F["info_age_ms"])
        for tag,r in (("fixed",F),("adapt",A),("dc",D)):
            for k in ("rms_ge3","peak_ge3","frac_bad3","min_gap23","max_gap23","amp_v32","rec_v3","h3_mean","collision"):
                row[f"{k}_{tag}"]=r[k]
        rows.append(row)
    print("  " + "-"*96)
    print("  pattern: D lowest spacing error (all conditions); A widest min gap. Under DEGRADED comms")
    print("  A & D raise min gap vs fixed, but at baseline D can sit slightly TIGHTER (still safe).")
    scsv=os.path.join(outdir,"chrono7_sweep_summary.csv")
    try:
        with open(scsv,"w",newline="") as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
        print(f"  summary CSV: {os.path.basename(scsv)}   per-condition figs: fig_chrono6_*.png")
    except Exception as e:
        print(f"  [WARN] summary CSV: {e}")
    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        x=list(range(len(rows))); xl=[r["case"] for r in rows]
        fig,axs=plt.subplots(1,3,figsize=(15,4.3))
        panels=[("RMS gap err vs active h (m)","rms_ge3","Spacing regulation",False),
                ("min gap V2-V3 (m)","min_gap23","Safety margin",True),
                ("velocity amp V3/V2","amp_v32","Velocity string stability",True)]
        for ax,(ylab,key,title,hline) in zip(axs,panels):
            for tag,mk in (("fixed","o-"),("adapt","s-"),("dc","^-")):
                ax.plot(x,[r[f"{key}_{tag}"] for r in rows],mk,label=tag)
            if key=="min_gap23": ax.axhline(VEHICLE_LENGTH,color="r",ls=":",label="veh len")
            if key=="amp_v32": ax.axhline(1.0,color="k",ls=":")
            ax.set_xticks(x); ax.set_xticklabels(xl,fontsize=8,rotation=20)
            ax.set_ylabel(ylab); ax.set_title(title); ax.grid(alpha=0.3); ax.legend(fontsize=8)
        fig.suptitle("CHRONO-7: fixed vs adaptive-h vs adaptive-h+delay-comp across conditions",fontsize=12)
        fig.tight_layout(rect=[0,0,1,0.95])
        fn=os.path.join(outdir,"fig_chrono7_matrix.png"); fig.savefig(fn,dpi=150); plt.close(fig)
        print(f"  matrix figure: {os.path.basename(fn)}")
    except Exception as e:
        print(f"  [note] matrix plot skipped: {e}")
    print("="*100)
    return 0


if __name__=="__main__":
    try: sys.exit(main())
    except Exception:
        print("[FAIL] runtime"); print(traceback.format_exc()); sys.exit(1)