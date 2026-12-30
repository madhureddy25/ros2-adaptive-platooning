#!/usr/bin/env python3
"""
CHRONO-5: communication-degradation SWEEP.

Self-contained, HEADLESS batch driver. It does NOT modify the frozen CHRONO-4B
script -- it reuses the SAME physics + the SAME frozen Phase-1 modules
(src.v2v_network, src.cacc_controller) and runs the SAME leader disturbance under
a range of communication conditions, so we can see how platoon performance changes
as the V2V link degrades. This is the "under communication degradation" dataset.

Sweep cases (delay, loss):
    A  0   ms /  0 %   (ideal link -- reference)
    B  50  ms /  2 %
    C  100 ms /  5 %   (CHRONO-4B baseline)
    D  150 ms / 10 %
    E  200 ms / 15 %

Per case it measures, from one 64 s run each:
    speed amplification V2/V1 and V3/V2      (string stability, amplitude)
    gap-error amplification V3/V2
    minimum inter-vehicle gap                 (safety)
    recovery time V1/V2/V3                     (temporal propagation)
    RMS CACC desired acceleration V2/V3        (control effort)
    effective packet loss + mean staleness     (link verification)
    collision flag + string-stable verdict

Outputs (next to this script):
    chrono5_sweep_summary.csv          one row per case (all metrics)
    chrono5_case_<delay>ms_<loss>pct.csv   per-case time series (for plotting)
    fig_sweep_amplification.png / _recovery.png / _mingap.png / _summary.png  (if matplotlib)

Run from the project root, in chrono_env:
    python chrono_five_sweep.py
Nothing in src/ is modified. Chrono supplies STATE only.
"""

import sys, os, math, csv, traceback
try:
    import string_stability as _SSM      # runtime string-stability monitor (print-only, additive)
except Exception:
    _SSM = None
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


# =====================================================================
# shared parameters (identical to the validated CHRONO-4B baseline)
# =====================================================================
SIM_END_TIME    = 64.0
LOG_EVERY_STEPS = 10
STEP            = 2e-3

TIME_GAP        = 0.5
STANDSTILL_DIST = 4.0
VEHICLE_LENGTH  = 4.6
CRUISE_SPEED    = 20.0

DIST_START = 34.0
DIST_DUR   = 6.0
DIST_DEPTH = 5.0
DIST_END   = DIST_START + DIST_DUR
KP_V       = 1.0

A_ACCEL_REF = 2.5
A_BRAKE_REF = 5.0
KP_TRIM     = 0.15
ACC_EMA     = 0.20
FF_CRUISE   = 0.50

SEED = 42

# --- sweep definitions -------------------------------------------------
# combined  : delay AND loss rise together (original CHRONO-5; confounded)
# delay     : CHRONO-5B delay-only -- LOSS FIXED at 5%, vary delay
# loss      : CHRONO-5B loss-only  -- DELAY FIXED at 100 ms, vary loss
# Separating them lets us attribute effects to delay vs loss independently.
# each case = (label, delay_s, loss_frac, broadcast_hz)
SWEEPS = {
    "combined": [("A",0.00,0.00,500),("B",0.05,0.02,500),("C",0.10,0.05,500),
                 ("D",0.15,0.10,500),("E",0.20,0.15,500)],
    "delay":    [("d0",0.00,0.05,500),("d1",0.05,0.05,500),("d2",0.10,0.05,500),
                 ("d3",0.15,0.05,500),("d4",0.20,0.05,500)],   # loss fixed 5%, rate 500
    "loss":     [("l0",0.10,0.00,500),("l1",0.10,0.02,500),("l2",0.10,0.05,500),
                 ("l3",0.10,0.10,500),("l4",0.10,0.15,500)],   # delay fixed 100 ms, rate 500
    # CHRONO-5C: fix delay 100 ms + loss 5%, vary V2V broadcast RATE 500->10 Hz.
    # At low rate a dropped packet leaves a real information gap -> loss starts to bite.
    "rate":     [("r0",0.10,0.05,500),("r1",0.10,0.05,100),("r2",0.10,0.05,50),
                 ("r3",0.10,0.05,20),("r4",0.10,0.05,10)],
    # diagnostic: 4 rates, single seed -- for inspecting the time-series CSVs first
    "ratediag": [("g500",0.10,0.05,500),("g100",0.10,0.05,100),
                 ("g20",0.10,0.05,20),("g10",0.10,0.05,10)],
}
# seeds per sweep -- rate sweep averages over several (low-rate loss is stochastic)
SEEDS = {"combined":[42], "delay":[42], "loss":[42], "rate":[42, 7, 123], "ratediag":[42]}

# --- string-stability classifier (three-band, avoids calling 1.02 "unstable")
STABLE_HI = 0.97      # ratio below this -> clearly attenuating
MARGIN_HI = 1.03      # ratio within [STABLE_HI, MARGIN_HI] -> marginal/neutral

def classify(ratio):
    if ratio is None or (isinstance(ratio, float) and math.isnan(ratio)): return "n/a"
    if ratio < STABLE_HI: return "STABLE"
    if ratio <= MARGIN_HI: return "margin"
    return "AMPLIFY"


@dataclass
class VehicleState:
    vehicle_id: int; role: str; t: float
    x: float; y: float; z: float
    vx: float; vy: float; vz: float
    speed: float; acceleration: float
    roll: float; pitch: float; yaw: float
    yaw_rate: float; wheel_speed: float
    throttle: float; braking: float; steering: float


def first_attr(mod, *names):
    for n in names:
        if hasattr(mod, n): return getattr(mod, n)
    return None


def read_state(vehicle, vehicle_id, role, t, inputs) -> VehicleState:
    v = vehicle.GetVehicle()
    body = v.GetChassisBody() if hasattr(v, 'GetChassisBody') else vehicle.GetChassisBody()
    pos = body.GetPos(); rot = body.GetRot()
    if hasattr(rot, 'GetCardanAnglesXYZ'):
        a = rot.GetCardanAnglesXYZ(); roll, pitch, yaw = a.x, a.y, a.z
    else:
        roll = pitch = yaw = float('nan')
    vel_world = body.GetPosDt() if hasattr(body, 'GetPosDt') else body.GetPos_dt()
    if hasattr(body, 'GetPosDt2'): acc_world = body.GetPosDt2()
    elif hasattr(body, 'GetPos_dtdt'): acc_world = body.GetPos_dtdt()
    else: acc_world = chrono.ChVector3d(0, 0, 0)
    if hasattr(rot, 'RotateBack'):
        vel_body = rot.RotateBack(vel_world); acc_body = rot.RotateBack(acc_world)
    else:
        vel_body = vel_world; acc_body = acc_world
    vx, vy, vz = vel_body.x, vel_body.y, vel_body.z
    speed = math.sqrt(vel_world.x**2 + vel_world.y**2 + vel_world.z**2)
    yaw_rate = float('nan')
    if hasattr(body, 'GetAngVelLocal'):
        try: yaw_rate = body.GetAngVelLocal().z
        except Exception: pass
    wheel_speed = float('nan')
    try:
        LEFT = getattr(veh, 'LEFT', 0)
        if hasattr(v, 'GetSpindleOmega'): wheel_speed = float(v.GetSpindleOmega(0, LEFT))
    except Exception:
        pass
    thr = float(inputs.m_throttle) if hasattr(inputs, 'm_throttle') else 0.0
    brk = float(inputs.m_braking)  if hasattr(inputs, 'm_braking')  else 0.0
    ste = float(inputs.m_steering) if hasattr(inputs, 'm_steering') else 0.0
    return VehicleState(vehicle_id, role, t, pos.x, pos.y, pos.z, vx, vy, vz,
                        speed, acc_body.x, roll, pitch, yaw, yaw_rate, wheel_speed, thr, brk, ste)


def state_to_physics(s):
    return PhysicsState(x=s.x, y=s.y, heading=s.yaw, velocity=s.vx,
                        acceleration=s.acceleration,
                        yaw_rate=(0.0 if math.isnan(s.yaw_rate) else s.yaw_rate),
                        wheel_slip=0.0, is_lifted=False)


def hold_throttle(v_ego):
    return max(0.0, min(1.0, FF_CRUISE * (v_ego / CRUISE_SPEED) ** 2))


def accel_to_driver(a_des, a_meas, v_ego):
    trim = KP_TRIM * (a_des - a_meas)
    if a_des >= 0.0:
        return max(0.0, min(1.0, hold_throttle(v_ego) + a_des / A_ACCEL_REF + trim)), 0.0
    return 0.0, max(0.0, min(1.0, (-a_des) / A_BRAKE_REF - trim))


def leader_target_speed(t):
    if t < 1.0:        return 0.0
    if t < 19.0:       return CRUISE_SPEED * (t - 1.0) / 18.0
    if t < DIST_START: return CRUISE_SPEED
    if t < DIST_END:
        ph = (t - DIST_START) / DIST_DUR
        return CRUISE_SPEED - 0.5 * DIST_DEPTH * (1.0 - math.cos(2.0 * math.pi * ph))
    return CRUISE_SPEED


# =====================================================================
# one simulation run for a given (delay, loss)
# =====================================================================
def run_case(label, comm_delay, packet_loss, outdir, sweep_name="", broadcast_hz=500.0, seed=SEED, write_csv=True):
    broadcast_every = max(1, int(round((1.0/broadcast_hz)/STEP)))   # throttle V2V broadcasts
    Vec = first_attr(chrono, 'ChVector3d', 'ChVectorD')
    Quat = first_attr(chrono, 'ChQuaterniond', 'ChQuaternionD')
    Coord = first_attr(chrono, 'ChCoordsysd', 'ChCoordsys')

    system = chrono.ChSystemNSC()
    if hasattr(system, 'SetGravitationalAcceleration'):
        system.SetGravitationalAcceleration(Vec(0, 0, -9.81))
    elif hasattr(system, 'Set_G_acc'):
        system.Set_G_acc(Vec(0, 0, -9.81))
    try:
        system.SetSolverType(chrono.ChSolver.Type_BARZILAIBORWEIN)
        system.GetSolver().AsIterative().SetMaxIterations(150)
        system.SetMaxPenetrationRecoverySpeed(4.0)
    except Exception:
        pass

    hmmwvs = [veh.HMMWV_Full(system) for _ in range(3)]
    G = STANDSTILL_DIST + VEHICLE_LENGTH
    spawn_x = [0.0, -G, -2.0 * G]; SPAWN_Z = 1.0
    cnone = first_attr(veh, 'CollisionType_NONE')
    for i, hv in enumerate(hmmwvs):
        if hasattr(hv, 'SetContactMethod'): hv.SetContactMethod(chrono.ChContactMethod_NSC)
        if cnone is not None and hasattr(hv, 'SetChassisCollisionType'): hv.SetChassisCollisionType(cnone)
        if hasattr(hv, 'SetChassisFixed'): hv.SetChassisFixed(False)
        if hasattr(hv, 'SetInitPosition'): hv.SetInitPosition(Coord(Vec(spawn_x[i], 0.0, SPAWN_Z), Quat(1,0,0,0)))
        e = first_attr(veh, 'EngineModelType_SHAFTS');                 hv.SetEngineType(e) if e else None
        tr = first_attr(veh, 'TransmissionModelType_AUTOMATIC_SHAFTS');hv.SetTransmissionType(tr) if tr else None
        d = first_attr(veh, 'DrivelineTypeWV_AWD');                    hv.SetDriveType(d) if d else None
        st = first_attr(veh, 'SteeringTypeWV_PITMAN_ARM');             hv.SetSteeringType(st) if st else None
        ti = first_attr(veh, 'TireModelType_TMEASY');                  hv.SetTireType(ti) if ti else None
        if hasattr(hv, 'SetTireStepSize'): hv.SetTireStepSize(1e-3)
    for hv in hmmwvs:
        hv.Initialize()
    bt = first_attr(getattr(chrono, 'ChCollisionSystem', object), 'Type_BULLET', 'Type_Bullet')
    if bt is not None and hasattr(system, 'SetCollisionSystemType'): system.SetCollisionSystemType(bt)

    terrain = veh.RigidTerrain(system)
    ROAD_LEN = max(800.0, CRUISE_SPEED * SIM_END_TIME * 1.4)
    mat = chrono.ChContactMaterialNSC(); mat.SetFriction(0.9); mat.SetRestitution(0.01)
    terrain.AddPatch(mat, Coord(Vec(ROAD_LEN/2 - 100.0, 0.0, 0.0), Quat(1,0,0,0)), ROAD_LEN, 16.0)
    terrain.Initialize()

    # ---- frozen Phase-1 layer, parameterized by the sweep case ----
    net = V2VNetwork(communication_delay=comm_delay, packet_loss_prob=packet_loss, seed=seed)
    cacc = {2: CACCController(time_gap=TIME_GAP, standstill_distance=STANDSTILL_DIST, vehicle_length=VEHICLE_LENGTH),
            3: CACCController(time_gap=TIME_GAP, standstill_distance=STANDSTILL_DIST, vehicle_length=VEHICLE_LENGTH)}
    TOPOLOGY = {2: (1, 1), 3: (2, 1)}
    VID = [1, 2, 3]; IDX = {1: 0, 2: 1, 3: 2}
    EXP_OFFSET = CRUISE_SPEED * comm_delay      # expected v*tau spacing offset

    DI = first_attr(veh, 'DriverInputs')
    def make_inputs(thr, brk=0.0, steer=0.0):
        di = DI(); di.m_throttle=float(thr); di.m_braking=float(brk); di.m_steering=float(steer)
        if hasattr(di, 'm_clutch'): di.m_clutch = 0.0
        return di
    KY, KYAW = 0.35, 1.2
    def lane_keep(y, yaw): return max(-1.0, min(1.0, -KY*y - KYAW*yaw))

    last_y = [0.0]*3; last_yaw = [0.0]*3
    seq = {1:0, 2:0, 3:0}
    acc_filt = [0.0]*3
    a_des_log = {2:0.0, 3:0.0}
    states = [read_state(hmmwvs[i], VID[i], "leader" if i==0 else "follower", 0.0,
                         make_inputs(0,0,0)) for i in range(3)]
    for i in range(3):
        acc_filt[i] = states[i].acceleration if math.isfinite(states[i].acceleration) else 0.0

    reads=0; delivered=0; none=0; bcast_events=0
    held={1:None, 2:None}; last_fresh_t={1:0.0, 2:0.0}; last_dt={1:None, 2:None}
    pkt_age_sum=0.0; pkt_age_n=0                        # age of freshly-arrived packets
    info_age_sum=0.0; info_age_n=0; info_age_max=0.0   # age of HELD info CACC operates on
    hold_sum=0.0; hold_n=0; hold_max=0.0               # time since last NEW packet (ZOH hold)
    collision=False
    LOG=[]
    frame=0

    _ssm = _SSM.monitor(f"CHRONO-5 {label}", t_settle=25.0, quiet=True) if _SSM else None
    while system.GetChTime() < SIM_END_TIME:
        t = system.GetChTime()
        # broadcast at the configured V2V rate (throttled), not every physics step
        if frame % broadcast_every == 0:
            bcast_events += 1
            for i in range(3):
                s = states[i]
                net.broadcast(V2VMessage(sender_id=VID[i], sequence_number=seq[VID[i]], sim_time=t,
                                         x=s.x, velocity=s.vx, acceleration=acc_filt[i]), t)
                seq[VID[i]] += 1

        v_tgt = leader_target_speed(t)
        a_cmd0 = max(-4.0, min(3.0, KP_V*(v_tgt - states[0].vx)))
        thr0, brk0 = accel_to_driver(a_cmd0, acc_filt[0], states[0].vx)
        inputs_list = [make_inputs(thr0, brk0, lane_keep(last_y[0], last_yaw[0])), None, None]

        # application-layer ZERO-ORDER HOLD: keep the last received packet per sender
        # and keep using it until a newer one arrives (what a real CACC receiver does).
        # CACC is never fed None mid-run -> low-rate behaviour is stale-but-valid, not
        # starved. Information age = t - held.sim_time GROWS during holds (the true age).
        for sid in (1,2):
            m = net.receive(sid, t); reads+=1
            if m is None:
                none+=1
            elif last_dt[sid] is None or m.sim_time != last_dt[sid]:
                # a genuinely NEW packet was delivered (distinct timestamp). Counting
                # every non-None read instead would conflate reads with deliveries and
                # push loss negative -- reads != transmissions != deliveries.
                delivered+=1; last_dt[sid]=m.sim_time
                held[sid]=m; last_fresh_t[sid]=t
                if t>1.0:
                    pkt_age_sum += (t-m.sim_time); pkt_age_n+=1
            # else: receiver returned the same packet again -> not a new delivery
            if held[sid] is not None and t>1.0:
                ia = t - held[sid].sim_time
                info_age_sum += ia; info_age_n += 1
                if ia > info_age_max: info_age_max = ia
                hd = t - last_fresh_t[sid]
                hold_sum += hd; hold_n += 1
                if hd > hold_max: hold_max = hd

        for vid in (2,3):
            i=IDX[vid]; pred_id, lead_id = TOPOLOGY[vid]
            cmd = cacc[vid].compute(state_to_physics(states[i]), held.get(pred_id), held.get(lead_id))
            a_des=float(cmd.desired_acceleration); a_des_log[vid]=a_des
            thr,brk = accel_to_driver(a_des, acc_filt[i], states[i].vx)
            inputs_list[i]=make_inputs(thr,brk,lane_keep(last_y[i], last_yaw[i]))

        terrain.Synchronize(t)
        for i,hv in enumerate(hmmwvs):
            hv.Synchronize(t, inputs_list[i], terrain)
        for hv in hmmwvs:
            hv.Advance(STEP)
        terrain.Advance(STEP)
        system.DoStepDynamics(STEP)

        for i,hv in enumerate(hmmwvs):
            s=read_state(hv, VID[i], "leader" if i==0 else "follower", t, inputs_list[i])
            states[i]=s; last_y[i]=s.y; last_yaw[i]=s.yaw
            a_raw = s.acceleration if math.isfinite(s.acceleration) else acc_filt[i]
            acc_filt[i]=ACC_EMA*a_raw+(1.0-ACC_EMA)*acc_filt[i]
        if _ssm: _ssm.update(t, states)

        g12=states[0].x-states[1].x; g23=states[1].x-states[2].x
        if g12<VEHICLE_LENGTH or g23<VEHICLE_LENGTH: collision=True
        des2=STANDSTILL_DIST+TIME_GAP*states[1].vx+VEHICLE_LENGTH
        des3=STANDSTILL_DIST+TIME_GAP*states[2].vx+VEHICLE_LENGTH
        if frame % LOG_EVERY_STEPS == 0:
            ia1 = (t - held[1].sim_time) if held[1] is not None else 0.0   # info age V2 uses (leader)
            ia2 = (t - held[2].sim_time) if held[2] is not None else 0.0   # info age V3 uses (pred)
            LOG.append(dict(t=t, v_tgt=v_tgt,
                            v1=states[0].vx, v2=states[1].vx, v3=states[2].vx,
                            gap12=g12, gap23=g23, gaperr2=g12-des2, gaperr3=g23-des3,
                            ades2=a_des_log[2], ades3=a_des_log[3],
                            infoage1_ms=ia1*1000.0, infoage2_ms=ia2*1000.0))
        frame += 1

    # ---- metrics ----
    def col(n): return [r[n] for r in LOG]
    T=col("t"); V={1:col("v1"),2:col("v2"),3:col("v3")}
    GE={2:col("gaperr2"),3:col("gaperr3")}
    base_idx=[k for k,tt in enumerate(T) if DIST_START-4.0<=tt<=DIST_START-0.5]
    mean=lambda xs: sum(xs)/len(xs) if xs else 0.0
    base_v={vid:mean([V[vid][k] for k in base_idx]) for vid in (1,2,3)}
    base_ge={vid:EXP_OFFSET for vid in (2,3)}
    dist_idx=[k for k,tt in enumerate(T) if tt>=DIST_START]

    peak_dv={}
    for vid in (1,2,3):
        peak_dv[vid]=max((abs(V[vid][k]-base_v[vid]) for k in dist_idx), default=0.0)
    peak_dge={}
    for vid in (2,3):
        peak_dge[vid]=max((abs(GE[vid][k]-base_ge[vid]) for k in dist_idx), default=0.0)
    min_gap12=min((LOG[k]["gap12"] for k in dist_idx), default=float('nan'))
    min_gap23=min((LOG[k]["gap23"] for k in dist_idx), default=float('nan'))

    Av21 = peak_dv[2]/peak_dv[1] if peak_dv[1]>1e-6 else float('nan')
    Av32 = peak_dv[3]/peak_dv[2] if peak_dv[2]>1e-6 else float('nan')
    Age32 = peak_dge[3]/peak_dge[2] if peak_dge[2]>1e-6 else float('nan')

    EPS_V=0.25; EPS_G=0.5; SUSTAIN=1.0; end_t=T[-1] if T else 0.0
    def recovery(vid):
        for k in dist_idx:
            if T[k]<DIST_END: continue
            if T[k]+SUSTAIN>end_t: return None
            ok=True; j=k
            while j<len(T) and T[j]<=T[k]+SUSTAIN:
                dv=abs(V[vid][j]-base_v[vid])
                dg=abs(GE[vid][j]-base_ge[vid]) if vid in (2,3) else 0.0
                if dv>EPS_V or dg>EPS_G: ok=False; break
                j+=1
            if ok: return max(0.0, T[k]-DIST_END)
        return None
    Trec={vid:recovery(vid) for vid in (1,2,3)}

    def rms(vid):
        xs=[LOG[k]["ades%d"%vid] for k in dist_idx]
        return math.sqrt(sum(a*a for a in xs)/len(xs)) if xs else 0.0

    # --- communication instrumentation (the corrected picture) ---
    # effective loss = (transmitted - delivered) / transmitted, from ACTUAL TX count
    # and DISTINCT deliveries (not controller reads). 2 relevant senders per TX event.
    transmitted = 2 * bcast_events
    eff_loss = 100.0*(1.0 - delivered/transmitted) if transmitted else 0.0
    pkt_age_ms  = 1000.0*pkt_age_sum/pkt_age_n if pkt_age_n else 0.0   # network delay only
    info_age_ms = 1000.0*info_age_sum/info_age_n if info_age_n else 0.0  # ZOH info age (mean)
    info_age_max_ms = 1000.0*info_age_max
    hold_ms     = 1000.0*hold_sum/hold_n if hold_n else 0.0
    hold_max_ms = 1000.0*hold_max
    # three-band classification (velocity uses the worst of the two speed ratios)
    worst_v = max([r for r in (Av21, Av32) if not math.isnan(r)], default=float('nan'))
    vel_class = classify(worst_v)
    spacing_class = classify(Age32)

    # normalized spacing-regulation error (post-settle window t>=20 s): captures both
    # the steady v*tau offset and the disturbance transient, relative to desired gap.
    DES_GAP = STANDSTILL_DIST + TIME_GAP*CRUISE_SPEED + VEHICLE_LENGTH   # ~18.6 m
    settle_idx = [k for k,tt in enumerate(T) if tt >= 20.0]
    def sp_stats(vid):
        xs = [abs(GE[vid][k]) for k in settle_idx]
        if not xs: return (0.0, 0.0, 0.0)
        return (sum(xs)/len(xs), math.sqrt(sum(x*x for x in xs)/len(xs)), max(xs))
    mae2, rmse2, pk2 = sp_stats(2)
    mae3, rmse3, pk3 = sp_stats(3)
    # fraction of post-settle time with |gap error| > 2 m (easy-to-explain metric)
    frac_bad3 = (sum(1 for k in settle_idx if abs(GE[3][k])>2.0)/len(settle_idx)) if settle_idx else 0.0
    max_gap23 = max((LOG[k]["gap23"] for k in dist_idx), default=float('nan'))

    broadcast_hz_eff = 1.0/(broadcast_every*STEP)

    # per-case time-series CSV (prefixed by sweep + rate + seed so cases don't collide)
    pfx = f"chrono5_{sweep_name}_" if sweep_name else "chrono5_"
    fn = os.path.join(outdir, f"{pfx}case_{int(comm_delay*1000)}ms_{int(packet_loss*100)}pct"
                              f"_{int(round(broadcast_hz_eff))}hz_s{seed}.csv")
    if write_csv:
        try:
            with open(fn,"w",newline="") as f:
                w=csv.DictWriter(f, fieldnames=list(LOG[0].keys())); w.writeheader(); w.writerows(LOG)
        except Exception as e:
            print(f"   [WARN] case CSV not written: {e}")

    if _ssm: print(f"      [{label}] " + _ssm.summary_line())
    return dict(
        label=label, rate_hz=broadcast_hz_eff, seed=seed,
        delay_ms=comm_delay*1000, loss_pct=packet_loss*100,
        peak_dv1=peak_dv[1], peak_dv2=peak_dv[2], peak_dv3=peak_dv[3],
        amp_v21=Av21, amp_v32=Av32, amp_ge32=Age32,
        mean_ge2=mae2, rms_ge2=rmse2, peak_ge2=pk2,
        mean_ge3=mae3, rms_ge3=rmse3, peak_ge3=pk3, rel_ge3=mae3/DES_GAP,
        frac_bad3=frac_bad3, min_gap12=min_gap12, min_gap23=min_gap23, max_gap23=max_gap23,
        rec_v1=Trec[1], rec_v2=Trec[2], rec_v3=Trec[3],
        rms_ades2=rms(2), rms_ades3=rms(3),
        eff_loss_pct=eff_loss, pkt_age_ms=pkt_age_ms,
        info_age_ms=info_age_ms, info_age_max_ms=info_age_max_ms,
        hold_ms=hold_ms, hold_max_ms=hold_max_ms,
        collision=collision, vel_class=vel_class, spacing_class=spacing_class,
        case_csv=os.path.basename(fn),
    )


def fmt(x, nd=2):
    if x is None: return "  n/a"
    if isinstance(x, float) and math.isnan(x): return "  nan"
    return f"{x:.{nd}f}"


def fmtc(v):  # None-safe recovery formatter
    return f"{v:.1f}" if v is not None else " n/a"


AVG_KEYS = ["amp_v21","amp_v32","amp_ge32","mean_ge2","rms_ge2","peak_ge2",
            "mean_ge3","rms_ge3","peak_ge3","rel_ge3","frac_bad3",
            "min_gap12","min_gap23","max_gap23",
            "rec_v1","rec_v2","rec_v3","rms_ades2","rms_ades3","eff_loss_pct",
            "pkt_age_ms","info_age_ms","info_age_max_ms","hold_ms","hold_max_ms"]

def aggregate(runs):
    """Average numeric metrics across seed-runs of the SAME case; recompute classes."""
    base = dict(runs[0]); n = len(runs)
    def avg(k):
        vals = [r[k] for r in runs if r[k] is not None and not (isinstance(r[k],float) and math.isnan(r[k]))]
        return (sum(vals)/len(vals)) if vals else None
    for k in AVG_KEYS:
        base[k] = avg(k)
    worst_v = max([x for x in (base["amp_v21"], base["amp_v32"]) if x is not None], default=float('nan'))
    base["vel_class"] = classify(worst_v)
    base["spacing_class"] = classify(base["amp_ge32"])
    base["collision"] = any(r["collision"] for r in runs)
    base["seed"] = f"avg{n}"
    return base


def run_sweep(sweep_name, cases, outdir):
    """Run one sweep; average over SEEDS[sweep_name]; print table, write CSV + plot."""
    print("\n" + "="*104)
    title = {"combined":"COMBINED (delay & loss rise together)",
             "delay":"DELAY-ONLY  (loss fixed 5%, rate 500 Hz)",
             "loss":"LOSS-ONLY   (delay fixed 100 ms, rate 500 Hz)",
             "rate":"RATE-ONLY   (delay 100 ms + loss 5%, vary broadcast rate)",
             "ratediag":"RATE DIAGNOSTIC (4 rates, seed 42, inspect CSVs first)"}.get(sweep_name, sweep_name)
    seeds = SEEDS.get(sweep_name, [SEED])
    print(f"  CHRONO-5 SWEEP: {title}   [seeds: {seeds}]")
    print("="*104)
    print("  running (headless)...")
    results=[]
    for (label, delay, loss, rate) in cases:
        print(f"   {label}: {rate:3.0f} Hz, delay {delay*1000:3.0f} ms, loss {loss*100:2.0f} % ...", end="", flush=True)
        try:
            seed_runs=[]
            for si, sd in enumerate(seeds):
                seed_runs.append(run_case(label, delay, loss, outdir, sweep_name,
                                          broadcast_hz=rate, seed=sd, write_csv=(si==0)))
            r = aggregate(seed_runs) if len(seed_runs) > 1 else seed_runs[0]
            results.append(r)
            print(f" done  [velV3/V2 {fmt(r['amp_v32'])} {r['vel_class']:7s}  "
                  f"gapV3/V2 {fmt(r['amp_ge32'])} {r['spacing_class']:7s}  "
                  f"rmsGE3 {fmt(r['rms_ge3'])}m  infoAge {fmt(r['info_age_ms'],0)}ms "
                  f"(max {fmt(r['info_age_max_ms'],0)})  {'SAFE' if not r['collision'] else 'COLLISION'}]")
        except Exception:
            print(" FAILED"); print(traceback.format_exc())
    if not results:
        return None

    hdr = ("case rate dly los | aV3/V2 aGAP | VEL/SPC class | rmsGE3 pkGE3 f>2m | minG23 maxG23 | "
           "pktAge infoAge(mx) hold(mx) | eLoss | safe")
    print("  " + hdr); print("  " + "-"*len(hdr))
    for r in results:
        print("  %-4s %4.0f %3.0f %3.0f | %6s %5s | %-6s %-6s | %6s %5s %4s | %6s %6s | "
              "%5s %5s(%3s) %4s(%3s) | %5s | %3s" % (
            r["label"], r["rate_hz"], r["delay_ms"], r["loss_pct"],
            fmt(r["amp_v32"]), fmt(r["amp_ge32"]),
            r["vel_class"], r["spacing_class"],
            fmt(r["rms_ge3"]), fmt(r["peak_ge3"]), fmt(r["frac_bad3"],2),
            fmt(r["min_gap23"]), fmt(r["max_gap23"]),
            fmt(r["pkt_age_ms"],0), fmt(r["info_age_ms"],0), fmt(r["info_age_max_ms"],0),
            fmt(r["hold_ms"],0), fmt(r["hold_max_ms"],0),
            fmt(r["eff_loss_pct"],1),
            "yes" if not r["collision"] else "NO"))
    print("  " + "-"*len(hdr))
    print(f"  classifier: STABLE<{STABLE_HI} | margin {STABLE_HI}-{MARGIN_HI} | AMPLIFY>{MARGIN_HI}")
    print("  pktAge=network delay only; infoAge=age of HELD packet CACC uses (grows at low rate);")
    print("  hold=time since last NEW packet; f>2m=fraction of settle time |gapErr3|>2 m")

    scsv = os.path.join(outdir, f"chrono5_summary_{sweep_name}.csv")
    try:
        with open(scsv,"w",newline="") as f:
            w=csv.DictWriter(f, fieldnames=list(results[0].keys())); w.writeheader(); w.writerows(results)
        print(f"  summary CSV : {os.path.basename(scsv)}   (per-case: chrono5_{sweep_name}_case_*.csv)")
    except Exception as e:
        print(f"  [WARN] summary CSV not written: {e}")

    # x-variable that changes in this sweep
    if sweep_name in ("rate","ratediag"):
        xvar = "broadcast rate (Hz)"; xval = [r["rate_hz"] for r in results]
    elif sweep_name == "loss":
        xvar = "packet loss (%)"; xval = [r["loss_pct"] for r in results]
    else:
        xvar = "delay (ms)"; xval = [r["delay_ms"] for r in results]
    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        fig, axs = plt.subplots(1, 3, figsize=(15, 4.3))
        a=axs[0]
        a.plot(xval,[r["amp_v32"] for r in results],"s-",label="speed V3/V2")
        a.plot(xval,[r["amp_ge32"] for r in results],"^--",color="#d62728",label="gap-error V3/V2")
        a.axhspan(STABLE_HI, MARGIN_HI, color="0.9", label="marginal band")
        a.axhline(1.0,color="k",ls=":",lw=1); a.set_xlabel(xvar); a.set_ylabel("amplification")
        a.set_title("String stability"); a.grid(alpha=0.3); a.legend(fontsize=7)
        if sweep_name in ("rate","ratediag"): a.set_xscale("log")
        a=axs[1]
        a.plot(xval,[r["rms_ge3"] for r in results],"o-",label="RMS spacing error V3")
        a.plot(xval,[r["peak_ge3"] for r in results],"s-",label="peak spacing error V3")
        a.set_xlabel(xvar); a.set_ylabel("spacing error (m)"); a.set_title("Spacing regulation")
        a.grid(alpha=0.3); a.legend(fontsize=7)
        if sweep_name in ("rate","ratediag"): a.set_xscale("log")
        a=axs[2]
        a.plot(xval,[r["pkt_age_ms"] for r in results],"o-",color="#1f77b4",label="packet age (delay)")
        a.plot(xval,[r["info_age_ms"] for r in results],"s-",color="#8c564b",label="info age (ZOH mean)")
        a.plot(xval,[r["info_age_max_ms"] for r in results],"^--",color="#8c564b",label="info age (max)")
        a.set_xlabel(xvar); a.set_ylabel("age (ms)"); a.set_title("Information age")
        a.grid(alpha=0.3); a.legend(fontsize=7)
        if sweep_name in ("rate","ratediag"): a.set_xscale("log")
        fig.suptitle(f"CHRONO-5 {title}", fontsize=12)
        fig.tight_layout(rect=[0,0,1,0.95])
        fn=os.path.join(outdir, f"fig_sweep_{sweep_name}.png")
        fig.savefig(fn, dpi=150); plt.close(fig)
        print(f"  figure      : {os.path.basename(fn)}")
    except Exception as e:
        print(f"  [note] plot skipped (matplotlib?): {e}  -- CSVs still written")
    return results


def main():
    outdir = os.path.dirname(os.path.abspath(__file__))
    sel = sys.argv[1].lower() if len(sys.argv) > 1 else "all"
    if sel == "all":
        order = ["combined", "delay", "loss", "rate"]
    elif sel in SWEEPS:
        order = [sel]
    else:
        print(f"usage: python {os.path.basename(__file__)} [combined|delay|loss|rate|ratediag|all]")
        return 2

    print("="*104)
    print("  CHRONO-5 / 5B / 5C  COMMUNICATION-DEGRADATION SWEEPS  (frozen V2V+CACC, headless)")
    print("="*104)
    print(f"  disturbance: leader {CRUISE_SPEED:.0f}->{CRUISE_SPEED-DIST_DEPTH:.0f}->{CRUISE_SPEED:.0f} m/s "
          f"on t=[{DIST_START:.0f},{DIST_END:.0f}] s;  each case = {SIM_END_TIME:.0f} s")
    print(f"  sweeps to run: {', '.join(order)}")

    for name in order:
        run_sweep(name, SWEEPS[name], outdir)

    print("\n" + "="*104)
    print("  delay-only isolates delay (loss 5%); loss-only isolates loss (delay 100 ms);")
    print("  rate-only (CHRONO-5C) lowers the V2V broadcast rate at fixed 100 ms/5%. As rate")
    print("  drops, staleness rises and loss stops being masked -- expect spacing error to grow.")
    print("="*104)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception:
        print("[FAIL] runtime"); print(traceback.format_exc()); sys.exit(1)