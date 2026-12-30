#!/usr/bin/env python3
"""
chrono_multistrategy.py  --  run the NEW control strategies on the SAME twin as CHRONO-6/7/8.

ADDITIVE: imports the frozen chrono_six_adaptive (c6) for every helper/constant and the
frozen src/ layer for V2V + CACC. It reproduces c6.run_scenario's plumbing EXACTLY (same
per-seed leader profile, same spawn jitter, same channel, same metrics) and only swaps the
per-follower CONTROL LAW for the selected strategy. Nothing in src/ or c6 is modified.

Baseline is NOT reimplemented: '--strategy baseline' delegates to c6.run_scenario so the
comparison is against your validated controller on an identical scenario.

Strategies:
    baseline   -> frozen CACC (adaptive-h + delay-comp) via chrono_six_adaptive   [validated]
    dmpc       -> Strategy 1: distributed MPC + delay compensation                [this file]
    (consensus, event, ftc, marl will be added one at a time after dmpc verifies)

Run from project root, in chrono_env:
    python chrono_multistrategy.py --strategy dmpc                 # one condition, baseline vs dmpc
    python chrono_multistrategy.py --strategy dmpc --watch         # with the 3D window
    python chrono_multistrategy.py --strategy dmpc --sweep         # across the CHRONO-7 matrix
    python chrono_multistrategy.py --strategy dmpc --seeds 8       # mini Monte-Carlo, paired
"""
import sys, os, math, csv, argparse, traceback, random
from collections import deque

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.getcwd())

try:
    import pychrono as chrono
    import pychrono.vehicle as veh
except Exception:
    print("[FAIL] pychrono import (run in chrono_env)"); print(traceback.format_exc()); sys.exit(1)
try:
    from src.v2v_network import V2VNetwork, V2VMessage
    from src.cacc_controller import CACCController, PhysicsState, ControlCommand
except Exception:
    print("[FAIL] Phase-1 src import (run from project root, in chrono_env)")
    print(traceback.format_exc()); sys.exit(1)

try:
    import chrono_six_adaptive as c6           # frozen CHRONO-6 implementation + all helpers
except Exception:
    print("[FAIL] could not import chrono_six_adaptive (run from project root)")
    print(traceback.format_exc()); sys.exit(1)

import strategies_ext as sx                    # our additive controller library
try:
    import string_stability as _SSM      # runtime string-stability monitor (print-only, additive)
except Exception:
    _SSM = None
import types as _types
# render-only graphics switches (scene_dress.py); set from the CLI in main()
_GFX=_types.SimpleNamespace(plain=False,stats=False,shadows=False,record=None,record_every=1,no_panel=False)

# ---- pull frozen constants/helpers straight from c6 (single source of truth) ----
STEP=c6.STEP; SIM_END_TIME=c6.SIM_END_TIME; LOG_EVERY_STEPS=c6.LOG_EVERY_STEPS; RENDER_EVERY=c6.RENDER_EVERY
TIME_GAP=c6.TIME_GAP; STANDSTILL_DIST=c6.STANDSTILL_DIST; VEHICLE_LENGTH=c6.VEHICLE_LENGTH
CRUISE_SPEED=c6.CRUISE_SPEED; DIST_START=c6.DIST_START; DIST_END=c6.DIST_END; DIST_DUR=c6.DIST_DUR
DIST_DEPTH=c6.DIST_DEPTH; KP_V=c6.KP_V; ACC_EMA=c6.ACC_EMA
H0=c6.H0; HMAX=c6.HMAX; S0=c6.S0; KGAIN=c6.KGAIN; PEAK_THRESH=c6.PEAK_THRESH
HDOT_MAX=c6.HDOT_MAX; IA_EMA_TAU=c6.IA_EMA_TAU; PEAK_WIN=c6.PEAK_WIN
CHRONO7_CASES=c6.CHRONO7_CASES
first_attr=c6.first_attr; read_state=c6.read_state; accel_to_driver=c6.accel_to_driver
_DummyVis=c6._DummyVis

STRATEGIES = ["baseline", "dmpc", "consensus", "event", "ftc", "marl"]
EXTRA_STRATEGIES = ["sscacc", "ccp", "sscacc_u", "sscacc_u2"]   # string-stable CACC (ss_cacc.py); continuous comms-state policy
                                                   # (item 4); sscacc with COMMANDED-acceleration broadcast (U5)

MARL_POLICY_OVERRIDE = None            # trainer sets this to evaluate a candidate policy
MARL_POLICY_FILE = "marl_policy.json"  # trained policy saved here by train_marl.py
_marl_warned = False

# ---- fault-tolerant demo (Strategy 4): inject actuator loss-of-effectiveness ----
# (vehicle_id, rho, t_start, t_end): V3 drive authority drops to rho over [t0,t1].
FAULT_SPEC = (3, 0.5, 30.0, 45.0)

# ---- event-triggered broadcast thresholds (Strategy 3) ----
ET_EPS_V = 0.15        # m/s   : transmit if speed moved this much since last tx
ET_EPS_A = 0.20        # m/s^2 : ... or acceleration moved this much
ET_MAX_SILENCE = 0.50  # s     : ... or this long since last tx (keeps info-age bounded, no Zeno)


class _EventCACC:
    """Control law = the FROZEN CACC (delay-compensated), identical to baseline. Used for the
    'event' strategy so the ONLY difference vs baseline is the communication schedule."""
    def __init__(self):
        self.cacc = CACCController(time_gap=TIME_GAP, standstill_distance=STANDSTILL_DIST,
                                   vehicle_length=VEHICLE_LENGTH)
    def compute(self, ego, pmsg, lmsg, t, h):
        self.cacc.time_gap = h
        cmd = self.cacc.compute(c6.state_to_physics(ego), c6.compensate(pmsg, t), c6.compensate(lmsg, t))
        return float(cmd.desired_acceleration)


def make_controller(strategy, vid):
    """Instantiate one per-follower controller for the chosen strategy."""
    if strategy == "dmpc":
        return sx.DMPCController(d0=STANDSTILL_DIST, L=VEHICLE_LENGTH, sim_step=STEP)
    if strategy == "consensus":
        return sx.ConsensusController(d0=STANDSTILL_DIST, L=VEHICLE_LENGTH, sim_step=STEP)
    if strategy in ("event", "cacc"):
        return _EventCACC()
    if strategy == "ftc":
        return sx.FTCController(d0=STANDSTILL_DIST, L=VEHICLE_LENGTH, sim_step=STEP)
    if strategy in ("sscacc_u", "sscacc_u2"):      # string-stable CACC, COMMANDED-acceleration feed-forward: every car
        import ss_cacc                             # broadcasts its command (run_new) -> floor 0 for identical cars
        c = ss_cacc.SSCACC(d0=STANDSTILL_DIST, L=VEHICLE_LENGTH, step=STEP, mode="u",
                           hdot_open=(0.2 if strategy == "sscacc_u2" else None))   # u2: R3, opens at 0.2 s/s
        if vid == 2:
            print("  " + c.note())
        return c
    if strategy == "sscacc":                       # string-stable CACC, measured-acceleration feed-forward
        import ss_cacc
        c = ss_cacc.SSCACC(d0=STANDSTILL_DIST, L=VEHICLE_LENGTH, step=STEP)
        if vid == 2:
            print("  " + c.note())
        return c
    if strategy == "ccp":                          # continuous comms-state time-gap policy (item 4)
        import strategy_adapter as _sa
        pol = sx.load_ccp_policy(os.path.join(os.path.dirname(os.path.abspath(__file__)), _sa.CCP_POLICY_FILE))
        if pol is None:
            raise FileNotFoundError("ccp: no valid ccp_policy.json - run 'python train_ccp.py'")
        return sx.CCPPolicyController(d0=STANDSTILL_DIST, L=VEHICLE_LENGTH, policy=pol)
    if strategy == "marl":
        global _marl_warned
        if MARL_POLICY_OVERRIDE is not None:
            policy = MARL_POLICY_OVERRIDE
        else:
            policy = sx.load_policy(os.path.join(os.path.dirname(os.path.abspath(__file__)), MARL_POLICY_FILE))
            if policy is None and not _marl_warned:
                print("  [MARL] no trained policy found (marl_policy.json) -> using UNTRAINED heuristic."
                      "  Run:  python train_marl.py   to train, then re-run.")
                _marl_warned = True
        return sx.MARLPolicyController(d0=STANDSTILL_DIST, L=VEHICLE_LENGTH, policy=policy)
    raise ValueError(f"unknown/not-yet-added strategy: {strategy}")


# ===================== one scenario run for a NEW strategy =====================
def run_new(strategy, delay, loss, rate, seed, outdir, watch=False, write_csv=True, adapt=True, fault=None):
    broadcast_every=max(1,int(round((1.0/rate)/STEP)))
    event_trigger = (strategy == "event")
    f_vid, f_rho, f_t0, f_t1 = (fault if fault else (0, 1.0, 0.0, 0.0))

    # ---- per-seed scenario -- IDENTICAL formula to c6.run_scenario (fair pairing) ----
    rng = random.Random(20250915 + 1000*seed)
    _dists = [(rng.uniform(24.0, 54.0), rng.uniform(4.0, 9.0), rng.uniform(3.0, 7.0))
              for _ in range(rng.randint(2, 4))]
    _spawn_jit = [0.0, rng.uniform(-1.5, 1.5), rng.uniform(-1.5, 1.5)]
    FAULT_BUMP=6.0; FAULT_RAMP=3.0     # leader speed-up during the fault window (stress the drive)
    def leader_prof(t):
        if t < 19.0: return CRUISE_SPEED*(t-1.0)/18.0
        v = CRUISE_SPEED
        for (ds, du, dp) in _dists:
            if ds <= t < ds+du:
                ph = (t-ds)/du
                v -= 0.5*dp*(1.0-math.cos(2.0*math.pi*ph))
        # fault-stress scenario: a sustained acceleration demand while the drive is degraded
        # (applied identically to BOTH compared arms, so the comparison stays fair)
        if f_vid and f_t0 <= t < f_t1:
            if t < f_t0+FAULT_RAMP:
                add = FAULT_BUMP*0.5*(1.0-math.cos(math.pi*(t-f_t0)/FAULT_RAMP))
            elif t < f_t1-FAULT_RAMP:
                add = FAULT_BUMP
            else:
                add = FAULT_BUMP*0.5*(1.0-math.cos(math.pi*(f_t1-t)/FAULT_RAMP))
            v += add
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
    _gnd=None
    if watch and not _GFX.plain:   # RENDER-ONLY ground plain under the road (5 cm lower; never touched)
        _gnd=terrain.AddPatch(mat,Coord(Vec(ROAD_LEN/2-100.0,0.0,-0.05),Quat(1,0,0,0)),ROAD_LEN,1200.0)
    _road=terrain.AddPatch(mat,Coord(Vec(ROAD_LEN/2-100.0,0.0,0.0),Quat(1,0,0,0)),ROAD_LEN,16.0)
    terrain.Initialize()
    import scene_dress as SD                       # render-only graphics (no-op headless / --plain)
    _viz=SD.generic_viz(chrono,veh,system,_GFX,watch,f"MULTI-STRATEGY  {strategy}",ROAD_LEN,16.0,
                        hmmwvs=hmmwvs,ground=_gnd,road=_road)

    if watch:
        vis=veh.ChWheeledVehicleVisualSystemIrrlicht()
        vis.SetWindowTitle(f"MULTI-STRATEGY {strategy.upper()}"); vis.SetWindowSize(1300,850)
        vis.SetChaseCamera(Vec(0,0,1.75),12.0,0.7); _viz.prepare(vis); vis.Initialize()
        if not _viz.lights_on(vis):                   # new sky box + sun + fill, else the old lights
            if hasattr(vis,'AddSkyBox'): vis.AddSkyBox()
            if hasattr(vis,'AddTypicalLights'): vis.AddTypicalLights()
        vis.AttachVehicle(hmmwvs[0].GetVehicle())
        if hasattr(vis,'BindAll'): vis.BindAll()
        _viz.attach(vis,RENDER_EVERY,STEP)
    else:
        vis=_DummyVis()

    # ---- frozen Phase-1 layer ----
    net=V2VNetwork(communication_delay=delay,packet_loss_prob=loss,seed=seed)
    TOPOLOGY={2:(1,1),3:(2,1)}; VID=[1,2,3]; IDX={1:0,2:1,3:2}
    ctrl={vid:make_controller(strategy,vid) for vid in (2,3)}   # NEW per-follower controllers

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
    u_cmd=[0.0,0.0,0.0]                       # last commanded accelerations (broadcast by sscacc_u runs)
    ia_mean={2:0.0,3:0.0}; ia_win={2:deque(maxlen=PEAK_WIN),3:deque(maxlen=PEAK_WIN)}
    h_cur={2:H0,3:H0}
    info_age_sum=0.0; info_age_n=0; info_age_max=0.0
    collision=False; LOG=[]; frame=0
    # event-triggered comms bookkeeping (per vehicle)
    v_last_tx={1:None,2:None,3:None}; a_last_tx={1:None,2:None,3:None}; t_last_tx={1:-1e9,2:-1e9,3:-1e9}
    n_tx=0; n_opp=0
    _ssm=(_SSM.monitor(f"multi-strategy [{strategy}]",t_settle=25.0) if (_SSM and (watch or write_csv))
          else None)                     # quiet inside Monte-Carlo batches

    while vis.Run():
        t=system.GetChTime()
        if t>=SIM_END_TIME: break
        if frame%broadcast_every==0:
            for i in range(3):
                s=states[i]; vid=VID[i]; n_opp+=1
                if event_trigger and v_last_tx[vid] is not None:
                    moved = (abs(s.vx - v_last_tx[vid]) > ET_EPS_V
                             or abs(acc_filt[i] - a_last_tx[vid]) > ET_EPS_A
                             or (t - t_last_tx[vid]) >= ET_MAX_SILENCE)
                    if not moved:
                        continue                      # skip this transmission (event not triggered)
                net.broadcast(V2VMessage(sender_id=vid,sequence_number=seq[vid],sim_time=t,
                                         x=s.x,velocity=s.vx,
                                         acceleration=(u_cmd[i] if strategy in ("sscacc_u", "sscacc_u2")
                                                       else acc_filt[i])),t)
                seq[vid]+=1; n_tx+=1
                v_last_tx[vid]=s.vx; a_last_tx[vid]=acc_filt[i]; t_last_tx[vid]=t
        v_tgt=leader_prof(t)
        a0=max(-4.0,min(3.0,KP_V*(v_tgt-states[0].vx)))
        u_cmd[0]=a0
        thr0,brk0=accel_to_driver(a0,acc_filt[0],states[0].vx)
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

        # ---- adaptive-h supervisor (same law as c6) -> supplies h to the strategy ----
        h_log={2:H0,3:H0}; hown_log={2:H0,3:H0}
        for vid in (2,3):
            pred_id=TOPOLOGY[vid][0]; ia=ia_now[pred_id]
            a=STEP/IA_EMA_TAU; ia_mean[vid]=(1-a)*ia_mean[vid]+a*ia
            ia_win[vid].append(ia); ia_peak=max(ia_win[vid]) if ia_win[vid] else ia
            if adapt:
                h_t=max(H0,min(HMAX,H0+KGAIN*(ia_mean[vid]-S0)))
                if ia_peak>PEAK_THRESH: h_t=HMAX
                dh=max(-c6.HDOT_DN*STEP,min(HDOT_MAX*STEP,h_t-h_cur[vid]))   # closing rate: c6.HDOT_DN (U4)
                h_cur[vid]+=dh
            else:
                h_cur[vid]=H0
            h_log[vid]=h_cur[vid]; hown_log[vid]=h_cur[vid]

        # ---- NEW STRATEGY control law (per follower) ----
        for vid in (2,3):
            i=IDX[vid]; pred_id,lead_id=TOPOLOGY[vid]
            pmsg=held.get(pred_id); lmsg=held.get(lead_id)
            a_des=float(ctrl[vid].compute(states[i], pmsg, lmsg, t, h_cur[vid]))
            hown_log[vid]=getattr(ctrl[vid],"last_h",None) or h_cur[vid]   # gap this law keeps (metrics only)
            a_des=max(-4.0,min(3.0,a_des))          # actuator clamp (safety authority stays here)
            u_cmd[i]=a_des                           # what sscacc_u runs broadcast
            # ---- actuator fault injection (Strategy 4): loss of DRIVE effectiveness ----
            a_app=a_des
            if vid==f_vid and f_t0<=t<f_t1 and a_des>0.0:
                a_app=f_rho*a_des                    # only drive/throttle authority is lost
            a_des_log[vid]=a_des
            thr,brk=accel_to_driver(a_app,acc_filt[i],states[i].vx)
            inputs_list[i]=make_inputs(thr,brk,lane_keep(last_y[i],last_yaw[i]))

        terrain.Synchronize(t)
        for i,hv in enumerate(hmmwvs): hv.Synchronize(t,inputs_list[i],terrain)
        if watch and frame%RENDER_EVERY==0:
            _viz.frame(t,states,inputs_list,held)
            vis.Synchronize(t,inputs_list[0]); vis.BeginScene(); vis.Render(); vis.EndScene()
            _viz.post(t)
        for hv in hmmwvs: hv.Advance(STEP)
        terrain.Advance(STEP)
        if watch: vis.Advance(STEP)
        system.DoStepDynamics(STEP)

        for i,hv in enumerate(hmmwvs):
            s=read_state(hv,VID[i],"leader" if i==0 else "follower",t,inputs_list[i])
            states[i]=s; last_y[i]=s.y; last_yaw[i]=s.yaw
            ar=s.acceleration if math.isfinite(s.acceleration) else acc_filt[i]
            acc_filt[i]=ACC_EMA*ar+(1.0-ACC_EMA)*acc_filt[i]
        if _ssm: _ssm.update(t,states)

        g12=states[0].x-states[1].x; g23=states[1].x-states[2].x
        if g12<VEHICLE_LENGTH or g23<VEHICLE_LENGTH: collision=True
        des2=STANDSTILL_DIST+h_log[2]*states[1].vx+VEHICLE_LENGTH
        des3=STANDSTILL_DIST+h_log[3]*states[2].vx+VEHICLE_LENGTH
        des2fx=STANDSTILL_DIST+TIME_GAP*states[1].vx+VEHICLE_LENGTH
        des3fx=STANDSTILL_DIST+TIME_GAP*states[2].vx+VEHICLE_LENGTH
        des3own=STANDSTILL_DIST+hown_log[3]*states[2].vx+VEHICLE_LENGTH
        if frame%LOG_EVERY_STEPS==0:
            LOG.append(dict(t=t,v_tgt=v_tgt,v1=states[0].vx,v2=states[1].vx,v3=states[2].vx,
                            gap12=g12,gap23=g23,gaperr2=g12-des2,gaperr3=g23-des3,
                            gaperr2fx=g12-des2fx,gaperr3fx=g23-des3fx,
                            ades2=a_des_log[2],ades3=a_des_log[3],
                            h2=h_log[2],h3=h_log[3],
                            infoage1_ms=ia_now[1]*1000.0,infoage2_ms=ia_now[2]*1000.0,
                            gaperr3own=g23-des3own,h3own=hown_log[3]))
        frame+=1

    # ---- metrics (identical definitions to c6.run_scenario) ----
    def col(n): return [r[n] for r in LOG]
    T=col("t"); V={1:col("v1"),2:col("v2"),3:col("v3")}; GE={2:col("gaperr2"),3:col("gaperr3")}
    base_idx=[k for k,tt in enumerate(T) if DIST_START-4.0<=tt<=DIST_START-0.5]
    mean=lambda xs: sum(xs)/len(xs) if xs else 0.0
    base_v={vid:mean([V[vid][k] for k in base_idx]) for vid in (1,2,3)}
    base_ge={vid:mean([GE[vid][k] for k in base_idx]) for vid in (2,3)}
    dist_idx=[k for k,tt in enumerate(T) if tt>=DIST_START]
    settle_idx=[k for k,tt in enumerate(T) if tt>=20.0]
    peak_dv={vid:max((abs(V[vid][k]-base_v[vid]) for k in dist_idx),default=0.0) for vid in (1,2,3)}
    Av32=peak_dv[3]/peak_dv[2] if peak_dv[2]>1e-6 else float('nan')
    Av21=peak_dv[2]/peak_dv[1] if peak_dv[1]>1e-6 else float('nan')
    W=c6._whole_window_metrics(T,V,LOG,_dists,None,mean)   # windows matching this seed's dips (see c6)
    def sp(vid):
        xs=[abs(GE[vid][k]) for k in settle_idx]
        return (mean(xs),math.sqrt(mean([x*x for x in xs])) if xs else 0.0,max(xs) if xs else 0.0)
    mae3,rms3,pk3=sp(3)
    frac_bad3=(sum(1 for k in settle_idx if abs(GE[3][k])>2.0)/len(settle_idx)) if settle_idx else 0.0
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

    pfx=f"multi_{strategy}_{int(delay*1000)}ms_{int(round(rate))}hz_{int(loss*100)}pct"
    fn=os.path.join(outdir,pfx+".csv")
    if write_csv:
        try:
            with open(fn,"w",newline="") as f:
                w=csv.DictWriter(f,fieldnames=list(LOG[0].keys())); w.writeheader(); w.writerows(LOG)
        except Exception as e:
            print(f"   [WARN] CSV not written: {e}")

    tx_saved_pct = 100.0*(1.0 - n_tx/n_opp) if n_opp else 0.0
    # fault-window V3 metrics (where the actuator loss actually bites)
    if f_vid:
        fwin=[k for k,tt in enumerate(T) if f_t0<=tt<=f_t1]
        gew=[GE[3][k] for k in fwin]
        rms_ge3_fault=math.sqrt(mean([g*g for g in gew])) if gew else float('nan')
        lag_max_fault=max(gew) if gew else float('nan')     # positive = fell behind predecessor
    else:
        rms_ge3_fault=float('nan'); lag_max_fault=float('nan')
    if _ssm: _ssm.report()
    return dict(mode=strategy,delay_ms=delay*1000,rate_hz=rate,loss_pct=loss*100,
                rms_ge3_fault=rms_ge3_fault,lag_max_fault=lag_max_fault,
                amp_v32=Av32,rms_ge3=rms3,peak_ge3=pk3,mean_ge3=mae3,frac_bad3=frac_bad3,
                rms_ge3_fx=rms3fx,peak_ge3_fx=pk3fx,mean_ge3_fx=mae3fx,
                min_gap23=min_gap23,max_gap23=max_gap23,rec_v3=rec(3),rms_ades3=rms_ades(3),
                info_age_ms=info_age_ms,info_age_max_ms=1000.0*info_age_max,
                h3_mean=h3_mean,h3_max=h3_max,collision=collision,
                n_tx=n_tx,n_opp=n_opp,tx_saved_pct=tx_saved_pct,csv=os.path.basename(fn),
                amp_v21=Av21,**W)


def run_any(strategy, delay, loss, rate, seed, outdir, watch=False, write_csv=True, fault=None):
    """Dispatch: baseline -> frozen c6; anything else -> run_new."""
    if strategy == "baseline":
        return c6.run_scenario("adaptive+dc", delay, loss, rate, seed, outdir, watch=watch, write_csv=write_csv)
    return run_new(strategy, delay, loss, rate, seed, outdir, watch=watch, write_csv=write_csv, fault=fault)


def arms(strategy):
    """Return (baseline_arm, strategy_arm, fault_spec) for a comparison.
    For 'ftc' the fair baseline is the frozen CACC under the SAME injected fault."""
    if strategy == "ftc":
        return ("cacc", "ftc", FAULT_SPEC)
    return ("baseline", strategy, None)


def fmt(x,nd=2):
    if x is None: return " n/a"
    if isinstance(x,float) and math.isnan(x): return " nan"
    return f"{x:.{nd}f}"


def compare_one(strategy, delay, loss, rate, seed, outdir, watch=False):
    base_arm, strat_arm, fspec = arms(strategy)
    if watch:                                     # M3 advisory on the strategy being compared (print-only)
        try:
            import rag_advisor
            rag_advisor.advise("strategy_" + strategy,
                               rag_advisor.Q_STRATEGY.get(strategy, rag_advisor.Q["degradation"]),
                               why=f"watching '{strategy}' vs baseline at {delay*1000:.0f} ms delay, "
                                   f"{loss*100:.0f}% loss")
        except Exception:
            pass
    blabel = "baseline" if base_arm == "baseline" else "CACC (faulted)"
    slabel = strategy + (" (faulted)" if fspec else "")
    if fspec:
        print(f"   [fault] V{fspec[0]} drive effectiveness -> {fspec[1]:.0%} over t=[{fspec[2]:.0f},{fspec[3]:.0f}]s")
    print(f"   {blabel:28s} ...", end="", flush=True)
    B=run_any(base_arm,delay,loss,rate,seed,outdir,watch=False,fault=fspec)
    print(f" gapErr {fmt(B['rms_ge3'])}m  minG {fmt(B['min_gap23'])}  vAmp {fmt(B['amp_v32'])}"
          f"  {'SAFE' if not B['collision'] else 'COLLISION'}")
    print(f"   {slabel:28s} ...", end="", flush=True)
    S=run_any(strat_arm,delay,loss,rate,seed,outdir,watch=watch,fault=fspec)
    print(f" gapErr {fmt(S['rms_ge3'])}m  minG {fmt(S['min_gap23'])}  vAmp {fmt(S['amp_v32'])}"
          f"  {'SAFE' if not S['collision'] else 'COLLISION'}")
    w=16; cols=[(blabel,B),(slabel,S)]
    print(f"\n  COMPARISON  (identical scenario; seed {seed})")
    print("  %-30s"%"metric" + "".join(f"{c:>{w}s}" for c,_ in cols))
    print("  "+"-"*(30+w*len(cols)))
    for name,k in [("velocity amp V3/V2","amp_v32"),("RMS gap err vs active h (m)","rms_ge3"),
                   ("peak gap err (m)","peak_ge3"),("frac time |gapErr3|>2m","frac_bad3"),
                   ("min gap V2-V3 (m)","min_gap23"),("max gap V2-V3 (m)","max_gap23"),
                   ("recovery V3 (s)","rec_v3"),("RMS a_des V3 (m/s2)","rms_ades3"),
                   ("mean time-gap h3 (s)","h3_mean"),
                   # 2026-11-28: windows that match this seed's dips (the rows above start at t = 34 s)
                   ("RMS gap err vs own h (m)","rms_ge3_own"),("  of which offset (m)","ge3_own_bias"),
                   ("mean h really kept (s)","h3_own_mean"),
                   ("string L2 gain V1->V2","l2_v21_w"),("string L2 gain V2->V3","l2_v32_w"),
                   ("min gap, whole run (m)","min_gap23_w"),("min TTC, whole run (s)","min_ttc_w")]:
        print("  %-30s"%name + "".join(f"{fmt(r.get(k)):>{w}s}" for _,r in cols))
    print("  "+"-"*(30+w*len(cols)))
    print(f"  info age mean/max: {fmt(B['info_age_ms'],0)}/{fmt(B['info_age_max_ms'],0)} ms")
    if "tx_saved_pct" in S and strategy == "event":
        print(f"  COMMS: {strategy} sent {S['n_tx']}/{S['n_opp']} messages "
              f"-> {fmt(S['tx_saved_pct'],1)}% fewer transmissions than periodic (baseline sends 100%)")
    if fspec:
        print(f"  FAULT WINDOW (t=[{fspec[2]:.0f},{fspec[3]:.0f}]s, V{fspec[0]} drive @ {fspec[1]:.0%}):")
        print(f"    RMS gap err V3:  CACC {fmt(B.get('rms_ge3_fault'))} m   FTC {fmt(S.get('rms_ge3_fault'))} m")
        print(f"    max lag V3:      CACC {fmt(B.get('lag_max_fault'))} m   FTC {fmt(S.get('lag_max_fault'))} m  (lower = recovered drive)")
    return {"baseline":B, strategy:S}


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--strategy",type=str,default="dmpc",choices=STRATEGIES+EXTRA_STRATEGIES)
    ap.add_argument("--delay",type=float,default=c6.DEF_DELAY*1000,help="ms")
    ap.add_argument("--loss",type=float,default=c6.DEF_LOSS*100,help="%%")
    ap.add_argument("--rate",type=float,default=c6.DEF_RATE,help="Hz")
    ap.add_argument("--seed",type=int,default=42)
    ap.add_argument("--watch",action="store_true")
    ap.add_argument("--sweep",action="store_true",help="across the CHRONO-7 condition matrix")
    ap.add_argument("--seeds",type=int,default=0,help="mini Monte-Carlo: paired baseline vs strategy over N seeds")
    ap.add_argument("--plain",action="store_true",help="watch without the new scenery / markers / labels")
    ap.add_argument("--stats",action="store_true",help="show Chrono's engine/gear stats panel")
    ap.add_argument("--shadows",action="store_true",help="EXPERIMENTAL Irrlicht shadow map")
    ap.add_argument("--no-panel",action="store_true",help="no sensor / V2V telemetry pop-up window")
    ap.add_argument("--record",metavar="DIR",default=None,help="save frames + telemetry for make_mp4.py")
    ap.add_argument("--record-every",type=int,default=1)
    args=ap.parse_args()
    _GFX.plain=args.plain; _GFX.stats=args.stats; _GFX.shadows=args.shadows; _GFX.no_panel=args.no_panel
    _GFX.record=args.record; _GFX.record_every=max(1,args.record_every)
    outdir=os.path.dirname(os.path.abspath(__file__))

    print("="*100)
    print(f"  MULTI-STRATEGY  baseline (frozen CACC) vs {args.strategy.upper()}   (src/ + c6 frozen)")
    print("="*100)

    if args.seeds and args.seeds>0:
        seeds=list(range(101,101+args.seeds))
        delay=args.delay/1000.0; loss=args.loss/100.0; rate=args.rate
        print(f"  mini Monte-Carlo: {args.seeds} seeds @ delay {delay*1000:.0f}ms rate {rate:.0f}Hz loss {loss*100:.0f}%")
        base_arm,strat_arm,fspec=arms(args.strategy)
        if fspec: print(f"  [fault] V{fspec[0]} drive -> {fspec[1]:.0%} over [{fspec[2]:.0f},{fspec[3]:.0f}]s (both arms)")
        # own-target RMS (the gap each law really keeps: differs for sscacc/marl), whole-run min gap and the
        # string-stability L2 gain (2026-11-28; see c6._whole_window_metrics); for FTC: where the fault bites
        mkey = "rms_ge3_fault" if fspec else "rms_ge3_own"
        import mc_utils as U
        db={"baseline":[], args.strategy:[]}; dg={"baseline":[], args.strategy:[]}; dl={"baseline":[], args.strategy:[]}
        coll={"baseline":0,args.strategy:0}
        pair=[]; pl=[]
        gw=lambda r: min(r["min_gap12_w"], r["min_gap23_w"])
        for sd in seeds:
            B=run_any(base_arm,delay,loss,rate,sd,outdir,write_csv=False,fault=fspec)
            S=run_any(strat_arm,delay,loss,rate,sd,outdir,write_csv=False,fault=fspec)
            db["baseline"].append(B[mkey]); db[args.strategy].append(S[mkey])
            dg["baseline"].append(gw(B)); dg[args.strategy].append(gw(S))
            dl["baseline"].append(B["l2_v21_w"]); dl[args.strategy].append(S["l2_v21_w"])
            coll["baseline"]+=int(B["collision"]); coll[args.strategy]+=int(S["collision"])
            if B[mkey] and B[mkey]>1e-9: pair.append(100.0*(B[mkey]-S[mkey])/B[mkey])
            if B["l2_v21_w"]==B["l2_v21_w"] and S["l2_v21_w"]==S["l2_v21_w"]: pl.append(S["l2_v21_w"]-B["l2_v21_w"])
            print(f"   seed {sd}: baseline {mkey} {fmt(B[mkey])}  {args.strategy} {fmt(S[mkey])}"
                  f"   minG {fmt(gw(B))}/{fmt(gw(S))}   L2 V1>V2 {fmt(B['l2_v21_w'],3)}/{fmt(S['l2_v21_w'],3)}")
        mean=U.mean
        print("  "+"-"*96)
        for k in ("baseline", args.strategy):
            print(f"  {k:10s} {mkey} {fmt(mean(db[k]))}  minGap(whole run) {fmt(mean(dg[k]))}  "
                  f"L2 V1>V2 {fmt(mean(dl[k]),3)}  coll {coll[k]}/{len(seeds)}")
        lo,hi=U.ci95(pair); lo2,hi2=U.ci95(pl)
        print(f"  -> {args.strategy} {mkey} improvement vs baseline: {fmt(mean(pair),1)}% "
              f"[95% CI {fmt(lo,1)}, {fmt(hi,1)}] (paired, n={len(pair)})")
        print(f"  -> string-stability L2 V1>V2 difference: {fmt(mean(pl),3)} [95% CI {fmt(lo2,3)}, {fmt(hi2,3)}] "
              f"(negative = {args.strategy} attenuates more)")
        print("="*100); return 0

    if not args.sweep:
        delay=args.delay/1000.0; loss=args.loss/100.0; rate=args.rate
        print(f"  single condition: delay {delay*1000:.0f} ms, loss {loss*100:.0f}%, rate {rate:.0f} Hz")
        compare_one(args.strategy,delay,loss,rate,args.seed,outdir,watch=args.watch)
        print("="*100); return 0

    print(f"  matrix ({len(CHRONO7_CASES)} conditions).  B=baseline  S={args.strategy}")
    print("  "+"-"*96)
    print("  %-10s %-11s | %-13s | %-13s | %-13s"%("case","link","RMS gapErr","min gap","vel amp"))
    print("  %-10s %-11s | %6s %6s | %6s %6s | %6s %6s"%("","","B","S","B","S","B","S"))
    print("  "+"-"*96)
    base_arm,strat_arm,fspec=arms(args.strategy)
    if fspec: print(f"  [fault] V{fspec[0]} drive -> {fspec[1]:.0%} over [{fspec[2]:.0f},{fspec[3]:.0f}]s (both arms)")
    rows=[]
    for (name,delay,loss,rate) in CHRONO7_CASES:
        B=run_any(base_arm,delay,loss,rate,args.seed,outdir,write_csv=False,fault=fspec)
        S=run_any(strat_arm,delay,loss,rate,args.seed,outdir,write_csv=True,fault=fspec)
        link=f"{delay*1000:.0f}ms/{rate:.0f}Hz"
        print("  %-10s %-11s | %6s %6s | %6s %6s | %6s %6s"%(
            name,link,fmt(B["rms_ge3"]),fmt(S["rms_ge3"]),
            fmt(B["min_gap23"]),fmt(S["min_gap23"]),fmt(B["amp_v32"]),fmt(S["amp_v32"])))
        row=dict(case=name,delay_ms=delay*1000,rate_hz=rate,loss_pct=loss*100)
        for tag,r in (("base",B),(args.strategy,S)):
            for k in ("rms_ge3","peak_ge3","frac_bad3","min_gap23","max_gap23","amp_v32","rec_v3","h3_mean","collision",
                      "rms_ge3_own","ge3_own_bias","h3_own_mean","min_gap12_w","min_gap23_w","min_ttc_w",
                      "l2_v21_w","l2_v32_w"):
                row[f"{k}_{tag}"]=r.get(k)
        rows.append(row)
    print("  "+"-"*96)
    print("  (min gap / vel amp above: legacy windows from t = 34 s; the CSV also has whole-run min gaps and the")
    print("   string-stability L2 gains, and the RMS gap error against the time gap each law really kept)")
    import mc_utils as U
    scsv=U.safe_output(os.path.join(outdir,f"multistrategy_{args.strategy}_sweep.csv"))
    try:
        with open(scsv,"w",newline="") as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
        print(f"  summary CSV: {os.path.basename(scsv)}")
    except Exception as e:
        print(f"  [WARN] CSV: {e}")
    print("="*100); return 0


if __name__=="__main__":
    try: sys.exit(main())
    except Exception:
        print("[FAIL] runtime"); print(traceback.format_exc()); sys.exit(1)