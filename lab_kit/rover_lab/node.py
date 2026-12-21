"""
node.py - the 10 Hz loop of one rover (plan Part B), used by rover_main.py on the Pis and by sil/sil_platoon.py.

  ESP32 T:1001 -> OdometryState (x, v, a), gyro yaw        LiDAR -> clear gap (T4b calibration), valid, age, new
  V2V (V2VLink, seeded receive-side DisturbanceInjector from START)  -> predecessor / leader messages
  follower: FollowerController.step (strategy, adaptive h, delay compensation, ACC fallback v1/v3, envelope) -> a_des
  leader / solo: Profile -> speed target (LeaderController, link-aware cap) or a direct a_des / PWM (test profiles)
  AccelToPWM -> desired PWM -> P4 slew limit -> SafetyCore (final authority) -> heading hold -> T:11 L/R
  V2V send (own state + platoon state) -> RunLogger row (one per cycle) -> live status to the laptop

Phases: GATE (start-up checks, motors held at 0) -> STANDBY (READY, waiting for START) -> RUN -> DONE or STOP.
Exit codes: 0 done, 2 stopped by the safety layer, 3 start gate failed, 4 aborted (operator / exception / no START).
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import platform
import statistics
import subprocess
import threading
import time
import traceback
from dataclasses import asdict, dataclass, field, replace
from typing import Dict, List, Optional, Tuple

import platoonx_ctrl as P

from .clock import TimeServer, choose_clock
from .config import HZ, ORDER, RoverConfig
from .esp32 import battery_voltage, ticks, tilt_deg
from .fault_monitor import LiftMonitor
from .heading import YawIntegral, apply_yaw_hold, update_yaw_deg
from .join import JoinAdmitter, JoinCandidate
from .road_events import RoadEvents
from .operator import OperatorChannel
from .profiles import Profile
from .rawlog import archive_previous, close_run_recorders, open_run_recorders
from .safety import SafetyCore, SafetyInputs
from .topology import Announcement, ElectionAgent, promoted_lane_end

EXIT_DONE, EXIT_SAFETY, EXIT_GATE, EXIT_ABORT = 0, 2, 3, 4
SW_FAULTS = ("lidar_freeze", "esp_freeze", "loop_stall", "battery_low", "v2v_mute")
KIT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


@dataclass
class RunSpec:
    rover: str = "R1"
    run_id: str = "test"
    stage: str = ""
    cond: str = ""
    strategy: str = "baseline"
    config: str = "rover_v3"            # rover (original switching) | rover_v3 (refined '+acc3' switching)
    adaptive: bool = True
    comp: bool = True
    envelope: bool = True
    fallback: bool = True
    h0: float = 0.5
    d0: float = 0.90
    solo: bool = False
    profile: str = "cruise"
    v_cruise: float = 0.22
    distance: float = 3.5
    duration: float = 60.0
    dip_at: float = 6.0
    dip_v: float = 0.10
    dip_hold: float = 2.0
    brake_at: float = 8.0
    brake_decel: float = -0.60
    hold_pwm: int = 40
    pwm_levels: List[int] = field(default_factory=lambda: [30, 45, 60, 75, 90])
    step_s: float = 3.0
    inj_delay: float = 0.0
    inj_jitter: float = 0.0
    inj_loss: float = 0.0
    inj_burst: Tuple[float, float] = (0.0, 1.0)
    inj_keep: int = 1
    inj_blackouts: List[Tuple[float, float]] = field(default_factory=list)
    inj_schedule: List[Tuple[float, float]] = field(default_factory=list)
    seed: int = 0
    fault: str = "none"                 # T8, leader only: pos | vel
    fault_start: float = 8.0
    fault_len: float = 6.0
    fault_size: Optional[float] = None
    sw_faults: List[Tuple[str, float]] = field(default_factory=list)
    initial_gap: float = 0.90
    gap_tol: float = 0.15
    clock: str = "auto"
    heartbeat: bool = True
    tilt_guard: bool = False
    lidar_required: bool = True
    min_battery: Optional[float] = None
    start_battery: Optional[float] = None
    autostart: Optional[float] = None
    start_timeout: float = 600.0
    gate_timeout: float = 30.0
    log_dir: str = "logs"
    quiet: bool = False
    event_eps_v: float = 0.02
    event_eps_a: float = 0.03
    event_silence: float = 0.30
    hdot_max: Optional[float] = None    # 2026-12-07 (W2): adaptive-gap rate limit (s/s); None = params default 0.2
    envelope_start: str = "legacy"      # 2026-12-07: "first-msg" = leader grades its link only after the first message
    # 2026-12-14 (Group C, add-on, OFF by default): leader election (topology.py) and sender-side V2V mute windows
    election: bool = False
    mute_windows: List[Tuple[float, float]] = field(default_factory=list)   # (t_run, duration); duration <= 0: to end
    # 2026-12-21 (Group C option, OFF by default): integral part of the heading hold (heading.YawIntegral)
    yaw_ki: float = 0.0                 # PWM per (deg * s); 0 = P-only hold exactly as before
    yaw_i_max: float = 8.0              # PWM, limit of the I trim
    # 2026-12-21 (Group C scenario 9A, OFF by default): lift-fault monitor (fault_monitor.LiftMonitor, followers only)
    lift_monitor: bool = False
    # 2026-12-21 (Group C scenarios 7 / 2, OFF by default): platoon order front to back (empty = R1, R2, R3 as before)
    # and the join handshake role ("off", "candidate": join at the rear, "admit": the leader answers join requests)
    order: List[str] = field(default_factory=list)
    join: str = "off"
    # 2026-12-21 (Group C road events, OFF by default): the leader's policy for a stop line, a speed zone and a box
    road_events: str = "off"            # "off" | "rule" (rule-aware) | "scripted" (the current leader, logged as such)

    @property
    def injecting(self) -> bool:
        return bool(self.inj_delay or self.inj_jitter or self.inj_loss or self.inj_burst[0] > 0 or self.inj_keep > 1
                    or self.inj_blackouts or self.inj_schedule)


def build_params(spec: RunSpec, rcfg: RoverConfig) -> P.PlatoonParams:
    base = P.ROVER_V3 if spec.config == "rover_v3" else P.ROVER
    p = replace(base, d0=spec.d0, h0=spec.h0, cruise_speed=spec.v_cruise, use_adaptive_gap=spec.adaptive,
                use_envelope=(spec.envelope and not spec.solo), use_fallback=spec.fallback, use_delay_comp=spec.comp,
                leader_wait_first_msg=(spec.envelope_start == "first-msg"))
    if spec.strategy == "sscacc" and p.ss_cfg is None:
        p = replace(p, ss_cfg=P.SSCACCConfig.rover())
    if spec.hdot_max is not None:                 # 2026-12-07 (W2): headway switching test; default unchanged
        p = replace(p, hdot_max=float(spec.hdot_max))
    return p


def code_hash() -> dict:
    """git commit if the kit is a git checkout, plus a content hash of the code that runs (always)."""
    h = hashlib.sha1()
    for sub in ("platoonx_ctrl", "rover_lab"):
        d = os.path.join(KIT, sub)
        for fn in sorted(os.listdir(d)) if os.path.isdir(d) else []:
            if fn.endswith((".py", ".json")) and fn != "rover_calib.json":
                with open(os.path.join(d, fn), "rb") as fh:
                    h.update(fn.encode() + fh.read())
    git = ""
    try:
        git = subprocess.run(["git", "-C", KIT, "rev-parse", "--short", "HEAD"], capture_output=True, text=True,
                             timeout=1.0).stdout.strip()
    except Exception:
        pass
    return dict(code_sha1=h.hexdigest()[:12], git=git or None)


def wifi_info() -> dict:
    try:
        out = subprocess.run(["iw", "dev", "wlan0", "link"], capture_output=True, text=True, timeout=1.0).stdout
    except Exception:
        return {}
    d = {}
    for line in out.splitlines():
        s = line.strip()
        if s.startswith("SSID:"):
            d["ssid"] = s.split(":", 1)[1].strip()
        elif s.startswith("freq:"):
            d["freq_mhz"] = s.split(":", 1)[1].strip()
        elif s.startswith("signal:"):
            d["signal_dbm"] = s.split(":", 1)[1].strip()
        elif s.startswith("Connected to"):
            d["ap"] = s.split()[2]
        elif s.startswith("tx bitrate:"):
            d["tx_bitrate"] = s.split(":", 1)[1].strip()
    return d


class RoverNode:
    def __init__(self, spec: RunSpec, rcfg: RoverConfig, esp, lidar, peer_cfgs: Dict[str, RoverConfig],
                 bind_ip: str = "0.0.0.0", print_fn=print, leader_ip: Optional[str] = None) -> None:
        self.spec, self.cfg = spec, rcfg
        self.esp, self.lidar = esp, lidar
        self.peers = peer_cfgs
        self.bind_ip = bind_ip
        self._print = print_fn
        self.name, self.me = rcfg.name, rcfg.id
        # Platoon order front to back (2026-12-21, Group C --order; default R1, R2, R3 = ids 0, 1, 2 as before)
        ids = {c.name: c.id for c in peer_cfgs.values()}
        ids[self.name] = self.me
        order = list(spec.order) or [n for n in ORDER if n in ids]
        if spec.order and (sorted(order) != sorted(ids) or (spec.election and order != [n for n in ORDER if n in ids])):
            raise ValueError(f"--order {','.join(order)}: must list the platoon's rovers {sorted(ids)} once each and "
                             f"cannot be combined with --election")
        pos = order.index(self.name)
        self.order_ids = [ids[n] for n in order]
        self._behind_ids = self.order_ids[pos + 1:]
        self._first_fol = self.order_ids[1] if len(self.order_ids) > 1 else None
        self.role = "solo" if spec.solo else ("leader" if pos == 0 else "follower")
        self.pred_id = self.order_ids[pos - 1] if self.role == "follower" else None
        lead = next((c for c in peer_cfgs.values() if c.name == order[0]), None)
        self.leader_addr = (leader_ip or (lead.ip if lead else rcfg.ip), (lead.time_port if lead else rcfg.time_port))
        s = rcfg.safety
        if spec.min_battery is not None:
            s.battery_min_v = spec.min_battery
        if spec.start_battery is not None:
            s.battery_start_v = spec.start_battery
        self.safety = SafetyCore(s)
        self.params = build_params(spec, rcfg)
        self.ready_evt = threading.Event()
        self.result: Optional[dict] = None
        self.op = None
        self.link = None
        self.tserver = None
        self.clock = None
        self.logger = None
        self.raw_recs: Dict[str, object] = {}
        self.raw_info: Dict[str, dict] = {}
        self.events: List[dict] = []
        self.seq = 0
        self.yaw = 0.0
        self._last_mono = None
        self._last_lidar_stamp = None
        self._pwm_prev = 0
        self._frozen: Dict[str, tuple] = {}
        self._stalled = False
        self._estop_t = None
        self.stats = dict(cycles=0, overruns=0, tx=0, tx_opp=0, max_period=0.0)
        self._loop_ms: List[float] = []
        self._min_gap = math.inf
        self._phase = "GATE"
        # Group C election state (stays at these values when spec.election is off: leader = R1, nobody promoted)
        self.leader_id = self.order_ids[0]
        self.elect: Optional[ElectionAgent] = None
        self.promoted = False
        self.lead_profile: Optional[Profile] = None
        # Group C heading option (None when --yaw-ki is 0: the hold is the P-only P4 function, nothing logged)
        self.yaw_i: Optional[YawIntegral] = (YawIntegral(spec.yaw_ki, spec.yaw_i_max) if spec.yaw_ki > 0 else None)
        # Group C lift monitor (None when --lift-monitor is off: nothing computed, nothing logged)
        self.lift: Optional[LiftMonitor] = LiftMonitor() if spec.lift_monitor else None
        # Group C join handshake (None when --join is off; candidate = follower joining at the rear, admit = leader)
        self.jcand = JoinCandidate(self.me) if (spec.join == "candidate" and self.role == "follower") else None
        self.jadm = (JoinAdmitter(self.me, platoon_size=len(self.order_ids))
                     if (spec.join == "admit" and self.role == "leader") else None)
        self._join_extra: dict = {}
        # Group C road events (leader only; None when --road-events is off)
        self.road: Optional[RoadEvents] = (RoadEvents(spec.road_events)
                                           if (spec.road_events in ("rule", "scripted") and self.role == "leader")
                                           else None)

    # ------------------------------------------------------------------------------------------------ utilities
    def log(self, *a) -> None:
        if not self.spec.quiet:
            self._print(f"[{self.name}] " + " ".join(str(x) for x in a), flush=True)

    def _event(self, ev: str, **kw) -> None:
        self.events.append(dict(t=round(time.monotonic(), 3), event=ev, **kw))

    def _estop_now(self, info: dict) -> float:
        """Called from the operator thread: motors to 0 immediately, then latch."""
        self.esp.drive(0, 0)
        t = time.monotonic()
        self.safety.latch("OPERATOR_ESTOP", t)
        self._estop_t = t
        return t

    def _active_faults(self, t_run: Optional[float]) -> set:
        if t_run is None:
            return set()
        return {k for k, t in self.spec.sw_faults if t_run >= t}

    def _msg(self, sid: Optional[int], now: float):
        if self.link is None or sid is None:
            return None
        m = self.link.latest(sid)
        if m is not None and self.clock.mode == "arrival":
            ta = self.link.arrival_time(sid)
            if ta is not None:
                m = P.V2VMessage(m.sender_id, m.sequence_number, ta, m.x, m.velocity, m.acceleration)
        return m

    def _st(self, sid: int, now: float, fresh: float = 2.0) -> str:
        if self.link is None:
            return ""
        m = self._msg(sid, now)
        if m is None or P.info_age(m, now) > fresh:
            return ""
        return str(self.link.latest_extra(sid).get("st", ""))

    # ------------------------------------------------------------------------------------------------ lifecycle
    def run(self) -> int:
        code = EXIT_ABORT
        why = ""
        try:
            code, why = self._run()
        except KeyboardInterrupt:
            why = "KEYBOARD_INTERRUPT"
            self.safety.latch(why, time.monotonic())
        except Exception as e:                                   # never leave the motors running
            why = f"EXCEPTION {e!r}"
            self.safety.latch(why, time.monotonic())
            self.log("ERROR", why)
            self.log(traceback.format_exc())
        finally:
            self._shutdown(code, why)
        return code

    def _shutdown(self, code: int, why: str) -> None:
        try:
            self.esp.stop()
        except Exception:
            pass
        try:
            self.raw_info = close_run_recorders(self.raw_recs, dict(esp32=self.esp, lidar=self.lidar))
        except Exception as e:
            self.log("could not close the raw sensor files:", e)
        summ = self._summary(code, why)
        self.result = summ
        try:
            if self.logger is not None:
                self.logger.close()
                with open(os.path.join(self.spec.log_dir, f"{self.spec.run_id}_{self.name}_summary.json"), "w") as fh:
                    json.dump(summ, fh, indent=1, default=str)
        except Exception as e:
            self.log("could not write the summary:", e)
        for obj in (self.link, self.op, self.tserver, self.clock):
            try:
                if obj is not None:
                    obj.close()
            except Exception:
                pass
        for obj in (self.lidar, self.esp):
            try:
                (obj.stop if obj is self.lidar else obj.close)()
            except Exception:
                pass
        self.ready_evt.set()
        self._print("SUMMARY " + json.dumps(summ, default=str), flush=True)

    # ------------------------------------------------------------------------------------------------ gate
    def _measure_gyro_bias(self, seed: List[float], window: float = 0.6, need: int = 12,
                           t_max: float = 1.2) -> Tuple[float, str]:
        """P5's stationary gyro calibration, at the end of the gate (wheels stopped, before READY): one gz sample per
        new T:1001 packet for at least 0.6 s and 12 samples (at most 1.2 s), median. Falls back to the gate-loop
        samples (>= 5), then to the configured bias. (2026-12-01: the gate loop alone usually passed after 3-4
        cycles, i.e. with < 5 samples, so the configured bias was used.)"""
        samples: List[float] = []
        t_last = -math.inf
        t0 = time.monotonic()
        while time.monotonic() - t0 < t_max and (time.monotonic() - t0 < window or len(samples) < need):
            if self.op.estop:
                break
            tel, age = self.esp.latest()
            t_arr = (time.monotonic() - age) if math.isfinite(age) else None
            g = tel.get("gz") if isinstance(tel, dict) else None
            if (t_arr is not None and t_arr > t_last + 0.005 and isinstance(g, (int, float))
                    and not isinstance(g, bool) and math.isfinite(g)):
                t_last = t_arr
                samples.append(float(g))
            time.sleep(0.02)
        if len(samples) >= 5:
            return statistics.median(samples), f"gate window ({len(samples)} samples)"
        if len(seed) >= 5:
            return sum(seed) / len(seed), f"gate loop ({len(seed)} samples)"
        return self.cfg.gyro_bias, "config"

    def _gate(self) -> Tuple[bool, str]:
        spec, sc = self.spec, self.cfg.safety
        if not self.esp.start():
            return False, "no ESP32 T:1001 telemetry (port, baud, feedback stream?)"
        try:
            if not self.lidar.start() and spec.lidar_required:
                return False, "no LiDAR scans"
        except Exception as e:
            if spec.lidar_required:
                return False, f"LiDAR: {e}"
        self.clock = choose_clock(spec.clock, self.role in ("leader", "solo"), self.leader_addr, self.log)
        if self.role != "solo":
            self.link = P.V2VLink(self.me, self.cfg.v2v_port, bind_ip=self.bind_ip,
                                  downstream=[(c.ip, c.v2v_port) for c in self.peers.values()])
        t0 = time.monotonic()
        gaps, batts, gzs = [], [], []
        why = "waiting"
        while time.monotonic() - t0 < spec.gate_timeout:
            if self.op.estop:
                return False, "E-stop during start-up"
            self.esp.drive(0, 0)
            tel, age = self.esp.latest()
            lid = self.lidar.read()
            now = self.clock.now()
            if self.link is not None:
                self.link.poll(now)
            b = battery_voltage(tel)
            if b is not None:
                batts = (batts + [b])[-10:]
            if isinstance(tel, dict) and isinstance(tel.get("gz"), (int, float)) and not isinstance(tel.get("gz"), bool) and math.isfinite(float(tel["gz"])):
                gzs = (gzs + [float(tel["gz"])])[-20:]
            if tel is None or age > sc.esp_timeout or ticks(tel) is None:
                why = f"ESP32 telemetry (age {age:.2f} s)"
            elif len(batts) < 3:
                why = "battery samples"
            elif statistics.median(batts) < sc.battery_start_v:
                why = (f"battery {statistics.median(batts):.2f} V < start gate {sc.battery_start_v:.2f} V "
                       f"(charge it; --start-battery to override on the bench)")
            elif spec.lidar_required and (not lid.valid or lid.age > sc.lidar_stale):
                why = "LiDAR forward return (valid, fresh)"
            else:
                g = None
                if lid.valid and lid.gap is not None:
                    g = (lid.gap - self.cfg.hw.lidar_offset_m) / self.cfg.hw.lidar_scale
                    gaps = (gaps + [g])[-5:]
                if self.role in ("leader", "solo"):
                    self._live_gyro_bias, self._gyro_bias_src = self._measure_gyro_bias(gzs)
                    self.x0, self.gap0 = 0.0, (statistics.median(gaps) if gaps else None)
                    return True, "ok"
                pm = self._msg(self.pred_id, now)
                st = self.link.latest_extra(self.pred_id).get("st") if pm is not None else None
                if pm is None or P.info_age(pm, now) > 0.5 or st not in ("READY", "RUN"):
                    why = f"V2V from the predecessor (R{self.pred_id + 1}) with a start position"
                elif len(gaps) < 5:
                    why = "LiDAR gap samples"
                else:
                    g0 = statistics.median(gaps)
                    if abs(g0 - spec.initial_gap) > spec.gap_tol:
                        why = (f"start gap {g0:.3f} m is not {spec.initial_gap:.2f} +- {spec.gap_tol:.2f} m "
                               f"(re-place the rover)")
                    else:
                        self._live_gyro_bias, self._gyro_bias_src = self._measure_gyro_bias(gzs)
                        self.x0, self.gap0 = pm.x - g0, g0
                        return True, "ok"
            time.sleep(1.0 / HZ)
        return False, why

    # ------------------------------------------------------------------------------------------------ main
    def _run(self) -> Tuple[int, str]:
        spec, cfg = self.spec, self.cfg
        self.op = OperatorChannel(self.name, cfg.op_port, cfg.status_port, bind_ip=self.bind_ip,
                                  on_estop=self._estop_now, run_id=spec.run_id)
        if self.role == "leader":
            self.tserver = TimeServer(cfg.time_port, bind_ip=self.bind_ip)
        self.log(f"run {spec.run_id}: role {self.role}, strategy {spec.strategy}, profile {spec.profile}")
        ok, why = self._gate()
        if not ok:
            self.log("START GATE FAILED:", why)
            return EXIT_GATE, f"START_GATE: {why}"
        dc = cfg.drive
        self.odo = P.OdometryState(cfg.cpm, x0=self.x0)
        self.drive = P.AccelToPWM(pwm_per_mps=dc.pwm_per_mps, pwm_deadband=dc.pwm_deadband, kp=dc.pi_kp,
                                  ki=dc.pi_ki, v_max=dc.v_max, max_pwm=dc.max_pwm)
        self.fctrl = P.FollowerController(self.params, spec.strategy) if self.role == "follower" else None
        self.lctrl = P.LeaderController(self.params) if self.role in ("leader", "solo") else None
        self.trigger = (P.EventTrigger(spec.event_eps_v, spec.event_eps_a, spec.event_silence)
                        if spec.strategy == "event" and self.role != "solo" else None)
        self.ff_cmd = spec.strategy == "sscacc" and self.params.ss_cfg is not None and self.params.ss_cfg.mode == "u"
        self.profile = Profile(spec.profile, v_cruise=spec.v_cruise, distance=spec.distance, dip_at=spec.dip_at,
                               dip_v=spec.dip_v, dip_hold=spec.dip_hold, brake_at=spec.brake_at,
                               brake_decel=spec.brake_decel, hold_pwm=spec.hold_pwm, pwm_levels=spec.pwm_levels,
                               step_s=spec.step_s, seed=spec.seed, duration=spec.duration)
        self.inj = None
        # 2026-12-07: the leader also degrades what it RECEIVES when its own command line has injection options
        # (plan P7: the link-aware speed cap of the leader needs the degraded link, as in the simulation). The plans
        # that inject only on the followers (P6, P8, P9NL) give the leader no such options: unchanged for them.
        if spec.injecting and self.role in ("follower", "leader"):
            self.inj = P.DisturbanceInjector(seed=spec.seed, delay=spec.inj_delay, jitter=spec.inj_jitter,
                                             loss=spec.inj_loss, burst_p_enter=spec.inj_burst[0],
                                             burst_p_exit=spec.inj_burst[1], keep_every=spec.inj_keep,
                                             blackouts=spec.inj_blackouts, delay_schedule=spec.inj_schedule)
        tel, _ = self.esp.latest()
        self.tick0 = ticks(tel)
        self.batt0 = battery_voltage(tel)
        os.makedirs(spec.log_dir, exist_ok=True)
        meta = dict(spec=asdict(spec), rover=cfg.to_dict(), params=asdict(self.params), role=self.role,
                    injector=self.inj.profile() if self.inj else None, clock=self.clock.info(), wifi=wifi_info(),
                    code=code_hash(), host=platform.node(), python=platform.python_version(), x0=self.x0,
                    gap0=self.gap0, ticks0=self.tick0, battery_start_v=self.batt0, esp32_rate_hz=self.esp.rate_hz(),
                    lidar=dict(backend=cfg.hw.lidar_backend, port=getattr(self.lidar, "port", None)))
        base = f"{spec.run_id}_{self.name}"
        moved = archive_previous(spec.log_dir, base)          # a repeated run id never overwrites an earlier attempt
        if moved:
            self.log(f"earlier attempt of {base} kept in {os.path.dirname(moved[0])}")
        self.raw_recs = open_run_recorders(spec.log_dir, base, dict(esp32=self.esp, lidar=self.lidar))
        meta["raw_files"] = {k: os.path.basename(r.path) for k, r in self.raw_recs.items()}
        if spec.election and self.role != "solo":
            self.elect = ElectionAgent(self.me, [c.id for c in self.peers.values()])
            meta["election"] = dict(lost_after_s=self.elect.cfg.lost_after, miss_threshold=self.elect.cfg.miss_threshold,
                                    period_s=self.elect.cfg.period)
        extra_cols = (("leader_id", "epoch", "elect") if self.elect is not None else ()) + \
                     (("yaw_i",) if self.yaw_i is not None else ()) + \
                     (("lift_r",) if self.lift is not None else ()) + \
                     (("join",) if (self.jcand is not None or self.jadm is not None) else ()) + \
                     (("road",) if self.road is not None else ())
        self.logger = (P.RunLogger(os.path.join(spec.log_dir, base), meta=meta, extra_columns=extra_cols)
                       if extra_cols else P.RunLogger(os.path.join(spec.log_dir, base), meta=meta))
        self.log(f"READY x0={self.x0:+.3f} m, start gap {self.gap0 if self.gap0 is None else round(self.gap0, 3)} m, "
                 f"battery {self.batt0} V, clock {self.clock.mode}")
        self._print(f"READY {self.name} {spec.run_id}", flush=True)
        self.ready_evt.set()

        # ---------------- STANDBY until START (operator), the predecessor running, or --autostart
        t_ready = time.monotonic()
        next_t = time.monotonic()
        last_warn = 0.0
        gz_win: List[float] = []                  # fresh gyro-z samples while standing still (bias used at START)
        t_gz = -math.inf
        self._phase = "STANDBY"
        while True:
            self._cycle("STANDBY", None)
            tel_s, age_s = self.esp.latest()
            t_arr = (time.monotonic() - age_s) if math.isfinite(age_s) else None
            g_s = tel_s.get("gz") if isinstance(tel_s, dict) else None
            if (t_arr is not None and t_arr > t_gz + 0.005 and age_s <= cfg.safety.esp_timeout
                    and isinstance(g_s, (int, float)) and not isinstance(g_s, bool) and math.isfinite(g_s)):
                t_gz = t_arr                      # one sample per cycle that sees a new T:1001 packet; last 40 (~4 s)
                gz_win = (gz_win + [float(g_s)])[-40:]
            if self.safety.latched:
                return self._linger("STOP"), self.safety.latch_reason
            started = self.op.start_evt.is_set() or (spec.autostart is not None and
                                                     time.monotonic() - t_ready >= spec.autostart)
            if self.role == "follower" and self._st(self.pred_id, self.clock.now()) == "RUN":
                started = True
            hb_ok = (not spec.heartbeat) or self.op.hb_age() <= cfg.safety.hb_timeout
            if started and hb_ok:
                break
            if started and not hb_ok and time.monotonic() - last_warn > 2.0:
                last_warn = time.monotonic()
                self.log("START received but no operator heartbeat - arm the GUI / orchestrator (or --heartbeat off)")
            if time.monotonic() - t_ready > spec.start_timeout:
                return EXIT_ABORT, "NO_START"
            next_t = self._sleep(next_t)

        # ---------------- RUN
        # Heading hold starts from the heading at START (2026-12-01). With the 0.15 deg/s gyro deadband a bias error
        # above ~2.5 LSB integrates while the rover waits in STANDBY, and the rover would steer that phantom heading
        # off at START. So: bias = the gate calibration, refined by the last ~4 s of STANDBY samples when STANDBY
        # was long enough (>= 10 samples), and yaw = 0 at START.
        bias_src = getattr(self, "_gyro_bias_src", "config")
        if len(gz_win) >= 10:
            self._live_gyro_bias = statistics.median(gz_win)
            bias_src = f"standby ({len(gz_win)} samples)"
        yaw_standby = self.yaw
        self.yaw = 0.0
        if self.yaw_i is not None:
            self.yaw_i.reset()
        self.t_start = time.monotonic()
        if self.link is not None:
            self.link.t_run0 = self.clock.now()
            self.link.injector = self.inj
        self._event("START", via=("operator" if self.op.start_evt.is_set() else "upstream/autostart"),
                    gyro_bias=round(getattr(self, "_live_gyro_bias", cfg.gyro_bias), 3), gyro_bias_src=bias_src,
                    yaw_standby_deg=round(yaw_standby, 2))
        self.log("RUN")
        self._phase = "RUN"
        still_since = None
        while True:
            t_run = time.monotonic() - self.t_start
            row = self._cycle("RUN", t_run)
            if self.safety.latched:
                self._event("STOP", reason=self.safety.latch_reason)
                return self._linger("STOP"), self.safety.latch_reason
            if self.role in ("leader", "solo"):
                if (self._profile().finished(self.odo.v, time.monotonic())
                        or (self.road is not None and self.road.finished)):     # rule-aware stop behind the box
                    break
            else:
                ld = self._st(self.leader_id, self.clock.now())
                pd = self._st(self.pred_id, self.clock.now())
                if "DONE" in (ld, pd) or t_run > spec.duration + 15.0:
                    if abs(self.odo.v) < 0.01:
                        still_since = still_since or time.monotonic()
                        if time.monotonic() - still_since > 1.5:
                            break
                    else:
                        still_since = None
            if t_run > spec.duration + 30.0:
                self.safety.latch("RUN_DURATION_EXCEEDED", time.monotonic())
            if row is not None and int(t_run * HZ) % 10 == 0:
                self.log(self._status_line(row))
            next_t = self._sleep(next_t)
        self._event("DONE")
        return self._linger("DONE"), "DONE"

    def _profile(self) -> Profile:
        """The motion profile in force: the run's own, or the promoted leader's (Group C election)."""
        return self.lead_profile if self.promoted and self.lead_profile is not None else self.profile

    def _muted(self, t_run: Optional[float]) -> bool:
        """Group C: sender-side V2V mute windows (scenario 1 / 5 dropout, scenario 6 flapping). Off by default."""
        if t_run is None or not self.spec.mute_windows:
            return False
        return any(t_run >= t0 and (d <= 0 or t_run < t0 + d) for t0, d in self.spec.mute_windows)

    def _election_step(self, now: float, t_run: Optional[float], lidar_ok: bool) -> str:
        """Group C: one election update per RUN cycle (only when spec.election is on). Returns the event name."""
        if self.elect is None or t_run is None or self.safety.latched or self.link is None:
            return ""
        ann = {}
        for c in self.peers.values():
            if self.link.latest(c.id) is not None:
                ex = self.link.latest_extra(c.id)
                ldr = ex.get("ldr")
                ann[c.id] = Announcement(int(ex.get("epoch", 0) or 0), int(ldr) if ldr is not None else None)
        d = self.elect.update(lambda i: self.link.receive_age(i, now), ann, lidar_ok=lidar_ok)
        if d.event == "NONE":
            return ""
        info = dict(d.detail)                       # detail keys never override the three fields below
        info.update(event_t_run=round(t_run, 3), new_leader=f"R{d.leader_id + 1}", epoch=d.epoch)
        info.pop("event", None)
        info.pop("t", None)
        if d.event == "PROMOTE":
            self.role = "leader"
            self.leader_id = self.me
            self.promoted = True
            self.link.epoch = d.epoch
            if self.lctrl is None:
                self.lctrl = P.LeaderController(self.params)
            s = self.spec
            self.lead_profile = Profile("cruise", v_cruise=s.v_cruise,
                                        distance=promoted_lane_end(s.distance, self.me, s.d0),
                                        duration=s.duration)
            info["lane_end_m"] = round(self.lead_profile.D, 3)
        elif d.event in ("RETARGET", "ADOPT"):
            self.leader_id = d.leader_id
            if d.event == "ADOPT":
                self.link.epoch = d.epoch
        self._event(f"ELECTION_{d.event}", **{k: (str(v) if isinstance(v, dict) else v) for k, v in info.items()})
        self.log(f"ELECTION {d.event}: leader {info['new_leader']}, epoch {d.epoch}, t={t_run:.2f}s {d.detail}")
        return d.event

    def _linger(self, phase: str) -> int:
        """Keep broadcasting the final state with the motors at 0. STOP: 2 s, so the rovers behind latch it too.
        DONE: until every rover BEHIND this one reports DONE / STOP (or is silent), at most 12 s - a rover that left
        early would make its follower's V2V go dark while it is still closing up."""
        self._phase = phase
        t0 = time.monotonic()
        next_t = t0
        behind = [c for c in self.peers.values() if c.id in self._behind_ids] if self.role != "solo" else []
        limit = 12.0 if (phase == "DONE" and behind) else 2.0
        while time.monotonic() - t0 < limit:
            self._cycle(phase, None)
            if phase == "DONE" and self.link is not None and time.monotonic() - t0 > 1.0:
                now = self.clock.now()
                if all(self._st(c.id, now, fresh=3.0) in ("DONE", "STOP", "") for c in behind):
                    break
            next_t = self._sleep(next_t)
        if phase == "DONE" and self.safety.latched:
            return EXIT_SAFETY
        return EXIT_DONE if phase == "DONE" else EXIT_SAFETY

    def _sleep(self, next_t: float) -> float:
        next_t += 1.0 / HZ
        d = next_t - time.monotonic()
        if d > 0:
            time.sleep(d)
        elif d < -0.5 / HZ:
            next_t = time.monotonic()
        return next_t

    # ------------------------------------------------------------------------------------------------ one cycle
    def _cycle(self, phase: str, t_run: Optional[float]) -> Optional[dict]:
        spec, cfg, dc, sc = self.spec, self.cfg, self.cfg.drive, self.cfg.safety
        mono = time.monotonic()
        period = (mono - self._last_mono) if self._last_mono is not None else 1.0 / HZ
        self._last_mono = mono
        dt = max(1e-3, min(period, 0.25))
        now = self.clock.now()
        sw = self._active_faults(t_run)
        # ---------------- sensors
        tel, esp_age = self.esp.latest()
        if "esp_freeze" in sw:
            if "esp" not in self._frozen:
                self._frozen["esp"] = (tel, mono - (esp_age if math.isfinite(esp_age) else 0.0))
            tel, esp_age = self._frozen["esp"][0], mono - self._frozen["esp"][1]
        tk = ticks(tel)
        if tk is not None and hasattr(self, "odo"):
            self.odo.update(tk[0], tk[1], mono)
        batt = battery_voltage(tel)
        if "battery_low" in sw:
            batt = sc.battery_min_v - 0.5
        bias = getattr(self, "_live_gyro_bias", cfg.gyro_bias)
        self.yaw = update_yaw_deg(self.yaw, tel, bias, period, dc.gyro_sens, dc.gyro_deadband)
        lid = self.lidar.read()
        if "lidar_freeze" in sw:
            if "lidar" not in self._frozen:
                self._frozen["lidar"] = (lid, mono)
            lid0, tf = self._frozen["lidar"]
            lid = type(lid)(lid0.gap, lid0.valid, (mono - tf) + lid0.age, lid0.stamp, lid0.n, lid0.rear_gap)
        raw = lid.gap
        gap = (raw - cfg.hw.lidar_offset_m) / cfg.hw.lidar_scale if (lid.valid and raw is not None) else None
        lidar_ok = gap is not None and lid.age <= sc.lidar_stale
        lidar_new = lid.stamp != self._last_lidar_stamp
        self._last_lidar_stamp = lid.stamp
        if gap is not None and phase == "RUN":
            self._min_gap = min(self._min_gap, gap)
        # ---------------- V2V
        pred = lead = fol = None
        elect_ev = ""
        if self.link is not None:
            self.link.poll(now)
            if phase == "RUN" and self.elect is not None:          # Group C: may change role / leader this cycle
                elect_ev = self._election_step(now, t_run, lidar_ok)
            if self.role == "follower":
                pred, lead = self._msg(self.pred_id, now), self._msg(self.leader_id, now)
            elif self.role == "leader":
                fol = self._msg(self._first_fol, now) if self._first_fol is not None else None
        pred_age = P.info_age(pred, now)
        lead_age = P.info_age(lead, now)
        upstream, up_stop = "", ""
        if self.role == "follower":
            ps, ls = self._st(self.pred_id, now), self._st(self.leader_id, now)
            upstream = f"{ps}/{ls}"
            for who, st in ((f"R{self.pred_id + 1}", ps), (f"R{self.leader_id + 1}", ls)):
                if st == "STOP":
                    up_stop = f"{who} STOP"
        # ---------------- Group C lift monitor (scenario 9A, --lift-monitor; followers only, see fault_monitor.py)
        if self.lift is not None and phase == "RUN" and hasattr(self, "odo") and not self.lift.reason:
            body_x = None
            if self.role == "follower" and lidar_ok and pred is not None and pred_age <= 0.30:
                body_x = pred.x + pred.velocity * pred_age - gap  # predecessor's position now - clear gap
            if self.lift.update(mono, self.odo.x, body_x) and not self.safety.latched:
                self.safety.latch(self.lift.reason, mono)          # the safety layer stops the motors this cycle
                self._event("LIFT_FAULT", event_t_run=round(t_run, 3), reason=self.lift.reason)
        # ---------------- Group C join handshake (scenarios 7 / 2, --join; see join.py). Off: nothing runs.
        join_ev = ""
        if phase == "RUN" and self.link is not None and hasattr(self, "odo"):
            if self.jcand is not None:
                self._join_extra, ev = self.jcand.update(
                    mono, gap if lidar_ok else None, lidar_ok, self.odo.v,
                    pred.velocity if pred is not None else None, pred_age if pred is not None else None,
                    self.link.latest_extra(self.leader_id))
                evs = [ev] if ev else []
            elif self.jadm is not None:
                self._join_extra, evs = self.jadm.update(
                    mono, {c.id: self.link.latest_extra(c.id) for c in self.peers.values()})
            else:
                evs = []
            for name, info in evs:
                join_ev = name
                self._event(name, event_t_run=round(t_run, 3), **info)
                if name == "JOIN_ADMITTED":                    # CACC from now on, at the admitted time gap
                    self.params = replace(self.params, h0=float(info["h"]))
                    self.fctrl = P.FollowerController(self.params, spec.strategy)
        # ---------------- control
        ego = P.EgoState(self.odo.x, self.odo.v, self.odo.a) if hasattr(self, "odo") else None
        out = None
        kind, val, ph = "v", 0.0, phase.lower()
        a_des, pwm_des, v_target = 0.0, 0, None
        lead_band, lead_cap = "", None
        if ego is not None and self.role == "follower":
            out = self.fctrl.step(now, dt, ego, pred, lead, gap if lidar_ok else None, lidar_ok, lidar_new,
                                  force_acc=(self.jcand is not None and not self.jcand.member))
            a_des = out.a_des
            if self.op.stop_req and phase == "RUN":
                a_des = min(a_des, -0.20)
            kind = "a"
        elif ego is not None:
            prof = self._profile()
            if phase == "RUN":
                kind, val, ph = prof.target(t_run, self.odo.x, self.odo.v)
                if self.op.stop_req:
                    kind, val, ph = "v", 0.0, "operator-stop"
                    prof.final = True
                elif self.road is not None and kind == "v":        # Group C road events: brake or cap, never faster
                    dm = self.road.demand(mono, self.odo.x, self.odo.v, gap if lidar_ok else None, lidar_ok,
                                          v_ref=(self.drive.v_ref if hasattr(self, "drive") else None))
                    if dm is not None and dm[0] == "a":
                        kind, val, ph = "a", dm[1], f"{ph}+{self.road.tag}"
                    elif dm is not None and dm[1] < val:
                        val, ph = dm[1], f"{ph}+{self.road.tag}"
                    for name, info in self.road.events:
                        self._event(name, event_t_run=round(t_run, 3), **info)
                    self.road.events.clear()
            if kind == "v":
                v_target = val
                a_des = self.lctrl.step(now, dt, self.odo.v, val, fol)
                if self.promoted and phase == "RUN":
                    # Group C: the promoted leader still has the old leader (or the wall) ahead of it on the lane:
                    # its speed law is capped by the ACC law on its own LiDAR (no V2V needed), braking kept in full
                    track = self.fctrl.trk.update(gap if lidar_ok else None, lidar_ok, now, lidar_new)
                    a_acc = self.fctrl.acc.command(self.odo.v, track, max(self.params.acc_h0, self.params.h0))
                    ph = f"promoted-{ph}"
                    if a_acc < a_des:
                        a_des, ph = a_acc, ph + "+acc"
            elif kind == "a":
                a_des = float(val)
            else:
                pwm_des = int(val)
            if self.role == "leader" and self.params.use_envelope:     # 2026-12-07: leader band + cap logged (P7)
                lead_band, lead_cap = self.lctrl.est.band, self.lctrl.cap.v_cap
        if phase != "RUN" or ego is None:
            if hasattr(self, "drive"):
                self.drive.reset(self.odo.v if ego is not None else 0.0)
            pwm_des = 0
        elif kind == "pwm":
            self.drive.reset(self.odo.v)
        else:
            pwm_des = self.drive.update(a_des, self.odo.v, dt)
        if pwm_des > self._pwm_prev + dc.pwm_ramp_up:
            pwm_des = self._pwm_prev + dc.pwm_ramp_up
        # ---------------- safety (final authority)
        est_gap = (pred.x - self.odo.x) if (pred is not None and ego is not None) else None
        overrun = phase == "RUN" and period > sc.loop_overrun
        if overrun:
            self.stats["overruns"] += 1
        self.stats["max_period"] = max(self.stats["max_period"], period if phase == "RUN" else 0.0)
        si = SafetyInputs(desired_pwm=pwm_des, requested=("RUN" if phase == "RUN" else "STANDBY"),
                          role=self.role, esp_age=esp_age, battery_v=batt, tilt_deg=tilt_deg(tel),
                          lidar_gap=gap, lidar_valid=lid.valid and gap is not None, lidar_age=lid.age,
                          lidar_required=spec.lidar_required, est_gap=est_gap, pred_age=pred_age,
                          fallback_on=self.params.use_fallback, upstream_stop=up_stop,
                          estop=self.op.estop, hb_required=(spec.heartbeat and phase == "RUN"),
                          hb_age=self.op.hb_age(), loop_overrun=overrun, loop_period=period,
                          tilt_guard=spec.tilt_guard)
        pwm, sstate, sreason = self.safety.decide(si, now=mono)
        if sstate == "STOP" and hasattr(self, "drive"):
            self.drive.reset(0.0)
        self._pwm_prev = pwm
        if self.yaw_i is None:
            pl, pr = apply_yaw_hold(pwm, self.yaw, dc.kp_yaw, dc.max_steer, dc.max_pwm, headroom=True)
        else:                                   # Group C option --yaw-ki: P + I (integrates only moving forward in RUN)
            moving = phase == "RUN" and pwm > 0 and hasattr(self, "odo") and self.odo.v > 0.05
            i_trim = self.yaw_i.update(self.yaw, dt, moving, dc.kp_yaw * self.yaw, dc.max_steer)
            pl, pr = apply_yaw_hold(pwm, self.yaw, dc.kp_yaw, dc.max_steer, dc.max_pwm, headroom=True, i_trim=i_trim)
        self.esp.drive(pl, pr)
        # ---------------- V2V send
        st = "STOP" if self.safety.latched else {"STANDBY": "READY", "RUN": "RUN", "DONE": "DONE"}.get(phase, phase)
        tx = 0
        a_tx = None
        if self.link is not None and ego is not None and "v2v_mute" not in sw and not self._muted(t_run):
            x_tx, v_tx = self.odo.x, self.odo.v
            if (self.role == "leader" and spec.fault != "none" and phase == "RUN"
                    and spec.fault_start <= t_run < spec.fault_start + spec.fault_len):
                size = spec.fault_size if spec.fault_size is not None else (0.5 if spec.fault == "pos" else 0.15)
                if spec.fault == "pos":
                    x_tx += size                       # T8: the V2V position claims more gap than there is
                else:
                    v_tx += size
            a_tx = a_des if self.ff_cmd else self.odo.a
            send = True
            if self.trigger is not None and phase == "RUN" and st == getattr(self, "_last_st", st):
                self.stats["tx_opp"] += 1
                send = self.trigger.should_send(v_tx, a_tx, now)
            if send:
                self.seq += 1
                extra = dict(st=st, rs=(self.safety.latch_reason[:40] if self.safety.latched else ""))
                if self.elect is not None:                  # Group C: announce the leader this rover follows
                    extra["ldr"] = self.leader_id
                if self._join_extra:                        # Group C join handshake fields (jq / jc / jm / jr / ja)
                    extra.update(self._join_extra)
                self.link.send_state(P.V2VMessage(self.me, self.seq, now, x_tx, v_tx, a_tx), extra=extra)
                tx = 1
                self.stats["tx"] += 1
            self._last_st = st
        # ---------------- log + status
        self.stats["cycles"] += 1
        loop_ms = 1000.0 * (time.monotonic() - mono)
        self._loop_ms.append(loop_ms)
        if ego is None or self.logger is None:
            return None
        row = dict(t=round(now, 4), rover=self.name, role=self.role, strategy=spec.strategy,
                   x=round(self.odo.x, 4), v=round(self.odo.v, 4), a=round(self.odo.a, 4),
                   odl=tk[0] if tk else "", odr=tk[1] if tk else "", yaw_deg=round(self.yaw, 3),
                   battery_v=batt, lidar_gap=(round(gap, 4) if gap is not None else ""), lidar_valid=int(lidar_ok),
                   lidar_age=(round(lid.age, 3) if math.isfinite(lid.age) else ""),
                   pred_seq=(pred.sequence_number if pred else ""),
                   pred_age=(round(pred_age, 4) if math.isfinite(pred_age) else ""),
                   lead_seq=(lead.sequence_number if lead else ""),
                   lead_age=(round(lead_age, 4) if math.isfinite(lead_age) else ""),
                   clock_offset_ms=self.clock.offset_ms_for_log(),
                   mode=(out.mode if out else ""),          # leader / solo: empty (rover_evidence convention)
                   h=(round(out.h, 4) if out else ""), band=(out.band if out else lead_band),
                   v_cap=(round(out.v_cap, 4) if out else (round(lead_cap, 4) if lead_cap is not None else "")),
                   a_law=(round(out.a_law, 4) if out else ""),
                   a_des=round(a_des, 4), limited_by=(out.limited_by if out else ""),
                   tracked_gap=(round(out.tracked_gap, 4) if out and out.tracked_gap is not None else ""),
                   pwm_desired=pwm_des, pwm_final=pwm, pwm_l=pl, pwm_r=pr, safety_state=sstate,
                   safety_reason=sreason, loop_ms=round(loop_ms, 2), fb_flags=(out.flags if out else ""),
                   fb_bias=(round(out.bias, 4) if out else ""), a_tx=(round(a_tx, 4) if a_tx is not None else ""),
                   lidar_raw=(round(raw, 4) if raw is not None else ""),
                   esp_age=(round(esp_age, 3) if math.isfinite(esp_age) else ""),
                   hb_age=(round(self.op.hb_age(), 3) if math.isfinite(self.op.hb_age()) else ""),
                   v_ref=round(self.drive.v_ref, 4) if hasattr(self, "drive") else "",
                   v_target=(round(v_target, 4) if v_target is not None else ""), tx=tx, upstream=upstream,
                   phase=(f"{phase}:{ph}" if self.role != "follower" else phase))
        if self.elect is not None:
            row.update(leader_id=f"R{self.leader_id + 1}", epoch=(self.link.epoch if self.link else ""), elect=elect_ev)
        if self.yaw_i is not None:
            row.update(yaw_i=round(self.yaw_i.value, 3))
        if self.lift is not None:
            row.update(lift_r=(round(self.lift.ratio, 3) if self.lift.ratio is not None else ""))
        if self.jcand is not None:
            row.update(join=(join_ev or self.jcand.state))
        elif self.jadm is not None:
            row.update(join=join_ev)
        if self.road is not None:
            row.update(road=self.road.tag if self.road.policy == "rule" else "scripted")
        self.logger.row(**row)
        if self.stats["cycles"] % 2 == 0:
            self.op.send_status(dict(type="STATUS", rover=self.name, run_id=spec.run_id, phase=phase, st=st,
                                     state=sstate, reason=sreason, mode=row["mode"], band=row["band"], h=row["h"],
                                     v=row["v"], x=row["x"], gap=row["lidar_gap"], pred_age=row["pred_age"],
                                     v_cap=row["v_cap"], pwm=pwm, batt=batt, t=row["t"]))
        if "loop_stall" in sw and not self._stalled:
            self._stalled = True
            time.sleep(0.35)                       # T0: makes the next period > 0.25 s
        return row

    def _status_line(self, r: dict) -> str:
        return (f"t={time.monotonic() - self.t_start:5.1f}s "
                f"x={r['x']:+.2f} v={r['v']:.3f} gap={r['lidar_gap']} mode={r['mode']} h={r['h']} "
                f"band={r['band']} age={r['pred_age']} pwm={r['pwm_final']} {r['safety_state']} {r['safety_reason']}")

    # ------------------------------------------------------------------------------------------------ summary
    def _summary(self, code: int, why: str) -> dict:
        lm = sorted(self._loop_ms) or [0.0]
        tel, _ = self.esp.latest() if self.esp else (None, None)
        x_end = getattr(getattr(self, "odo", None), "x", None)
        d = dict(run_id=self.spec.run_id, rover=self.name, role=self.role, strategy=self.spec.strategy,
                 profile=self.spec.profile, exit_code=code,
                 outcome={EXIT_DONE: "DONE", EXIT_SAFETY: "STOP", EXIT_GATE: "GATE_FAIL"}.get(code, "ABORT"),
                 reason=why or self.safety.latch_reason, first_latch=self.safety.latch_reason,
                 t_run_s=round(time.monotonic() - self.t_start, 2) if hasattr(self, "t_start") else 0.0,
                 x0=getattr(self, "x0", None), gap0=getattr(self, "gap0", None),
                 distance_m=(round(x_end - self.x0, 4) if x_end is not None and hasattr(self, "x0") else None),
                 min_lidar_gap_m=(round(self._min_gap, 4) if math.isfinite(self._min_gap) else None),
                 cycles=self.stats["cycles"], overruns=self.stats["overruns"],
                 max_period_s=round(self.stats["max_period"], 3),
                 loop_ms_p50=round(lm[len(lm) // 2], 2), loop_ms_p99=round(lm[int(0.99 * (len(lm) - 1))], 2),
                 loop_ms_max=round(lm[-1], 2), tx=self.stats["tx"], tx_opportunities=self.stats["tx_opp"],
                 battery_start_v=getattr(self, "batt0", None), battery_end_v=battery_voltage(tel),
                 ticks0=getattr(self, "tick0", None), ticks_end=ticks(tel),
                 clock=(self.clock.info() if self.clock else None),
                 link=(self.link.stats if self.link else None), safety_events=self.safety.events,
                 events=self.events, estop_rx_to_zero_s=None,
                 esp32=(dict(self.esp.stats) if hasattr(self.esp, "stats") else None),
                 breakaway_pwm=getattr(getattr(self, "profile", None), "moved_pwm", None),
                 raw_files=self.raw_info or None)
        if getattr(self, "inj", None) is not None:
            drops = {}
            for e in self.inj.log:
                if "drop" in e:
                    drops[e["drop"]] = drops.get(e["drop"], 0) + 1
            d["injector_drops"] = drops
            d["injector_passed"] = sum(1 for e in self.inj.log if "delay" in e)
        if self.op is not None and self.op.estop_info:
            ei = self.op.estop_info
            d["estop"] = dict(src=ei.get("src"), rx_to_zero_ms=(round(1000 * (self._estop_t - ei["t_rx"]), 2)
                                                                 if self._estop_t else None))
        return d
