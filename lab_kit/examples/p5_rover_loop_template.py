#!/usr/bin/env python3
"""
p5_rover_loop_template.py - how the PLATOON-X controllers plug into the P4 rover loop.

This is a TEMPLATE. The four hardware hooks (HW class) map onto what p4_distance_platoon.py already
has: ESP32Link (T:1001 telemetry, T:11 commands), LidarModule.get_forward_gap_info(), the UDP V2V
socket, and safe_decision() + SafetyGuard. Replace the stub bodies with those calls.

    python examples/p5_rover_loop_template.py --dry-run --role R2      # offline, fake hardware
    python examples/p5_rover_loop_template.py --role R2 --strategy baseline   # on the rover (after wiring HW)
    python examples/p5_rover_loop_template.py --dry-run --role R2 --config rover_v3 --strategy sscacc
        (rover_v3 = refined '+acc3' switching; sscacc = string-stable CACC, mode "u": EVERY rover, the leader too,
         must then broadcast its commanded acceleration a_des - this template does it when --strategy sscacc)

Per 10 Hz cycle (follower):
    telemetry -> OdometryState (x, v, a)          LiDAR -> gap, valid, new
    V2V UDP   -> ClockedReceiver (newest per sender)
    FollowerController.step(...) -> a_des (m/s^2)
    AccelToPWM.update(a_des, v)  -> desired PWM
    safe_decision(desired PWM, ...)  -> final PWM  (UNCHANGED P4 safety authority)
    apply_yaw_hold(final PWM, yaw)   -> L/R PWM -> ESP32 T:11
    broadcast own V2VMessage

IMPORTANT before using the ACC fallback on hardware: P4's safe_decision() latches STOP on V2V
timeout (>= 0.60 s). With that rule the fallback (which takes over at 0.50 s) only gets 0.1 s
before the STOP. To use the fallback, change the V2V-timeout rule to: "V2V lost -> keep going in
ACC on the LiDAR while the LiDAR is valid; STOP only if LiDAR is also stale/invalid". Keep every
other P4 rule (LiDAR stop/caution, ESP32 staleness, battery, E-stop, loop overrun) as it is.
"""
import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import platoonx_ctrl as P  # noqa: E402

ROVER_IDS = {"R1": 0, "R2": 1, "R3": 2}
ROVER_CPM = {"R1": 104.00, "R2": 103.50, "R3": 103.03}   # from the P3/P4 calibration
HZ = 10.0


class HW:
    """Hardware hooks. Replace the stubs with the P4 implementations."""

    def __init__(self, role, dry_run):
        self.role, self.dry = role, dry_run
        self._t0 = time.monotonic()
        self._ticks = 0.0
        self._pwm = 0

    def telemetry(self):
        """Return the latest T:1001 dict (needs odl, odr) or None.  P4: ESP32Link.latest()."""
        if self.dry:
            self._ticks += self._pwm / 263.0 * ROVER_CPM[self.role] / HZ   # fake: ~263 PWM per m/s
            return {"T": 1001, "odl": self._ticks, "odr": self._ticks, "gz": 0}
        raise NotImplementedError("wire ESP32Link here")

    def lidar(self):
        """Return (gap_m, valid, timestamp) of the forward return.  P4: LidarModule.get_forward_gap_info()."""
        if self.dry:
            return 1.0, True, time.monotonic()
        raise NotImplementedError("wire LidarModule here")

    def recv_v2v(self):
        """Return a list of received V2VMessage (non-blocking UDP).  Use V2VMessage.from_bytes()."""
        if self.dry:
            now = time.monotonic() - self._t0
            return [P.V2VMessage(0, int(now * 10), now - 0.05, 1.0 + 0.2 * now, 0.2, 0.0)]
        raise NotImplementedError("wire the UDP socket here")

    def send_v2v(self, msg):
        if self.dry:
            return
        raise NotImplementedError("sock.sendto(msg.to_bytes(), (successor_ip, port))")

    def safe_pwm(self, desired_pwm):
        """P4 safe_decision(desired_pwm, ...) -> (pwm, state, reason). Final authority."""
        if self.dry:
            return desired_pwm, "MOVE", "dry-run"
        raise NotImplementedError("call safe_decision() exactly as in P4")

    def drive(self, pwm_l, pwm_r):
        self._pwm = 0.5 * (pwm_l + pwm_r)
        if self.dry:
            return
        raise NotImplementedError('esp.send({"T": 11, "L": pwm_l, "R": pwm_r})')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--role", default="R2", choices=list(ROVER_IDS))
    ap.add_argument("--strategy", default="baseline", choices=P.STRATEGIES_V3)
    ap.add_argument("--config", default="rover", choices=["rover", "rover_v3"],
                    help="rover = original switching (default); rover_v3 = refined '+acc3' switching")
    ap.add_argument("--fault", default="none", choices=["none", "pos", "vel"],
                    help="test T8 (sender side, leader R1 only): broadcast position + size m or speed + size m/s")
    ap.add_argument("--fault-start", type=float, default=20.0)
    ap.add_argument("--fault-len", type=float, default=15.0)
    ap.add_argument("--fault-size", type=float, default=None, help="default 0.5 m (pos) / 0.15 m/s (vel)")
    ap.add_argument("--initial-gap-m", type=float, default=1.0)
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    me = ROVER_IDS[args.role]
    hw = HW(args.role, args.dry_run)
    params = P.ROVER_V3 if args.config == "rover_v3" else P.ROVER
    if args.strategy == "sscacc" and params.ss_cfg is None:
        params = P.PlatoonParams(**{**params.__dict__, "ss_cfg": P.SSCACCConfig.rover()})
    ff_cmd = args.strategy == "sscacc" and params.ss_cfg.mode == "u"    # broadcast the COMMANDED acceleration
    odo = P.OdometryState(ROVER_CPM[args.role], x0=-args.initial_gap_m * me)   # clear-gap frame
    drive = P.AccelToPWM()
    rx = P.ClockedReceiver()
    ctrl = P.FollowerController(params, args.strategy) if me > 0 else None
    lead = P.LeaderController(params) if me == 0 else None
    seq = 0
    last_lidar_ts = None
    t0 = time.monotonic()
    next_t = t0
    while True:
        now = time.monotonic() - t0                          # use a synchronised clock on hardware
        if now > args.seconds:
            break
        dt = 1.0 / HZ
        tel = hw.telemetry()
        if tel:
            odo.update(tel["odl"], tel["odr"], now)
        for m in hw.recv_v2v():
            rx.push(m, now)
        ego = P.EgoState(odo.x, odo.v, odo.a)

        if me == 0:
            a_des = lead.step(now, dt, odo.v, params.cruise_speed, rx.get(1))
            info = "leader"
        else:
            gap, valid, ts = hw.lidar()
            new = ts != last_lidar_ts
            last_lidar_ts = ts
            out = ctrl.step(now, dt, ego, rx.get(me - 1), rx.get(0), gap, valid, new)
            a_des = out.a_des
            info = f"{out.mode}{out.flags} h={out.h:.2f} band={out.band} age={out.pred_age*1000:.0f}ms"

        pwm = drive.update(a_des, odo.v, dt)
        pwm, state, reason = hw.safe_pwm(pwm)                 # P4 safety keeps final authority
        if state == "STOP":
            drive.reset(0.0)
        hw.drive(pwm, pwm)                                    # add apply_yaw_hold() trim here
        seq += 1
        x_tx, v_tx = odo.x, odo.v
        if me == 0 and args.fault != "none" and args.fault_start <= now < args.fault_start + args.fault_len:
            size = args.fault_size if args.fault_size is not None else (0.5 if args.fault == "pos" else 0.15)
            if args.fault == "pos":
                x_tx += size                                  # V2V claims more gap than there is (T8)
            else:
                v_tx += size
        hw.send_v2v(P.V2VMessage(me, seq, now, x_tx, v_tx, a_des if ff_cmd else odo.a))
        print(f"t={now:5.2f}  x={odo.x:+.3f}  v={odo.v:.3f}  a_des={a_des:+.3f}  pwm={pwm:3d}  {info}")

        next_t += dt
        time.sleep(max(0.0, next_t - time.monotonic()))


if __name__ == "__main__":
    main()
