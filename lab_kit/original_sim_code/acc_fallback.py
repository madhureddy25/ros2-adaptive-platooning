#!/usr/bin/env python3
"""
PLATOON-X - range-sensor ACC fallback with an alpha-beta range tracker  (ADDITIVE)

Used when the V2V link is dark (CACC -> ACC on the onboard range sensor). It keeps the SAME ACC law
and gains as range_sensor.ACCController (k_p 0.45, k_d 0.9, a in [-4, 2.5]) but feeds it a tracked
gap and closing speed instead of raw readings. range_sensor.py is not modified (9A/11 unchanged).

Why (measured on the Chrono twin, stress campaign, seeds 205-212): with raw readings the fallback
removed the collisions but command jerk rose 4.8 -> 12.9, because
  (1) closing speed came from differencing 15 Hz readings with 4 cm noise (~0.85 m/s noise), and
  (2) a missed return made ACCController command 0 m/s^2 - releasing the brake for a sensor period.
The tracker predicts between readings and through missed returns, so neither happens.

    RangeTracker.update(reading, t) -> (gap, closing_rate, time_since_last_valid)
    SensorACC.command(ego_v, tracker_state, h)  -> a_des
"""
import math

ALPHA, BETA = 0.6, 0.2          # alpha-beta gains (range-rate noise ~6x lower than raw differencing)
K_P, K_D = 0.45, 0.9            # same as range_sensor.ACCController
A_MIN, A_MAX = -4.0, 2.5
LOST_GRACE = 0.6                # s without a valid return before easing off
LOST_DECEL = -1.0               # m/s^2 when the target has been lost for LOST_GRACE


class RangeTracker:
    """Alpha-beta tracker on the clear (bumper-to-bumper) gap. Call EVERY sim step with the sensor's
    current reading object; a new reading is detected by object identity (RangeSensor returns the
    same held object between updates)."""

    def __init__(self, step):
        self.step = step
        self.d = None; self.v = 0.0
        self._last_obj = None; self._t_meas = None; self._t_valid = None

    def update(self, reading, t):
        if self.d is not None:
            self.d += self.v * self.step                       # predict every step
        new = reading is not self._last_obj
        self._last_obj = reading
        if new and reading.valid and reading.distance is not None:
            if self.d is None:
                self.d, self.v = reading.distance, 0.0
            else:
                T = max(self.step, t - self._t_meas) if self._t_meas is not None else self.step
                r = reading.distance - self.d
                self.d += ALPHA * r
                self.v += (BETA / T) * r
            self._t_meas = t; self._t_valid = t
        since = (t - self._t_valid) if self._t_valid is not None else math.inf
        return self.d, self.v, since


class SensorACC:
    """ACC law of range_sensor.ACCController on tracked inputs."""

    def __init__(self, d0):
        self.d0 = d0

    def command(self, ego_v, track, h):
        d, v_rel, since = track
        if d is None or since > LOST_GRACE:
            return LOST_DECEL                                   # no target for a while: ease off
        a = K_P * (d - (self.d0 + h * ego_v)) + K_D * v_rel     # tracker keeps predicting through dropouts
        return max(A_MIN, min(A_MAX, a))


class BurstOutage:
    """Optional sensor degradation for robustness tests: wraps a RangeSensor and makes it BLIND for
    `dur` seconds at random times (Poisson, `rate_per_s` bursts per second) - e.g. spray, glare,
    occlusion. Its random stream is drawn every step, so it is identical across controller arms."""

    def __init__(self, sensor, rate_per_s, dur, step, seed):
        import random as _r
        self.sensor = sensor; self.p = rate_per_s * step; self.dur = dur
        self._rng = _r.Random(7_000_000 + int(seed)); self._until = -1.0
        self._blind = None

    def measure(self, ego_x, pred_x, now):
        rd = self.sensor.measure(ego_x, pred_x, now)       # keep the sensor's own stream in step
        if self._rng.random() < self.p:
            self._until = max(self._until, now + self.dur)
        if now < self._until:
            if self._blind is None or self._blind_t != rd:  # new held object each sensor update
                from range_sensor import RangeReading
                self._blind = RangeReading(None, 0.0, False); self._blind_t = rd
            return self._blind
        return rd


if __name__ == "__main__":
    import random, statistics as st
    import range_sensor as rs
    step = 2e-3; sens = rs.RangeSensor(sim_step=step, seed=7); trk = RangeTracker(step)
    raw_rr, trk_rr = [], []
    ego, pred, v_rel = 0.0, 25.0, -1.0          # closing at 1 m/s
    t = 0.0
    for k in range(int(10 / step)):
        pred += (10.0 + v_rel) * step; ego += 10.0 * step
        rd = sens.measure(ego, pred, t); tr = trk.update(rd, t)
        if t > 2.0:
            if rd.valid: raw_rr.append(rd.range_rate)
            trk_rr.append(tr[1])
        t += step
    e_raw = st.pstdev(raw_rr); e_trk = st.pstdev(trk_rr)
    ok = e_trk < e_raw / 3 and abs(st.mean(trk_rr) - v_rel) < 0.1
    acc = SensorACC(4.0)
    ok &= acc.command(10.0, (None, 0.0, math.inf), 0.9) == LOST_DECEL
    ok &= acc.command(10.0, (5.0, -2.0, 0.07), 0.9) < -2.0      # close and closing -> brakes (not 0)
    print(f"range-rate noise: raw {e_raw:.3f} m/s  tracked {e_trk:.3f} m/s  mean tracked {st.mean(trk_rr):+.3f}")
    print("SELF-TEST:", "PASS" if ok else "FAIL")
