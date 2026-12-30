#!/usr/bin/env python3
"""
range_sensor.py  --  virtual forward range sensor (LiDAR/radar) for the ACC fallback.

Builds out the LiDAR stub in sensors.py into a WORKING distance sensor, used ONLY when M4 switches
a follower from CACC to ACC (loss of the V2V feed-forward). It measures the CLEAR longitudinal gap
to the predecessor directly from geometry (ground-truth in sim; the real STL-19P LiDAR on hardware)
and adds realistic imperfection: finite update rate, Gaussian noise, a maximum range, and random
dropouts (missed returns). Range-rate (closing speed) is estimated by differencing successive
valid measurements -- because in ACC there is NO V2V to give the predecessor's velocity.

This is the honest answer to "how do you measure the gap without V2V": the CACC loop uses V2V-shared
positions; the ACC fallback uses THIS local range sensor -- no communication required.

Pure-python: the same class works in the PyChrono scenario and on the Raspberry Pi (feed it the
LiDAR's measured range instead of a geometric gap).
"""
import random


class RangeReading:
    __slots__ = ("distance", "range_rate", "valid")
    def __init__(self, distance, range_rate, valid):
        self.distance = distance        # measured CLEAR gap (bumper-to-bumper), m; None if no return
        self.range_rate = range_rate    # d(distance)/dt, m/s (+ = opening, - = closing)
        self.valid = valid              # True if a return was obtained this tick


class RangeSensor:
    """Forward-looking range sensor for one follower."""
    def __init__(self, veh_len=4.6, max_range=40.0, noise_std=0.04, dropout_prob=0.02,
                 update_rate=15.0, sim_step=2e-3, seed=0):
        self.veh_len = veh_len
        self.max_range = max_range          # m; targets beyond this give no return
        self.noise_std = noise_std          # m; 1-sigma range noise
        self.dropout_prob = dropout_prob    # per-measurement missed-return probability
        self.update_every = max(1, int(round((1.0 / update_rate) / sim_step)))
        self._rng = random.Random(seed)
        self._k = 0
        self._held = RangeReading(None, 0.0, False)
        self._last_d = None
        self._last_t = None

    def measure(self, ego_x, pred_x, now):
        """Return a RangeReading. Call every sim step; it self-throttles to the sensor rate and
        holds the last reading between updates (zero-order hold, like a real sensor stream)."""
        if self._k % self.update_every != 0:
            self._k += 1
            return self._held
        self._k += 1

        true_gap = (pred_x - ego_x) - self.veh_len      # clear bumper-to-bumper range
        if true_gap > self.max_range or true_gap < -0.5:
            self._held = RangeReading(None, 0.0, False)  # target out of range / behind
            return self._held
        if self._rng.random() < self.dropout_prob:
            self._held = RangeReading(None, 0.0, False)  # missed return this tick
            return self._held

        meas = max(0.0, true_gap + self._rng.gauss(0.0, self.noise_std))
        rr = 0.0
        if self._last_d is not None and self._last_t is not None and now > self._last_t:
            rr = (meas - self._last_d) / (now - self._last_t)
        self._last_d, self._last_t = meas, now
        self._held = RangeReading(meas, rr, True)
        return self._held


class ACCController:
    """Autonomous (non-cooperative) ACC using ONLY the range sensor -- the M4 fallback controller.
    No V2V, so no leader feed-forward and no predecessor velocity; closing speed comes from
    range-rate. Uses a LARGER headway than CACC because it has less information (safe, not tight)."""
    def __init__(self, d0, L, h=0.9, k_p=0.45, k_d=0.9, a_min=-4.0, a_max=2.5,
                 lost_decel=-1.0, lost_grace=0.6, sim_step=2e-3):
        self.d0 = d0; self.L = L; self.h = h
        self.k_p = k_p; self.k_d = k_d
        self.a_min = a_min; self.a_max = a_max
        self.lost_decel = lost_decel        # gentle decel if the target is lost for a while
        self.lost_grace = lost_grace        # s of allowed dropout before we start easing off
        self._lost_t = 0.0
        self.dt = sim_step

    def compute(self, ego_v, reading):
        if not reading.valid:
            self._lost_t += self.dt
            if self._lost_t < self.lost_grace:
                return 0.0                  # brief dropout -> coast (ZOH already held last range)
            return self.lost_decel          # sustained loss of return -> ease off for safety
        self._lost_t = 0.0
        clear = reading.distance
        d_des = self.d0 + self.h * ego_v                 # desired clear gap (ACC headway)
        a = self.k_p * (clear - d_des) + self.k_d * reading.range_rate
        return max(self.a_min, min(self.a_max, a))