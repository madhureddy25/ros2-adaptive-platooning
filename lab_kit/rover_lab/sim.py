"""
sim.py - simulated rovers for software-in-the-loop (SIL) runs: the same RoverNode code, simulated ESP32 + LiDAR.

Plant per rover (rover scale, deliberately NOT identical to the controller's defaults so the PI has work to do):
  PWM -> wheel speed: v_ss = (|PWM| - deadband) / k (sign of PWM), first-order lag tau 0.25 s, 0.1 s dead time;
  PWM 0 -> the motor driver brakes at ~1.5 m/s^2 (P2: 1-3 cm stopping distance from 0.2 m/s);
  odometry in ticks (cpm per metre, integer), T:1001 at 20 Hz, battery slowly draining, gyro bias + noise.
LiDAR: the clear gap to the rover ahead (the leader sees a wall), 10 Hz scans, 4 mm noise, optional sensor offset.
Real time: a physics thread steps the world at 200 Hz; the nodes run their normal 10 Hz loops in threads.
Optional yaw model (2026-12-21, Group C heading checks; OFF unless a test sets yaw_gain > 0 on a rover): while the
rover is driven (moving, mean PWM above the deadband; braking at PWM ~0 turns nothing), yaw rate =
-yaw_gain * ((PWM L - R) - steer_asym) deg/s (+ = left / CCW; the rover needs L - R =
steer_asym to go straight), integrated to yaw and to the sideways offset y; the gyro reads it (16.4 LSB per deg/s).
With yaw_gain = 0 nothing changes (same physics, same gyro values, same random draws).
Lift (2026-12-21, Group C scenario 9A): world.lift(name) holds the rover's body still (no position change) while its
wheels keep turning with the same motor model (odometry ticks advance). Off unless a test or plan lifts a rover.
"""
from __future__ import annotations

import math
import random
import threading
import time
from collections import deque
from typing import Dict, Optional, Sequence

from .config import ORDER, ROVERS
from .lidar import LidarReading

PLANTS = {"R1": dict(k=263.0, db=10.0), "R2": dict(k=275.0, db=12.0), "R3": dict(k=252.0, db=9.0)}


class SimRover:
    def __init__(self, name: str, p0: float, k: float, db: float, tau: float = 0.25, dead: float = 0.10,
                 brake: float = 1.5, battery: float = 11.6) -> None:
        self.name = name
        self.p, self.v = p0, 0.0
        self.k, self.db, self.tau, self.dead, self.brake = k, db, tau, dead, brake
        self.pwm = 0.0
        self.queue = deque()
        self.ticks = 5000.0 + 37.0 * ROVERS[name]["id"]
        self.cpm = ROVERS[name]["cpm"]
        self.battery = battery
        self.bias = ROVERS[name]["gyro_bias"]
        self.yaw_gain, self.steer_asym = 0.0, 0.0      # optional yaw model (off): deg/s per PWM, PWM L - R to go straight
        self.diff, self.yaw, self.yaw_rate, self.y = 0.0, 0.0, 0.0, 0.0
        self.lifted = False                            # Group C 9A: body held still, wheels turn (same motor model)


class SimWorld:
    def __init__(self, gaps: Sequence[float] = (0.90, 0.90), length: float = 0.26, wall: float = 6.0,
                 lidar_offset: float = 0.0, lidar_noise: float = 0.004, seed: int = 1,
                 plants: Optional[Dict[str, dict]] = None, names: Sequence[str] = ORDER) -> None:
        self.length, self.wall = length, wall
        self.lidar_offset, self.lidar_noise = lidar_offset, lidar_noise
        self.seed = seed
        self.lock = threading.Lock()
        self.t = 0.0
        self.names = list(names)
        pl = plants or PLANTS
        self.r: Dict[str, SimRover] = {}
        p = 0.0
        for i, n in enumerate(self.names):
            if i > 0:
                p -= length + gaps[min(i - 1, len(gaps) - 1)]
            self.r[n] = SimRover(n, p, **pl.get(n, PLANTS["R1"]))
        self._run = False
        self._th = None
        self.min_gap = {n: math.inf for n in self.names[1:]}      # true clear gap (ground truth for SIL checks)

    # -------------------------------------------------------------- physics
    def set_pwm(self, name: str, l: float, r: float) -> None:
        with self.lock:
            ro = self.r[name]
            ro.queue.append((self.t + ro.dead, 0.5 * (float(l) + float(r)), float(l) - float(r)))

    def step(self, dt: float) -> None:
        with self.lock:
            self.t += dt
            for ro in self.r.values():
                while ro.queue and ro.queue[0][0] <= self.t:
                    _, ro.pwm, ro.diff = ro.queue.popleft()
                pw = ro.pwm
                if abs(pw) <= ro.db:
                    dv = ro.brake * dt
                    ro.v = 0.0 if abs(ro.v) <= dv else ro.v - math.copysign(dv, ro.v)
                else:
                    v_ss = math.copysign((abs(pw) - ro.db) / ro.k, pw)
                    ro.v += (v_ss - ro.v) * min(1.0, dt / ro.tau)
                if not ro.lifted:                           # lifted (9A): the wheels (v, ticks) turn, the body stays
                    ro.p += ro.v * dt
                if ro.yaw_gain > 0.0 and not ro.lifted:     # optional yaw model (Group C heading checks)
                    driven = abs(ro.v) > 0.005 and abs(pw) > ro.db   # braking / coasting at PWM ~0: no asymmetry
                    ro.yaw_rate = -ro.yaw_gain * (ro.diff - ro.steer_asym) if driven else 0.0
                    ro.yaw += ro.yaw_rate * dt
                    ro.y += ro.v * math.sin(math.radians(ro.yaw)) * dt
                ro.ticks += ro.v * dt * ro.cpm
                ro.battery -= dt * (0.0004 + 0.00002 * abs(pw))
            for i, n in enumerate(self.names[1:], 1):
                g = (self.r[self.names[i - 1]].p - self.length) - self.r[n].p
                if g < self.min_gap[n]:
                    self.min_gap[n] = g

    def start(self, hz: float = 200.0) -> None:
        self._run = True

        def loop():
            last = time.monotonic()
            while self._run:
                time.sleep(1.0 / hz)
                now = time.monotonic()
                self.step(min(0.05, now - last))
                last = now
        self._th = threading.Thread(target=loop, name="sim-physics", daemon=True)
        self._th.start()

    def stop(self) -> None:
        self._run = False
        if self._th is not None:
            self._th.join(timeout=0.5)

    # -------------------------------------------------------------- geometry
    def gap_ahead(self, name: str) -> float:
        with self.lock:
            i = self.names.index(name)
            me = self.r[name]
            if i == 0:
                return self.wall - me.p
            ahead = self.r[self.names[i - 1]]
            return (ahead.p - self.length) - me.p

    def gap_behind(self, name: str) -> float:
        with self.lock:
            i = self.names.index(name)
            me = self.r[name]
            if i == len(self.names) - 1:
                return 5.0
            back = self.r[self.names[i + 1]]
            return (me.p - self.length) - back.p

    def contact(self) -> bool:
        return any(self.gap_ahead(n) <= 0.0 for n in self.names[1:])

    def lift(self, name: str, on: bool = True) -> None:
        """Group C scenario 9A: hold the rover's body still while its wheels keep turning (or put it down)."""
        with self.lock:
            self.r[name].lifted = bool(on)


class SimESP32:
    def __init__(self, world: SimWorld, name: str, rate: float = 20.0) -> None:
        self.w, self.name, self.rate = world, name, rate
        self.stats = dict(lines=0, t1001=0, bad=0, rx_err=0, tx=0, tx_err=0)
        self.port = "sim"
        self._rng = random.Random(hash(name) & 0xFFFF)

    def start(self, wait_s: float = 0.0) -> bool:
        return True

    def latest(self):
        now = time.monotonic()
        tick = math.floor(now * self.rate) / self.rate
        with self.w.lock:
            ro = self.w.r[self.name]
            d = {"T": 1001, "L": round(ro.v, 3), "R": round(ro.v, 3), "odl": int(ro.ticks), "odr": int(ro.ticks),
                 "gz": ro.bias + self._rng.gauss(0.0, 3.0) + (ro.yaw_rate * 16.4 if ro.yaw_gain > 0.0 else 0.0),
                 "ax": 0, "ay": 0, "az": 16384,
                 "v": round(ro.battery, 2)}
        self.stats["t1001"] += 1
        return d, now - tick

    def rate_hz(self, window: float = 2.0) -> float:
        return self.rate

    def drive(self, l, r) -> bool:
        self.w.set_pwm(self.name, l, r)
        self.stats["tx"] += 1
        return True

    def send(self, cmd: dict) -> bool:
        if cmd.get("T") == 11:
            return self.drive(cmd.get("L", 0), cmd.get("R", 0))
        return True

    def stop(self, repeats: int = 1) -> None:
        self.drive(0, 0)

    def close(self) -> None:
        self.stop()


class SimLidar:
    def __init__(self, world: SimWorld, name: str, hz: float = 10.0) -> None:
        self.w, self.name, self.hz = world, name, hz
        self.port = "sim"

    def start(self, wait_s: float = 0.0) -> bool:
        return True

    def read(self) -> LidarReading:
        now = time.monotonic()
        k = math.floor(now * self.hz)
        stamp = k / self.hz
        rng = random.Random((k * 131 + hash(self.name)) & 0xFFFFFFFF)
        g = self.w.gap_ahead(self.name) + self.w.lidar_offset + rng.gauss(0.0, self.w.lidar_noise)
        rg = self.w.gap_behind(self.name) + rng.gauss(0.0, self.w.lidar_noise)
        ok = 0.05 <= g <= 8.0
        return LidarReading(g if ok else None, ok, now - stamp, stamp, 30 if ok else 0, rg, self.hz)

    def stop(self) -> None:
        pass
