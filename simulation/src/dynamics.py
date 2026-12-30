"""Lightweight 2D vehicle physics engine for the digital twin.

This module defines a VehicleDynamics class that simulates a simple planar
vehicle using a bicycle model. It is intentionally dependency‑free (only the
Python standard library) and designed to be imported without requiring any
changes to existing project files.

The physics state is the single source of truth for the digital twin; all
virtual sensors should derive their readings from an instance of PhysicsState
returned by VehicleDynamics.step().
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple


@dataclass
class PhysicsState:
    """Complete planar state of the vehicle.

    Attributes are expressed in SI units unless noted otherwise.
    """
    x: float = 0.0          # longitudinal position (m)
    y: float = 0.0          # lateral position (m)
    heading: float = 0.0    # yaw angle (rad), zero = pointing along +x
    velocity: float = 0.0   # linear speed along vehicle heading (m/s), + = forward
    acceleration: float = 0.0  # linear acceleration (m/s^2)
    yaw_rate: float = 0.0   # angular velocity (rad/s), + = counter‑clockwise
    wheel_slip: float = 0.0 # normalized slip (0 = perfect grip, 1 = full slip)
    is_lifted: bool = False # True when the vehicle is lifted off the ground


class VehicleDynamics:
    """Bicycle‑model vehicle dynamics with force‑based dynamics limited to forces.

    The class is deliberately kept independent: it stores only the physical
    parameters needed for force calculations and integrates state using a
    simple explicit Euler step. All numeric constants are exposed as named
    instance attributes so that future extensions (wind, tire model, etc.) can
    be added without changing the public API.
    """

    # Small tolerances used to avoid division by zero or stiction issues
    _VELOCITY_EPSILON: float = 1e-6
    _ROLLING_RESISTANCE_VELOCITY_THRESHOLD: float = 1e-3

    def __init__(
        self,
        mass: float = 3.5,
        length: float = 0.30,
        track_width: float = 0.25,
        Cd: float = 0.35,
        frontal_area: float = 0.05,
        rho: float = 1.225,
        Crr: float = 0.015,
        g: float = 9.81,
        max_torque: float = 2.5,
        wheel_radius: float = 0.04,
        max_velocity: float = 1.5,
        max_steering_angle: float = 0.6,
    ) -> None:
        """Create a vehicle with the given physical parameters.

        Parameters
        ----------
        mass : float
            Vehicle mass (kg). Must be > 0.
        length : float
            Wheelbase (distance between front and rear axles) (m).
        track_width : float
            Distance between left and right wheels (m).
        Cd : float
            Drag coefficient (dimensionless).
        frontal_area : float
            Frontal area (m^2).
        rho : float
            Air density (kg/m^3).
        Crr : float
            Coefficient of rolling resistance.
        g : float
            Gravitational acceleration (m/s^2).
        max_torque : float
            Maximum torque deliverable at the wheels (Nm).
        wheel_radius : float
            Radius of the wheels (m). Must be > 0.
        max_velocity : float
            Speed limiter (m/s) to prevent runaway integration.
        max_steering_angle : float
            Maximum steering angle (rad) allowed for the front wheels.

        Raises
        ------
        ValueError
            If mass or wheel_radius is not positive.
        """
        if mass <= 0:
            raise ValueError("mass must be positive")
        if wheel_radius <= 0:
            raise ValueError("wheel_radius must be positive")

        # Store all constants as named attributes for easy reference/tuning
        self.mass: float = mass
        self.length: float = length
        self.track_width: float = track_width
        self.Cd: float = Cd
        self.frontal_area: float = frontal_area
        self.rho: float = rho
        self.Crr: float = Crr
        self.g: float = g
        self.max_torque: float = max_torque
        self.wheel_radius: float = wheel_radius
        self.max_velocity: float = max_velocity
        self.max_steering_angle: float = max_steering_angle

        # Internal state
        self.state: PhysicsState = PhysicsState()

    # -----------------------------------------------------------------
    # Public API
    # -----------------------------------------------------------------
    def set_pose(self, x: float, y: float, heading: float) -> None:
        """Teleport the vehicle to a given pose (position and heading)."""
        self.state.x = x
        self.state.y = y
        self.state.heading = self._normalize_heading(heading)
        # Velocity and acceleration are left unchanged; caller can reset if needed

    def trigger_lift_fault(self, status: bool) -> None:
        """Simulate a lift fault (wheels off the ground)."""
        self.state.is_lifted = bool(status)

    def step(
        self,
        throttle_cmd: float,
        steering_angle: float,
        dt: float,
    ) -> PhysicsState:
        """Advance the simulation by one time step.

        Parameters
        ----------
        throttle_cmd : float
            Normalized throttle in [-1, 1] (reverse to forward). Values outside
            this range are clamped.
        steering_angle : float
            Front wheel steering angle (rad). Positive = left turn (CCW yaw).
        dt : float
            Time step (s). Must be positive.

        Returns
        -------
        PhysicsState
            The updated state after integrating the dynamics.
        """
        if dt <= 0:
            raise ValueError("dt must be positive")

        # Normalize inputs using the helper clamp
        throttle = self._clamp(throttle_cmd, -1.0, 1.0)
        delta = self._clamp(steering_angle, -self.max_steering_angle, self.max_steering_angle)

        if self.state.is_lifted:
            # Lift‑fault mode: body does not move, wheels spin freely
            self.state.wheel_slip = 1.0
            # Acceleration from torque (ignoring drag/roll while lifted)
            torque = throttle * self.max_torque
            F_wheel = torque / self.wheel_radius if self.wheel_radius != 0 else 0.0
            acceleration = F_wheel / self.mass
            # Integrate velocity (like in _integrate_state)
            self.state.velocity += acceleration * dt
            v_before = self.state.velocity   # velocity after integration, before clamping
            self.state.velocity = self._clamp(
                self.state.velocity, -self.max_velocity, self.max_velocity
            )
            if v_before != self.state.velocity:
                self.state.acceleration = 0.0
            else:
                self.state.acceleration = acceleration
            # Position and heading remain fixed
            self.state.yaw_rate = 0.0
            # x, y, heading unchanged
        else:
            # Normal mode: integrate using Newton's second law
            self.state.wheel_slip = 0.0
            # Compute net longitudinal force
            F_net = self._compute_net_force(throttle)
            self.state.acceleration = F_net / self.mass
            # Integrate the full state (velocity, heading, position)
            self._integrate_state(dt, throttle, delta)

        return self.state

    def get_skid_steer_velocities(self) -> Tuple[float, float]:
        """Convert bicycle state to equivalent left/right wheel speeds.

        Uses the current yaw rate and track width to compute the linear speed
        of each track (as if the vehicle were a skid‑steer platform).

        Returns
        -------
        (v_left, v_right) : tuple[float, float]
            Linear speed of left and right wheels (m/s).
        """
        v = self.state.velocity
        yaw = self.state.yaw_rate
        w = self.track_width
        v_left = v - (yaw * w / 2.0)
        v_right = v + (yaw * w / 2.0)
        return v_left, v_right

    # -----------------------------------------------------------------
    # Private helper methods
    # -----------------------------------------------------------------
    def _compute_tractive_force(self, throttle: float) -> float:
        """Force generated at the rear wheel from throttle command.

        Simple mapping: F = (throttle * max_torque) / wheel_radius
        """
        if self.wheel_radius == 0:
            return 0.0
        torque = throttle * self.max_torque
        return torque / self.wheel_radius

    def _compute_drag_force(self, velocity: float) -> float:
        """Aerodynamic drag force opposing motion.

        F_drag = 0.5 * rho * Cd * A * v^2, sign opposite to velocity.
        """
        return 0.5 * self.rho * self.Cd * self.frontal_area * velocity * abs(velocity)

    def _compute_rolling_resistance(self, velocity: float) -> float:
        """Rolling resistance force opposing motion.

        Only active when speed is above a tiny threshold to avoid stiction
        issues at exactly zero.
        """
        if abs(velocity) < self._ROLLING_RESISTANCE_VELOCITY_THRESHOLD:
            return 0.0
        return self.mass * self.g * self.Crr * math.copysign(1.0, velocity)

    def _compute_net_force(self, throttle: float) -> float:
        """Net longitudinal force acting on the vehicle.

        Returns
        -------
        float
            Tractive force minus drag and rolling resistance.
        """
        F_tractive = self._compute_tractive_force(throttle)
        F_drag = self._compute_drag_force(self.state.velocity)
        F_roll = self._compute_rolling_resistance(self.state.velocity)
        return F_tractive - F_drag - F_roll

    def _integrate_state(self, dt: float, throttle: float, delta: float) -> None:
        """Integrate vehicle state for normal (non‑lifted) mode.

        Updates velocity, yaw rate, heading, and position using Euler
        integration. Assumes ``self.state.acceleration`` has already been
        set from the net force.
        """
        # Integrate velocity
        self.state.velocity += self.state.acceleration * dt
        # Saturate to physical limits
        v_before = self.state.velocity
        self.state.velocity = self._clamp(
            self.state.velocity, -self.max_velocity, self.max_velocity
        )
        # If velocity was clamped (hit the limit), set acceleration to zero
        if v_before != self.state.velocity:
            self.state.acceleration = 0.0

        # Yaw rate from bicycle model: yaw_rate = (v / length) * tan(delta)
        # Guard against division by zero (length > 0 by construction) and
        # avoid taking tan of a huge angle when velocity is near zero.
        if abs(self.state.velocity) > self._VELOCITY_EPSILON and self.length != 0:
            self.state.yaw_rate = (self.state.velocity / self.length) * math.tan(delta)
        else:
            self.state.yaw_rate = 0.0

        # Integrate heading
        self.state.heading += self.state.yaw_rate * dt
        self.state.heading = self._normalize_heading(self.state.heading)

        # Integrate position (Euler)
        self.state.x += self.state.velocity * math.cos(self.state.heading) * dt
        self.state.y += self.state.velocity * math.sin(self.state.heading) * dt

    @staticmethod
    def _normalize_heading(angle: float) -> float:
        """Normalize an angle to the interval [-pi, pi] using atan2(sin, cos)."""
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def _clamp(value: float, low: float, high: float) -> float:
        """Clamp a value to [low, high]."""
        return max(low, min(high, value))


# -----------------------------------------------------------------
# Self‑test (executed only when run as a script)
# -----------------------------------------------------------------
if __name__ == "__main__":
    # Create three vehicles: leader and two followers
    leader = VehicleDynamics()
    follower1 = VehicleDynamics()
    follower2 = VehicleDynamics()

    # Initial pose: leader at origin, followers slightly behind on x‑axis
    leader.set_pose(0.0, 0.0, 0.0)
    follower1.set_pose(-0.5, 0.0, 0.0)
    follower2.set_pose(-1.0, 0.0, 0.0)

    # Simulation parameters
    dt = 0.02          # 50 Hz
    total_time = 2.0   # seconds
    steps = int(total_time / dt)
    print_interval = int(0.5 / dt)  # every ~0.5 s

    # Constant inputs: mild forward throttle, small left steering
    throttle_cmd = 0.3
    steering_angle = 0.05  # rad (~2.9 deg)

    print("=== Normal operation ===")
    for i in range(steps):
        leader.step(throttle_cmd, steering_angle, dt)
        follower1.step(throttle_cmd, steering_angle, dt)
        follower2.step(throttle_cmd, steering_angle, dt)

        if i % print_interval == 0:
            t = i * dt
            print(
                f"t={t:5.2f}s | "
                f"Leader: v={leader.state.velocity:5.3f} m/s, a={leader.state.acceleration:5.3f} m/s², "
                f"({leader.state.x:5.3f}, {leader.state.y:5.3f}) | "
                f"F1: v={follower1.state.velocity:5.3f}, "
                f"F2: v={follower2.state.velocity:5.3f}"
            )

    # Simulate a lift fault on follower2 for a short period
    print("\n=== Lift fault on follower2 ===")
    follower2.trigger_lift_fault(True)
    fault_steps = int(0.8 / dt)  # 0.8 seconds of lifted wheels
    for i in range(fault_steps):
        follower2.step(throttle_cmd, steering_angle, dt)
        if i % print_interval == 0:
            t = total_time + i * dt
            print(
                f"t={t:5.2f}s (lifted) | "
                f"F2: v={follower2.state.velocity:5.3f} m/s, a={follower2.state.acceleration:5.3f} m/s², "
                f"wheel_slip={follower2.state.wheel_slip:5.3f}, "
                f"pos=({follower2.state.x:5.3f}, {follower2.state.y:5.3f}), "
                f"heading={follower2.state.heading:5.3f} rad"
            )

    # Show final states
    print("\n=== Final states ===")
    print(
        f"Leader:  v={leader.state.velocity:5.3f}, a={leader.state.acceleration:5.3f}, "
        f"pos=({leader.state.x:5.3f}, {leader.state.y:5.3f})"
    )
    print(
        f"Follower1: v={follower1.state.velocity:5.3f}, a={follower1.state.acceleration:5.3f}, "
        f"pos=({follower1.state.x:5.3f}, {follower1.state.y:5.3f})"
    )
    print(
        f"Follower2: v={follower2.state.velocity:5.3f}, a={follower2.state.acceleration:5.3f}, "
        f"wheel_slip={follower2.state.wheel_slip:5.3f}, "
        f"pos=({follower2.state.x:5.3f}, {follower2.state.y:5.3f})"
    )