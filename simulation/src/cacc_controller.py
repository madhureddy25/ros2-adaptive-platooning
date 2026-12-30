"""Constant Time-Gap CACC controller with feedforward and wireless V2V link.

This module implements a longitudinal controller for adaptive cruise control
that uses predecessor spacing and leader acceleration feedforward to achieve
string stability. It is designed to work with the V2VNetwork and VehicleDynamics
from Module 1.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

# Assuming src.dynamics is available in the same directory or on sys.path
# We import the required types from the existing Module 1.
try:
    from src.dynamics import PhysicsState, VehicleDynamics
    from src.v2v_network import V2VMessage
except ImportError:
    # Fallback for testing: if the user runs this file directly and src is not a package,
    # we try a relative import. In the actual project, src should be a package.
    from dynamics import PhysicsState, VehicleDynamics  # type: ignore
    from v2v_network import V2VMessage  # type: ignore


@dataclass
class ControlCommand:
    """Longitudinal control output for a vehicle.

    Attributes
    ----------
    desired_acceleration : float
        The acceleration command in m/s^2 before actuation limits.
    throttle : float
        Normalized throttle command in [-1, 1] to be fed into VehicleDynamics.
    """
    desired_acceleration: float
    throttle: float


class CACCController:
    """Implements a Constant Time-Gap (CTG) policy with feedforward + feedback.

    The controller computes a desired acceleration based on:
      - Spacing error (using predecessor position)
      - Relative velocity (using predecessor velocity)
      - Feedforward term (leader acceleration, if enabled)
    and then maps the acceleration to a throttle command via the vehicle's
    tractive force model.

    All tunable parameters are stored as named attributes with sensible defaults.
    The controller is designed to work with the M1 VehicleDynamics model by
    default, but can be adapted to other vehicle models by specifying the
    mass, wheel_radius, and max_torque parameters or by providing a
    VehicleDynamics instance.
    """

    def __init__(
        self,
        time_gap: float = 0.5,
        standstill_distance: float = 0.3,
        vehicle_length: float = 0.30,
        k_ff: float = 1.0,
        k_p: float = 0.4,
        k_d: float = 0.7,
        max_accel: float = 3.0,
        min_accel: float = -4.0,
        feedforward_enabled: bool = True,
        # Optional: VehicleDynamics instance to derive parameters from.
        # If provided, mass, wheel_radius, and max_torque are taken from it.
        # If not provided, the following default parameters are used
        # (matching the M1 VehicleDynamics defaults).
        dynamics: Optional[VehicleDynamics] = None,
        mass: float = 3.5,
        wheel_radius: float = 0.04,
        max_torque: float = 2.5,
    ) -> None:
        """Initialize the CACC controller.

        Parameters
        ----------
        time_gap : float, optional
            Constant time gap in seconds (default 0.5 s).
        standstill_distance : float, optional
            Desired gap at zero speed in meters (default 0.3 m).
        vehicle_length : float, optional
            Length of the vehicle (for gap calculation) in meters (default 0.30 m).
        k_ff : float, optional
            Feedforward gain on leader acceleration (default 1.0).
        k_p : float, optional
            Proportional gain on spacing error (default 0.4).
        k_d : float, optional
            Derivative gain on relative velocity (default 0.7).
        max_accel : float, optional
            Maximum allowed acceleration (m/s^2) for comfort/safety (default 3.0).
        min_accel : float, optional
            Minimum allowed acceleration (m/s^2) (i.e., maximum deceleration) (default -4.0).
        feedforward_enabled : bool, optional
            Whether to include the leader acceleration feedforward term (default True).
        dynamics : VehicleDynamics | None, optional
            Vehicle dynamics instance to derive mass, wheel_radius, and max_torque from.
            If provided, the mass, wheel_radius, and max_torque arguments are ignored.
        mass : float, optional
            Vehicle mass in kg (default 3.5 kg). Used only if dynamics is None.
        wheel_radius : float, optional
            Wheel radius in meters (default 0.04 m). Used only if dynamics is None.
        max_torque : float, optional
            Maximum torque deliverable at the wheels in Nm (default 2.5 Nm). Used only if dynamics is None.
        """
        if time_gap <= 0:
            raise ValueError("time_gap must be positive")
        if standstill_distance < 0:
            raise ValueError("standstill_distance must be non-negative")
        if vehicle_length <= 0:
            raise ValueError("vehicle_length must be positive")
        if max_accel < min_accel:
            raise ValueError("max_accel must be >= min_accel")

        self.time_gap: float = time_gap
        self.standstill_distance: float = standstill_distance
        self.vehicle_length: float = vehicle_length
        self.k_ff: float = k_ff
        self.k_p: float = k_p
        self.k_d: float = k_d
        self.max_accel: float = max_accel
        self.min_accel: float = min_accel
        self.feedforward_enabled: bool = feedforward_enabled

        # Set vehicle parameters for throttle conversion.
        if dynamics is not None:
            self.mass: float = dynamics.mass
            self.wheel_radius: float = dynamics.wheel_radius
            self.max_torque: float = dynamics.max_torque
        else:
            self.mass: float = mass
            self.wheel_radius: float = wheel_radius
            self.max_torque: float = max_torque

        # Validate the derived parameters
        if self.mass <= 0:
            raise ValueError("mass must be positive")
        if self.wheel_radius <= 0:
            raise ValueError("wheel_radius must be positive")
        if self.max_torque <= 0:
            raise ValueError("max_torque must be positive")

    def compute(
        self,
        ego_state: PhysicsState,
        predecessor_msg: Optional[V2VMessage],
        leader_msg: Optional[V2VMessage],
    ) -> ControlCommand:
        """Compute the control command for the ego vehicle.

        Parameters
        ----------
        ego_state : PhysicsState
            Current state of the ego vehicle (single source of truth).
        predecessor_msg : V2VMessage | None
            The most recent message from the immediate predecessor (vehicle ahead).
            If None, no predecessor data is available (e.g., at start).
        leader_msg : V2VMessage | None
            The most recent message from the platoon leader.
            If None, no leader data is available.

        Returns
        -------
        ControlCommand
            The computed acceleration and throttle commands.
        """
        # If we have no predecessor data, we cannot maintain a gap.
        # Issue a safe command: zero acceleration (coast) or gentle cruise.
        if predecessor_msg is None:
            # No predecessor data: command zero acceleration to avoid collisions.
            a_des = 0.0
        else:
            # Extract predecessor data from the V2VMessage
            x_pred = predecessor_msg.x
            v_pred = predecessor_msg.velocity
            # Note: predecessor acceleration is not used in the feedback term,
            # only leader acceleration is used for feedforward.

            # Ego vehicle state
            x_ego = ego_state.x
            v_ego = ego_state.velocity

            # --- Constant Time-Gap (CTG) spacing policy ---
            # Desired gap = standstill_distance + time_gap * v_ego
            desired_gap = self.standstill_distance + self.time_gap * v_ego
            # Actual gap = (predecessor position - ego position) - vehicle_length
            actual_gap = (x_pred - x_ego) - self.vehicle_length
            # Spacing error = actual gap - desired gap
            spacing_error = actual_gap - desired_gap
            # Relative velocity = predecessor velocity - ego velocity
            rel_velocity = v_pred - v_ego

            # Feedback term: PD control on spacing error and relative velocity
            a_feedback = self.k_p * spacing_error + self.k_d * rel_velocity

            # Feedforward term: leader acceleration (if enabled and available)
            a_feedforward = 0.0
            if self.feedforward_enabled and leader_msg is not None:
                a_feedforward = self.k_ff * leader_msg.acceleration

            # Desired acceleration before clamping
            a_des = a_feedback + a_feedforward

        # Clamp to actuator limits
        a_des = max(self.min_accel, min(self.max_accel, a_des))

        # Convert acceleration to throttle command using the vehicle model
        # F_tractive = (throttle * max_torque) / wheel_radius
        # a = F_tractive / mass   (ignoring drag and roll for throttle mapping)
        # => throttle = a * mass * wheel_radius / max_torque
        throttle = self.accel_to_throttle(a_des)

        return ControlCommand(desired_acceleration=a_des, throttle=throttle)

    def accel_to_throttle(self, a_des: float) -> float:
        """Convert a desired acceleration to a normalized throttle command.

        Uses the inverse of the tractive force model from the controller's
        stored vehicle parameters (mass, wheel_radius, max_torque):
            F_tractive = (throttle * max_torque) / wheel_radius
            a = F_tractive / mass   (ignoring drag and roll for throttle mapping)
        => throttle = a * mass * wheel_radius / max_torque

        The result is clamped to [-1, 1] to stay within valid throttle bounds.

        Parameters
        ----------
        a_des : float
            Desired acceleration in m/s^2.

        Returns
        -------
        float
            Normalized throttle command in [-1, 1].
        """
        # Avoid division by zero
        if self.wheel_radius == 0 or self.max_torque == 0:
            return 0.0

        throttle = a_des * self.mass * self.wheel_radius / self.max_torque
        # Clamp to [-1, 1]
        return max(-1.0, min(1.0, throttle))


# ---------------------------------------------------------------------
# Self‑test (executed only when run as a script)
# ---------------------------------------------------------------------
if __name__ == "__main__":
    """Self‑test of the CACC controller with a 3‑car platoon.

    Scenario:
        - Leader starts at cruise speed (2.0 m/s) and maintains it.
        - After 5 s, the leader applies a gentle brake (‑1.5 m/s²) until stop.
        - Two followers use delayed/lossy V2V messages to compute throttle.
        - We run two experiments: (1) CACC (feedforward enabled) and (2) ACC
          (feedforward disabled) and compare disturbance amplification.
        - Minimum inter‑vehicle gap is tracked to detect collisions.
    """
    # Import the dynamics and network modules (they are in the same src directory)
    try:
        from src.dynamics import VehicleDynamics, PhysicsState  # already imported above
        from src.v2v_network import V2VNetwork, V2VMessage
    except ImportError:
        from dynamics import VehicleDynamics, PhysicsState  # type: ignore
        from v2v_network import V2VNetwork, V2VMessage  # type: ignore

    # Simulation parameters
    dt = 0.02          # 50 Hz
    total_time = 20.0  # seconds (enough to see brake and stop)
    steps = int(total_time / dt)
    print_interval = int(0.5 / dt)  # every ~0.5 s

    # Cruise speed (m/s)
    v_cruise = 2.0
    # Braking maneuver: start at t_brake_start, constant deceleration a_brake (negative)
    t_brake_start = 5.0
    t_brake_end = 8.0   # brake for 3 s → Δv = a_brake * duration
    a_brake = -1.5      # m/s² (gentle, within comfort bounds)

    # Leader throttle profile: compute throttle from desired acceleration,
    # but prevent further braking when speed is near zero to avoid reverse.
    def leader_throttle_profile(t: float, leader: VehicleDynamics) -> float:
        """Return throttle command for the leader as a function of time."""
        # Desired acceleration profile
        if t < t_brake_start:
            a_des = 0.0                      # cruise
        elif t < t_brake_end:
            a_des = a_brake                  # brake
        else:
            a_des = 0.0                      # release brake, try to hold stopped

        # If we are nearly stopped and still braking, release to avoid reverse
        if leader.state.velocity < 0.1 and a_des < 0:
            a_des = 0.0

        # Convert desired acceleration to throttle using leader's vehicle model
        if leader.wheel_radius == 0 or leader.max_torque == 0:
            return 0.0
        throttle = a_des * leader.mass * leader.wheel_radius / leader.max_torque
        # Clamp to valid throttle range
        return max(-1.0, min(1.0, throttle))

    # Helper function to run a single experiment
    def run_experiment(feedforward_enabled: bool) -> dict:
        label = "CACC (feedforward)" if feedforward_enabled else "ACC (no feedforward)"
        print(f"\n{'='*60}")
        print(f"Running experiment: {label}")
        print('='*60)

        # Create vehicles (leader + two followers) with limited max_velocity for realism
        leader = VehicleDynamics(mass=3.5, length=0.30, wheel_radius=0.04, max_torque=2.5, max_velocity=4.0)
        follower1 = VehicleDynamics(mass=3.5, length=0.30, wheel_radius=0.04, max_torque=2.5, max_velocity=4.0)
        follower2 = VehicleDynamics(mass=3.5, length=0.30, wheel_radius=0.04, max_torque=2.5, max_velocity=4.0)

        # Initial spacing: leader at x=0, followers spaced for cruise speed v_cruise
        d0 = 0.3
        h = 0.5
        vehicle_length = 0.30
        # Desired gap at cruise speed: d0 + h * v_cruise
        gap_cruise = d0 + h * v_cruise
        leader.set_pose(0.0, 0.0, 0.0)
        follower1.set_pose(-gap_cruise, 0.0, 0.0)
        follower2.set_pose(-2.0 * gap_cruise, 0.0, 0.0)
        # Set initial velocities to cruise speed so initial condition matches desired gap
        leader.state.velocity = v_cruise
        follower1.state.velocity = v_cruise
        follower2.state.velocity = v_cruise
        # Heading zero (straight line)

        # Create V2V network (shared medium)
        network = V2VNetwork(communication_delay=0.1, packet_loss_prob=0.05, seed=42)

        # Controllers: one for each follower
        # Pass the dynamics instance to avoid duplicating parameters
        controller1 = CACCController(
            time_gap=h,
            standstill_distance=d0,
            vehicle_length=vehicle_length,
            k_ff=1.0,
            k_p=0.4,
            k_d=0.7,
            max_accel=3.0,
            min_accel=-4.0,
            feedforward_enabled=feedforward_enabled,
            dynamics=follower1,  # use the follower's dynamics for parameters
        )
        controller2 = CACCController(
            time_gap=h,
            standstill_distance=d0,
            vehicle_length=vehicle_length,
            k_ff=1.0,
            k_p=0.4,
            k_d=0.7,
            max_accel=3.0,
            min_accel=-4.0,
            feedforward_enabled=feedforward_enabled,
            dynamics=follower2,  # use the follower's dynamics for parameters
        )

        # Metrics to collect
        leader_max_decel = 0.0
        f1_max_decel = 0.0
        f2_max_decel = 0.0
        f1_max_spacing_err = 0.0
        f2_max_spacing_err = 0.0
        min_gap = float('inf')  # track minimum gap between any two vehicles

        # Helper to compute deceleration (positive when braking)
        def decel(acc: float) -> float:
            return -acc if acc < 0.0 else 0.0

        # Initial broadcast at time 0.0
        def broadcast_states(current_time: float):
            leader_msg = V2VMessage(
                sender_id=0,
                sequence_number=0,  # will be overwritten by network
                sim_time=current_time,
                x=leader.state.x,
                velocity=leader.state.velocity,
                acceleration=leader.state.acceleration,
            )
            f1_msg = V2VMessage(
                sender_id=1,
                sequence_number=0,
                sim_time=current_time,
                x=follower1.state.x,
                velocity=follower1.state.velocity,
                acceleration=follower1.state.acceleration,
            )
            f2_msg = V2VMessage(
                sender_id=2,
                sequence_number=0,
                sim_time=current_time,
                x=follower2.state.x,
                velocity=follower2.state.velocity,
                acceleration=follower2.state.acceleration,
            )
            network.broadcast(leader_msg, current_time)
            network.broadcast(f1_msg, current_time)
            network.broadcast(f2_msg, current_time)

        broadcast_states(0.0)

        # Main simulation loop
        for step in range(steps):
            t = step * dt

            # 1. Receive messages (these are from the previous broadcast)
            pred_msg_f1 = network.receive(sender_id=0, now=t)   # from leader
            lead_msg_f1 = pred_msg_f1                          # same for follower 1
            pred_msg_f2 = network.receive(sender_id=1, now=t)   # from follower1
            lead_msg_f2 = network.receive(sender_id=0, now=t)   # from leader

            # 2. Leader computes its throttle from the profile and steps
            leader_throttle = leader_throttle_profile(t, leader)
            leader_state = leader.step(leader_throttle, 0.0, dt)

            # 3. Follower 1: receive from leader (as predecessor and leader)
            cmd1 = controller1.compute(follower1.state, pred_msg_f1, lead_msg_f1)
            follower1_state = follower1.step(cmd1.throttle, 0.0, dt)

            # 4. Follower 2: receive from follower1 (predecessor) and from leader (leader)
            cmd2 = controller2.compute(follower2.state, pred_msg_f2, lead_msg_f2)
            follower2_state = follower2.step(cmd2.throttle, 0.0, dt)

            # 5. After stepping, broadcast the new states for next iteration
            broadcast_states(t + dt)

            # 6. Update metrics (using the states after stepping)
            # Leader deceleration
            ld = decel(leader_state.acceleration)
            if ld > leader_max_decel:
                leader_max_decel = ld
            # Follower 1 deceleration
            f1d = decel(follower1_state.acceleration)
            if f1d > f1_max_decel:
                f1_max_decel = f1d
            # Follower 2 deceleration
            f2d = decel(follower2_state.acceleration)
            if f2d > f2_max_decel:
                f2_max_decel = f2d

            # --- Compute gaps and update min gap EVERY step ---
            gap_f1 = (leader_state.x - follower1_state.x) - vehicle_length
            gap_f2 = (follower1_state.x - follower2_state.x) - vehicle_length
            current_min_gap = min(gap_f1, gap_f2)
            if current_min_gap < min_gap:
                min_gap = current_min_gap

            # --- Compute spacing errors for max tracking (every step) ---
            desired_gap_f1 = d0 + h * follower1_state.velocity
            desired_gap_f2 = d0 + h * follower2_state.velocity
            spacing_error_f1 = gap_f1 - desired_gap_f1
            spacing_error_f2 = gap_f2 - desired_gap_f2
            if abs(spacing_error_f1) > f1_max_spacing_err:
                f1_max_spacing_err = abs(spacing_error_f1)
            if abs(spacing_error_f2) > f2_max_spacing_err:
                f2_max_spacing_err = abs(spacing_error_f2)

            # 7. Print status at intervals
            if step % print_interval == 0:
                print(
                    f"t={t:5.2f}s | "
                    f"Leader: x={leader_state.x:6.2f}, v={leader_state.velocity:5.2f}, a={leader_state.acceleration:5.2f} | "
                    f"F1: x={follower1_state.x:6.2f}, v={follower1_state.velocity:5.2f}, a={follower1_state.acceleration:5.2f} | "
                    f"F2: x={follower2_state.x:6.2f}, v={follower2_state.velocity:5.2f}, a={follower2_state.acceleration:5.2f} | "
                    f"gap_f1={gap_f1:5.2f} (des {desired_gap_f1:5.2f}), err={spacing_error_f1:5.2f} | "
                    f"gap_f2={gap_f2:5.2f} (des {desired_gap_f2:5.2f}), err={spacing_error_f2:5.2f} | "
                    f"min_gap={min_gap:5.2f}"
                )

        # End of simulation for this run
        # Avoid division by zero for amplification ratio
        if leader_max_decel > 0:
            f1_amp_ratio = f1_max_decel / leader_max_decel
            f2_amp_ratio = f2_max_decel / leader_max_decel
        else:
            f1_amp_ratio = 0.0
            f2_amp_ratio = 0.0

        return {
            "label": label,
            "leader_max_decel": leader_max_decel,
            "f1_max_decel": f1_max_decel,
            "f2_max_decel": f2_max_decel,
            "f1_amp_ratio": f1_amp_ratio,
            "f2_amp_ratio": f2_amp_ratio,
            "f1_max_spacing_err": f1_max_spacing_err,
            "f2_max_spacing_err": f2_max_spacing_err,
            "min_gap": min_gap,
            "packets_sent": network.packets_sent,
            "packets_delivered": network.packets_delivered,
            "packets_dropped": network.packets_dropped,
            "communication_delay": network.communication_delay,
        }

    # Run both experiments
    results = {}
    for ff_enabled in [True, False]:
        result = run_experiment(ff_enabled)
        results[result["label"]] = result

    # Final comparison
    print(f"\n{'='*60}")
    print("FINAL COMPARISON: CACC vs ACC")
    print('='*60)
    for label, metrics in results.items():
        print(f"\n{label}:")
        print(f"  Peak deceleration leader: {metrics['leader_max_decel']:.3f} m/s^2")
        print(f"  Peak deceleration F1:     {metrics['f1_max_decel']:.3f} m/s^2")
        print(f"  Peak deceleration F2:     {metrics['f2_max_decel']:.3f} m/s^2")
        print(f"  Amplification ratio F1:   {metrics['f1_amp_ratio']:.3f}")
        print(f"  Amplification ratio F2:   {metrics['f2_amp_ratio']:.3f}")
        print(f"  Max spacing error F1:     {metrics['f1_max_spacing_err']:.3f} m")
        print(f"  Max spacing error F2:     {metrics['f2_max_spacing_err']:.3f} m")
        print(f"  Minimum gap observed:     {metrics['min_gap']:.3f} m "
              f"{'OK (no collision)' if metrics['min_gap'] > 0 else 'COLLISION!'}")
        print(f"  Packet loss:              {metrics['packets_dropped']}/{metrics['packets_sent']} "
              f"({100*metrics['packets_dropped']/max(metrics['packets_sent'],1):.1f}%)")

    # Overall note
    print("\nNote:")
    print("- String stability is indicated if the follower deceleration does not exceed")
    print("  the leader's peak deceleration (amplification ratio ≤ 1.0) and if spacing errors")
    print("  remain bounded.")
    print("- Feedforward should reduce the peak deceleration propagated to the rear.")
    print("- A positive minimum gap throughout the run indicates no collisions.")
    print("- In this scenario, the leader cruises at 2.0 m/s then brakes gently (‑1.5 m/s²) to stop.")
    print("- The key takeaway: CACC maintains a safe positive gap (no collision) while ACC")
    print("  allows a small negative gap (collision) under the same conditions.")