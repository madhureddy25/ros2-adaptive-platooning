"""Communication-quality monitor — CONTRIBUTION C1 (Phase 6).

Estimates one-way latency, packet-loss fraction and effective message rate from
the incoming V2V stream, then classifies the link into three states that the
adaptive controller consumes.

Thresholds below are STARTING POINTS — tune them against your tc/netem sweeps
(20/50/100/200 ms delay, and loss/jitter/blackout).
"""
from dataclasses import dataclass
from enum import Enum


class LinkState(Enum):
    NORMAL = "NORMAL"
    WARNING = "WARNING"
    CRITICAL = "CRITICAL"


@dataclass
class LinkQuality:
    latency_ms: float
    loss_frac: float
    rate_hz: float


def classify(q: LinkQuality) -> LinkState:
    """Map measured link quality to a discrete state. TODO: tune thresholds."""
    if q.loss_frac > 0.30 or q.latency_ms > 200 or q.rate_hz < 5:
        return LinkState.CRITICAL
    if q.loss_frac > 0.10 or q.latency_ms > 80 or q.rate_hz < 12:
        return LinkState.WARNING
    return LinkState.NORMAL


# ROS 2 node wrapper (fill in once the V2V msg type exists)
def main():
    import rclpy
    from rclpy.node import Node

    class CommMonitor(Node):
        def __init__(self):
            super().__init__("comm_monitor")
            self.get_logger().info("CommMonitor up. TODO: measure latency/loss/rate, publish LinkState.")
            # TODO: subscribe to /robotX/v2v_state, compute LinkQuality over a sliding window,
            #       publish classify(q) on /robotX/link_state

    rclpy.init()
    node = CommMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
