"""PLATOON-X rover controller package (pure Python 3, no third-party dependencies)."""
from .messages import EgoState, V2VMessage, compensate, info_age
from .cacc import CACCController
from .adaptive_gap import AdaptiveTimeGap
from .link_envelope import (CRITICAL, NORMAL, WARNING, LinkAwareEnvelope, LinkReliabilityEstimator,
                            SpeedCap, ff_accel)
from .acc_fallback import FallbackSwitch, RangeTracker, SensorACC
from .strategies import STRATEGIES, EventTrigger
from .params import ROVER, SIM_HMMWV, PlatoonParams
from .platoon_controller import FollowerController, FollowerOutput, LeaderController
from .rover_bridge import AccelToPWM, ClockedReceiver, OdometryState

__all__ = [n for n in dir() if not n.startswith("_")]
