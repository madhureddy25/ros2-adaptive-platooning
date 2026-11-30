"""PLATOON-X rover controller package (pure Python 3, no third-party dependencies)."""
from .messages import EgoState, V2VMessage, compensate, info_age
from .cacc import CACCController
from .adaptive_gap import AdaptiveTimeGap
from .link_envelope import (CRITICAL, NORMAL, WARNING, LinkAwareEnvelope, LinkReliabilityEstimator,
                            SpeedCap, ff_accel)
from .acc_fallback import FallbackSwitch, RangeTracker, SensorACC
from .strategies import STRATEGIES, STRATEGIES_V3, EventTrigger
from .params import ROVER, ROVER_V3, SIM_HMMWV, SIM_HMMWV_V3, PlatoonParams
from .fallback_v3 import FallbackConfig, FallbackV3, guard_limit, predict_gap, shift_x
from .sscacc import SSCACC, SSCACCConfig
from . import stability
from .platoon_controller import FollowerController, FollowerOutput, LeaderController
from .rover_bridge import AccelToPWM, ClockedReceiver, OdometryState
from .v2v_link import DisturbanceInjector, V2VLink
from .run_logger import COLUMNS, RunLogger

__all__ = [n for n in dir() if not n.startswith("_")]
