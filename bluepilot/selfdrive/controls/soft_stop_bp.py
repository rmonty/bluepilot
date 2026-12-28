"""Soft Stop: ease the last few mph of a stop instead of finishing at full braking.

At a light or sign the driving model usually keeps asking for -1.5 to -2.2 m/s^2 until the car is stopped, so the car
stops abruptly and a meter or two short of where the driver would. Below SOFT_V this caps how hard openpilot brakes,
tapering to a gentle hold at a standstill; the car rolls the rest of the way smoothly.

It only ever asks for less braking, and never less than the lead-car follower asks for, so a car ahead keeps
openpilot's normal gap. It steps aside when:
- the plan comes from the lead-car follower,
- a car ahead is too close: the eased stop, plus the brakes' lag, would not end LEAD_MARGIN_M short of it even if
  that car were already stopped,
- the request is harder than URGENT_A (something the model wants stopped now),
- BPSoftStop is off (read once a second).
The panda's limits are unchanged; this sits inside them.

SoftHold: openpilot's stopping state ramps the brakes toward a hard hold as soon as the plan says "stop", while the
car may still be creeping. It keeps that ramp at HOLD_A until the car is standing, for at most HOLD_MAX_S so a slope
cannot keep the hold off.
"""
import numpy as np

from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource

SOFT_V = 5.5                 # m/s (12 mph): the floor starts here, above anything it binds at
FLOOR_BP = [0.0, 1.0, 2.0, 4.0, 5.5]   # m/s
FLOOR_V = [-0.6, -1.0, -1.4, -1.9, -2.5]  # m/s^2: the hardest braking allowed at each speed
URGENT_A = -2.8              # m/s^2: harder requests pass through untouched
LEAD_MARGIN_M = 4.0          # m: the eased stop must end at least this far short of a car ahead
BRAKE_LAG_S = 0.5            # s of travel before a braking request takes effect
HOLD_A = -0.8                # m/s^2: the stopping ramp waits here while the car is still moving
HOLD_BELOW_V = 1.0           # m/s: faster than this the ramp does not wait
HOLD_MAX_S = 1.5             # s: longest wait


def soft_stop_floor(v_ego: float) -> float:
  """The hardest braking Soft Stop allows at this speed."""
  return float(np.interp(v_ego, FLOOR_BP, FLOOR_V))


def stopping_distance(v_ego: float) -> float:
  """Metres an eased stop needs from v_ego: braking at the floor all the way down, after the brakes' lag."""
  v = np.linspace(0.0, max(v_ego, 0.0), 50)
  x = v / -np.interp(v, FLOOR_BP, FLOOR_V)  # ds/dv = v / deceleration
  return float(v_ego * BRAKE_LAG_S + np.sum((x[1:] + x[:-1]) / 2) * (v[1] - v[0]))


def soften(a_target: float, v_ego: float, source, lead_present: bool, lead_d: float, a_follow: float) -> float:
  """a_target, eased for the end of a stop when there is room; otherwise unchanged. a_follow is the lead-car
  follower's own target: the result never brakes less than that."""
  if not 0.3 < v_ego < SOFT_V or a_target >= 0.0 or a_target < URGENT_A:
    return a_target
  if source not in (LongitudinalPlanSource.e2e, LongitudinalPlanSource.cruise):
    return a_target
  if lead_present and lead_d - stopping_distance(v_ego) < LEAD_MARGIN_M:
    return a_target
  return max(a_target, min(soft_stop_floor(v_ego), a_follow))


class SoftStop:
  def __init__(self):
    self.params = Params()
    self.enabled = self.params.get_bool("BPSoftStop")
    self.frame = 0

  def update(self, a_target: float, v_ego: float, source, radar_state, a_follow: float) -> float:
    self.frame += 1
    if self.frame % 20 == 0:  # the planner runs at 20 Hz
      self.enabled = self.params.get_bool("BPSoftStop")
    if not self.enabled:
      return a_target
    lead = radar_state.leadOne
    return soften(a_target, v_ego, source, lead.present, lead.dRel, a_follow)


class SoftHold:
  def __init__(self):
    self.params = Params()
    self.enabled = self.params.get_bool("BPSoftStop")
    self.frame = 0
    self.waited = 0

  def waiting(self, stopping: bool, v_ego: float, standstill: bool, output_accel: float) -> bool:
    """True while the stopping state should keep output_accel as it is instead of braking harder."""
    self.frame += 1
    if self.frame % 100 == 0:  # longitudinal control runs at 100 Hz
      self.enabled = self.params.get_bool("BPSoftStop")
    if not stopping:
      self.waited = 0
      return False
    if not self.enabled or standstill or v_ego >= HOLD_BELOW_V or output_accel > HOLD_A:
      return False
    self.waited += 1
    return self.waited <= HOLD_MAX_S / DT_CTRL
