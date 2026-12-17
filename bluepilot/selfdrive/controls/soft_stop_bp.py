"""Soft Stop: ease the last few mph of a stop instead of finishing at full braking.

At a light or sign the driving model usually keeps asking for -1.5 to -2.2 m/s^2 until the car is stopped, so the car
stops abruptly and a meter or two short of where the driver would. Below SOFT_V this caps how hard openpilot brakes,
tapering to a gentle hold at a standstill; the car rolls the rest of the way smoothly.

It only ever asks for less braking, and steps aside when:
- the plan comes from the lead-car follower (a car ahead keeps openpilot's normal gap),
- a lead is within LEAD_CLEAR_M,
- the request is harder than URGENT_A (something the model wants stopped now),
- BPSoftStop is off (read once a second).
The panda's limits are unchanged; this sits inside them.
"""
import numpy as np

from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource

SOFT_V = 5.5                 # m/s (12 mph): the floor starts here, above anything it binds at
FLOOR_BP = [0.0, 1.0, 2.0, 4.0, 5.5]   # m/s
FLOOR_V = [-0.6, -1.0, -1.4, -1.9, -2.5]  # m/s^2: the hardest braking allowed at each speed
URGENT_A = -2.8              # m/s^2: harder requests pass through untouched
LEAD_CLEAR_M = 15.0          # m: a lead closer than this turns it off


def soft_stop_floor(v_ego: float) -> float:
  """The hardest braking Soft Stop allows at this speed."""
  return float(np.interp(v_ego, FLOOR_BP, FLOOR_V))


def soften(a_target: float, v_ego: float, source, lead_present: bool, lead_d: float) -> float:
  """a_target, eased for the end of a stop when nothing is close ahead; otherwise unchanged."""
  if not 0.3 < v_ego < SOFT_V or a_target >= 0.0 or a_target < URGENT_A:
    return a_target
  if source not in (LongitudinalPlanSource.e2e, LongitudinalPlanSource.cruise):
    return a_target
  if lead_present and lead_d < LEAD_CLEAR_M:
    return a_target
  return max(a_target, soft_stop_floor(v_ego))


class SoftStop:
  def __init__(self):
    self.params = Params()
    self.enabled = self.params.get_bool("BPSoftStop")
    self.frame = 0

  def update(self, a_target: float, v_ego: float, source, radar_state) -> float:
    self.frame += 1
    if self.frame % 20 == 0:  # the planner runs at 20 Hz
      self.enabled = self.params.get_bool("BPSoftStop")
    if not self.enabled:
      return a_target
    lead = radar_state.leadOne
    return soften(a_target, v_ego, source, lead.present, lead.dRel)
