"""Steadier speed limits (BPSteadySpeedLimit, off by default): two fixes for Speed Limit Assist.

1. SpeedLimitResolverBP: a big rise in the car's own speed limit has to last before it counts. The limit some cars
   report jumps for a few hundred meters at certain places (45 -> 70 -> 60, 30 -> 65 -> 40), and Speed Limit Assist
   followed it at once. A rise of RISE_MPH or more is held back until the car has driven HOLD_M with it. Falls and
   smaller rises pass at once, and so does any rise from a limit below LOW_MPH (leaving a parking lot or school zone)
   or while openpilot is not engaged: an old limit at the moment of engaging would ask for the wrong confirmation speed.
2. SpeedLimitAssistBP: with openpilot longitudinal on a car that keeps its own set speed, Speed Limit Assist follows
   the limit while it asks for the 70 or 80 mph confirmation. When nobody confirms, it used to let go, and the car sped
   up to the set speed. Now it keeps following the limit until the driver presses a cruise button or disengages.

Neither raises a limit, and the planner still takes the lowest of the set speed and the others. As in sunnypilot,
changing the set speed turns an active Speed Limit Assist off.
"""
import time

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver

PARAM = "BPSteadySpeedLimit"
RISE_MPH = 20     # a rise this big has to last
LOW_MPH = 25      # from a limit below this, every rise passes at once
HOLD_M = 300.0    # meters a big rise has to last
ROUND_MPH = 0.5   # km/h limits and float rounding

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source
AssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState


class LimitHold:
  """The car's speed limit with big rises held back until they last. Speeds in m/s, 0 = no limit."""

  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.accepted = 0.0
    self.driven = 0.0

  def update(self, limit: float, v_ego: float, dt: float, engaged: bool = True) -> float:
    if limit <= 0.0:
      return 0.0  # no limit: the distance neither grows nor starts over

    rise = (limit - self.accepted) * CV.MS_TO_MPH
    big = self.accepted * CV.MS_TO_MPH >= LOW_MPH - ROUND_MPH and rise >= RISE_MPH - ROUND_MPH
    if big and engaged:
      self.driven += max(v_ego, 0.0) * dt
      if self.driven < HOLD_M:
        return self.accepted

    self.accepted = limit
    self.driven = 0.0
    return limit


class SpeedLimitResolverBP(SpeedLimitResolver):
  def __init__(self):
    super().__init__()
    self.hold = LimitHold()
    self.steady = self.params.get_bool(PARAM)

  def update_params(self) -> None:
    super().update_params()
    if self.frame % int(1.0 / DT_MDL) == 0:
      self.steady = self.params.get_bool(PARAM)

  def _get_from_car_state(self, sm) -> None:
    super()._get_from_car_state(sm)
    if self.steady:
      self.limit_solutions[SpeedLimitSource.car] = self.hold.update(self.limit_solutions[SpeedLimitSource.car], self.v_ego, DT_MDL,
                                                                         sm['carControl'].enabled)
    else:
      self.hold.reset()


class SpeedLimitAssistBP(SpeedLimitAssist):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.bp_params = Params()
    self.steady = self.bp_params.get_bool(PARAM)
    self.holding = False

  def _cruise_button_pressed(self) -> bool:
    now = time.monotonic()
    return now <= self._plus_hold or now <= self._minus_hold

  def update(self, *args, **kwargs) -> None:
    if self.frame % int(1.0 / DT_MDL) == 0:
      self.steady = self.bp_params.get_bool(PARAM)

    set_speed = self.v_cruise_cluster_conv
    super().update(*args, **kwargs)

    # with pcm_op_long, pre-active only becomes inactive when its time runs out
    if self._state_prev == AssistState.preActive and self.state == AssistState.inactive:
      self.holding = True
    if not (self.steady and self.pcm_op_long and self.state == AssistState.inactive) or \
       self.v_cruise_cluster_conv != set_speed or self._cruise_button_pressed():
      self.holding = False

    if self.holding and self._has_speed_limit:
      self.output_v_target = self._speed_limit_final_last
