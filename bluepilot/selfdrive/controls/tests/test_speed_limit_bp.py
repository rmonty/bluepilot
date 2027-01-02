import time
from types import SimpleNamespace
from unittest import mock

from openpilot.cereal import custom
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import CAR
from openpilot.bluepilot.selfdrive.controls.speed_limit_bp import HOLD_M, PARAM, LimitHold, SpeedLimitAssistBP, SpeedLimitResolverBP
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode, Policy
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import PRE_ACTIVE_GUARD_PERIOD
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

MPH = CV.MPH_TO_MS
AssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState


def drive(hold: LimitHold, mph: float, meters: float, v: float = 20.0) -> list[int]:
  return [round(hold.update(mph * MPH, v, DT_MDL) / MPH) for _ in range(round(meters / (v * DT_MDL)))]


class TestLimitHold(OpenpilotTestCase):
  def setup_method(self):
    self.hold = LimitHold()

  def test_short_jump_never_shows(self):
    self.assertEqual(set(drive(self.hold, 45, 100)), {45})
    self.assertEqual(set(drive(self.hold, 70, 145)), {45})
    self.assertEqual(set(drive(self.hold, 60, 100)), {60})

  def test_lasting_rise_counts_after_the_distance(self):
    drive(self.hold, 45, 100)
    got = drive(self.hold, 70, HOLD_M + 20)
    self.assertEqual(got[0], 45)
    self.assertEqual(got[-1], 70)
    self.assertAlmostEqual(got.count(45) * 20 * DT_MDL, HOLD_M, delta=2)

  def test_first_limit_small_rises_and_falls_pass_at_once(self):
    for mph in (65, 30, 45, 60, 35, 50):
      self.assertEqual(drive(self.hold, mph, 1)[0], mph)

  def test_rise_from_a_very_low_limit_passes_at_once(self):
    drive(self.hold, 5, 50)
    self.assertEqual(drive(self.hold, 45, 1)[0], 45)

  def test_lost_limit_neither_counts_nor_forgets(self):
    drive(self.hold, 45, 100)
    drive(self.hold, 70, 200)
    self.assertEqual(set(drive(self.hold, 0, 500)), {0})
    self.assertEqual(drive(self.hold, 70, 1)[0], 45)
    self.assertEqual(drive(self.hold, 70, 110)[-1], 70)

  def test_standing_still_does_not_count(self):
    drive(self.hold, 30, 100)
    self.assertEqual({round(self.hold.update(60 * MPH, 0.0, DT_MDL) / MPH) for _ in range(2000)}, {30})

  def test_not_engaged_follows_the_car(self):
    drive(self.hold, 35, 100)
    self.assertEqual(round(self.hold.update(60 * MPH, 20.0, DT_MDL, engaged=False) / MPH), 60)
    self.assertEqual(drive(self.hold, 60, 1)[0], 60)  # engaging then starts from the real limit

  def test_two_jumps_do_not_add_up(self):
    drive(self.hold, 45, 100)
    for _ in range(3):
      self.assertEqual(set(drive(self.hold, 70, 200)), {45})
      drive(self.hold, 45, 20)

  def test_never_above_the_reported_limit(self):
    for mph in (45, 70, 60, 35, 65, 30, 55, 25, 45):
      self.assertLessEqual(max(drive(self.hold, mph, 180)), mph)


class TestResolver(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()
    self.params.put("SpeedLimitPolicy", int(Policy.car_state_priority), block=True)
    self.params.put("SpeedLimitOffsetType", 0, block=True)

  def limits(self, *mph, engaged=True):
    resolver, got = SpeedLimitResolverBP(), []
    for limit in mph:
      sm = {"carStateSP": SimpleNamespace(speedLimit=limit * MPH), "carControl": SimpleNamespace(enabled=engaged)}
      with mock.patch.object(resolver, "_get_from_map_data"):
        resolver.update(20.0, sm)
      got.append(round(resolver.speed_limit / MPH))
    return got

  def test_setting(self):
    self.params.put_bool(PARAM, False, block=True)
    self.assertEqual(self.limits(45, 70, 60), [45, 70, 60])
    self.params.put_bool(PARAM, True, block=True)
    self.assertEqual(self.limits(45, 70, 60), [45, 45, 60])
    self.assertEqual(self.limits(45, 70, 60, engaged=False), [45, 70, 60])


class TestAssist(OpenpilotTestCase):
  """A Ford with openpilot longitudinal, set to 70 mph in a 50 zone: Speed Limit Assist wants 80 to confirm."""

  def setup_method(self):
    self.params = Params()
    self.params.put("SpeedLimitMode", int(Mode.assist), block=True)
    self.params.put_bool("IsMetric", False, block=True)
    self.params.put_bool(PARAM, True, block=True)
    self.build()

  def build(self):
    CI = interfaces[CAR.FORD_MUSTANG_MACH_E_MK1]
    CP = CI.get_non_essential_params(CAR.FORD_MUSTANG_MACH_E_MK1)
    CP_SP = CI.get_non_essential_params_sp(CP, CAR.FORD_MUSTANG_MACH_E_MK1)
    CP.openpilotLongitudinalControl = True
    sunnypilot_interfaces.setup_interfaces(CI(CP, CP_SP), self.params)
    self.sla = SpeedLimitAssistBP(CP, CP_SP)
    self.assertTrue(self.sla.pcm_op_long)

  def run_for(self, seconds, limit=50, set_speed=70, engaged=True):
    for _ in range(round(seconds / DT_MDL)):
      self.sla.update(engaged, False, 45 * MPH, 0.0, set_speed * MPH, limit * MPH, limit * MPH, True, 0.0, EventsSP())
    return round(self.sla.output_v_target / MPH) if self.sla.output_v_target != V_CRUISE_UNSET else None

  def time_out(self):
    self.assertEqual(self.run_for(5), 50)
    self.assertEqual(self.sla.state, AssistState.preActive)
    got = self.run_for(PRE_ACTIVE_GUARD_PERIOD[True])
    self.assertEqual(self.sla.state, AssistState.inactive)
    return got

  def test_keeps_the_limit_when_nobody_confirms(self):
    self.assertEqual(self.time_out(), 50)
    self.assertEqual(self.run_for(120), 50)
    self.assertEqual(self.run_for(1, limit=40), 40)  # and follows it
    self.assertEqual(self.run_for(1, limit=55), 55)

  def test_off_lets_go_as_before(self):
    self.params.put_bool(PARAM, False, block=True)
    self.build()
    self.assertIsNone(self.time_out())

  def test_set_speed_change_releases(self):
    self.time_out()
    self.assertIsNone(self.run_for(0.1, set_speed=65))
    self.assertIsNone(self.run_for(5, set_speed=65))

  def test_cruise_button_releases_without_a_set_speed_change(self):
    self.time_out()
    self.sla._plus_hold = time.monotonic() + 0.5
    self.assertIsNone(self.run_for(DT_MDL))
    self.sla._plus_hold = 0.0
    self.assertIsNone(self.run_for(5))

  def test_disengaging_releases_and_engaging_starts_over(self):
    self.time_out()
    self.assertIsNone(self.run_for(1, engaged=False))
    self.assertEqual(self.time_out(), 50)

  def test_turning_the_setting_off_releases(self):
    self.time_out()
    self.params.put_bool(PARAM, False, block=True)
    self.assertIsNone(self.run_for(1.1))

  def test_confirming_still_works(self):
    self.run_for(5)
    self.assertEqual(self.run_for(1, set_speed=80), 50)
    self.assertEqual(self.sla.state, AssistState.active)
    self.assertFalse(self.sla.holding)
