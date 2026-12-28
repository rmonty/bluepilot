import unittest

from openpilot.bluepilot.selfdrive.controls.soft_stop_bp import HOLD_A, HOLD_MAX_S, URGENT_A, SoftHold, soft_stop_floor, soften, stopping_distance
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource

E2E = LongitudinalPlanSource.e2e
LEAD = LongitudinalPlanSource.lead0


def ease(a, v, source=E2E, lead=False, d=0.0, follow=1.0):
  return soften(a, v, source, lead, d, follow)


class TestSoftStop(unittest.TestCase):
  def test_eases_the_end_of_a_stop(self):
    self.assertEqual(ease(-2.0, 1.0), soft_stop_floor(1.0))
    self.assertGreater(ease(-2.0, 1.0), -2.0)

  def test_never_asks_for_more_braking(self):
    for a in (-0.3, -0.8, -1.2):
      for v in (0.5, 1.5, 3.0):
        self.assertGreaterEqual(ease(a, v), a)

  def test_floor_tapers_toward_standstill(self):
    floors = [soft_stop_floor(v) for v in (0.0, 1.0, 2.0, 4.0, 5.5)]
    self.assertEqual(floors, sorted(floors, reverse=True))

  def test_steps_aside(self):
    self.assertEqual(ease(-2.0, 1.0, source=LEAD), -2.0)                # the lead-car follower
    self.assertEqual(ease(URGENT_A - 0.1, 1.0), URGENT_A - 0.1)         # an urgent stop
    self.assertEqual(ease(-2.0, 7.0), -2.0)                             # above its speed range
    self.assertEqual(ease(-2.0, 0.1), -2.0)                             # stopped: the stopping state holds
    self.assertEqual(ease(0.5, 1.0), 0.5)                               # not braking

  def test_eases_behind_a_car_only_with_room(self):
    self.assertEqual(ease(-2.0, 1.0, lead=True, d=8.0), soft_stop_floor(1.0))
    self.assertEqual(ease(-2.0, 1.0, lead=True, d=4.5), -2.0)
    self.assertEqual(ease(-2.0, 4.0, lead=True, d=8.0), -2.0)           # faster needs more room
    self.assertGreater(ease(-2.0, 4.0, lead=True, d=20.0), -2.0)

  def test_never_brakes_less_than_the_follower(self):
    self.assertEqual(ease(-2.0, 1.0, lead=True, d=20.0, follow=-1.6), -1.6)
    self.assertEqual(ease(-1.2, 1.0, lead=True, d=20.0, follow=-1.6), -1.2)

  def test_stopping_distance_grows_with_speed(self):
    d = [stopping_distance(v) for v in (0.0, 1.0, 2.0, 4.0, 5.5)]
    self.assertEqual(d, sorted(d))
    self.assertEqual(d[0], 0.0)


class TestSoftHold(unittest.TestCase):
  def setUp(self):
    self.hold = SoftHold()
    self.hold.enabled, self.hold.frame = True, -10**9  # do not reread the setting during the test

  def test_waits_only_while_creeping(self):
    self.assertTrue(self.hold.waiting(True, 0.15, False, HOLD_A))
    self.assertFalse(self.hold.waiting(True, 0.0, True, HOLD_A))        # standing: ramp to the hold
    self.assertFalse(self.hold.waiting(True, 3.0, False, HOLD_A))       # still driving
    self.assertFalse(self.hold.waiting(True, 0.15, False, -0.3))        # ramp up to HOLD_A first
    self.assertFalse(self.hold.waiting(False, 0.15, False, HOLD_A))

  def test_gives_up_after_a_while(self):
    waits = [self.hold.waiting(True, 0.2, False, HOLD_A) for _ in range(int(HOLD_MAX_S * 100) + 20)]
    self.assertTrue(waits[0])
    self.assertFalse(waits[-1])

  def test_off_setting_does_nothing(self):
    self.hold.enabled = False
    self.assertFalse(self.hold.waiting(True, 0.15, False, HOLD_A))


if __name__ == "__main__":
  unittest.main()
