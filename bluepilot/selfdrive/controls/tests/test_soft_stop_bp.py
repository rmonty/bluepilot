import unittest

from openpilot.bluepilot.selfdrive.controls.soft_stop_bp import URGENT_A, soft_stop_floor, soften
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource

E2E = LongitudinalPlanSource.e2e
LEAD = LongitudinalPlanSource.lead0


class TestSoftStop(unittest.TestCase):
  def test_eases_the_end_of_a_stop(self):
    self.assertEqual(soften(-2.0, 1.0, E2E, False, 0.0), soft_stop_floor(1.0))
    self.assertGreater(soften(-2.0, 1.0, E2E, False, 0.0), -2.0)

  def test_never_asks_for_more_braking(self):
    for a in (-0.3, -0.8, -1.2):
      for v in (0.5, 1.5, 3.0):
        self.assertGreaterEqual(soften(a, v, E2E, False, 0.0), a)

  def test_floor_tapers_toward_standstill(self):
    floors = [soft_stop_floor(v) for v in (0.0, 1.0, 2.0, 4.0, 5.5)]
    self.assertEqual(floors, sorted(floors, reverse=True))

  def test_steps_aside(self):
    self.assertEqual(soften(-2.0, 1.0, LEAD, False, 0.0), -2.0)            # the lead-car follower
    self.assertEqual(soften(-2.0, 1.0, E2E, True, 8.0), -2.0)              # a car close ahead
    self.assertEqual(soften(URGENT_A - 0.1, 1.0, E2E, False, 0.0), URGENT_A - 0.1)  # an urgent stop
    self.assertEqual(soften(-2.0, 7.0, E2E, False, 0.0), -2.0)             # above its speed range
    self.assertEqual(soften(-2.0, 0.1, E2E, False, 0.0), -2.0)             # stopped: the stopping state holds
    self.assertEqual(soften(0.5, 1.0, E2E, False, 0.0), 0.5)               # not braking

  def test_far_lead_does_not_block(self):
    self.assertGreater(soften(-2.0, 1.0, E2E, True, 30.0), -2.0)


if __name__ == "__main__":
  unittest.main()
