"""BluePilot: the navigation lane suggestion (display only)."""
import unittest
from types import SimpleNamespace as NS

from openpilot.selfdrive.ui.bp.onroad import nav_lane_hint as h


def model(far_left=0.0, far_right=0.0, left_room=1.0, right_room=1.0):
  """A modelV2 stand-in: own lane lines at -1.8 / +1.8 m, road edges `room` beyond them."""
  def line(y):
    return NS(y=[y])
  return NS(laneLineProbs=[far_left, 0.9, 0.9, far_right],
            laneLines=[line(-5.5), line(-1.8), line(1.8), line(5.5)],
            roadEdges=[line(-1.8 - left_room), line(1.8 + right_room)])


def instr(t="off ramp", m="slight right", d=800.0):
  return NS(maneuverType=t, maneuverModifier=m, maneuverDistance=d)


class TestNavLaneHint(unittest.TestCase):
  def test_side(self):
    self.assertEqual(h.maneuver_side("off ramp", "slight right"), "right")
    self.assertEqual(h.maneuver_side("fork", "slight left"), "left")
    self.assertIsNone(h.maneuver_side("continue", "right"))
    self.assertIsNone(h.maneuver_side("turn", "uturn"))
    self.assertIsNone(h.maneuver_side("off ramp", "straight"))

  def test_lane_on_side_needs_line_and_room(self):
    self.assertTrue(h.lane_on_side(model(far_right=0.8, right_room=4.0), "right"))
    self.assertFalse(h.lane_on_side(model(far_right=0.8, right_room=1.5), "right"))  # shoulder only
    self.assertFalse(h.lane_on_side(model(far_right=0.1, right_room=4.0), "right"))
    self.assertTrue(h.lane_on_side(model(far_left=0.8, left_room=4.0), "left"))
    self.assertFalse(h.lane_on_side(NS(), "left"))  # malformed model: no hint

  def test_wanted_side(self):
    m = model(far_right=0.8, right_room=4.0)
    self.assertEqual(h.wanted_side(instr(), m, 30.0), "right")
    self.assertIsNone(h.wanted_side(instr(), model(), 30.0))           # already in the right lane
    self.assertIsNone(h.wanted_side(instr(), m, 8.0))                  # city speed
    self.assertIsNone(h.wanted_side(instr(d=3000.0), m, 30.0))         # too far
    self.assertIsNone(h.wanted_side(instr(d=1500.0), m, 20.0))         # beyond a minute at 20 m/s
    self.assertIsNone(h.wanted_side(instr(m="slight left"), m, 30.0))  # no lane on the left

  def test_smoothing(self):
    s = h.LaneHint()
    for _ in range(h.ON_FRAMES - 1):
      self.assertIsNone(s.update("right"))
    self.assertEqual(s.update("right"), "right")
    for _ in range(h.OFF_FRAMES - 1):
      self.assertEqual(s.update(None), "right")
    self.assertIsNone(s.update(None))
    s.update("left")
    self.assertIsNone(s.update(None))  # a one-frame blip never shows


if __name__ == "__main__":
  unittest.main()
