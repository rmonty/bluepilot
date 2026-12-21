import math
import unittest

import numpy as np

from openpilot.selfdrive.ui.bp.onroad import blindspot_hatch_bp as bh

# model frame: x ahead, y positive to the right (left lines are negative), z up
XS = np.linspace(0.0, 60.0, 31)


def line(y: float) -> np.ndarray:
  return np.stack([XS, np.full_like(XS, y), np.zeros_like(XS)], axis=1)


LANE_LINES = [line(-5.4), line(-1.8), line(1.8), line(5.4)]   # far-left, left, right, far-right
GOOD_PROBS = [0.9, 0.9, 0.9, 0.9]
EDGES = [line(-5.6), line(5.6)]


class TestHatchStrips(unittest.TestCase):
  def test_strips_between_the_lines_and_slanted(self):
    for side, sign in ((bh.LEFT, -1.0), (bh.RIGHT, 1.0)):
      strips = bh.hatch_strips(side, LANE_LINES, GOOD_PROBS)
      self.assertEqual(strips.shape[1:], (4, 3))
      self.assertGreater(strips.shape[0], 5)
      self.assertLessEqual(strips.shape[0], bh.MAX_STRIPS)
      inner_near, inner_far, outer_far, outer_near = (strips[:, i] for i in range(4))
      np.testing.assert_allclose(np.abs(inner_near[:, 1]), 1.8, atol=1e-5)    # inner edge sits on the ego lane line
      np.testing.assert_allclose(np.abs(outer_near[:, 1]), 5.4, atol=1e-5)    # outer edge on the far lane line
      self.assertTrue(np.all(sign * outer_near[:, 1] > sign * inner_near[:, 1]))
      np.testing.assert_allclose(outer_near[:, 0] - inner_near[:, 0], bh.STRIP_SLANT_M, atol=1e-5)  # diagonal
      np.testing.assert_allclose(inner_far[:, 0] - inner_near[:, 0], bh.STRIP_LENGTH_M, atol=1e-5)
      np.testing.assert_allclose(outer_far[:, 0] - outer_near[:, 0], bh.STRIP_LENGTH_M, atol=1e-5)

  def test_near_to_far_ordering_and_range(self):
    strips = bh.hatch_strips(bh.LEFT, LANE_LINES, GOOD_PROBS)
    starts = strips[:, 0, 0]
    self.assertTrue(np.all(np.diff(starts) > 0))
    np.testing.assert_allclose(np.diff(starts), bh.STRIP_PITCH_M, atol=1e-5)
    self.assertGreaterEqual(starts.min(), bh.NEAR_X_M - 1e-6)
    self.assertLessEqual(strips[:, 2, 0].max(), bh.FAR_X_M + 1e-6)

  def test_left_and_right_mirror(self):
    left = bh.hatch_strips(bh.LEFT, LANE_LINES, GOOD_PROBS)
    right = bh.hatch_strips(bh.RIGHT, LANE_LINES, GOOD_PROBS)
    self.assertEqual(left.shape, right.shape)
    mirrored = left * np.array([1.0, -1.0, 1.0], dtype=np.float32)
    np.testing.assert_allclose(mirrored, right, atol=1e-5)

  def test_phase_slides_stripes_toward_the_car(self):
    a = bh.hatch_strips(bh.LEFT, LANE_LINES, GOOD_PROBS, phase_m=0.0)
    b = bh.hatch_strips(bh.LEFT, LANE_LINES, GOOD_PROBS, phase_m=0.4)
    # every stripe in b is a stripe in a moved 0.4 m toward the car (a stripe may leave at the near end)
    shifted = a[:, 0, 0] - 0.4
    for x in b[:, 0, 0]:
      self.assertTrue(np.any(np.isclose(shifted, x, atol=1e-4)) or x > a[-1, 0, 0] - 1e-4)
    # a whole pitch looks identical
    c = bh.hatch_strips(bh.LEFT, LANE_LINES, GOOD_PROBS, phase_m=bh.STRIP_PITCH_M)
    np.testing.assert_allclose(a, c, atol=1e-4)

  def test_road_edge_is_the_outer_boundary_when_the_far_line_is_unsure(self):
    probs = [0.1, 0.9, 0.9, 0.1]
    strips = bh.hatch_strips(bh.RIGHT, LANE_LINES, probs, EDGES, [0.1, 0.1])
    self.assertGreater(strips.shape[0], 0)
    np.testing.assert_allclose(strips[:, 3, 1], 5.6, atol=1e-5)
    # an uncertain edge is not used
    self.assertEqual(bh.hatch_strips(bh.RIGHT, LANE_LINES, probs, EDGES, [0.1, 0.9]).shape[0], 0)

  def test_nothing_on_missing_or_invalid_data(self):
    empty = (0, 4, 3)
    self.assertEqual(bh.hatch_strips(bh.LEFT, [], [], [], []).shape, empty)
    self.assertEqual(bh.hatch_strips(bh.RIGHT, LANE_LINES[:2], GOOD_PROBS[:2]).shape, empty)
    self.assertEqual(bh.hatch_strips(bh.RIGHT, LANE_LINES, [0.9, 0.9]).shape, empty)
    self.assertEqual(bh.hatch_strips("up", LANE_LINES, GOOD_PROBS).shape, empty)
    self.assertEqual(bh.hatch_strips(bh.LEFT, LANE_LINES, [0.9, 0.1, 0.9, 0.9]).shape, empty)   # ego line unsure
    self.assertEqual(bh.hatch_strips(bh.LEFT, LANE_LINES, [0.1, 0.9, 0.9, 0.9]).shape, empty)   # no outer, no edge
    self.assertEqual(bh.hatch_strips(bh.LEFT, LANE_LINES, GOOD_PROBS, phase_m=float("nan")).shape, empty)
    self.assertEqual(bh.hatch_strips(bh.LEFT, None, GOOD_PROBS).shape, empty)
    nan_line = line(-1.8)
    nan_line[3, 1] = np.nan
    self.assertEqual(bh.hatch_strips(bh.LEFT, [LANE_LINES[0], nan_line, LANE_LINES[2], LANE_LINES[3]], GOOD_PROBS).shape, empty)
    short = [LANE_LINES[0], line(-1.8)[:1], LANE_LINES[2], LANE_LINES[3]]
    self.assertEqual(bh.hatch_strips(bh.LEFT, short, GOOD_PROBS).shape, empty)
    backwards = [LANE_LINES[0], line(-1.8)[::-1], LANE_LINES[2], LANE_LINES[3]]
    self.assertEqual(bh.hatch_strips(bh.LEFT, backwards, GOOD_PROBS).shape, empty)

  def test_implausible_lane_width_draws_nothing(self):
    too_wide = [line(-12.0), line(-1.8), line(1.8), line(12.0)]
    self.assertEqual(bh.hatch_strips(bh.LEFT, too_wide, GOOD_PROBS).shape[0], 0)
    too_narrow = [line(-2.2), line(-1.8), line(1.8), line(2.2)]
    self.assertEqual(bh.hatch_strips(bh.LEFT, too_narrow, GOOD_PROBS).shape[0], 0)
    crossed = [line(-0.5), line(-1.8), line(1.8), line(0.5)]   # far line on the wrong side of the ego line
    self.assertEqual(bh.hatch_strips(bh.LEFT, crossed, GOOD_PROBS).shape[0], 0)

  def test_lines_that_end_early_drop_the_far_strips(self):
    short_far = [line(-5.4)[:12], line(-1.8), line(1.8), line(5.4)]   # outer line ends at x = 22
    strips = bh.hatch_strips(bh.LEFT, short_far, GOOD_PROBS)
    self.assertGreater(strips.shape[0], 0)
    self.assertLessEqual(strips[:, 2, 0].max(), 22.0 + 1e-6)


class TestFadeAndProjection(unittest.TestCase):
  def test_fade_in_and_out(self):
    value = 0.0
    for _ in range(300):
      value = bh.fade_step(value, 1.0, 0.05)
    self.assertGreater(value, 0.99)
    self.assertLessEqual(value, 1.0)
    for _ in range(300):
      value = bh.fade_step(value, 0.0, 0.05)
    self.assertEqual(value, 0.0)
    mid = bh.fade_step(0.0, 1.0, bh.FADE_TAU_S)
    self.assertAlmostEqual(mid, 1.0 - math.exp(-1.0), places=6)

  def test_fade_ignores_bad_numbers(self):
    self.assertEqual(bh.fade_step(float("nan"), 1.0, 0.05), 0.0)
    self.assertEqual(bh.fade_step(0.5, 1.0, -1.0), 0.0)
    self.assertLessEqual(bh.fade_step(5.0, 1.0, 0.05), 1.0)

  def test_alphas_follow_fade_and_distance(self):
    strips = bh.hatch_strips(bh.LEFT, LANE_LINES, GOOD_PROBS)
    full = bh.strip_alphas(strips, 1.0)
    self.assertAlmostEqual(float(full[0]), bh.HATCH_MAX_ALPHA, places=5)    # near strips are full strength
    self.assertTrue(np.all(np.diff(full) <= 1e-6))                           # fading toward the far end
    self.assertLess(float(full[-1]), float(full[0]))
    np.testing.assert_allclose(bh.strip_alphas(strips, 0.5), full * 0.5, atol=1e-6)
    self.assertTrue(np.all(bh.strip_alphas(strips, 0.0) == 0.0))
    self.assertTrue(np.all(bh.strip_alphas(strips, float("nan")) == 0.0))
    self.assertEqual(bh.strip_alphas(np.empty((0, 4, 3), dtype=np.float32), 1.0).shape, (0,))

  def test_projection_drops_what_cannot_be_drawn(self):
    strips = bh.hatch_strips(bh.LEFT, LANE_LINES, GOOD_PROBS)
    # a simple pinhole: screen x = 300 + 300*y/x, screen y = 200 + 100/x ... expressed as a 3x3 over (x, y, z) -> (u, v, w)
    transform = np.array([[0.0, 300.0, 300.0], [0.0, 0.0, 100.0], [1.0, 0.0, 0.0]])
    points, kept = bh.project_strips(strips, transform)
    self.assertEqual(points.shape, (strips.shape[0], 4, 2))
    self.assertTrue(np.isfinite(points).all())
    np.testing.assert_array_equal(kept, np.arange(strips.shape[0]))
    # left lane projects left of centre
    self.assertTrue(np.all(points[:, :, 0] < 300.0))
    # a clip that excludes everything, a transform that puts everything behind the camera, and junk transforms
    self.assertEqual(bh.project_strips(strips, transform, (0.0, 0.0, 10.0, 10.0))[0].shape[0], 0)
    behind = transform * np.array([[1.0], [1.0], [-1.0]])
    self.assertEqual(bh.project_strips(strips, behind)[0].shape[0], 0)
    self.assertEqual(bh.project_strips(strips, np.full((3, 3), np.nan))[0].shape[0], 0)
    self.assertEqual(bh.project_strips(strips, np.eye(2))[0].shape[0], 0)
    self.assertEqual(bh.project_strips(np.empty((0, 4, 3), dtype=np.float32), transform)[0].shape[0], 0)


class TestParamAndMixin(unittest.TestCase):
  class _Params:
    def __init__(self, value=False, raises=False):
      self.value, self.raises = value, raises

    def get_bool(self, key):
      assert key == bh.PARAM
      if self.raises:
        raise KeyError(key)
      return self.value

  def test_param_is_off_by_default_and_fails_quiet(self):
    self.assertEqual(bh.PARAM, "BPBlindspotHatch")
    mixin = bh.BlindspotHatchMixin()
    mixin._init_blindspot_hatch(self._Params(False))
    self.assertFalse(mixin._bsh_on)
    mixin._init_blindspot_hatch(self._Params(raises=True))
    self.assertFalse(mixin._bsh_on)   # unknown key / params unavailable reads as off
    mixin._init_blindspot_hatch(self._Params(True))
    self.assertTrue(mixin._bsh_on)

  def test_off_draws_nothing_and_clears_the_fade(self):
    mixin = bh.BlindspotHatchMixin()
    mixin._init_blindspot_hatch(self._Params(False))
    mixin._bsh_fade = {bh.LEFT: 0.7, bh.RIGHT: 0.7}
    mixin._draw_blindspot_hatch()   # no renderer attributes exist: must not touch them, must not raise
    self.assertEqual(mixin._bsh_fade, {bh.LEFT: 0.0, bh.RIGHT: 0.0})

  def test_a_drawing_failure_is_swallowed(self):
    mixin = bh.BlindspotHatchMixin()
    mixin._init_blindspot_hatch(self._Params(True))
    mixin._draw_blindspot_hatch()   # raylib / ui_state / renderer fields are absent here: draws nothing, raises nothing


if __name__ == "__main__":
  unittest.main()
