import json
import math
import unittest

from openpilot.bluepilot.selfdrive.controls.curve_speed_controller.learning import (
  BUCKET_COUNT, CURVATURES, HISTORY_WEIGHT, KEYS, MAX_COMFORT, MIN_COMFORT, NUDGE_WEIGHT, LearnedCurve, bucket_index, monotone_fit)


class TestMonotoneFit(unittest.TestCase):
  def test_already_increasing_is_unchanged(self):
    self.assertEqual(monotone_fit([1.0, 2.0, 3.0], [1, 1, 1]), (1.0, 2.0, 3.0))

  def test_violators_pool_to_their_weighted_mean(self):
    fit = monotone_fit([1.0, 3.0, 2.0], [1, 1, 3])
    self.assertAlmostEqual(fit[0], 1.0)
    self.assertAlmostEqual(fit[1], (3.0 + 2.0 * 3) / 4)
    self.assertEqual(fit[1], fit[2])

  def test_result_is_never_decreasing(self):
    values = [3.0, 1.0, 2.5, 0.5, 2.0, 4.0, 1.0]
    fit = monotone_fit(values, [2, 1, 5, 1, 3, 1, 9])
    self.assertEqual(len(fit), len(values))
    self.assertTrue(all(b >= a - 1e-12 for a, b in zip(fit, fit[1:], strict=False)))

  def test_rejects_bad_input(self):
    for values, weights in [([1.0], [0]), ([math.nan], [1]), ([1.0], [1.5]), ([1.0, 2.0], [1])]:
      with self.subTest(values=values, weights=weights), self.assertRaises(ValueError):
        monotone_fit(values, weights)


class TestLearnedCurve(unittest.TestCase):
  def test_grid_is_24_log_buckets(self):
    self.assertEqual(len(CURVATURES), BUCKET_COUNT)
    self.assertEqual(bucket_index(CURVATURES[0]), 0)
    self.assertEqual(bucket_index(CURVATURES[-1]), BUCKET_COUNT - 1)
    self.assertEqual(bucket_index(-CURVATURES[5]), 5)
    self.assertEqual(bucket_index(1.0), BUCKET_COUNT - 1)   # clamped above
    self.assertEqual(bucket_index(0.0), 0)                  # clamped below
    with self.assertRaises(ValueError):
      bucket_index(math.inf)

  def test_prior_comfort_rises_with_curvature_within_limits(self):
    curve = LearnedCurve()
    comforts = [curve.comfort(k) for k in CURVATURES]
    self.assertEqual(comforts, sorted(comforts))
    self.assertTrue(all(MIN_COMFORT <= c <= MAX_COMFORT for c in comforts))

  def test_observations_pull_the_fit_toward_the_driver_and_stay_monotone(self):
    curve = LearnedCurve()
    k = CURVATURES[12]
    before = curve.comfort(k)
    for _ in range(500):
      curve.observe(k, 1.3)  # a gentle driver
    self.assertLess(curve.comfort(k), before)
    self.assertGreaterEqual(curve.comfort(k), MIN_COMFORT)
    fit = [curve.comfort(x) for x in CURVATURES]
    self.assertTrue(all(b >= a - 1e-12 for a, b in zip(fit, fit[1:], strict=False)))
    self.assertTrue(curve.dirty)
    self.assertGreater(curve.progress, 0.0)

  def test_history_weight_is_capped(self):
    curve = LearnedCurve()
    k = CURVATURES[8]
    for _ in range(HISTORY_WEIGHT + 400):
      curve.observe(k, 2.0)
    curve.observe(k, 3.0)
    bucket = curve._buckets[bucket_index(k)]
    self.assertEqual(bucket.count, HISTORY_WEIGHT + 401)
    self.assertAlmostEqual(bucket.average, 2.0 + 1.0 / (HISTORY_WEIGHT + 1))

  def test_nudge_is_clamped_and_weighted(self):
    curve = LearnedCurve()
    k = CURVATURES[3]
    curve.nudge(k, 9.0)
    bucket = curve._buckets[bucket_index(k)]
    self.assertEqual(bucket.count, NUDGE_WEIGHT)
    self.assertEqual(bucket.average, MAX_COMFORT)
    with self.assertRaises(ValueError):
      curve.nudge(k, math.nan)

  def test_bad_samples_are_rejected(self):
    curve = LearnedCurve()
    for k, a in [(math.nan, 2.0), (0.01, -1.0), (0.01, math.inf)]:
      with self.subTest(k=k, a=a), self.assertRaises(ValueError):
        curve.observe(k, a)
    self.assertFalse(curve.dirty)

  def test_document_round_trip_and_save_acknowledgement(self):
    curve = LearnedCurve()
    curve.observe(CURVATURES[10], 2.4)
    curve.observe(CURVATURES[15], 2.7)
    revision = curve.revision
    loaded = LearnedCurve.load(json.loads(json.dumps(curve.document())))
    self.assertTrue(loaded.valid)
    self.assertEqual(loaded.reason, "loaded")
    self.assertFalse(loaded.curve.dirty)  # loading never marks data dirty
    for k in CURVATURES:
      self.assertAlmostEqual(loaded.curve.comfort(k), curve.comfort(k))
    curve.observe(CURVATURES[10], 2.5)
    curve.acknowledge_saved(revision)  # an older save leaves newer samples dirty
    self.assertTrue(curve.dirty)
    curve.acknowledge_saved(curve.revision)
    self.assertFalse(curve.dirty)
    with self.assertRaises(ValueError):
      curve.acknowledge_saved(curve.revision + 1)

  def test_legacy_mapping_loads_as_migrated(self):
    loaded = LearnedCurve.load({KEYS[4]: {"average": 1.9, "count": 50}})
    self.assertTrue(loaded.valid)
    self.assertTrue(loaded.migrated)

  def test_any_bad_entry_rejects_the_whole_document(self):
    good = {"average": 2.0, "count": 10}
    for document in [
      [],
      "text",
      {"version": 2, "buckets": {}},
      {"version": 1, "buckets": {}, "extra": 1},
      {"version": 1, "buckets": {KEYS[0]: good, KEYS[1]: {"average": math.nan, "count": 10}}},
      {"version": 1, "buckets": {KEYS[0]: {"average": 2.0, "count": 0}}},
      {"version": 1, "buckets": {KEYS[0]: {"average": 2.0, "count": True}}},
      {"version": 1, "buckets": {"not a number": good}},
      {"version": 1, "buckets": {KEYS[0]: {"average": 2.0}}},
    ]:
      with self.subTest(document=document):
        loaded = LearnedCurve.load(document)
        self.assertFalse(loaded.valid)
        self.assertEqual(loaded.curve.document()["buckets"], {})

  def test_empty_document_is_valid(self):
    loaded = LearnedCurve.load(None)
    self.assertTrue(loaded.valid)
    self.assertEqual(loaded.reason, "empty")


if __name__ == "__main__":
  unittest.main()
