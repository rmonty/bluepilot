import json
import math
import unittest
from types import SimpleNamespace as NS

from openpilot.bluepilot.selfdrive.controls.curve_speed_controller import curve_speed_bp as bp
from openpilot.bluepilot.selfdrive.controls.curve_speed_controller.learning import LearnedCurve

STEP_NS = 50_000_000
SERVICES = ('modelV2', 'carState', 'controlsState', 'selfdriveState', 'radarState')


class FakeParams:
  def __init__(self, **values):
    self.values = dict(values)
    self.puts = []

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key):
    return self.values.get(key)

  def put(self, key, value):
    self.puts.append((key, value))
    self.values[key] = value


class Clock:
  def __init__(self):
    self.now = 10_000_000_000

  def __call__(self):
    return self.now


class FakeSM:
  """The SubMaster fields the adapter reads: a car on a steady curve with openpilot longitudinal engaged."""
  def __init__(self, clock, curvature=0.01, v_ego=25.0):
    self.clock = clock
    self.curvature = curvature
    self.v_ego = v_ego
    self.engaged = True
    self.lead = False
    self.fresh = True
    self.model_age_ns = 10_000_000
    self.valid = dict.fromkeys(SERVICES, True)
    self.alive = dict.fromkeys(SERVICES, True)
    self.updated = {'modelV2': True}
    self.logMonoTime = {'modelV2': 0}

  def tick(self):
    self.clock.now += STEP_NS
    self.logMonoTime['modelV2'] = self.clock.now - self.model_age_ns
    self.updated['modelV2'] = self.fresh

  def __getitem__(self, name):
    n = 33
    if name == 'modelV2':
      return NS(orientationRate=NS(z=[self.curvature * self.v_ego] * n), velocity=NS(x=[self.v_ego] * n),
                position=NS(x=[200.0 * i / (n - 1) for i in range(n)]))
    if name == 'carState':
      return NS(vEgo=self.v_ego, leftBlinker=False, rightBlinker=False, gasPressed=False, brakePressed=False)
    if name == 'controlsState':
      return NS(longControlState='pid' if self.engaged else 'off', forceDecel=False, curvature=self.curvature)
    if name == 'selfdriveState':
      return NS(enabled=self.engaged)
    if name == 'radarState':
      return NS(leadOne=NS(status=self.lead))
    raise KeyError(name)


def make(params=None, long=True, **sm_kwargs):
  clock = Clock()
  params = params if params is not None else FakeParams(BPCurveSpeedController=True)
  controller = bp.CurveSpeedControllerBP(NS(openpilotLongitudinalControl=long), params=params, clock=clock)
  return controller, FakeSM(clock, **sm_kwargs), params


def run(controller, sm, frames, v_cruise=30.0):
  out = []
  for _ in range(frames):
    sm.tick()
    out.append(controller.update(sm, v_cruise, True))
  return out


class TestCurveSpeedControllerBP(unittest.TestCase):
  def test_off_by_default_is_a_pass_through(self):
    controller, sm, params = make(FakeParams())
    self.assertIsNone(controller.runtime)
    self.assertEqual(run(controller, sm, 60), [30.0] * 60)
    self.assertEqual(params.puts, [])

  def test_on_a_curve_it_only_lowers_the_cruise_speed(self):
    controller, sm, _ = make()
    out = run(controller, sm, 100)
    self.assertTrue(all(v <= 30.0 for v in out))
    self.assertLess(out[-1], 30.0)
    self.assertGreaterEqual(out[-1], bp.MIN_CEILING)
    # A lower planner speed is never raised
    sm.tick()
    self.assertEqual(controller.update(sm, 12.0, True), 12.0)

  def test_straight_road_has_no_ceiling(self):
    controller, sm, _ = make(curvature=0.0)
    self.assertEqual(run(controller, sm, 60), [30.0] * 60)

  def test_needs_openpilot_longitudinal(self):
    controller, sm, _ = make(long=False)
    self.assertEqual(run(controller, sm, 60), [30.0] * 60)

  def test_stale_model_means_no_target(self):
    controller, sm, _ = make()
    self.assertLess(run(controller, sm, 40)[-1], 30.0)
    sm.model_age_ns = 400_000_000   # older than the runtime's 150 ms limit
    out = run(controller, sm, 10)
    self.assertEqual(out[-1], 30.0)
    sm.model_age_ns = 10_000_000
    sm.fresh = False                # no new model frame
    self.assertEqual(run(controller, sm, 10)[-1], 30.0)

  def test_invalid_services_mean_no_target(self):
    controller, sm, _ = make()
    sm.valid['controlsState'] = False
    self.assertEqual(run(controller, sm, 60), [30.0] * 60)

  def test_force_decel_and_bad_cruise_pass_through(self):
    controller, sm, _ = make()
    run(controller, sm, 40)
    for v in (0.0, -1.0, math.nan, math.inf):
      sm.tick()
      out = controller.update(sm, v, True)
      self.assertTrue(out is v or out == v)

  def test_an_exception_means_no_target(self):
    controller, sm, _ = make()
    run(controller, sm, 40)
    broken = NS(logMonoTime={}, updated={}, valid={}, alive={})
    self.assertEqual(controller.update(broken, 30.0, True), 30.0)

  def test_switching_off_returns_to_the_planner_speed(self):
    params = FakeParams(BPCurveSpeedController=True)
    controller, sm, _ = make(params)
    self.assertLess(run(controller, sm, 40)[-1], 30.0)
    params.values['BPCurveSpeedController'] = False
    out = run(controller, sm, bp.PARAM_READ_FRAMES)
    self.assertEqual(out[-1], 30.0)
    self.assertIsNone(controller.runtime)

  def test_unreadable_saved_comfort_is_kept_and_disables_it(self):
    for raw in (b"{not json", b"\xff\xfe", b'{"version": 9, "buckets": {}}'):
      with self.subTest(raw=raw):
        params = FakeParams(BPCurveSpeedController=True, BPCurveComfortData=raw)
        controller, sm, _ = make(params)
        self.assertEqual(run(controller, sm, 60), [30.0] * 60)
        sm.engaged = False  # the driver drives the curve: it must not learn over the stored bytes
        run(controller, sm, 200)
        self.assertEqual(params.puts, [])
        self.assertEqual(params.values['BPCurveComfortData'], raw)

  def test_a_failed_read_is_not_an_empty_document(self):
    class FailingRead(FakeParams):
      def get(self, key):
        raise OSError("read failed")
    params = FailingRead(BPCurveSpeedController=True)
    controller, sm, _ = make(params, v_ego=16.0)
    self.assertFalse(controller.runtime.document_valid)
    sm.engaged = False
    run(controller, sm, 200)
    self.assertEqual(params.puts, [])

  def test_learns_while_the_driver_drives_and_saves_a_valid_document(self):
    params = FakeParams(BPCurveSpeedController=True)
    controller, sm, _ = make(params, v_ego=16.0)  # 0.01 * 16^2 = 2.56 m/s^2: in a curve
    sm.engaged = False
    run(controller, sm, 100)
    sm.curvature = 0.0  # out of the curve: learning stops and the samples are saved
    run(controller, sm, 5)
    self.assertTrue(params.puts)
    key, value = params.puts[-1]
    self.assertEqual(key, bp.DATA_PARAM)
    loaded = LearnedCurve.load(json.loads(value.decode()))
    self.assertTrue(loaded.valid)
    self.assertGreater(loaded.curve.progress, 0.0)
    self.assertFalse(controller.runtime.curve.dirty)

  def test_no_learning_behind_a_lead(self):
    params = FakeParams(BPCurveSpeedController=True)
    controller, sm, _ = make(params, v_ego=16.0)
    sm.engaged = False
    sm.lead = True
    run(controller, sm, 100)
    self.assertEqual(params.puts, [])

  def test_lower_only_guard(self):
    self.assertEqual(bp._lower_only(30.0, None), 30.0)
    self.assertEqual(bp._lower_only(30.0, 31.0), 30.0)
    self.assertEqual(bp._lower_only(30.0, math.nan), 30.0)
    self.assertEqual(bp._lower_only(30.0, 1.0), 30.0)  # below the apex floor: a bug, not a target
    self.assertEqual(bp._lower_only(30.0, 20.0), 20.0)

  def test_parse_document(self):
    self.assertEqual(bp.parse_document(None), (None, True))
    self.assertEqual(bp.parse_document(b""), (None, True))
    self.assertEqual(bp.parse_document(b'{"a": 1}'), ({"a": 1}, True))
    self.assertEqual(bp.parse_document(b"{"), (None, False))
    self.assertEqual(bp.parse_document(b"\xff"), (None, False))
    self.assertEqual(bp.parse_document(5), (None, False))


if __name__ == "__main__":
  unittest.main()
