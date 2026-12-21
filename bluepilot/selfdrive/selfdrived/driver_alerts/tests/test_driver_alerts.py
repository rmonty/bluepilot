"""The StarPilot-derived driver alerts: blind-spot warning, lead departing, and the selfdrived glue."""
import unittest
from types import SimpleNamespace as NS

from opendbc.car.structs import car
from openpilot.bluepilot.selfdrive.selfdrived.driver_alerts.blindspot_alert import blindspot_warning
from openpilot.bluepilot.selfdrive.selfdrived.driver_alerts.departure_alert import (
  DURATION_NS, DepartureEpisode, lead_departure_inputs,
)

GearShifter = car.CarState.GearShifter
NOW = 100_000_000_000
DRIVE = NOW - 10_000_000_000


class Messages(dict):
  """A SubMaster stand-in: items, logMonoTime and all_checks."""
  def __init__(self, active=False, **items):
    super().__init__(deviceState=NS(started=True, startedMonoTime=DRIVE), carControl=NS(latActive=active), **items)
    self.logMonoTime = dict.fromkeys(('deviceState', 'carControl', 'modelV2', 'radarState'), NOW - 10_000_000)
    self.healthy = True

  def all_checks(self, _services):
    return self.healthy


def car_state(**kw):
  return NS(**({'leftBlinker': True, 'rightBlinker': False, 'leftBlindspot': True, 'rightBlindspot': False,
               'canValid': True, 'canTimeout': False, 'standstill': False, 'vEgo': 10.0, 'gasPressed': False,
               'gearShifter': GearShifter.drive} | kw))


def warn(cs, sm, **kw):
  return blindspot_warning(cs, sm, **({'loud': False, 'without_lateral': False, 'now_ns': NOW} | kw))


class TestBlindspotWarning(unittest.TestCase):
  def test_each_switch_covers_its_own_lateral_state(self):
    for loud, without in ((False, False), (True, False), (False, True), (True, True)):
      for active in (False, True):
        with self.subTest(loud=loud, without=without, active=active):
          self.assertEqual(warn(car_state(), Messages(active), loud=loud, without_lateral=without),
                           loud if active else without)

  def test_wrong_side_hazards_and_bad_can_never_warn(self):
    for fields in ({'leftBlinker': False}, {'rightBlinker': True}, {'leftBlindspot': False, 'rightBlindspot': True},
                   {'canValid': False}, {'canTimeout': True}):
      for active in (False, True):
        with self.subTest(fields=fields, active=active):
          self.assertFalse(warn(car_state(**fields), Messages(active), loud=True, without_lateral=True))

  def test_right_side(self):
    cs = car_state(leftBlinker=False, leftBlindspot=False, rightBlinker=True, rightBlindspot=True)
    self.assertTrue(warn(cs, Messages(), without_lateral=True))

  def test_mute_at_standstill_only_for_the_disengaged_warning(self):
    for fields in ({'standstill': True}, {'vEgo': 0.49}):
      self.assertTrue(warn(car_state(**fields), Messages(), without_lateral=True))
      self.assertFalse(warn(car_state(**fields), Messages(), without_lateral=True, mute_at_standstill=True))
      self.assertTrue(warn(car_state(**fields), Messages(True), loud=True, mute_at_standstill=True))

  def test_stale_offroad_or_unhealthy_inputs_stay_quiet(self):
    cs, sm = car_state(), Messages()
    for key in ('deviceState', 'carControl'):
      stamp = sm.logMonoTime[key]
      sm.logMonoTime[key] = NOW - 3_000_000_000
      self.assertFalse(warn(cs, sm, without_lateral=True))
      sm.logMonoTime[key] = NOW + 1
      self.assertFalse(warn(cs, sm, without_lateral=True))
      sm.logMonoTime[key] = stamp
    sm.healthy = False
    self.assertFalse(warn(cs, sm, without_lateral=True))
    sm.healthy = True
    sm['deviceState'].started = False
    self.assertFalse(warn(cs, sm, without_lateral=True))

  def test_malformed_input_fails_quiet(self):
    self.assertFalse(warn(NS(), Messages(), loud=True, without_lateral=True))
    self.assertFalse(warn(car_state(), {}, loud=True, without_lateral=True))


def step(owner, tick, **kw):
  values = {'drive': DRIVE, 'model_ns': NOW + tick * 50_000_000, 'now_ns': NOW + tick * 50_000_000,
            'stationary': True, 'valid': True, 'light': False, 'model_stopped': False, 'tracked': True,
            'distance': 10.0, 'lead_speed': 0.0, 'lead_id': 1, 'enabled': (False, True)}
  return owner.step(**(values | kw))


class TestDepartureEpisode(unittest.TestCase):
  def test_fires_once_and_rearms_after_moving(self):
    owner = DepartureEpisode()
    self.assertEqual(step(owner, 1), (0, 0))
    first = step(owner, 2, distance=11.0, lead_speed=1.0)
    self.assertEqual(first, (2, NOW + 100_000_000))
    self.assertEqual(step(owner, 2, distance=11.0, lead_speed=1.0), first)  # same model frame: held
    self.assertEqual(step(owner, 3, distance=12.0, lead_speed=1.5), first)
    self.assertEqual(step(owner, 2 + DURATION_NS // 50_000_000, distance=20.0, lead_speed=2.0), (0, 0))  # 3 s
    self.assertEqual(step(owner, 70), (0, 0))
    self.assertEqual(step(owner, 71, distance=11.0, lead_speed=1.0), (0, 0))  # once per stop
    self.assertEqual(step(owner, 72, stationary=False), (0, 0))
    self.assertEqual(step(owner, 73), (0, 0))
    self.assertEqual(step(owner, 74, distance=11.0, lead_speed=1.0)[0], 2)

  def test_needs_valid_input_and_the_setting(self):
    owner = DepartureEpisode()
    self.assertEqual(step(owner, 1, distance=11.0, lead_speed=1.0), (0, 0))  # moving lead is no baseline
    step(owner, 2)
    self.assertEqual(step(owner, 3, valid=False), (0, 0))
    self.assertEqual(step(owner, 4, distance=11.0, lead_speed=1.0), (0, 0))  # baseline lost with the invalid frame
    step(owner, 5)
    self.assertEqual(step(owner, 6, distance=12.0, lead_speed=1.0, enabled=(False, False)), (0, 0))

  def test_a_new_lead_starts_a_new_baseline(self):
    owner = DepartureEpisode()
    step(owner, 1)
    self.assertEqual(step(owner, 2, lead_id=2, distance=30.0, lead_speed=2.0), (0, 0))
    step(owner, 3, lead_id=2, distance=33.0, lead_speed=0.0)
    self.assertEqual(step(owner, 4, lead_id=2, distance=33.9, lead_speed=1.0), (0, 0))  # under 1 m
    self.assertEqual(step(owner, 5, lead_id=2, distance=34.0, lead_speed=0.9), (0, 0))  # under 1 m/s
    self.assertEqual(step(owner, 6, lead_id=2, distance=34.0, lead_speed=1.0)[0], 2)

  def test_green_light_branch_never_fires_when_disabled(self):
    owner = DepartureEpisode()
    step(owner, 1, tracked=False, light=True, model_stopped=True)
    self.assertEqual(step(owner, 2, tracked=False, light=False, model_stopped=False), (0, 0))


def radar_lead(**kw):
  return NS(**({'present': True, 'radar': True, 'radarTrackId': 7, 'dRel': 10.0, 'vLead': 0.0, 'modelProb': 0.9,
               'yRel': 0.0} | kw))


def cp(**kw):
  return NS(**({'passive': False, 'dashcamOnly': False, 'notCar': False, 'radarUnavailable': False} | kw))


class TestLeadDepartureInputs(unittest.TestCase):
  def inputs(self, lead=None, cs=None, params=None):
    sm = Messages(radarState=NS(leadOne=lead or radar_lead()))
    return lead_departure_inputs(sm, cs or car_state(standstill=True, vEgo=0.0), params or cp(), now_ns=NOW)

  def test_stopped_radar_lead_is_tracked(self):
    got = self.inputs()
    self.assertTrue(got['stationary'] and got['valid'] and got['tracked'])
    self.assertEqual(got['lead_id'], (True, 7))
    self.assertFalse(got['light'] or got['model_stopped'])

  def test_not_stopped_in_a_forward_gear(self):
    for cs in (car_state(standstill=False), car_state(standstill=True, gasPressed=True),
               car_state(standstill=True, gearShifter=GearShifter.reverse)):
      self.assertFalse(self.inputs(cs=cs)['stationary'])

  def test_vision_lead_only_without_radar(self):
    vision = radar_lead(radar=False, radarTrackId=-1)
    self.assertFalse(self.inputs(lead=vision)['tracked'])
    got = self.inputs(lead=vision, params=cp(radarUnavailable=True))
    self.assertTrue(got['tracked'] and got['vision_lead'])
    for kw in ({'modelProb': 0.8}, {'dRel': 26.0}, {'yRel': 2.0}):
      self.assertFalse(self.inputs(lead=radar_lead(radar=False, radarTrackId=-1, **kw),
                                   params=cp(radarUnavailable=True))['tracked'])

  def test_dashcam_and_offroad_give_none(self):
    self.assertIsNone(self.inputs(params=cp(dashcamOnly=True)))
    self.assertIsNone(self.inputs(params=cp(passive=True)))
    sm = Messages(radarState=NS(leadOne=radar_lead()))
    sm['deviceState'].started = False
    self.assertIsNone(lead_departure_inputs(sm, car_state(standstill=True), cp(), now_ns=NOW))

  def test_stale_model_is_invalid(self):
    sm = Messages(radarState=NS(leadOne=radar_lead()))
    sm.logMonoTime['modelV2'] = NOW - 200_000_000
    self.assertFalse(lead_departure_inputs(sm, car_state(standstill=True), cp(), now_ns=NOW)['valid'])


class FakeParams:
  def __init__(self, **values):
    self.values = values

  def get_bool(self, key):
    return self.values.get(key, False)


class FakeEvents:
  def __init__(self, names=()):
    self.names = list(names)

  def add(self, name):
    self.names.append(name)


class TestDriverAlertsBP(unittest.TestCase):
  def setUp(self):
    from openpilot.bluepilot.selfdrive.selfdrived.driver_alerts.driver_alerts_bp import DriverAlertsBP, LANE_CHANGE_BLOCKED
    from openpilot.bluepilot.selfdrive.selfdrived.events_bp import EventNameBP
    self.DriverAlertsBP, self.blocked, self.EventNameBP = DriverAlertsBP, LANE_CHANGE_BLOCKED, EventNameBP

  def test_off_by_default_adds_nothing(self):
    alerts, events_bp = self.DriverAlertsBP(FakeParams()), FakeEvents()
    sm = Messages(radarState=NS(leadOne=radar_lead()))
    alerts.update(sm, car_state(), cp(), FakeEvents(), events_bp, now_ns=NOW)
    self.assertEqual(events_bp.names, [])

  def test_blindspot_event_yields_to_lane_change_blocked(self):
    alerts = self.DriverAlertsBP(FakeParams(BPLoudBlindspotAlertWhenDisengaged=True))
    sm = Messages(radarState=NS(leadOne=radar_lead()))
    events_bp = FakeEvents()
    alerts.update(sm, car_state(), cp(), FakeEvents(), events_bp, now_ns=NOW)
    self.assertEqual(events_bp.names, [self.EventNameBP.loudBlindspot])
    events_bp = FakeEvents()
    alerts.update(sm, car_state(), cp(), FakeEvents([self.blocked]), events_bp, now_ns=NOW)
    self.assertEqual(events_bp.names, [])

  def test_lead_departing_event(self):
    alerts = self.DriverAlertsBP(FakeParams(BPLeadDepartingAlert=True))
    stopped = car_state(standstill=True, vEgo=0.0, leftBlinker=False)
    raised = []
    for tick, (distance, speed) in enumerate(((10.0, 0.0), (10.0, 0.0), (11.2, 1.2))):
      sm = Messages(radarState=NS(leadOne=radar_lead(dRel=distance, vLead=speed)))
      now = NOW + tick * 50_000_000
      sm.logMonoTime['modelV2'] = now - 1_000_000
      events_bp = FakeEvents()
      alerts.update(sm, stopped, cp(), FakeEvents(), events_bp, now_ns=now)
      raised.append(events_bp.names)
    self.assertEqual(raised, [[], [], [self.EventNameBP.leadDeparting]])

  def test_errors_fail_quiet(self):
    alerts = self.DriverAlertsBP(FakeParams(BPLeadDepartingAlert=True, BPLoudBlindspotAlert=True))
    events_bp = FakeEvents()
    alerts.update({}, NS(), NS(), FakeEvents(), events_bp, now_ns=NOW)
    self.assertEqual(events_bp.names, [])


if __name__ == '__main__':
  unittest.main()
