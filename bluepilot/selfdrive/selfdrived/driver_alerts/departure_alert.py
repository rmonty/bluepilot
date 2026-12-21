# DepartureEpisode is from StarPilot openpilot/starpilot/audio/departure_alert.py (MIT), and the stopped-lead
# qualification in lead_departure_inputs follows its DepartureNotifications.sample. Copyright (c) 2018, Comma.ai, Inc.;
# Copyright (c) 2026, firestar5683 and StarPilot contributors. See THIRD_PARTY_NOTICES.md and STARPILOT_MIT_LICENSE.
"""Lead departing notice (BPLeadDepartingAlert): a chime when the vehicle stopped ahead pulls away while we stay
stopped in a forward gear.

DepartureEpisode is StarPilot's one-shot state machine, unchanged. It also holds StarPilot's green-light branch
(notice kind 1), which BluePilot never enables: StarPilot feeds it from its conditional-experimental-mode stop
detector, which BluePilot does not have (see THIRD_PARTY_NOTICES.md). Only kind 2, lead departing, is used.

StarPilot computes its inputs in the planner through its SceneProjector and publishes them in its own cereal message;
here lead_departure_inputs reads radarState's leadOne, carState and modelV2's frame time in selfdrived directly. Same
rules for a lead to count while stopped: a radar-matched lead with a radar track, or on a car without radar a vision
lead the model is at least 85 % sure of, within 25 m and 1.6 m of center.

Presentation only. Anything missing, stale or malformed resets the episode and shows nothing.
"""
import math

from opendbc.car.structs import car

GearShifter = car.CarState.GearShifter
FORWARD_GEARS = (GearShifter.drive, GearShifter.low, GearShifter.manumatic)
DURATION_NS = 3_000_000_000
MODEL_MAX_AGE_NS = 150_000_000
LEAD_DEPARTING = 2  # DepartureEpisode's notice kind for a departing lead (1: green light, unused here)


def stopped_in_forward_gear(cs) -> bool:
  return bool(cs.standstill and not cs.gasPressed and cs.gearShifter in FORWARD_GEARS)


class DepartureEpisode:
  def __init__(self):
    self.reset()

  def reset(self):
    self.drive = 0
    self.last_model = 0
    self.light_armed = False
    self.sign_seen = False
    self.lead_distance = None
    self.lead_id = None
    self.fired = False
    self.notice = (0, 0)

  def step(self, *, drive, model_ns, now_ns, stationary, valid, light, model_stopped, tracked,
           distance, lead_speed, lead_id, enabled, sign=False, vision_lead=False):
    if drive != self.drive:
      self.reset()
      self.drive = drive
    elif model_ns < self.last_model:
      self.light_armed = False
      self.lead_distance = self.lead_id = None
      return (0, 0)
    if not stationary:
      self.sign_seen = False
      self.light_armed = False
      self.lead_distance = self.lead_id = None
      self.fired = False
      self.notice = (0, 0)
    if not valid:
      self.light_armed = False
      self.lead_distance = self.lead_id = None
      return (0, 0)
    if model_ns <= self.last_model:
      return self.notice if now_ns - self.notice[1] < DURATION_NS else (0, 0)
    self.last_model = model_ns
    if stationary and not self.fired:
      self.sign_seen |= sign
      if tracked:
        self.light_armed = False
        if self.lead_id != lead_id:
          self.lead_distance = None
        self.lead_id = lead_id
        if self.lead_distance is None and lead_speed < 1.:
          self.lead_distance = distance
        elif vision_lead and abs(lead_speed) < .2 and distance < self.lead_distance:
          self.lead_distance = distance
        if (enabled[1] and self.lead_distance is not None and distance - self.lead_distance >= 1. and lead_speed >= 1.):
          self.notice, self.fired = (2, model_ns), True
      else:
        self.lead_distance = self.lead_id = None
        if enabled[0] and self.light_armed and not model_stopped and not self.sign_seen:
          self.notice, self.fired = (1, model_ns), True
        self.light_armed = light and model_stopped and not self.sign_seen
    if (not stationary or not self.notice[0] or not enabled[self.notice[0] - 1] or
        not 0 <= now_ns - self.notice[1] < DURATION_NS):
      return (0, 0)
    return self.notice


def lead_departure_inputs(sm, cs, cp, *, now_ns: int) -> dict | None:
  """DepartureEpisode.step's keyword inputs from selfdrived's SubMaster (deviceState, modelV2, radarState), carState
  and CarParams, or None when the drive is not on or the car cannot use it (the episode is then reset)."""
  device = sm['deviceState']
  if not device.started or not sm.all_checks(['deviceState']) or cp.passive or cp.dashcamOnly or cp.notCar:
    return None
  drive, model_ns = int(device.startedMonoTime), int(sm.logMonoTime['modelV2'])
  stationary = stopped_in_forward_gear(cs)
  lead = sm['radarState'].leadOne
  present, radar = bool(lead.present), bool(lead.radar)
  radar_id = int(lead.radarTrackId)
  distance, lead_speed = float(lead.dRel), float(lead.vLead)
  tracked = vision_lead = False
  if stationary and present:
    if radar and radar_id >= 0:
      tracked = True
    elif (not radar and getattr(cp, 'radarUnavailable', False) and float(lead.modelProb) >= .85 and
          0. < distance < 25. and abs(float(lead.yRel)) <= 1.6):
      vision_lead = tracked = True
  valid = (sm.all_checks(['modelV2', 'radarState']) and cs.canValid and not cs.canTimeout and
           drive < model_ns <= now_ns and now_ns - model_ns <= MODEL_MAX_AGE_NS and
           (not tracked or (math.isfinite(distance) and math.isfinite(lead_speed))))
  return {'drive': drive, 'model_ns': model_ns, 'now_ns': now_ns, 'stationary': stationary, 'valid': bool(valid),
          'light': False, 'model_stopped': False, 'tracked': tracked, 'distance': distance, 'lead_speed': lead_speed,
          'lead_id': (radar, radar_id), 'sign': False, 'vision_lead': vision_lead}
