"""BluePilot: informational driver alerts ported from StarPilot, each off by default, raised as BluePilot events.

  - loudBlindspot (BPLoudBlindspotAlert, BPLoudBlindspotAlertWhenDisengaged, BPLoudBlindspotAlertMuteAtStandstill):
    blindspot_alert.py.
  - leadDeparting (BPLeadDepartingAlert): departure_alert.py.

selfdrived calls update() once a frame. It only adds events to EventsBP; it never changes control. The settings are
read once a second. Any error resets the state and adds nothing for that frame.
"""
import time

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.bluepilot.selfdrive.selfdrived.driver_alerts.blindspot_alert import blindspot_warning
from openpilot.bluepilot.selfdrive.selfdrived.driver_alerts.departure_alert import (
  LEAD_DEPARTING, DepartureEpisode, lead_departure_inputs,
)
from openpilot.bluepilot.selfdrive.selfdrived.events_bp import EventNameBP

BLINDSPOT_PARAMS = ("BPLoudBlindspotAlert", "BPLoudBlindspotAlertWhenDisengaged", "BPLoudBlindspotAlertMuteAtStandstill")
LEAD_DEPARTING_PARAM = "BPLeadDepartingAlert"
PARAMS = (*BLINDSPOT_PARAMS, LEAD_DEPARTING_PARAM)
PARAM_READ_NS = 1_000_000_000
LANE_CHANGE_BLOCKED = log.OnroadEvent.EventName.laneChangeBlocked


class DriverAlertsBP:
  def __init__(self, params: Params | None = None):
    self._params = params if params is not None else Params()
    self._settings = dict.fromkeys(PARAMS, False)
    self._next_read_ns = 0
    self._episode = DepartureEpisode()
    self._error_logged = False

  def _read_settings(self, now_ns: int) -> None:
    if now_ns < self._next_read_ns:
      return
    self._next_read_ns = now_ns + PARAM_READ_NS
    for key in PARAMS:
      try:
        self._settings[key] = bool(self._params.get_bool(key))
      except Exception:
        self._settings[key] = False

  def update(self, sm, cs, cp, events, events_bp, now_ns: int | None = None) -> None:
    """sm: selfdrived's SubMaster; cs: this frame's carState; cp: CarParams; events: openpilot's Events (read only,
    for laneChangeBlocked); events_bp: EventsBP, where the alerts go."""
    now_ns = time.monotonic_ns() if now_ns is None else now_ns
    try:
      self._read_settings(now_ns)
      loud, without_lateral, mute = (self._settings[k] for k in BLINDSPOT_PARAMS)
      # openpilot's own laneChangeBlocked, when raised this frame, already says the same with the same chime
      if (not _has_lane_change_blocked(events) and
          blindspot_warning(cs, sm, loud=loud, without_lateral=without_lateral, now_ns=now_ns, mute_at_standstill=mute)):
        events_bp.add(EventNameBP.loudBlindspot)

      if not self._settings[LEAD_DEPARTING_PARAM]:
        self._episode.reset()
      else:
        inputs = lead_departure_inputs(sm, cs, cp, now_ns=now_ns)
        if inputs is None:
          self._episode.reset()
        elif self._episode.step(**inputs, enabled=(False, True))[0] == LEAD_DEPARTING:
          events_bp.add(EventNameBP.leadDeparting)
    except Exception:
      self._episode.reset()
      if not self._error_logged:
        self._error_logged = True
        cloudlog.exception("driver_alerts_bp: update failed; alerts skipped")


def _has_lane_change_blocked(events) -> bool:
  return LANE_CHANGE_BLOCKED in events.names
