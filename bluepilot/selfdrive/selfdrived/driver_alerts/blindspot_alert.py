# Derived from StarPilot openpilot/starpilot/audio/blindspot_alert.py (MIT). Copyright (c) 2018, Comma.ai, Inc.;
# Copyright (c) 2026, firestar5683 and StarPilot contributors. See THIRD_PARTY_NOTICES.md and STARPILOT_MIT_LICENSE.
"""Blind-spot warning on a signal toward an occupied blind spot (BPLoudBlindspotAlert and its two options).

openpilot already warns ("Car Detected in Blindspot", laneChangeBlocked) but only while engaged and only in the
pre-lane-change state, which needs lateral active and the lane-change minimum speed. This covers what it leaves out:

  - BPLoudBlindspotAlert: with steering active, on any signal toward an occupied blind spot, at any speed and in any
    lane-change state.
  - BPLoudBlindspotAlertWhenDisengaged: the same with steering not active (openpilot and MADS both off).
  - BPLoudBlindspotAlertMuteAtStandstill: no disengaged warning while stopped (below 0.5 m/s).

Presentation only: it reads carState, carControl and deviceState and returns whether to show the warning. It never
blocks, starts or changes a lane change or any control. Anything missing, stale or malformed gives False.
"""

DEVICE_MAX_AGE_NS = 2_000_000_000
CONTROL_MAX_AGE_NS = 200_000_000


def blindspot_warning(cs, sm, *, loud: bool, without_lateral: bool, now_ns: int, mute_at_standstill: bool = False) -> bool:
  """Whether to show the warning this frame. cs: carState; sm: selfdrived's SubMaster (deviceState, carControl);
  loud / without_lateral / mute_at_standstill: the three settings; now_ns: time.monotonic_ns()."""
  if not loud and not without_lateral:
    return False
  try:
    if not sm['deviceState'].started or not sm.all_checks(['deviceState', 'carControl']):
      return False
    if any(not 0 < int(sm.logMonoTime[key]) <= now_ns or now_ns - int(sm.logMonoTime[key]) > limit
           for key, limit in (('deviceState', DEVICE_MAX_AGE_NS), ('carControl', CONTROL_MAX_AGE_NS))):
      return False
    if not cs.canValid or cs.canTimeout:
      return False
    matching_signal = (bool(cs.leftBlinker) != bool(cs.rightBlinker) and
                       bool((cs.leftBlinker and cs.leftBlindspot) or (cs.rightBlinker and cs.rightBlindspot)))
    standstill = bool(getattr(cs, 'standstill', False) or float(getattr(cs, 'vEgo', 1.0)) < 0.5)
    lateral_active = bool(sm['carControl'].latActive)
    unmuted = not (mute_at_standstill and standstill)
    return bool(matching_signal and ((loud and lateral_active) or (without_lateral and not lateral_active and unmuted)))
  except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
    return False
