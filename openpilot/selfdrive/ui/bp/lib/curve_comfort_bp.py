"""Curve Speed Controller settings helpers: status of the learned comfort data and its reset. Config only.

The controller (bluepilot/selfdrive/controls/curve_speed_controller) owns the data in BPCurveComfortData. This reads it
the way the controller does, to tell the driver whether anything is learned and whether the saved data is damaged (a
damaged document keeps the controller inactive until it is cleared), and clears it on request. Reset is offered
offroad only: the planner holds the learned state in memory while driving and could write it back.
"""
from openpilot.bluepilot.selfdrive.controls.curve_speed_controller.curve_speed_bp import DATA_PARAM, parse_document
from openpilot.bluepilot.selfdrive.controls.curve_speed_controller.runtime import Runtime

ENABLE_PARAM = "BPCurveSpeedController"
NO_LEAD_PARAM = "BPCurveSpeedControllerNoLead"

EMPTY, LEARNED, DAMAGED, UNKNOWN = "empty", "learned", "damaged", "unknown"


def comfort_state(raw: object) -> str:
  """EMPTY, LEARNED or DAMAGED for the raw stored value, judged as the controller judges it."""
  try:
    document, readable = parse_document(raw)
    if not readable:
      return DAMAGED
    if document is None:
      return EMPTY
    return LEARNED if Runtime(document).document_valid else DAMAGED
  except Exception:
    return DAMAGED


def read_state(params) -> str:
  try:
    return comfort_state(params.get(DATA_PARAM))
  except Exception:  # unknown key or a failed read: do not claim anything
    return UNKNOWN


def status_text(state: str) -> str:
  """Plain English, untranslated; callers wrap it in tr()."""
  return {
    EMPTY: "Nothing learned yet.",
    LEARNED: "Learned data saved.",
    DAMAGED: "Saved data is damaged: the controller stays inactive until it is reset.",
  }.get(state, "Learned data status unavailable.")


def reset_comfort(params) -> bool:
  """Clear the learned data. True if the param is now empty."""
  try:
    params.remove(DATA_PARAM)
  except Exception:
    return False
  return read_state(params) == EMPTY
