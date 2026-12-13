"""BluePilot (personal test): a lane suggestion from the navigation route. Display only.

When the route's next maneuver leaves the road to one side (an exit, a fork, a turn) and it is about a minute away,
and the driving model sees another lane on that side, the navigation panel shows "Move right" / "Move left".
Nothing here steers, changes lanes or touches controls: the driver decides, and a turn-signal tap makes the lane
change as usual.

The route has no lane guidance (navd leaves navInstruction.lanes empty), so "is there a lane on that side" comes
from the model: the far lane line on that side (laneLineProbs[0] / [3]) and the room to the road edge beyond the
car's own lane line. Model frame: y is meters to the right.
"""
from __future__ import annotations

SIDE_TYPES = ("off ramp", "fork", "turn", "end of road", "exit", "ramp")
LOOKAHEAD_S = 60.0              # show the hint this long before the maneuver at the current speed
MIN_DISTANCE, MAX_DISTANCE = 300.0, 2500.0
MIN_SPEED = 13.0                # m/s (~30 mph): city turns have their own arrow already
LANE_PROB = 0.4                 # the far line on that side is probably there
EDGE_ROOM = 3.0                 # m of road beyond the car's own lane line on that side
ON_FRAMES, OFF_FRAMES = 20, 40  # UI frames (20 Hz): ~1 s to show, ~2 s to hide, so it does not flicker


def maneuver_side(maneuver_type: str, modifier: str) -> str | None:
  """'left' / 'right' when the maneuver leaves to that side, else None."""
  t, m = (maneuver_type or "").lower(), (modifier or "").lower()
  if not any(s in t for s in SIDE_TYPES):
    return None
  if "uturn" in m or "straight" in m:
    return None
  if "right" in m:
    return "right"
  if "left" in m:
    return "left"
  return None


def lane_on_side(model, side: str) -> bool:
  """Whether the model sees another lane on that side of the car's lane."""
  try:
    probs = list(model.laneLineProbs)
    lines, edges = model.laneLines, model.roadEdges
    if side == "right":
      far_prob = probs[3]
      room = float(edges[1].y[0]) - float(lines[2].y[0])
    else:
      far_prob = probs[0]
      room = float(lines[1].y[0]) - float(edges[0].y[0])
  except (IndexError, AttributeError, TypeError, ValueError):
    return False
  return far_prob > LANE_PROB and room > EDGE_ROOM


def wanted_side(instruction, model, v_ego: float) -> str | None:
  """The side to move toward right now, before smoothing; None when no hint applies."""
  if v_ego < MIN_SPEED:
    return None
  side = maneuver_side(instruction.maneuverType, instruction.maneuverModifier)
  if side is None:
    return None
  distance = float(instruction.maneuverDistance)
  if not (0 < distance <= min(MAX_DISTANCE, max(MIN_DISTANCE, v_ego * LOOKAHEAD_S))):
    return None
  return side if lane_on_side(model, side) else None


class LaneHint:
  """Smooths wanted_side so the banner neither flickers nor lingers."""

  def __init__(self):
    self.side: str | None = None
    self._candidate: str | None = None
    self._count = 0

  def update(self, side: str | None) -> str | None:
    if side == self.side:
      self._candidate, self._count = None, 0
      return self.side
    if side != self._candidate:
      self._candidate, self._count = side, 0
    self._count += 1
    if self._count >= (ON_FRAMES if side is not None else OFF_FRAMES):
      self.side, self._candidate, self._count = side, None, 0
    return self.side


class LaneHintBanner:
  """Draws the hint across the top of the navigation panel's map (hooked from mici/onroad/navigation.py)."""

  def __init__(self):
    self._hint = LaneHint()
    self._failed = False

  def render(self, rect, instruction) -> None:
    """instruction: the current navInstruction, or None while there is no route. Never raises: a hint must not
    take the onroad UI down."""
    try:
      self._render(rect, instruction)
    except Exception:
      if not self._failed:
        self._failed = True
        try:
          from openpilot.common.swaglog import cloudlog
          cloudlog.exception("nav_lane_hint: render failed")
        except Exception:
          pass

  def _render(self, rect, instruction) -> None:
    import raylib_nb as rl
    from openpilot.selfdrive.ui.ui_state import ui_state
    from openpilot.system.ui.lib.application import FontWeight, TextAlignment
    from openpilot.system.ui.widgets.label import gui_label

    sm = ui_state.sm
    side = None
    if instruction is not None and sm.valid['modelV2'] and sm.valid['carState']:
      side = wanted_side(instruction, sm['modelV2'], sm['carState'].vEgo)
    side = self._hint.update(side)
    if side is None:
      return
    band = rl.Rectangle(rect.x, rect.y, rect.width, 46)
    rl.draw_rectangle_rec(band, rl.Color(245, 158, 11, 235))
    text = "Move right  >>" if side == "right" else "<<  Move left"
    gui_label(band, text, 30, rl.Color(20, 20, 20, 255), FontWeight.BOLD,
              alignment=TextAlignment.CENTER)
