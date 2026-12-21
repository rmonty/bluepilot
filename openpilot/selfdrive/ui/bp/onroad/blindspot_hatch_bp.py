# BluePilot: yellow diagonal hatching on the adjacent lane while a vehicle is in the blind spot.
#
# Derived in part from StarPilot's blind-spot lane shading (openpilot/selfdrive/ui/onroad/model_renderer.py,
# StarPilotHQ/StarPilot, branch `stable`): the choice of the adjacent lane's two boundary lines, the 0.25 line
# confidence floor, the per-sample validity checks (finite, in front of the camera, within draw distance, lines in
# order) and the idea of filling that lane in car space. StarPilot fills the lane with one flat polygon; the hatch
# strips, colour, scrolling and fade below are BluePilot's own.
#
# Copyright (c) 2018, Comma.ai, Inc.
# Copyright (c) 2026, firestar5683 and StarPilot contributors
# Licensed under the MIT License (STARPILOT_MIT_LICENSE and THIRD_PARTY_NOTICES_BLINDSPOT_HATCH.md, in this folder).
#
# Presentation only: nothing here reads or writes control state. Every function returns "nothing to draw"
# (an empty array) on missing, short, non-finite or implausible lane data.
#
# The geometry is plain numpy, so it runs and is tested without raylib; raylib is imported only when drawing.
import math
import time

import numpy as np

PARAM = "BPBlindspotHatch"

# --- tuning knobs ------------------------------------------------------------------------------------------------
HATCH_COLOR = (255, 196, 0)    # amber yellow (r, g, b)
HATCH_MAX_ALPHA = 0.55         # strip opacity at full fade-in, before the distance fade
STRIP_LENGTH_M = 0.55          # each stripe's length along the road
STRIP_PITCH_M = 1.5            # start-to-start spacing (gap = pitch - length)
STRIP_SLANT_M = 1.4            # how far the outer edge trails the inner edge along the road: the diagonal
NEAR_X_M = 3.0                 # hatch starts this far ahead of the camera
FAR_X_M = 35.0                 # and stops here
DISTANCE_FADE_START_M = 18.0   # opacity ramps to 0 between this and FAR_X_M
FADE_TAU_S = 0.15              # fade in/out time constant (same feel as the red edge glow's filter)
# ------------------------------------------------------------------------------------------------------------------

MIN_LINE_PROB = 0.25           # StarPilot's confidence floor for a lane line to be drawn against
MAX_EDGE_STD = 0.5             # a road edge this uncertain is not trusted as the outer boundary
MIN_LANE_WIDTH_M = 1.5         # adjacent lane narrower/wider than this at a strip is implausible: skip the strip
MAX_LANE_WIDTH_M = 5.5
MAX_STRIPS = 64                # hard cap on polygons per side per frame

LEFT, RIGHT = "left", "right"


def _line_ok(points) -> bool:
  p = np.asarray(points)
  return p.ndim == 2 and p.shape[1] == 3 and p.shape[0] >= 2 and bool(np.isfinite(p).all()) and bool(np.all(np.diff(p[:, 0]) > 0))


def _side_lines(side: str, lane_lines, lane_line_probs, road_edges, road_edge_stds):
  """(inner, outer) boundary points (N,3) of the adjacent lane on `side`, or None when they cannot be trusted.

  Model lane lines are ordered far-left, left, right, far-right. The inner boundary is the ego lane's own line; the
  outer is the far lane line, else the road edge on that side. Left is negative y in this frame."""
  if side not in (LEFT, RIGHT):
    return None
  inner_i, outer_i = (1, 0) if side == LEFT else (2, 3)
  try:
    probs = np.asarray(lane_line_probs, dtype=np.float64)
    if len(lane_lines) <= max(inner_i, outer_i) or probs.shape[0] <= max(inner_i, outer_i):
      return None
    if not probs[inner_i] > MIN_LINE_PROB:
      return None
    inner = np.asarray(lane_lines[inner_i], dtype=np.float64)
    if not _line_ok(inner):
      return None
    outer = None
    if probs[outer_i] > MIN_LINE_PROB:
      cand = np.asarray(lane_lines[outer_i], dtype=np.float64)
      if _line_ok(cand):
        outer = cand
    if outer is None:  # no far lane line: the road edge on that side, if it is confident
      edge_i = 0 if side == LEFT else 1
      stds = np.asarray(road_edge_stds, dtype=np.float64)
      if len(road_edges) > edge_i and stds.shape[0] > edge_i and stds[edge_i] <= MAX_EDGE_STD:
        cand = np.asarray(road_edges[edge_i], dtype=np.float64)
        if _line_ok(cand):
          outer = cand
  except (TypeError, ValueError):
    return None
  if outer is None:
    return None
  return inner, outer


def hatch_strips(side: str, lane_lines, lane_line_probs, road_edges=(), road_edge_stds=(), phase_m: float = 0.0) -> np.ndarray:
  """Hatch parallelograms for the adjacent lane on `side`, in car space: shape (S, 4, 3), corners ordered
  inner-near, inner-far, outer-far, outer-near; strips ordered near to far. Shape (0, 4, 3) when there is nothing to draw.

  Stripes sit at fixed spacing along the road. `phase_m` (the distance driven, any value) slides them toward the car so
  they stay put on the road instead of on the screen. The outer edge of each stripe trails the inner by STRIP_SLANT_M."""
  empty = np.empty((0, 4, 3), dtype=np.float32)
  lines = _side_lines(side, lane_lines, lane_line_probs, road_edges, road_edge_stds)
  if lines is None or not math.isfinite(phase_m):
    return empty
  inner, outer = lines

  first = math.ceil((NEAR_X_M + float(phase_m)) / STRIP_PITCH_M)
  starts = (first + np.arange(MAX_STRIPS)) * STRIP_PITCH_M - float(phase_m)
  starts = starts[starts + STRIP_SLANT_M + STRIP_LENGTH_M <= FAR_X_M]
  if starts.size == 0:
    return empty

  xi0, xi1 = starts, starts + STRIP_LENGTH_M                       # inner edge of each stripe
  xo0, xo1 = starts + STRIP_SLANT_M, starts + STRIP_SLANT_M + STRIP_LENGTH_M   # outer edge, trailing

  def at(line, xs):  # np.interp clamps outside the line; the range check below drops those strips
    return np.interp(xs, line[:, 0], line[:, 1]), np.interp(xs, line[:, 0], line[:, 2])

  # the inner line must span the stripe's inner edge; the outer line from there to the stripe's trailing outer edge
  in_range = ((xi0 >= max(inner[0, 0], outer[0, 0])) & (xi1 <= inner[-1, 0]) & (xo1 <= outer[-1, 0]))
  yi0, zi0 = at(inner, xi0)
  yi1, zi1 = at(inner, xi1)
  yo0, zo0 = at(outer, xo0)
  yo1, zo1 = at(outer, xo1)

  # lane width where the stripe starts, measured at the same distance on both lines
  width = np.abs(np.interp(xi0, outer[:, 0], outer[:, 1]) - yi0)
  sign = -1.0 if side == LEFT else 1.0   # the outer line lies this way from the inner one
  outward = sign * (np.interp(xi0, outer[:, 0], outer[:, 1]) - yi0) > 0
  keep = in_range & outward & (width >= MIN_LANE_WIDTH_M) & (width <= MAX_LANE_WIDTH_M)
  keep &= np.isfinite(yi0 + yi1 + yo0 + yo1 + zi0 + zi1 + zo0 + zo1)
  if not keep.any():
    return empty

  corners = np.stack([
    np.stack([xi0, yi0, zi0], axis=1),
    np.stack([xi1, yi1, zi1], axis=1),
    np.stack([xo1, yo1, zo1], axis=1),
    np.stack([xo0, yo0, zo0], axis=1),
  ], axis=1)
  return corners[keep].astype(np.float32)


def strip_alphas(strips: np.ndarray, fade: float) -> np.ndarray:
  """Opacity 0..1 for each strip: the side's fade-in/out times the fade toward the far end of the hatch."""
  if strips.shape[0] == 0:
    return np.empty(0, dtype=np.float32)
  fade = float(min(max(fade, 0.0), 1.0)) if math.isfinite(fade) else 0.0
  x = strips[:, :, 0].mean(axis=1)
  span = max(FAR_X_M - DISTANCE_FADE_START_M, 1e-6)
  dist = np.clip((FAR_X_M - x) / span, 0.0, 1.0)
  return (HATCH_MAX_ALPHA * fade * dist).astype(np.float32)


def fade_step(current: float, target: float, dt: float, tau: float = FADE_TAU_S) -> float:
  """One first-order step of the fade toward `target` (0 or 1); snaps to 0 once it is imperceptible."""
  if not (math.isfinite(current) and math.isfinite(target) and math.isfinite(dt)) or dt < 0:
    return 0.0
  current = min(max(current, 0.0), 1.0)
  target = min(max(target, 0.0), 1.0)
  value = current + (target - current) * (1.0 - math.exp(-dt / tau))
  return 0.0 if (target == 0.0 and value < 0.01) else min(value, 1.0)


def project_strips(strips: np.ndarray, transform: np.ndarray, clip: tuple[float, float, float, float] | None = None):
  """Project car-space strips to screen: (points (S,4,2), kept index). A strip with any corner behind the camera,
  non-finite or (with `clip` = x, y, w, h) outside the clip region is dropped."""
  empty = np.empty((0, 4, 2), dtype=np.float32), np.empty(0, dtype=np.int64)
  if strips.shape[0] == 0:
    return empty
  try:
    t = np.asarray(transform, dtype=np.float64)
    if t.shape != (3, 3) or not np.isfinite(t).all():
      return empty
    proj = strips.reshape(-1, 3).astype(np.float64) @ t.T
  except (TypeError, ValueError):
    return empty
  with np.errstate(divide="ignore", invalid="ignore"):
    xy = proj[:, :2] / proj[:, 2:3]
  ok = (proj[:, 2] > 1e-3) & np.isfinite(xy).all(axis=1)
  if clip is not None:
    cx, cy, cw, ch = clip
    ok &= (xy[:, 0] >= cx) & (xy[:, 0] <= cx + cw) & (xy[:, 1] >= cy) & (xy[:, 1] <= cy + ch)
  keep = ok.reshape(-1, 4).all(axis=1)
  return xy.reshape(-1, 4, 2)[keep].astype(np.float32), np.flatnonzero(keep)


class BlindspotHatchMixin:
  """Draws the hatch for a model renderer that has `_lane_lines`, `_road_edges`, `_lane_line_probs`,
  `_road_edge_stds`, `_car_space_transform`, `_clip_region` and `_rect` (both the tici and mici renderers do)."""

  def _init_blindspot_hatch(self, params) -> None:
    self._bsh_params = params
    self._bsh_on = self._bsh_read()
    self._bsh_fade = {LEFT: 0.0, RIGHT: 0.0}
    self._bsh_phase = 0.0
    self._bsh_last = time.monotonic()
    self._bsh_counter = 0

  def _bsh_read(self) -> bool:
    try:
      return bool(self._bsh_params.get_bool(PARAM))
    except Exception:  # unknown key on an old build, params unavailable: off
      return False

  def _draw_blindspot_hatch(self, offset=(0.0, 0.0)) -> None:
    """Call once per frame, after the lane lines are updated. Never raises: a failure draws nothing."""
    self._bsh_counter += 1
    if self._bsh_counter >= 60:  # re-read the param about once a second, not every frame
      self._bsh_counter = 0
      self._bsh_on = self._bsh_read()
    now = time.monotonic()
    dt = min(max(now - self._bsh_last, 0.0), 0.1)
    self._bsh_last = now
    if not self._bsh_on:
      self._bsh_fade = {LEFT: 0.0, RIGHT: 0.0}
      return
    try:
      self._draw_blindspot_hatch_inner(dt, offset)
    except Exception:  # presentation only: never let a drawing problem reach the rest of the UI
      return

  def _draw_blindspot_hatch_inner(self, dt: float, offset) -> None:
    from openpilot.selfdrive.ui.ui_state import ui_state
    import raylib_nb as rl
    from openpilot.system.ui.lib.polygon import draw_polygon

    sm = ui_state.sm
    left = right = False
    if sm.valid['carState']:
      cs = sm['carState']
      left, right = bool(cs.leftBlindspot), bool(cs.rightBlindspot)
      self._bsh_phase = (self._bsh_phase + max(0.0, float(cs.vEgo)) * dt) % STRIP_PITCH_M
    for side, occupied in ((LEFT, left), (RIGHT, right)):
      self._bsh_fade[side] = fade_step(self._bsh_fade[side], 1.0 if occupied else 0.0, dt)
    if not (self._bsh_fade[LEFT] > 0.0 or self._bsh_fade[RIGHT] > 0.0) or not sm.valid['modelV2']:
      return

    lines = [ln.raw_points for ln in self._lane_lines]
    edges = [ed.raw_points for ed in self._road_edges]
    clip = self._clip_region
    clip_t = (clip.x, clip.y, clip.width, clip.height)
    shift = np.asarray(offset, dtype=np.float32)
    for side in (LEFT, RIGHT):
      if self._bsh_fade[side] <= 0.0:
        continue
      strips = hatch_strips(side, lines, self._lane_line_probs, edges, self._road_edge_stds, self._bsh_phase)
      points, kept = project_strips(strips, self._car_space_transform, clip_t)
      if points.shape[0] == 0:
        continue
      alphas = strip_alphas(strips, self._bsh_fade[side])[kept]
      for quad, alpha in zip(points, alphas, strict=True):
        a = int(255 * float(alpha))
        if a > 0:
          draw_polygon(self._rect, quad + shift, rl.Color(*HATCH_COLOR, a))
