"""BluePilot adapter for the ported Curve Speed Controller (off by default).

The longitudinal planner calls `CurveSpeedControllerBP.update` once per model frame with the cruise speed it already
wants (after Smart Cruise Control and Speed Limit Assist). The answer is that speed or a lower one, never higher:

- `BPCurveSpeedController` off (the default), or the param unknown: the planner's speed, untouched.
- No openpilot longitudinal control: the planner's speed. Steering is never touched.
- Stale or invalid model, clock or numbers, a saved comfort document that cannot be read, or any exception here: the
  planner's speed. There is no target, never an invented one.

Learned comfort lives in `BPCurveComfortData` (JSON as bytes). A document that cannot be parsed or validated is never
overwritten: the controller stays inactive and does not learn until the param is cleared.
"""
import json
import time

from openpilot.bluepilot.selfdrive.controls.curve_speed_controller.learning import finite_number
from openpilot.bluepilot.selfdrive.controls.curve_speed_controller.runtime import Frame, Result, Runtime
from openpilot.bluepilot.selfdrive.controls.curve_speed_controller.target import MIN_SPEED, CurveProfile

ENABLE_PARAM = "BPCurveSpeedController"
NO_LEAD_PARAM = "BPCurveSpeedControllerNoLead"
DATA_PARAM = "BPCurveComfortData"
PARAM_READ_FRAMES = 20  # the planner runs at 20 Hz: read the switches once a second
MIN_CEILING = MIN_SPEED - 0.01  # the envelope never goes below StarPilot's 25 mph apex floor; lower is a bug, not a target


def parse_document(raw: object) -> tuple[object, bool]:
  """(document, readable). Unset or empty is readable and empty; anything that does not parse is unreadable."""
  if raw is None or raw in (b"", ""):
    return None, True
  try:
    text = raw.decode("utf-8") if isinstance(raw, bytes) else raw
    if not isinstance(text, str):
      return None, False
    return json.loads(text), True
  except (UnicodeDecodeError, ValueError, TypeError, RecursionError):
    return None, False


def _lower_only(v_cruise: float, ceiling: object) -> float:
  if (ceiling is None or not finite_number(ceiling) or not finite_number(v_cruise) or
      ceiling < MIN_CEILING or ceiling >= v_cruise):
    return v_cruise
  return float(ceiling)


class CurveSpeedControllerBP:
  def __init__(self, CP, params=None, clock=time.monotonic_ns):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.clock = clock
    self.system_longitudinal = bool(CP.openpilotLongitudinalControl)
    self.runtime: Runtime | None = None
    self.last_result: Result | None = None
    self.frame = 0
    self._read_params()

  def _get_bool(self, key: str) -> bool:
    try:
      return bool(self.params.get_bool(key))
    except Exception:  # an unknown key (an older params_keys.h) reads as off
      return False

  def _read_params(self) -> None:
    enabled = self._get_bool(ENABLE_PARAM)
    no_lead = self._get_bool(NO_LEAD_PARAM)
    if enabled and self.runtime is None:
      self.runtime = self._load_runtime(no_lead)
    elif not enabled and self.runtime is not None:
      self._save()
      self.runtime = None
      self.last_result = None
    if self.runtime is not None:
      self.runtime.no_lead = no_lead

  def _load_runtime(self, no_lead: bool) -> Runtime:
    document, readable = None, False
    try:
      document, readable = parse_document(self.params.get(DATA_PARAM))
    except Exception:  # a failed read is not an empty document
      pass
    runtime = Runtime(document if readable else None, enabled=True, no_lead=no_lead)
    if not readable:
      # Preserve the stored bytes: no control, no learning, no write until someone clears the param.
      runtime.document_valid = False
      runtime.document_reason = "unreadable_document"
    return runtime

  def _save(self) -> None:
    runtime = self.runtime
    if runtime is None or not runtime.document_valid or not runtime.curve.dirty:
      return
    revision = runtime.curve.revision
    text = json.dumps(runtime.curve.document(), separators=(",", ":"))
    self.params.put(DATA_PARAM, text.encode())
    runtime.acknowledge_saved(revision)

  def _frame(self, sm, v_cruise: float, now_ns: int) -> Frame:
    model_ns = sm.logMonoTime['modelV2']
    car_state = sm['carState']
    controls = sm['controlsState']
    inputs_fresh = bool(sm.updated['modelV2'] and
                        all(sm.valid[s] and sm.alive[s] for s in ('modelV2', 'carState', 'controlsState', 'selfdriveState')))
    profile = CurveProfile.from_model(sm['modelV2'], model_ns) if inputs_fresh and type(model_ns) is int else None
    lead_known = sm.valid['radarState'] and sm.alive['radarState']
    lead = bool(sm['radarState'].leadOne.status) if lead_known else None
    return Frame(
      now_ns=now_ns,
      model_ns=model_ns,
      inputs_fresh=inputs_fresh,
      profile=profile,
      system_longitudinal=self.system_longitudinal,
      long_active=controls.longControlState != 'off',
      enabled=bool(sm['selfdriveState'].enabled),
      force_decel=bool(controls.forceDecel),
      cruise_mps=float(v_cruise),
      ego_mps=float(car_state.vEgo),
      measured_curvature=float(controls.curvature),
      tracking_lead=lead,
      blinker=bool(car_state.leftBlinker or car_state.rightBlinker),
      gas_pressed=bool(car_state.gasPressed),
      brake_pressed=bool(car_state.brakePressed),
      following_lead=lead,
    )

  def update(self, sm, v_cruise: float, cruise_selected: bool) -> float:
    """v_cruise, or a lower speed for a curve ahead. cruise_selected: the cruise candidate won last frame's plan."""
    try:
      return self._update(sm, v_cruise, cruise_selected)
    except Exception:
      if self.runtime is not None:
        self.runtime.reset()
      self.last_result = None
      try:
        from openpilot.common.swaglog import cloudlog
        cloudlog.exception("curve speed controller: no target this frame")
      except Exception:
        pass
      return v_cruise

  def _update(self, sm, v_cruise: float, cruise_selected: bool) -> float:
    self.frame += 1
    if self.frame % PARAM_READ_FRAMES == 0:
      self._read_params()
    runtime = self.runtime
    if runtime is None:
      return v_cruise
    if not finite_number(v_cruise) or v_cruise <= 0:  # force decel (0) or garbage: the planner's own speed
      runtime.reset()
      self.last_result = None
      return v_cruise
    if runtime.pending_ns:
      # Last frame's ceiling counts as applied only when the cruise candidate won the plan.
      runtime.confirm_applied(runtime.pending_ns, applied=bool(cruise_selected))
    result = runtime.step(self._frame(sm, v_cruise, self.clock()))
    self.last_result = result
    if result.dirty_revision is not None:
      try:
        self._save()
      except Exception:  # a failed write stays dirty and is retried; it never changes the target
        pass
    return _lower_only(v_cruise, result.ceiling_mps)
