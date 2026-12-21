# Curve Speed Controller (BluePilot, off by default)

Ported from StarPilot's Curve Speed Controller (see `THIRD_PARTY_NOTICES.md`). It learns how hard the driver likes to
corner (lateral acceleration per curvature, 24 logarithmic buckets, a weighted monotone fit, driver feedback), builds
a forward curve profile from the driving model, and turns it into a speed with an approach deceleration.

- `learning.py`: `LearnedCurve`, the comfort curve. Pure; no Params.
- `target.py`: `CurveProfile`, `evaluate` (the envelope) and `TargetFilter` (seeding, filter, release, slew). Pure.
- `runtime.py`: `Runtime`, the per-frame decisions: freshness, eligibility, learning and feedback. Pure.
- `curve_speed_bp.py`: the adapter the longitudinal planner calls. It reads `BPCurveSpeedController`,
  `BPCurveSpeedControllerNoLead` and `BPCurveComfortData`, and returns `min(v_cruise, ceiling)`.

What it may do:

- Only lower the planner's cruise speed for a curve ahead. The planner's lead, model and force-decel braking keep their
  authority; the result is `min()`ed with the planner's own `v_cruise`, so it can never raise a speed.
- Fail safe: stale or invalid model, clock or numeric input, an unreadable saved comfort document, any exception in
  the adapter, or the switch off all mean no ceiling (the planner's own `v_cruise`), never an invented speed.
- It needs openpilot longitudinal control. It never touches steering.
- It learns only while the driver controls the speed (not engaged, or gas/brake pressed), with no lead and no blinker.

Not ported: StarPilot's driver accel-button feedback event (card-side), its settings and calibration UI, weather
reduction (StarPilot also has no qualified producer; it is always zero) and its status/glow publisher.
