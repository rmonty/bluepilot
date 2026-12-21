# Blind spot hatching: third-party notice

`blindspot_hatch_bp.py` is derived in part from StarPilot's blind-spot lane shading under the MIT License. The full
license text, with both copyright notices, is in [`STARPILOT_MIT_LICENSE`](STARPILOT_MIT_LICENSE) in this folder and
must travel with the code.

| Code | Source | Copyright | License |
| --- | --- | --- | --- |
| lane-boundary selection and validity checks in `blindspot_hatch_bp.py` | [StarPilot](https://github.com/StarPilotHQ/StarPilot) `openpilot/selfdrive/ui/onroad/model_renderer.py`, `_draw_blind_spot_lanes` (branch `stable`, commit `fe2b7d289c14d2c12674b3ad40e96f9506caea0e`) | Copyright (c) 2018, Comma.ai, Inc.; Copyright (c) 2026, firestar5683 and StarPilot contributors | MIT, `STARPILOT_MIT_LICENSE` |

StarPilot fills the adjacent lane with one flat red polygon. It has no hatching. The hatch strips, yellow colour,
scrolling, distance fade and fade in/out are BluePilot's own; what is shared is which lines bound the lane, the 0.25
line confidence floor and the finite / in-front-of-camera / in-order checks.
