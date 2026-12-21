# Curve Speed Controller: third-party notices

BluePilot's Curve Speed Controller uses code from StarPilot under the MIT License. The full licence text, with both
copyright notices, is in [`LICENSE`](LICENSE) in this folder and must travel with the code.

| Code | Source | Copyright | License |
| --- | --- | --- | --- |
| `learning.py`, `target.py`, `runtime.py` | [StarPilot](https://github.com/StarPilotHQ/StarPilot) `openpilot/starpilot/curve_speed/` (branch `stable`, commit `17c446a1c093cf60ebf75c8612bd769eb9389108`) | Copyright (c) 2018, Comma.ai, Inc.; Copyright (c) 2026, firestar5683 and StarPilot contributors | MIT, `LICENSE` |
| `normalized_origin` in `target.py` | StarPilot `openpilot/starpilot/model_geometry.py` (same commit) | as above | MIT, `LICENSE` |

BluePilot's changes to the ported files: import paths, the inlined `normalized_origin`, and a provenance header. The
numerical policy is unchanged. `curve_speed_bp.py` (the planner adapter, params and persistence) and the tests are
BluePilot's own. StarPilot's `preferences.py`, `actions.py`, `host.py` and `status.py` (its settings UI, calibration
editor and status publisher) were not ported.
