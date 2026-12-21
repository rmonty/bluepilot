# Driver alerts: third-party notice

`blindspot_alert.py` and `departure_alert.py` are derived from StarPilot under the MIT License. The full license
text, with both copyright notices, is in [`STARPILOT_MIT_LICENSE`](STARPILOT_MIT_LICENSE) in this folder and must
travel with the code.

| Code | Source | Copyright | License |
| --- | --- | --- | --- |
| the warning rule in `blindspot_alert.py` | [StarPilot](https://github.com/StarPilotHQ/StarPilot) `openpilot/starpilot/audio/blindspot_alert.py`, `blindspot_alert` (branch `stable`, commit `fe2b7d289c14d2c12674b3ad40e96f9506caea0e`) | Copyright (c) 2018, Comma.ai, Inc.; Copyright (c) 2026, firestar5683 and StarPilot contributors | MIT, `STARPILOT_MIT_LICENSE` |
| `DepartureEpisode` in `departure_alert.py` (unchanged), and the stopped-lead rules in `lead_departure_inputs` | StarPilot `openpilot/starpilot/audio/departure_alert.py`, `DepartureEpisode` and `DepartureNotifications.sample` (same commit) | Copyright (c) 2018, Comma.ai, Inc.; Copyright (c) 2026, firestar5683 and StarPilot contributors | MIT, `STARPILOT_MIT_LICENSE` |

What differs from StarPilot:

- StarPilot builds its own `Alert` and splices it into selfdrived's alert list, replacing laneChangeBlocked. Here
  the rules only return a decision; the alerts are BluePilot events (`events_bp.py`: `loudBlindspot`,
  `leadDeparting`), and the blind-spot warning is skipped on frames where openpilot's laneChangeBlocked is raised.
- StarPilot's Kia Niro side-detector mode (`side_detector_only`) is left out.
- StarPilot runs the departure episode in its planner on its SceneProjector and publishes the result in its own
  cereal message. Here it runs in selfdrived on radarState's leadOne and carState. A lead StarPilot's lead detector
  tracks but that is neither radar-matched with a track nor a qualifying vision lead is not used.
- StarPilot's Green Light Alert is not ported. Its signal (`stop_light_detected`, `raw_model_stopped`) comes from the
  stop detector of StarPilot's conditional experimental mode, a multi-second hysteresis state machine with its own
  owner context, that BluePilot does not have. `DepartureEpisode` keeps the branch, never enabled.
