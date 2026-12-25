"""BluePilot MICI: Longitudinal tuning panel — BP long bypass, downhill comp, regen coasting (grayed with a note where the
car has no regen, vehicle_support.py)."""

from collections.abc import Callable

from openpilot.selfdrive.ui.bp.lib.vehicle_support import regen_supported
from openpilot.selfdrive.ui.bp.lib import curve_comfort_bp
from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigButtonBP, BigParamControlBP
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller


class LongitudinalLayoutMici(NavScroller):
  def __init__(self, back_callback: Callable[[], None] | None = None):
    super().__init__()
    if back_callback is not None:
      self.set_back_callback(back_callback)

    self.disable_BP_long = BigParamControlBP("Bypass BP Longitudinal Control", "disable_BP_long_UI")
    self.disable_downhill_comp = BigParamControlBP("Disable Downhill Compensation", "disable_downhill_comp_UI")
    self.regen_blend = BigParamControlBP("Regen Coasting (Stock-Like Decel Experimental)", "BPLongRegenBlend")
    self._regen_supported = True
    self.regen_blend.set_enabled(lambda: self._regen_supported)
    # Curve Speed Controller: slows for curves ahead from learned comfort; can only lower the set speed. Off by default.
    self.curve_speed = BigParamControlBP("Curve Speed Controller", curve_comfort_bp.ENABLE_PARAM)
    self.curve_speed_no_lead = BigParamControlBP("Curve Speed: No Lead Car Only", curve_comfort_bp.NO_LEAD_PARAM)
    self.curve_reset = BigButtonBP("Reset Learned Curve Comfort")
    self.curve_reset.set_click_callback(self._ask_curve_reset)
    self.curve_reset.set_enabled(ui_state.is_offroad)  # the planner holds learned state in memory while driving

    self._scroller.add_widgets([
      self.disable_BP_long,
      self.disable_downhill_comp,
      self.regen_blend,
      self.curve_speed,
      self.curve_speed_no_lead,
      self.curve_reset,
    ])

    self._refresh_toggles = (
      ("disable_BP_long_UI", self.disable_BP_long),
      ("disable_downhill_comp_UI", self.disable_downhill_comp),
      ("BPLongRegenBlend", self.regen_blend),
      (curve_comfort_bp.ENABLE_PARAM, self.curve_speed),
      (curve_comfort_bp.NO_LEAD_PARAM, self.curve_speed_no_lead),
    )

    ui_state.add_offroad_transition_callback(self._update_toggles)

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()
    self._regen_supported = regen_supported(ui_state.CP)
    self.regen_blend.set_value("" if self._regen_supported else tr("not supported on this vehicle"))
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
    self._update_curve_status()

  def _update_curve_status(self):
    state = curve_comfort_bp.read_state(ui_state.params)
    self.curve_reset.set_value({curve_comfort_bp.EMPTY: tr("nothing learned"), curve_comfort_bp.LEARNED: tr("learned"),
                                curve_comfort_bp.DAMAGED: tr("damaged")}.get(state, ""))

  def _ask_curve_reset(self):
    icon = gui_app.texture("icons_mici/settings/device/uninstall.png", 64, 64)
    gui_app.push_widget(BigConfirmationDialog(tr("slide to reset learned curve comfort"), icon, self._reset_curve, red=True))

  def _reset_curve(self):
    curve_comfort_bp.reset_comfort(ui_state.params)
    self._update_curve_status()
