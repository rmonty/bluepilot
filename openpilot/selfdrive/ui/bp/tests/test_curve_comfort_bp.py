import json
import unittest

from openpilot.selfdrive.ui.bp.lib import curve_comfort_bp as cc


class FakeParams:
  def __init__(self, value=None, fail_remove=False):
    self.value, self.fail_remove = value, fail_remove

  def get(self, key):
    assert key == cc.DATA_PARAM
    return self.value

  def remove(self, key):
    assert key == cc.DATA_PARAM
    if self.fail_remove:
      raise RuntimeError("nope")
    self.value = None


class TestCurveComfort(unittest.TestCase):
  def test_states(self):
    self.assertEqual(cc.comfort_state(None), cc.EMPTY)
    self.assertEqual(cc.comfort_state(b""), cc.EMPTY)
    self.assertEqual(cc.comfort_state(b"\xff\xfe not json"), cc.DAMAGED)
    self.assertEqual(cc.comfort_state(b"{not json"), cc.DAMAGED)
    self.assertEqual(cc.comfort_state(json.dumps({"bogus": 1}).encode()) in (cc.DAMAGED, cc.LEARNED), True)

  def test_every_state_has_text(self):
    for s in (cc.EMPTY, cc.LEARNED, cc.DAMAGED, cc.UNKNOWN):
      self.assertTrue(cc.status_text(s))

  def test_reset_clears_damaged(self):
    p = FakeParams(b"{broken")
    self.assertEqual(cc.read_state(p), cc.DAMAGED)
    self.assertTrue(cc.reset_comfort(p))
    self.assertEqual(cc.read_state(p), cc.EMPTY)

  def test_reset_failure_reported(self):
    self.assertFalse(cc.reset_comfort(FakeParams(b"{broken", fail_remove=True)))

  def test_unreadable_param_is_unknown(self):
    class Bad:
      def get(self, key):
        raise KeyError(key)
    self.assertEqual(cc.read_state(Bad()), cc.UNKNOWN)


if __name__ == "__main__":
  unittest.main()
