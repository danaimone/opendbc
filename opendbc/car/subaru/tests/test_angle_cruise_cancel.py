import unittest
from collections import defaultdict

from opendbc.car import structs
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR

ES_DISTANCE = 0x221


class TestAngleCruiseCancel(unittest.TestCase):
  def setUp(self):
    CP = CarInterface.get_non_essential_params(CAR.SUBARU_OUTBACK_2023)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.SUBARU_OUTBACK_2023)
    self.CI = CarInterface(CP, CP_SP)
    CS = self.CI.CS
    CS.es_dashstatus_msg = CS.es_lkas_state_msg = CS.es_infotainment_msg = CS.es_distance_msg = defaultdict(int)

  def _cancel_frames(self, brake_pressed):
    """openpilot asks to cancel cruise for 0.2 s. Returns the number of ES_Distance frames sent."""
    CS = self.CI.CS
    CS.out = structs.CarState(vEgo=20., vEgoRaw=20., brakePressed=brake_pressed)
    CC = structs.CarControl()
    CC.cruiseControl.cancel = True
    CC = CC.as_reader()
    sent = 0
    for _ in range(20):
      _, can_sends = self.CI.CC.update(CC, structs.CarControlSP(), CS, 0)
      sent += sum(addr == ES_DISTANCE for addr, _, _ in can_sends)
    return sent

  def test_cancel_is_sent_without_the_brake(self):
    self.assertGreater(self._cancel_frames(brake_pressed=False), 0)

  def test_no_cancel_while_the_driver_brakes(self):
    self.assertEqual(self._cancel_frames(brake_pressed=True), 0)


if __name__ == "__main__":
  unittest.main()
