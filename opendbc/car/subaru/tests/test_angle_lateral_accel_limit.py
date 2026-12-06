import unittest
from collections import defaultdict

from opendbc.car import structs
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR

ES_LKAS_ANGLE = 0x124
HIGHWAY_SPEED = 20.
# 3.6 m/s^2 of lateral acceleration at 20 m/s is about 20 deg of steering wheel on these cars
WHEEL_FAR_PAST_THE_LIMIT = 60.
WHEEL_INSIDE_THE_LIMIT = 5.


class TestAngleLateralAccelLimit(unittest.TestCase):
  def setUp(self):
    CP = CarInterface.get_non_essential_params(CAR.SUBARU_OUTBACK_2023)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.SUBARU_OUTBACK_2023)
    self.CI = CarInterface(CP, CP_SP)
    CS = self.CI.CS
    CS.es_dashstatus_msg = CS.es_lkas_state_msg = CS.es_infotainment_msg = CS.es_distance_msg = defaultdict(int)

  def _steer(self, seconds, wheel_angle, driver_torque=0):
    """The plan asks for a straight wheel. Returns (commanded angle, LKAS_Request)."""
    CS = self.CI.CS
    CS.out = structs.CarState(vEgo=HIGHWAY_SPEED, vEgoRaw=HIGHWAY_SPEED, steeringAngleDeg=wheel_angle, steeringTorque=driver_torque,
                              steeringPressed=abs(driver_torque) > 80)
    CC = structs.CarControl(latActive=True, enabled=True).as_reader()
    request = None
    for _ in range(int(seconds * 100)):
      actuators, can_sends = self.CI.CC.update(CC, structs.CarControlSP(), CS, 0)
      for addr, dat, _ in can_sends:
        if addr == ES_LKAS_ANGLE:
          request = bool(dat[1] & 0x10)
    return actuators.steeringAngleDeg, request

  def test_steering_lets_go_when_the_driver_turns_past_the_limit(self):
    _, request = self._steer(1., 0.)
    self.assertTrue(request)
    for sign in (1, -1):
      with self.subTest(sign=sign):
        angle, request = self._steer(0.1, sign * WHEEL_FAR_PAST_THE_LIMIT, driver_torque=sign * 300)
        self.assertFalse(request)
        self.assertAlmostEqual(angle, sign * WHEEL_FAR_PAST_THE_LIMIT, delta=0.5)

  def test_steering_does_not_start_past_the_limit(self):
    _, request = self._steer(1., WHEEL_FAR_PAST_THE_LIMIT)
    self.assertFalse(request)

  def test_steering_returns_inside_the_limit_after_release(self):
    self._steer(1., 0.)
    self._steer(0.1, WHEEL_FAR_PAST_THE_LIMIT, driver_torque=300)
    _, request = self._steer(0.1, WHEEL_INSIDE_THE_LIMIT, driver_torque=300)
    self.assertFalse(request)
    _, request = self._steer(0.1, WHEEL_INSIDE_THE_LIMIT)
    self.assertTrue(request)


if __name__ == "__main__":
  unittest.main()
