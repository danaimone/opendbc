import unittest
from collections import defaultdict

from opendbc.car import structs
from opendbc.car.subaru.carcontroller import LKAS_BEYOND_LIMIT, LKAS_MAX_CMD_ANGLE
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR

ES_LKAS_ANGLE = 0x124
PARKING_SPEED = 1.


class TestAngleEpsRange(unittest.TestCase):
  def setUp(self):
    CP = CarInterface.get_non_essential_params(CAR.SUBARU_OUTBACK_2023)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.SUBARU_OUTBACK_2023)
    self.CI = CarInterface(CP, CP_SP)
    CS = self.CI.CS
    CS.es_dashstatus_msg = CS.es_lkas_state_msg = CS.es_infotainment_msg = CS.es_distance_msg = defaultdict(int)

  def _steer(self, seconds, plan_angle, wheel_angle=None, driver_torque=0):
    """Returns (commanded angle, LKAS_Request). The wheel follows the command unless wheel_angle holds it."""
    CS = self.CI.CS
    request, angle = None, 0.
    for _ in range(int(seconds * 100)):
      wheel = angle if wheel_angle is None else wheel_angle
      CS.out = structs.CarState(vEgo=PARKING_SPEED, vEgoRaw=PARKING_SPEED, steeringAngleDeg=wheel, steeringTorque=driver_torque,
                                steeringPressed=abs(driver_torque) > 80)
      CC = structs.CarControl(latActive=True, enabled=True)
      CC.actuators.steeringAngleDeg = plan_angle
      actuators, can_sends = self.CI.CC.update(CC.as_reader(), structs.CarControlSP(), CS, 0)
      angle = actuators.steeringAngleDeg
      for addr, dat, _ in can_sends:
        if addr == ES_LKAS_ANGLE:
          request = bool(dat[1] & 0x10)
    return angle, request

  def test_command_stops_at_the_eps_range(self):
    for sign in (1, -1):
      with self.subTest(sign=sign):
        self.setUp()
        angle, request = self._steer(20., sign * 400.)
        self.assertTrue(request)
        self.assertAlmostEqual(angle, sign * LKAS_MAX_CMD_ANGLE, delta=0.5)

  def test_steering_lets_go_when_the_driver_turns_past_the_range(self):
    self._steer(20., 400.)
    beyond = LKAS_MAX_CMD_ANGLE + LKAS_BEYOND_LIMIT + 1
    angle, request = self._steer(0.1, 400., wheel_angle=beyond, driver_torque=300)
    self.assertFalse(request)
    self.assertAlmostEqual(angle, beyond, delta=0.5)

  def test_steering_returns_inside_the_range_after_release(self):
    self._steer(20., 400.)
    self._steer(0.1, 400., wheel_angle=300., driver_torque=300)
    _, request = self._steer(0.1, 100., wheel_angle=LKAS_MAX_CMD_ANGLE + 1)
    self.assertFalse(request)
    _, request = self._steer(0.1, 100., wheel_angle=LKAS_MAX_CMD_ANGLE - 1, driver_torque=300)
    self.assertFalse(request)
    _, request = self._steer(0.1, 100., wheel_angle=LKAS_MAX_CMD_ANGLE - 1)
    self.assertTrue(request)


if __name__ == "__main__":
  unittest.main()
