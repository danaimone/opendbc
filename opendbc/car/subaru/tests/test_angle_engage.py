import unittest
from collections import defaultdict

from opendbc.car import structs
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR

ES_LKAS_ANGLE = 0x124
SPEED = 5.
WHEEL_ANGLE = 30.
PLAN_ANGLE = 0.


class TestAngleEngage(unittest.TestCase):
  def setUp(self):
    CP = CarInterface.get_non_essential_params(CAR.SUBARU_OUTBACK_2023)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.SUBARU_OUTBACK_2023)
    self.CI = CarInterface(CP, CP_SP)
    CS = self.CI.CS
    CS.es_dashstatus_msg = CS.es_lkas_state_msg = CS.es_infotainment_msg = CS.es_distance_msg = defaultdict(int)

  def _frames(self, seconds, driver_torque):
    """The driver holds the wheel at WHEEL_ANGLE while the plan asks for PLAN_ANGLE. Returns [(commanded angle, LKAS_Request)] per steering frame."""
    CS = self.CI.CS
    CS.out = structs.CarState(vEgo=SPEED, vEgoRaw=SPEED, steeringAngleDeg=WHEEL_ANGLE, steeringTorque=driver_torque,
                              steeringPressed=abs(driver_torque) > 80)
    CC = structs.CarControl(latActive=True, enabled=True)
    CC.actuators.steeringAngleDeg = PLAN_ANGLE
    CC = CC.as_reader()
    frames = []
    for _ in range(int(seconds * 100)):
      actuators, can_sends = self.CI.CC.update(CC, structs.CarControlSP(), CS, 0)
      frames += [(actuators.steeringAngleDeg, bool(dat[1] & 0x10)) for addr, dat, _ in can_sends if addr == ES_LKAS_ANGLE]
    return frames

  def test_first_command_is_the_wheel_angle(self):
    waiting = self._frames(1., driver_torque=300)
    self.assertFalse(any(request for _, request in waiting))
    angle, request = self._frames(0.1, driver_torque=0)[0]
    self.assertTrue(request)
    self.assertAlmostEqual(angle, WHEEL_ANGLE, delta=0.05)


if __name__ == "__main__":
  unittest.main()
