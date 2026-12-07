import unittest
from collections import defaultdict

from opendbc.car import structs
from opendbc.car.subaru.carcontroller import LKAS_DRIVER_TORQUE_LEAD, LKAS_MAX_LEAD
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR

ES_LKAS_ANGLE = 0x124
PLAN_ANGLE = 40.
WHEEL_ANGLE = 0.
SPEED = 10.
FIRM_TORQUE, FIRM_LEAD = LKAS_DRIVER_TORQUE_LEAD[0][-1], LKAS_DRIVER_TORQUE_LEAD[1][-1]
HAND_STEERING_TORQUE = 100.
RESTING_HANDS_TORQUE = 20.


class TestAngleDriverOverride(unittest.TestCase):
  def setUp(self):
    CP = CarInterface.get_non_essential_params(CAR.SUBARU_OUTBACK_2023)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.SUBARU_OUTBACK_2023)
    self.CI = CarInterface(CP, CP_SP)
    CS = self.CI.CS
    CS.es_dashstatus_msg = CS.es_lkas_state_msg = CS.es_infotainment_msg = CS.es_distance_msg = defaultdict(int)

  def _hold_wheel(self, seconds, driver_torque):
    """Driver holds the wheel still at WHEEL_ANGLE while the plan asks for PLAN_ANGLE. Returns (commanded angle, LKAS_Request)."""
    CS = self.CI.CS
    CS.out = structs.CarState(vEgo=SPEED, vEgoRaw=SPEED, steeringAngleDeg=WHEEL_ANGLE, steeringTorque=driver_torque,
                              steeringPressed=abs(driver_torque) > 80)
    CC = structs.CarControl(latActive=True, enabled=True)
    CC.actuators.steeringAngleDeg = PLAN_ANGLE
    CC = CC.as_reader()
    request = None
    for _ in range(int(seconds * 100)):
      actuators, can_sends = self.CI.CC.update(CC, structs.CarControlSP(), CS, 0)
      for addr, dat, _ in can_sends:
        if addr == ES_LKAS_ANGLE:
          request = bool(dat[1] & 0x10)
    return actuators.steeringAngleDeg, request

  def test_light_hands_get_the_full_lead(self):
    angle, request = self._hold_wheel(3., driver_torque=0)
    self.assertTrue(request)
    self.assertAlmostEqual(angle - WHEEL_ANGLE, LKAS_MAX_LEAD, delta=0.5)

  def test_firm_push_keeps_the_command_near_the_wheel(self):
    self._hold_wheel(3., driver_torque=0)
    angle, request = self._hold_wheel(1., driver_torque=FIRM_TORQUE + 50)
    self.assertTrue(request)
    self.assertLess(FIRM_LEAD, LKAS_MAX_LEAD / 2)
    self.assertAlmostEqual(angle - WHEEL_ANGLE, FIRM_LEAD, delta=0.5)

  def test_push_in_either_direction_counts(self):
    self._hold_wheel(3., driver_torque=0)
    angle, _ = self._hold_wheel(1., driver_torque=-(FIRM_TORQUE + 50))
    self.assertAlmostEqual(angle - WHEEL_ANGLE, FIRM_LEAD, delta=0.5)

  def test_hand_steering_effort_keeps_the_command_near_the_wheel(self):
    self._hold_wheel(3., driver_torque=0)
    angle, request = self._hold_wheel(1., driver_torque=HAND_STEERING_TORQUE)
    self.assertTrue(request)
    self.assertLess(angle - WHEEL_ANGLE, 3.)

  def test_resting_hands_get_the_full_lead(self):
    angle, _ = self._hold_wheel(3., driver_torque=RESTING_HANDS_TORQUE)
    self.assertAlmostEqual(angle - WHEEL_ANGLE, LKAS_MAX_LEAD, delta=0.5)

  def test_command_pulls_away_slowly_after_the_driver_lets_go(self):
    self._hold_wheel(3., driver_torque=0)
    self._hold_wheel(1., driver_torque=FIRM_TORQUE + 50)
    angle, _ = self._hold_wheel(0.5, driver_torque=0)
    self.assertLess(angle - WHEEL_ANGLE, LKAS_MAX_LEAD / 2)

  def test_full_lead_returns_after_the_driver_lets_go(self):
    self._hold_wheel(3., driver_torque=0)
    self._hold_wheel(1., driver_torque=FIRM_TORQUE + 50)
    angle, request = self._hold_wheel(3., driver_torque=0)
    self.assertTrue(request)
    self.assertAlmostEqual(angle - WHEEL_ANGLE, LKAS_MAX_LEAD, delta=0.5)


if __name__ == "__main__":
  unittest.main()
