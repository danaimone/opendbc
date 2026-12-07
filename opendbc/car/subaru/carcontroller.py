import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, make_tester_present_msg
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.lateral import apply_driver_steer_torque_limits, apply_steer_angle_limits_vm, common_fault_avoidance, get_max_angle_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.subaru import subarucan
from opendbc.car.subaru.values import CAR, DBC, GLOBAL_ES_ADDR, CanBus, CarControllerParams, SubaruFlags
from opendbc.car.vehicle_model import VehicleModel

from opendbc.sunnypilot.car.subaru.stop_and_go import SnGCarController

# FIXME: These limits aren't exact. The real limit is more than likely over a larger time period and
# involves the total steering angle change rather than rate, but these limits work well for now
MAX_STEER_RATE = 25  # deg/s
MAX_STEER_RATE_FRAMES = 7  # tx control frames needed before torque can be cut

LKAS_MAX_LEAD = 15.  # deg; the command never runs further than this from a wheel the driver holds still
LKAS_DRIVER_TORQUE_LEAD = ([40., 100.], [LKAS_MAX_LEAD, 2.])  # driver torque -> deg; the harder the driver pushes, the closer the command stays to the wheel
LKAS_LEAD_RECOVERY_RATE = 6.  # deg/s; how fast the command may pull away from the wheel again after the driver lets go
LKAS_LEAD_PER_RATE = 0.15  # s; extra lead while the wheel moves on its own, so tracking isn't capped; none while the driver holds it
LKAS_MAX_CMD_ANGLE = 180.  # deg; the Outback EPS never drives the wheel past ~187 on its own, commanding beyond it stalls and faults
LKAS_BEYOND_LIMIT = 5.  # deg; the wheel can pass the max command angle by this much before steering lets go


def get_safety_CP():
  # match safety: Crosstrek 2024+ steer ratio (13.0), the lowest of the angle LKAS cars
  # Forester 2022 has the same wheelbase and mass as the Crosstrek
  from opendbc.car.subaru.interface import CarInterface
  CP = CarInterface.get_non_essential_params(CAR.SUBARU_FORESTER_2022)
  CP.steerRatio = 13.0
  return CP


class CarController(CarControllerBase, SnGCarController):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    SnGCarController.__init__(self, CP, CP_SP)
    self.apply_torque_last = 0
    self.apply_angle_last = 0
    self.lat_active_last = False

    self.cruise_button_prev = 0
    self.steer_rate_counter = 0

    self.p = CarControllerParams(CP)
    self.packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])

    if CP.flags & SubaruFlags.LKAS_ANGLE:
      self.VM = VehicleModel(get_safety_CP())
      self.angle_filter = FirstOrderFilter(0.0, 0.3, DT_CTRL)
      self.driver_torque_lpf = FirstOrderFilter(0.0, 0.1, DT_CTRL)
      self.driver_lead = LKAS_MAX_LEAD

  def update_angle_steering(self, CC, CS):
    # filter at the control loop rate, including frames without a steering message
    self.driver_torque_lpf.update(abs(CS.out.steeringTorque))
    self.driver_lead = min(float(np.interp(self.driver_torque_lpf.x, *LKAS_DRIVER_TORQUE_LEAD)), self.driver_lead + LKAS_LEAD_RECOVERY_RATE * DT_CTRL)
    if CC.latActive and self.lat_active_last:
      self.angle_filter.update_alpha(float(np.interp(CS.out.vEgo, [5.0, 10.0, 20.0], [0.3, 0.1, 0.0])))
      self.angle_filter.update(CC.actuators.steeringAngleDeg)
      lead = self.driver_lead
      if not CS.out.steeringPressed:
        lead += LKAS_LEAD_PER_RATE * abs(CS.out.steeringRateDeg) * self.driver_lead / LKAS_MAX_LEAD
      self.angle_filter.x = float(np.clip(self.angle_filter.x, CS.out.steeringAngleDeg - lead, CS.out.steeringAngleDeg + lead))
      self.angle_filter.x = float(np.clip(self.angle_filter.x, -LKAS_MAX_CMD_ANGLE, LKAS_MAX_CMD_ANGLE))
    else:
      self.angle_filter.x = CS.out.steeringAngleDeg

    if (self.frame % self.p.STEER_STEP) != 0:
      return []

    # engaging while the driver steers can start beyond the lateral accel limit, panda blocks those frames
    # and the EPS faults on the missing message. wait for the driver to release the wheel
    max_cmd_angle = min(LKAS_MAX_CMD_ANGLE, get_max_angle_vm(max(CS.out.vEgoRaw, 1.), self.VM, self.p))
    max_wheel_angle = max_cmd_angle + (LKAS_BEYOND_LIMIT if self.lat_active_last else 0.)
    lat_active = CC.latActive and abs(CS.out.steeringAngleDeg) < max_wheel_angle and (self.lat_active_last or not CS.out.steeringPressed)
    self.lat_active_last = lat_active

    apply_angle = apply_steer_angle_limits_vm(self.angle_filter.x, self.apply_angle_last, CS.out.vEgo,
                                              CS.out.steeringAngleDeg, lat_active, self.p, self.VM)

    self.apply_angle_last = apply_angle
    return [subarucan.create_steering_control_angle(self.packer, apply_angle, lat_active)]

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    hud_control = CC.hudControl
    pcm_cancel_cmd = CC.cruiseControl.cancel

    can_sends = []

    # *** steering ***
    if self.CP.flags & SubaruFlags.LKAS_ANGLE:
      can_sends.extend(self.update_angle_steering(CC, CS))

    elif (self.frame % self.p.STEER_STEP) == 0:
      apply_torque = int(round(actuators.torque * self.p.STEER_MAX))

      # limits due to driver torque

      new_torque = int(round(apply_torque))
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.p)

      if not CC.latActive:
        apply_torque = 0

      if self.CP.flags & SubaruFlags.PREGLOBAL:
        can_sends.append(subarucan.create_preglobal_steering_control(self.packer, self.frame // self.p.STEER_STEP, apply_torque, CC.latActive))
      else:
        apply_steer_req = CC.latActive

        if self.CP.flags & SubaruFlags.STEER_RATE_LIMITED:
          # Steering rate fault prevention
          self.steer_rate_counter, apply_steer_req = \
            common_fault_avoidance(abs(CS.out.steeringRateDeg) > MAX_STEER_RATE, apply_steer_req,
                                   self.steer_rate_counter, MAX_STEER_RATE_FRAMES)

        can_sends.append(subarucan.create_steering_control(self.packer, apply_torque, apply_steer_req))

      self.apply_torque_last = apply_torque

    # *** longitudinal ***

    if CC.longActive:
      apply_throttle = int(round(np.interp(actuators.accel, CarControllerParams.THROTTLE_LOOKUP_BP, CarControllerParams.THROTTLE_LOOKUP_V)))
      apply_rpm = int(round(np.interp(actuators.accel, CarControllerParams.RPM_LOOKUP_BP, CarControllerParams.RPM_LOOKUP_V)))
      apply_brake = int(round(np.interp(actuators.accel, CarControllerParams.BRAKE_LOOKUP_BP, CarControllerParams.BRAKE_LOOKUP_V)))

      # limit min and max values
      cruise_throttle = np.clip(apply_throttle, CarControllerParams.THROTTLE_MIN, CarControllerParams.THROTTLE_MAX)
      cruise_rpm = np.clip(apply_rpm, CarControllerParams.RPM_MIN, CarControllerParams.RPM_MAX)
      cruise_brake = np.clip(apply_brake, CarControllerParams.BRAKE_MIN, CarControllerParams.BRAKE_MAX)
    else:
      cruise_throttle = CarControllerParams.THROTTLE_INACTIVE
      cruise_rpm = CarControllerParams.RPM_MIN
      cruise_brake = CarControllerParams.BRAKE_MIN

    # *** alerts and pcm cancel ***
    if self.CP.flags & SubaruFlags.PREGLOBAL:
      if self.frame % 5 == 0:
        # 1 = main, 2 = set shallow, 3 = set deep, 4 = resume shallow, 5 = resume deep
        # disengage ACC when OP is disengaged
        if pcm_cancel_cmd:
          cruise_button = 1
        # turn main on if off and past start-up state
        elif not CS.out.cruiseState.available and CS.ready:
          cruise_button = 1
        else:
          cruise_button = CS.cruise_button

        # unstick previous mocked button press
        if cruise_button == 1 and self.cruise_button_prev == 1:
          cruise_button = 0
        self.cruise_button_prev = cruise_button

        can_sends.append(subarucan.create_preglobal_es_distance(self.packer, cruise_button, CS.es_distance_msg))

    else:
      if self.frame % 10 == 0:
        can_sends.append(subarucan.create_es_dashstatus(self.packer, self.frame // 10, CS.es_dashstatus_msg, CC.enabled,
                                                        self.CP.openpilotLongitudinalControl, CC.longActive, hud_control.leadVisible))

        can_sends.append(subarucan.create_es_lkas_state(self.packer, self.frame // 10, CS.es_lkas_state_msg, CC.enabled, hud_control.visualAlert,
                                                        hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                                        hud_control.leftLaneDepart, hud_control.rightLaneDepart))

        if self.CP.flags & SubaruFlags.SEND_INFOTAINMENT:
          can_sends.append(subarucan.create_es_infotainment(self.packer, self.frame // 10, CS.es_infotainment_msg, hud_control.visualAlert))

      if self.CP.openpilotLongitudinalControl:
        if self.frame % 5 == 0:
          can_sends.append(subarucan.create_es_status(self.packer, self.frame // 5, CS.es_status_msg,
                                                      self.CP.openpilotLongitudinalControl, CC.longActive, cruise_rpm))

          can_sends.append(subarucan.create_es_brake(self.packer, self.frame // 5, CS.es_brake_msg,
                                                     self.CP.openpilotLongitudinalControl, CC.longActive, cruise_brake))

          can_sends.append(subarucan.create_es_distance(self.packer, self.frame // 5, CS.es_distance_msg, 0, pcm_cancel_cmd,
                                                        self.CP.openpilotLongitudinalControl, cruise_brake > 0, cruise_throttle))
      else:
        # the car cancels cruise by itself on a brake press
        car_cancels = bool(self.CP.flags & SubaruFlags.LKAS_ANGLE) and CS.out.brakePressed
        if pcm_cancel_cmd and not car_cancels:
          if not (self.CP.flags & SubaruFlags.HYBRID):
            bus = CanBus.alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else CanBus.main
            can_sends.append(subarucan.create_es_distance(self.packer, CS.es_distance_msg["COUNTER"] + 1, CS.es_distance_msg, bus, pcm_cancel_cmd))

      if self.CP.flags & SubaruFlags.DISABLE_EYESIGHT:
        # Tester present (keeps eyesight disabled)
        if self.frame % 100 == 0:
          can_sends.append(make_tester_present_msg(GLOBAL_ES_ADDR, CanBus.camera, suppress_response=True))

        # Create all of the other eyesight messages to keep the rest of the car happy when eyesight is disabled
        if self.frame % 5 == 0:
          can_sends.append(subarucan.create_es_highbeamassist(self.packer))

        if self.frame % 10 == 0:
          can_sends.append(subarucan.create_es_static_1(self.packer))

        if self.frame % 2 == 0:
          can_sends.append(subarucan.create_es_static_2(self.packer))

    can_sends.extend(SnGCarController.create_stop_and_go(self, self.packer, CC, CS, self.frame))

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last
    new_actuators.torque = self.apply_torque_last / self.p.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last

    self.frame += 1
    return new_actuators, can_sends
