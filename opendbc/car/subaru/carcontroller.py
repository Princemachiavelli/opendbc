import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, make_tester_present_msg, rate_limit
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.lateral import apply_driver_steer_torque_limits, apply_steer_angle_limits_vm, common_fault_avoidance, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.subaru import subarucan
from opendbc.car.subaru.values import CAR, DBC, GLOBAL_ES_ADDR, CanBus, CarControllerParams, SubaruFlags
from opendbc.car.vehicle_model import VehicleModel

# FIXME: These limits aren't exact. The real limit is more than likely over a larger time period and
# involves the total steering angle change rather than rate, but these limits work well for now
MAX_STEER_RATE = 25  # deg/s
MAX_STEER_RATE_FRAMES = 7  # tx control frames needed before torque can be cut
# Ascent 2023 EPS hard-clamps LKAS steering travel at +/-200.00 deg; upstream ANGLE_LIMITS.STEER_ANGLE_MAX (190 deg)
# keeps active steering strictly below the EPS clamp with a 5 deg driver-override release margin.
MAX_ACTIVE_ANGLE_DEG = float(CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX)


def get_safety_CP():
  # match safety: Ascent 2023 geometry (wheelbase 2.89 m, empirical steer_ratio 16.5)
  from opendbc.car.subaru.interface import CarInterface
  return CarInterface.get_non_essential_params(CAR.SUBARU_ASCENT_2023)


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_torque_last = 0
    self.apply_angle_last = 0
    self.lat_ready = False
    self.lat_active_last = False

    self.cruise_button_prev = 0
    self.steer_rate_counter = 0

    self.p = CarControllerParams(CP)
    self.packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    self.VM = VehicleModel(get_safety_CP())
    self.angle_filter = FirstOrderFilter(0.0, 0.3, DT_CTRL * self.p.STEER_STEP)

  def update_angle_steering(self, CC, CS):
    if (self.frame % self.p.STEER_STEP) != 0:
      return []

    actuators = CC.actuators
    actual_deg = float(CS.out.steeringAngleDeg) if np.isfinite(CS.out.steeringAngleDeg) else 0.0
    cmd_deg = float(actuators.steeringAngleDeg)
    inputs_finite = bool(np.isfinite(cmd_deg) and np.isfinite(CS.out.steeringAngleDeg))
    v_ego = float(CS.out.vEgo) if np.isfinite(CS.out.vEgo) else 0.0
    v_ego_raw = float(CS.out.vEgoRaw) if np.isfinite(CS.out.vEgoRaw) else 0.0
    if not np.isfinite(self.apply_angle_last):
      self.apply_angle_last = actual_deg

    # the EPS faults if the driver turns past the max angle while we steer, 5 deg margin to not toggle at the limit
    lat_active = CC.latActive and inputs_finite and self.lat_ready and abs(actual_deg) < self.p.ANGLE_LIMITS.STEER_ANGLE_MAX + 5
    self.lat_active_last = lat_active

    # smooth the desired angle at low speed to prevent steering wheel oscillation
    self.angle_filter.x = self.apply_angle_last
    if self.CP.carFingerprint == CAR.SUBARU_ASCENT_2023:
      # Keep moderate low-speed smoothing while cutting stock 0.30s lag ~2-3x during tight turns.
      base_rc = float(np.interp(v_ego, [5.0, 10.0, 20.0], [0.16, 0.08, 0.0]))
      turn_demand = max(
        abs(cmd_deg),
        abs(cmd_deg - actual_deg) * 2.5,
      ) if inputs_finite else 0.0
      turn_scale = float(np.interp(turn_demand, [15.0, 40.0], [1.0, 0.65]))
      self.angle_filter.update_alpha(base_rc * turn_scale)
    else:
      self.angle_filter.update_alpha(np.interp(v_ego, [5, 10, 20], [0.3, 0.1, 0.0]))
    self.angle_filter.update(cmd_deg if inputs_finite else actual_deg)

    apply_angle = apply_steer_angle_limits_vm(self.angle_filter.x, self.apply_angle_last, v_ego_raw,
                                              actual_deg, lat_active, self.p, self.VM)

    # the max angle gets smaller with speed, keep that change within the jerk limit too
    if lat_active:
      max_angle_delta = get_max_angle_delta_vm(max(v_ego_raw, 1), self.VM, self.p)
      apply_angle = rate_limit(apply_angle, self.apply_angle_last, -max_angle_delta, max_angle_delta)

    if not np.isfinite(apply_angle):
      apply_angle = actual_deg

    can_sends = [subarucan.create_steering_control_angle(self.packer, apply_angle, lat_active)]
    self.apply_angle_last = apply_angle

    # only start steering when the wheel is within the limits
    max_angle = get_max_angle_vm(max(v_ego_raw - 1, 1), self.VM, self.p)  # same speed tolerance as panda
    within_max = lat_active or abs(actual_deg) < self.p.ANGLE_LIMITS.STEER_ANGLE_MAX
    self.lat_ready = CC.latActive and inputs_finite and within_max and abs(apply_angle) < max_angle
    return can_sends

  def update(self, CC, CS, now_nanos):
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
      if self.CP.flags & SubaruFlags.ASCENT_LKAS_ALERT:
        # Ascent 2023 empirical tune (routes 00000010, 0000002c, 0000002e):
        # - CVT engine braking (808) on cmdAccel < 0
        # - Piecewise throttle curve clearing the ~2150 rolling-resistance threshold
        # - Exact stock EyeSight 1200 RPM engaged floor
        apply_throttle = int(round(np.interp(actuators.accel, [-1.0, 0.0, 0.15, 0.5, 1.0, 2.0],
                                             [CarControllerParams.THROTTLE_ENGINE_BRAKE,
                                              CarControllerParams.THROTTLE_INACTIVE,
                                              2150, 2550, 2950,
                                              CarControllerParams.THROTTLE_MAX])))
        apply_rpm = int(round(np.interp(actuators.accel, [0.0, 2.0], [1200, CarControllerParams.RPM_MAX])))
      else:
        apply_throttle = int(round(np.interp(actuators.accel, CarControllerParams.THROTTLE_LOOKUP_BP, CarControllerParams.THROTTLE_LOOKUP_V)))
        apply_rpm = int(round(np.interp(actuators.accel, CarControllerParams.RPM_LOOKUP_BP, CarControllerParams.RPM_LOOKUP_V)))
      apply_brake = int(round(np.interp(actuators.accel, CarControllerParams.BRAKE_LOOKUP_BP, CarControllerParams.BRAKE_LOOKUP_V)))

      # limit min and max values
      throttle_max = int(np.interp(CS.out.vEgo, [20.0, 35.0], [CarControllerParams.THROTTLE_MAX, 2800]))
      cruise_throttle = np.clip(apply_throttle, CarControllerParams.THROTTLE_MIN, throttle_max)
      cruise_rpm = np.clip(apply_rpm, CarControllerParams.RPM_MIN, CarControllerParams.RPM_MAX)
      cruise_brake = np.clip(apply_brake, CarControllerParams.BRAKE_MIN, CarControllerParams.BRAKE_MAX)
    else:
      cruise_throttle = CarControllerParams.THROTTLE_INACTIVE
      cruise_rpm = CarControllerParams.RPM_MIN
      cruise_brake = CarControllerParams.BRAKE_MIN

    # *** alerts and pcm cancel ***
    if self.CP.flags & SubaruFlags.ASCENT_LKAS_ALERT and CS.es_lkas_alert_msg is not None:
      can_sends.append(subarucan.create_es_lkas_alert(
        self.packer, CS.es_lkas_alert_msg, self.lat_active_last and CC.latActive, hud_control.visualAlert))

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

      # ES_Distance can't cancel on angle LKAS, but EyeSight cancels by itself when the driver unbuckles or brakes
      if (self.CP.flags & SubaruFlags.LKAS_ANGLE) and not self.CP.openpilotLongitudinalControl:
        for msg in CS.dashlights_msgs:
          can_sends.append(subarucan.create_dashlights(self.packer, msg, pcm_cancel_cmd and not (CS.out.brakePressed or CS.out.stockAeb)))

      if self.CP.openpilotLongitudinalControl:
        if self.frame % 5 == 0:
          long_bus = CanBus.alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else CanBus.main
          can_sends.append(subarucan.create_es_status(self.packer, self.frame // 5, CS.es_status_msg,
                                                      self.CP.openpilotLongitudinalControl, CC.longActive, cruise_rpm,
                                                      brake_lights=cruise_brake > 0, bus=long_bus))

          can_sends.append(subarucan.create_es_brake(self.packer, self.frame // 5, CS.es_brake_msg,
                                                     self.CP.openpilotLongitudinalControl, CC.longActive, cruise_brake, bus=long_bus))

          can_sends.append(subarucan.create_es_distance(self.packer, self.frame // 5, CS.es_distance_msg, long_bus, pcm_cancel_cmd,
                                                        self.CP.openpilotLongitudinalControl, cruise_brake > 0, cruise_throttle))
          if self.CP.flags & SubaruFlags.ASCENT_LKAS_ALERT:
            can_sends.append(subarucan.create_es_distance_22c(self.frame // 5, CC.longActive, cruise_brake > 0,
                                                              cruise_throttle, pcm_cancel_cmd, bus=long_bus))
      else:
        if pcm_cancel_cmd:
          if not (self.CP.flags & (SubaruFlags.HYBRID | SubaruFlags.LKAS_ANGLE)):
            bus = CanBus.alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else CanBus.main
            can_sends.append(subarucan.create_es_distance(self.packer, CS.es_distance_msg["COUNTER"] + 1, CS.es_distance_msg, bus, pcm_cancel_cmd))

      if self.CP.flags & SubaruFlags.DISABLE_EYESIGHT:
        # Tester present (keeps eyesight disabled)
        if self.frame % 100 == 0:
          can_sends.append(make_tester_present_msg(GLOBAL_ES_ADDR, CanBus.camera, suppress_response=True))

        # Poll EyeSight steering-wheel cruise buttons via UDS DID 0x1530 (20 Hz, staggered from TesterPresent)
        if self.frame % 5 == 2:
          can_sends.append((GLOBAL_ES_ADDR, b"\x03\x22\x15\x30\x00\x00\x00\x00", CanBus.camera))

        # Auto High Beam (0x22A, 20 Hz): active when engaged > 22 mph and no lead vehicle ahead
        if self.frame % 5 == 0:
          high_beam_req = bool(CC.enabled and (CS.out.vEgo > 10.0) and (not hud_control.leadVisible))
          can_sends.append(subarucan.create_es_highbeamassist(self.packer, self.frame // 5, hba_available=True, high_beam_req=high_beam_req))

        if self.frame % 10 == 0:
          can_sends.append(subarucan.create_es_static_1(self.packer, self.frame // 10))
          if self.CP.flags & SubaruFlags.ASCENT_LKAS_ALERT:
            if CS.es_lkas_alert_msg is None:
              can_sends.append(subarucan.create_es_lkas_alert_neutral(self.packer, self.frame // 10))
            can_sends.extend(subarucan.create_es_ascent_keepalives())

        if self.frame % 2 == 0:
          can_sends.append(subarucan.create_es_static_2(self.packer, self.frame // 2, cruise_brake))
          if self.CP.flags & SubaruFlags.LKAS_ANGLE:
            can_sends.append(subarucan.create_es_lkas_keepalive(self.frame // 2))

    new_actuators = actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.p.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last
    if self.CP.flags & SubaruFlags.LKAS_ANGLE:
      new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
