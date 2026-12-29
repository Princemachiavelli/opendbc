#!/usr/bin/env python3
import enum
import unittest
import numpy as np

from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.subaru.carcontroller import get_safety_CP
from opendbc.car.subaru.values import CarControllerParams, SubaruSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety import ALTERNATIVE_EXPERIENCE
import opendbc.safety.tests.common as common
from functools import partial


class SubaruMsg(enum.IntEnum):
  Brake_Status      = 0x13c
  CruiseControl     = 0x240
  Throttle          = 0x40
  Steering_Torque   = 0x119
  Wheel_Speeds      = 0x13a
  ES_LKAS           = 0x122
  ES_LKAS_ANGLE     = 0x124
  ES_Distance       = 0x221
  ES_DashStatus     = 0x321
  ES_LKAS_State     = 0x322
  ES_Infotainment   = 0x323
  Dashlights        = 0x390
  ES_LKAS_Alert     = 0x3c4


SUBARU_MAIN_BUS = 0
SUBARU_ALT_BUS  = 1
SUBARU_CAM_BUS  = 2


def lkas_tx_msgs(alt_bus):
  return [[SubaruMsg.ES_LKAS,           SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Distance,       alt_bus],
          [SubaruMsg.ES_DashStatus,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_LKAS_State,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Infotainment,   SUBARU_MAIN_BUS]]


def fwd_blacklisted_addr():
  return {SUBARU_CAM_BUS: [SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment]}


class TestSubaruSafetyBase(common.CarSafetyTest):
  DBC = "subaru_global_2017_generated"
  SAFETY_MODEL = CarParams.SafetyModel.subaru

  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment)}
  FWD_BLACKLISTED_ADDRS = fwd_blacklisted_addr()

  MAX_RT_DELTA = 940

  DRIVER_TORQUE_ALLOWANCE = 60
  DRIVER_TORQUE_FACTOR = 50

  ALT_MAIN_BUS = SUBARU_MAIN_BUS

  INACTIVE_GAS = 1818

  def _torque_driver_msg(self, torque):
    values = {"Steer_Torque_Sensor": torque}
    return self.packer.make_can_msg_safety("Steering_Torque", 0, values)

  def _speed_msg(self, speed):
    values = {s: speed * 3.6 for s in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("Wheel_Speeds", self.ALT_MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"Brake": brake}
    return self.packer.make_can_msg_safety("Brake_Status", self.ALT_MAIN_BUS, values)

  def _user_gas_msg(self, gas):
    values = {"Throttle_Pedal": gas}
    return self.packer.make_can_msg_safety("Throttle", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("CruiseControl", self.ALT_MAIN_BUS, values)


class TestSubaruStockLongitudinalSafetyBase(TestSubaruSafetyBase):
  def _cancel_msg(self, cancel, cruise_throttle=0):
    values = {"Cruise_Cancel": cancel, "Cruise_Throttle": cruise_throttle}
    return self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, values)

  def test_cancel_message(self):
    # test that we can only send the cancel message (ES_Distance) with inactive throttle (1818) and Cruise_Cancel=1
    for cancel in [True, False]:
      self._generic_limit_safety_check(partial(self._cancel_msg, cancel), self.INACTIVE_GAS, self.INACTIVE_GAS, 0, 2**12, 1, self.INACTIVE_GAS, cancel)


class TestSubaruTorqueSafetyBase(TestSubaruSafetyBase, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):
  MAX_RATE_UP = 50
  MAX_RATE_DOWN = 70
  MAX_TORQUE_LOOKUP = [0], [2047]

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 7
  MAX_INVALID_STEERING_FRAMES = 1
  STEER_STEP = 2

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_Output": torque, "LKAS_Request": steer_req}
    return self.packer.make_can_msg_safety("ES_LKAS", SUBARU_MAIN_BUS, values)


class TestSubaruGen1TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruTorqueSafetyBase):
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS)


class TestSubaruGen2TorqueSafetyBase(TestSubaruTorqueSafetyBase):
  ALT_MAIN_BUS = SUBARU_ALT_BUS

  MAX_RATE_UP = 40
  MAX_RATE_DOWN = 40
  MAX_TORQUE_LOOKUP = [0], [1000]


class TestSubaruGen2TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2

  TX_MSGS = lkas_tx_msgs(SUBARU_ALT_BUS)


class TestSubaruAngleSafetyBase(TestSubaruSafetyBase, common.AngleSteeringSafetyTest):
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment),
                             SUBARU_CAM_BUS: (SubaruMsg.Dashlights,)}
  FWD_BLACKLISTED_ADDRS = {SUBARU_CAM_BUS: list(RELAY_MALFUNCTION_ADDRS[SUBARU_MAIN_BUS]), SUBARU_MAIN_BUS: [SubaruMsg.Dashlights]}
  TX_MSGS = [[addr, SUBARU_MAIN_BUS] for addr in RELAY_MALFUNCTION_ADDRS[SUBARU_MAIN_BUS]] + [[SubaruMsg.Dashlights, SUBARU_CAM_BUS]]

  ES_STATUS_BUS = SUBARU_CAM_BUS

  STEER_ANGLE_MAX = 190
  DEG_TO_CAN = 100

  LATERAL_FREQUENCY = 50  # Hz

  cnt_angle_cmd = 0

  def setUp(self):
    super().setUp()
    cp = get_safety_CP()
    self.VM = VehicleModel(cp)
    self.limits = CarControllerParams(cp)

  def _get_steer_cmd_angle_max(self, speed):
    return get_max_angle_vm(max(speed, 1), self.VM, self.limits)

  def _angle_cmd_msg(self, angle, enabled, increment_timer=True):
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    values = {"LKAS_Output": angle, "LKAS_Request": enabled}
    return self.packer.make_can_msg_safety("ES_LKAS_ANGLE", SUBARU_MAIN_BUS, values)

  def _angle_meas_msg(self, angle):
    values = {"Steering_Angle": angle}
    return self.packer.make_can_msg_safety("Steering_2", SUBARU_MAIN_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("ES_Status", self.ES_STATUS_BUS, values)

  def test_angle_cmd_when_enabled(self):
    # lateral accel and jerk limits, safety allows one CAN unit of tolerance. the angle limit doesn't fit in the message below 4 m/s
    for speed in np.linspace(4, 40, 100):
      self._reset_speed_measurement(speed + 1)
      speed = max(self.safety.get_vehicle_speed_min() - 1, 1)  # safety fudges the speed
      max_angle = int(get_max_angle_vm(speed, self.VM, self.limits) * self.DEG_TO_CAN + 1)
      max_delta = int(get_max_angle_delta_vm(speed, self.VM, self.limits) * self.DEG_TO_CAN + 1)

      for last, limit in ((max_angle, max_angle), (0, max_delta)):
        for sign in (-1, 1):
          for over in (0, 1):
            self.safety.set_controls_allowed(True)
            self.safety.set_desired_angle_last(sign * last)
            self.assertEqual(not over, self._tx(self._angle_cmd_msg(sign * (limit + over) / self.DEG_TO_CAN, True)))

  def test_angle_cmd_past_max_angle(self):
    # the wheel turns further than the max angle, safety allows one CAN unit of tolerance
    for sign in (-1, 1):
      self._reset_angle_measurement(sign * 400)
      for over in (0, 1):
        angle = self.STEER_ANGLE_MAX + (1 + over) / self.DEG_TO_CAN
        self.assertEqual(not over, self._tx(self._angle_cmd_msg(sign * angle, False)))

  def test_dashlights(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self.packer.make_can_msg_safety("Dashlights", SUBARU_CAM_BUS, {})))


class TestSubaruGen1AngleSafety(TestSubaruAngleSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.LKAS_ANGLE


class TestSubaruGen2AngleSafety(TestSubaruAngleSafetyBase):
  ALT_MAIN_BUS = SUBARU_ALT_BUS
  ES_STATUS_BUS = SUBARU_ALT_BUS
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LKAS_ANGLE


class TestSubaruGen2AngleAlertStockLongitudinalSafety(TestSubaruGen2AngleSafety):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LKAS_ANGLE | SubaruSafetyFlags.ASCENT_LKAS_ALERT
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment, SubaruMsg.ES_LKAS_Alert),
                             SUBARU_CAM_BUS: (SubaruMsg.Dashlights,)}
  FWD_BLACKLISTED_ADDRS = {SUBARU_CAM_BUS: list(RELAY_MALFUNCTION_ADDRS[SUBARU_MAIN_BUS]), SUBARU_MAIN_BUS: [SubaruMsg.Dashlights]}
  TX_MSGS = [[addr, SUBARU_MAIN_BUS] for addr in RELAY_MALFUNCTION_ADDRS[SUBARU_MAIN_BUS]] + [[SubaruMsg.Dashlights, SUBARU_CAM_BUS]]

  def test_ascent_lkas_alert_tx(self):
    valid = self.packer.make_can_msg_safety("ES_LKAS_Alert", SUBARU_MAIN_BUS, {"COUNTER": 3, "LKAS_Alert_Msg": 0})
    self.assertTrue(self._tx(valid))

    bad_csum = self.packer.make_can_msg_safety("ES_LKAS_Alert", SUBARU_MAIN_BUS, {"COUNTER": 3, "LKAS_Alert_Msg": 0})
    bad_csum.data[0] ^= 0xFF
    self.assertFalse(self._tx(bad_csum))

  def test_ascent_lkas_alert_requires_lkas_angle(self):
    self.safety.set_safety_hooks(self.SAFETY_MODEL, SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.ASCENT_LKAS_ALERT)
    msg = self.packer.make_can_msg_safety("ES_LKAS_Alert", SUBARU_MAIN_BUS, {"COUNTER": 1})
    self.assertFalse(self._tx(msg))


class TestSubaruGen2AngleAlertSngSafety(TestSubaruGen2AngleAlertStockLongitudinalSafety):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LKAS_ANGLE | SubaruSafetyFlags.ASCENT_LKAS_ALERT | SubaruSafetyFlags.SNG
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment, SubaruMsg.ES_LKAS_Alert),
                             SUBARU_CAM_BUS: (SubaruMsg.Dashlights, SubaruMsg.Throttle)}
  TX_MSGS = ([[addr, SUBARU_MAIN_BUS] for addr in RELAY_MALFUNCTION_ADDRS[SUBARU_MAIN_BUS]] +
             [[SubaruMsg.Dashlights, SUBARU_CAM_BUS], [SubaruMsg.Throttle, SUBARU_CAM_BUS]])

  def _es_dashstatus_msg(self, cruise_on, cruise_fault=0):
    return self.packer.make_can_msg_safety("ES_DashStatus", SUBARU_CAM_BUS, {
      "Cruise_On": cruise_on, "Cruise_Fault": cruise_fault,
    })

  def _es_distance_msg(self, close_dist_raw):
    return self.packer.make_can_msg_safety("ES_Distance", SUBARU_ALT_BUS, {"Close_Distance": close_dist_raw * 0.019607})

  def _sng_throttle_msg(self, pedal, counter=1, signal1=0, rpm=700, cruise=40, combo=40, off_accel=0, signal3=7):
    return self.packer.make_can_msg_safety("Throttle", SUBARU_CAM_BUS, {
      "COUNTER": counter, "Signal1": signal1, "Engine_RPM": rpm, "Throttle_Pedal": pedal,
      "Throttle_Cruise": cruise, "Throttle_Combo": combo, "Off_Accel": off_accel, "Signal3": signal3,
    })

  def _bus0_throttle_msg(self, pedal=0, counter=0, signal1=0, rpm=700, cruise=0, combo=0, off_accel=12, signal3=7):
    return self.packer.make_can_msg_safety("Throttle", SUBARU_MAIN_BUS, {
      "COUNTER": counter, "Signal1": signal1, "Engine_RPM": rpm, "Throttle_Pedal": pedal,
      "Throttle_Cruise": cruise, "Throttle_Combo": combo, "Off_Accel": off_accel, "Signal3": signal3,
    })

  def test_sng_throttle_tx_and_fwd_lease(self):
    # Normally bus 0 -> 2 Throttle forwards transparently
    self.assertEqual(SUBARU_CAM_BUS, self.safety.safety_fwd_hook(SUBARU_MAIN_BUS, SubaruMsg.Throttle))
    self.assertEqual(SUBARU_CAM_BUS, self.safety.safety_fwd_hook(SUBARU_MAIN_BUS, SubaruMsg.Steering_Torque))
    self.assertEqual(SUBARU_MAIN_BUS, self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.Throttle))

    # Denied before controls_allowed / bus-0 throttle / lead departure
    self.assertFalse(self._tx(self._sng_throttle_msg(15)))

    self.safety.set_controls_allowed(True)
    self._rx(self._pcm_status_msg(1))
    self._rx(self._speed_msg(0))
    self._rx(self._user_brake_msg(0))
    self.assertFalse(self._tx(self._sng_throttle_msg(15)))  # no bus-0 throttle yet
    self._rx(self._bus0_throttle_msg(pedal=0, counter=0, rpm=700))

    # Not yet departing (too small / flat / out of range)
    self._rx(self._es_distance_msg(20))
    self._rx(self._es_distance_msg(150))
    self.assertFalse(self._tx(self._sng_throttle_msg(15)))

    self._rx(self._es_distance_msg(100))
    self._rx(self._es_distance_msg(100))
    self.assertFalse(self._tx(self._sng_throttle_msg(15)))
    self._rx(self._es_distance_msg(250))
    self.assertFalse(self._tx(self._sng_throttle_msg(15)))
    self._rx(self._es_distance_msg(100))
    self._rx(self._es_distance_msg(120))
    self.assertFalse(self._tx(self._sng_throttle_msg(15)))
    self._rx(self._es_distance_msg(100))
    self._rx(self._es_distance_msg(160))

    # Pedal out of [5, 15], bad checksum, or invalid fields -> denied
    self.assertFalse(self._tx(self._sng_throttle_msg(4)))
    self.assertFalse(self._tx(self._sng_throttle_msg(16)))
    bad_csum = self._sng_throttle_msg(15)
    bad_csum.data[0] ^= 0xFF
    self.assertFalse(self._tx(bad_csum))
    self.assertFalse(self._tx(self._sng_throttle_msg(15, signal1=1)))
    self.assertFalse(self._tx(self._sng_throttle_msg(15, rpm=850)))
    self.assertFalse(self._tx(self._sng_throttle_msg(15, rpm=550)))
    self.assertFalse(self._tx(self._sng_throttle_msg(15, cruise=41)))
    self.assertFalse(self._tx(self._sng_throttle_msg(15, combo=41)))
    self.assertFalse(self._tx(self._sng_throttle_msg(15, off_accel=12)))
    self.assertFalse(self._tx(self._sng_throttle_msg(15, signal3=6)))
    bad_neutral = self._sng_throttle_msg(15)
    bad_neutral.data[3] ^= 0x80
    bad_neutral.data[0] = (bad_neutral.data[0] + 0x80) & 0xFF
    self.assertFalse(self._tx(bad_neutral))

    # Valid SNG pulse (including small idle RPM drift) allowed and activates <25ms bus 0->2 forwarding block
    self.safety.set_timer(100_000)
    self.assertTrue(self._tx(self._sng_throttle_msg(15, rpm=715)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(SUBARU_MAIN_BUS, SubaruMsg.Throttle))

    # Pressing brake or gas immediately restores transparent forwarding and blocks TX
    self._rx(self._user_brake_msg(1))
    self.safety.set_controls_allowed(True)
    self.assertEqual(SUBARU_CAM_BUS, self.safety.safety_fwd_hook(SUBARU_MAIN_BUS, SubaruMsg.Throttle))
    self.assertFalse(self._tx(self._sng_throttle_msg(15)))
    self._rx(self._user_brake_msg(0))

    self._rx(self._bus0_throttle_msg(pedal=20, counter=2, rpm=700))
    self.safety.set_controls_allowed(True)
    self.assertEqual(SUBARU_CAM_BUS, self.safety.safety_fwd_hook(SUBARU_MAIN_BUS, SubaruMsg.Throttle))
    self.assertFalse(self._tx(self._sng_throttle_msg(15)))
    self._rx(self._bus0_throttle_msg(pedal=0, counter=3, rpm=700))

    # Lease expiry after 25ms restores transparent forwarding
    self.safety.set_timer(130_000)
    self.assertEqual(SUBARU_CAM_BUS, self.safety.safety_fwd_hook(SUBARU_MAIN_BUS, SubaruMsg.Throttle))

    # Vehicle moving blocks TX immediately and resets lead-departing latch
    self._rx(self._speed_msg(5))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._sng_throttle_msg(15)))
    self._rx(self._es_distance_msg(170))
    self.assertFalse(self._tx(self._sng_throttle_msg(15)))
    self._rx(self._speed_msg(0))
    self.safety.set_controls_allowed(False)
    self._rx(self._es_distance_msg(170))
    self.assertFalse(self._tx(self._sng_throttle_msg(15)))

  def test_sng_requires_ascent_alert(self):
    self.safety.set_safety_hooks(self.SAFETY_MODEL, SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LKAS_ANGLE | SubaruSafetyFlags.SNG)
    self.assertFalse(self._tx(self._sng_throttle_msg(15)))

  def test_mads_always_on_lateral(self):
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)
    self.assertFalse(self.safety.get_controls_allowed())

    # Cruise_On rising edge enters controls; Cruise_Fault or Cruise_On=0 exits immediately
    self._rx(self._es_dashstatus_msg(0))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._es_dashstatus_msg(1, cruise_fault=1))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._es_dashstatus_msg(1))
    self.assertTrue(self.safety.get_controls_allowed())

    # Brake (standstill + moving) and gas presses do not exit controls in MADS
    self._rx(self._speed_msg(10))
    self._rx(self._user_brake_msg(1))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._user_brake_msg(0))
    self._rx(self._speed_msg(0))
    self._rx(self._user_brake_msg(1))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._user_brake_msg(0))
    self._rx(self._bus0_throttle_msg(pedal=25, counter=1, rpm=900))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._bus0_throttle_msg(pedal=0, counter=2, rpm=700))

    # Stock ACC Cruise_Activated=0 keeps MADS controls_allowed, but blocks SNG throttle TX
    self._rx(self._pcm_status_msg(0))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._es_distance_msg(100))
    self._rx(self._es_distance_msg(160))
    self.assertFalse(self._tx(self._sng_throttle_msg(15, rpm=700)))

    # Once stock ACC Cruise_Activated=1, SNG throttle TX is allowed on lead departure
    self._rx(self._pcm_status_msg(1))
    self._rx(self._es_distance_msg(100))
    self._rx(self._es_distance_msg(160))
    self.safety.set_timer(200_000)
    self.assertTrue(self._tx(self._sng_throttle_msg(15, rpm=700)))
    self._rx(self._pcm_status_msg(0))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(self._sng_throttle_msg(15, rpm=700)))

    # Heartbeat timeout drops controls_allowed (e.g. parked), re-arms when openpilot heartbeat engages
    self.safety.safety_heartbeat(False)
    for _ in range(3):
      self.safety.safety_heartbeat_check()
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._es_dashstatus_msg(1))
    self.assertFalse(self.safety.get_controls_allowed())
    self.safety.safety_heartbeat(True)
    self._rx(self._es_dashstatus_msg(1))
    self.assertTrue(self.safety.get_controls_allowed())

    # Cruise_On=0 exits controls even when heartbeat_engaged is True
    self._rx(self._es_dashstatus_msg(0))
    self.assertFalse(self.safety.get_controls_allowed())
    self.safety.safety_heartbeat(False)


if __name__ == "__main__":
  unittest.main()
