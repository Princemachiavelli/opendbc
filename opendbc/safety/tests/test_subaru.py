#!/usr/bin/env python3
import enum
import unittest
import numpy as np

from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.subaru.carcontroller import get_safety_CP
from opendbc.car.subaru.values import CarControllerParams, SubaruSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py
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
  ES_Brake          = 0x220
  ES_Status         = 0x222
  ES_Distance_2     = 0x22C
  ES_LKAS_Alert     = 0x3c4
  ES_UDS_Request    = 0x787
  ES_UDS_Response   = 0x78f
  ES_HighBeamAssist = 0x22A
  ES_STATIC_1       = 0x325
  ES_STATIC_2       = 0x121
  ES_ASCENT_324     = 0x324
  ES_ASCENT_326     = 0x326
  ES_ASCENT_327     = 0x327
  ES_ASCENT_3C5     = 0x3C5
  ES_ASCENT_3C6     = 0x3C6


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


class TestSubaruGen2AngleAlertLongitudinalSafety(TestSubaruAngleSafetyBase, common.LongitudinalGasBrakeSafetyTest):
  ALT_MAIN_BUS = SUBARU_ALT_BUS
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LKAS_ANGLE | SubaruSafetyFlags.ASCENT_LKAS_ALERT | SubaruSafetyFlags.LONG
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment, SubaruMsg.ES_LKAS, SubaruMsg.ES_HighBeamAssist,
                                               SubaruMsg.ES_STATIC_1, SubaruMsg.ES_STATIC_2,
                                               SubaruMsg.ES_ASCENT_324, SubaruMsg.ES_ASCENT_326, SubaruMsg.ES_ASCENT_327,
                                               SubaruMsg.ES_ASCENT_3C5, SubaruMsg.ES_ASCENT_3C6, SubaruMsg.ES_LKAS_Alert)}
  FWD_BLACKLISTED_ADDRS = {SUBARU_CAM_BUS: list(RELAY_MALFUNCTION_ADDRS[SUBARU_MAIN_BUS])}
  TX_MSGS = ([[addr, SUBARU_MAIN_BUS] for addr in RELAY_MALFUNCTION_ADDRS[SUBARU_MAIN_BUS]] +
             [[SubaruMsg.ES_Distance, SUBARU_ALT_BUS],
              [SubaruMsg.ES_Distance_2, SUBARU_ALT_BUS],
              [SubaruMsg.ES_Brake, SUBARU_ALT_BUS],
              [SubaruMsg.ES_Status, SUBARU_ALT_BUS],
              [SubaruMsg.ES_UDS_Request, SUBARU_CAM_BUS]])

  MIN_GAS = 808
  MAX_GAS = 3400
  INACTIVE_GAS = 1818
  MAX_POSSIBLE_GAS = 2**13

  MIN_BRAKE = 0
  MAX_BRAKE = 600
  MAX_POSSIBLE_BRAKE = 2**16

  MIN_RPM = 0
  MAX_RPM = 3600
  MAX_POSSIBLE_RPM = 2**13

  # Ascent 2023 openpilot longitudinal disables EyeSight and uses UDS DID 0x1530 buttons
  def test_dashlights(self):
    pass

  def test_disable_control_allowed_from_cruise(self):
    pass

  def test_enable_control_allowed_from_cruise(self):
    pass

  def test_cruise_engaged_prev(self):
    pass

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("CruiseControl", self.ALT_MAIN_BUS, values)

  def _uds_button_msg(self, btn, hdr=b"\x04\x62\x15\x30"):
    return libsafety_py.make_CANPacket(SubaruMsg.ES_UDS_Response, SUBARU_CAM_BUS, hdr + bytes([btn, 0, 0, 0]))

  def _send_brake_msg(self, brake):
    return self.packer.make_can_msg_safety("ES_Brake", self.ALT_MAIN_BUS, {"Brake_Pressure": brake})

  def _send_gas_msg(self, gas):
    return self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, {"Cruise_Throttle": gas})

  def _send_gas_22c_msg(self, gas):
    thr = int(gas) & 0x1FFF
    data = bytearray([0x00, 0x71, thr & 0xFF, ((thr >> 8) & 0x1F) | 0x20, 0x80, 0xFF, 0x00, 0x90])
    data[0] = (0x2C + 0x02 + sum(data[1:])) & 0xFF
    return libsafety_py.make_CANPacket(SubaruMsg.ES_Distance_2, self.ALT_MAIN_BUS, bytes(data))

  def test_es_distance_22c_safety(self):
    self._generic_limit_safety_check(self._send_gas_22c_msg, self.MIN_GAS, self.MAX_GAS, 0, self.MAX_POSSIBLE_GAS, 1, self.INACTIVE_GAS)
    self.safety.set_controls_allowed(True)
    bad = self._send_gas_22c_msg(2200)
    bad.data[0] ^= 0xFF
    self.assertFalse(self._tx(bad))

  def _send_rpm_msg(self, rpm):
    return self.packer.make_can_msg_safety("ES_Status", self.ALT_MAIN_BUS, {"Cruise_RPM": rpm})

  def test_rpm_safety_check(self):
    self._generic_limit_safety_check(self._send_rpm_msg, self.MIN_RPM, self.MAX_RPM, 0, self.MAX_POSSIBLE_RPM, 1)

  def test_speed_dependent_gas_limit(self):
    self.safety.set_controls_allowed(True)
    # At 25 m/s (90 km/h): max_gas = 3400 - (25 - 20) * 40 = 3200
    self._reset_speed_measurement(25.0)
    self.assertTrue(self._tx(self._send_gas_msg(3180)))
    self.assertFalse(self._tx(self._send_gas_msg(3300)))
    # Above 35 m/s (126 km/h): clamped at 2800
    self._reset_speed_measurement(40.0)
    self.assertTrue(self._tx(self._send_gas_msg(2800)))
    self.assertFalse(self._tx(self._send_gas_msg(2801)))

  def test_hba_checksum(self):
    valid = self.packer.make_can_msg_safety("ES_HighBeamAssist", SUBARU_MAIN_BUS, {"COUNTER": 2, "HBA_Available": 1})
    self.assertTrue(self._tx(valid))
    bad = self.packer.make_can_msg_safety("ES_HighBeamAssist", SUBARU_MAIN_BUS, {"COUNTER": 2, "HBA_Available": 1})
    bad.data[0] ^= 0xFF
    self.assertFalse(self._tx(bad))

  def test_es_lkas_neutral_keepalive(self):
    valid = libsafety_py.make_CANPacket(SubaruMsg.ES_LKAS, SUBARU_MAIN_BUS, b'\x49\x26\x00\x00\x00\x00\x00\x00')
    self.assertTrue(self._tx(valid))
    bad_csum = libsafety_py.make_CANPacket(SubaruMsg.ES_LKAS, SUBARU_MAIN_BUS, b'\x48\x26\x00\x00\x00\x00\x00\x00')
    self.assertFalse(self._tx(bad_csum))
    bad_torque = libsafety_py.make_CANPacket(SubaruMsg.ES_LKAS, SUBARU_MAIN_BUS, b'\x4a\x26\x01\x00\x00\x00\x00\x00')
    self.assertFalse(self._tx(bad_torque))
    bad_tail = libsafety_py.make_CANPacket(SubaruMsg.ES_LKAS, SUBARU_MAIN_BUS, b'\x4a\x26\x00\x00\x00\x00\x01\x00')
    self.assertFalse(self._tx(bad_tail))

  def test_es_uds_message(self):
    tester_present = b'\x02\x3E\x80\x00\x00\x00\x00\x00'
    button_rdbi = b'\x03\x22\x15\x30\x00\x00\x00\x00'
    old_rdbi = b'\x03\x22\x11\x30\x00\x00\x00\x00'
    bad_hi = b'\x02\x3E\x80\x00\x01\x00\x00\x00'
    bad_rdbi_hi = b'\x03\x22\x15\x30\x01\x00\x00\x00'
    bad_cmd = b'\x03\xAA\xAA\x00\x00\x00\x00\x00'
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(SubaruMsg.ES_UDS_Request, SUBARU_CAM_BUS, tester_present)))
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(SubaruMsg.ES_UDS_Request, SUBARU_CAM_BUS, button_rdbi)))
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(SubaruMsg.ES_UDS_Request, SUBARU_CAM_BUS, old_rdbi)))
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(SubaruMsg.ES_UDS_Request, SUBARU_CAM_BUS, bad_hi)))
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(SubaruMsg.ES_UDS_Request, SUBARU_CAM_BUS, bad_rdbi_hi)))
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(SubaruMsg.ES_UDS_Request, SUBARU_CAM_BUS, bad_cmd)))

  def test_uds_set_resume_cancel_buttons(self):
    for btn_prev in range(8):
      for btn_cur in range(8):
        self._rx(self._uds_button_msg(0))
        self.safety.set_controls_allowed(False)
        for _ in range(3):
          self._rx(self._uds_button_msg(btn_prev))
          self.assertFalse(self.safety.get_controls_allowed())
        set_fall = ((btn_cur & 2) == 0) and ((btn_prev & 2) != 0)
        res_fall = ((btn_cur & 4) == 0) and ((btn_prev & 4) != 0)
        should_enable = (set_fall or res_fall) and ((btn_cur & 1) == 0)
        self._rx(self._uds_button_msg(btn_cur))
        self.assertEqual(should_enable, self.safety.get_controls_allowed())
    # Cancel (bit 0) exits controls immediately
    self.safety.set_controls_allowed(True)
    self._rx(self._uds_button_msg(1))
    self.assertFalse(self.safety.get_controls_allowed())
    # Non-0x1530 UDS response must be ignored
    self.safety.set_controls_allowed(True)
    self._rx(self._uds_button_msg(1, hdr=b"\x04\x62\x11\x30"))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_long_requires_ascent_alert(self):
    self.safety.set_safety_hooks(self.SAFETY_MODEL, SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LKAS_ANGLE | SubaruSafetyFlags.LONG)
    self.assertFalse(self._tx(self._send_brake_msg(0)))


if __name__ == "__main__":
  unittest.main()
