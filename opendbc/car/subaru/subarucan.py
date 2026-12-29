from opendbc.car import structs
from opendbc.car.subaru.values import CanBus

VisualAlert = structs.CarControl.HUDControl.VisualAlert


def create_steering_control(packer, apply_torque, steer_req):
  values = {
    "LKAS_Output": apply_torque,
    "LKAS_Request": steer_req,
    "SET_1": 1
  }
  return packer.make_can_msg("ES_LKAS", 0, values)


def create_steering_control_angle(packer, apply_torque, steer_req):
  values = {
    "LKAS_Output": apply_torque,
    "LKAS_Request": steer_req,
    "SET_3": 3
  }
  return packer.make_can_msg("ES_LKAS_ANGLE", 0, values)


def create_steering_status(packer):
  return packer.make_can_msg("ES_LKAS_State", 0, {})


def create_es_lkas_alert(packer, es_lkas_alert_msg, lateral_active, visual_alert):
  values = {s: es_lkas_alert_msg[s] for s in [
    "COUNTER",
    "Signal1",
    "LKAS_Alert",
    "LKAS_Alert_Msg",
    "LKAS_HUD_Lights",
    "ACC_Lead_LED",
    "Signal2",
  ]}

  # Suppress stock EyeSight hands-on nag and LKAS-disabled alerts on 0x3C4 while openpilot is actively steering
  if lateral_active and visual_alert != VisualAlert.steerRequired:
    if values["LKAS_Alert_Msg"] in (1, 7):
      values["LKAS_Alert_Msg"] = 0
      if values["LKAS_HUD_Lights"] in (1, 2, 4, 48):
        values["LKAS_HUD_Lights"] = 0
      if values["LKAS_Alert"] in (24, 27, 28, 30):
        values["LKAS_Alert"] = 0
    elif values["LKAS_Alert_Msg"] == 0:
      if values["LKAS_Alert"] in (27, 30):
        values["LKAS_Alert"] = 0
        if values["LKAS_HUD_Lights"] in (1, 2, 4, 48):
          values["LKAS_HUD_Lights"] = 0
      elif values["LKAS_Alert"] == 0 and values["LKAS_HUD_Lights"] == 2:
        values["LKAS_HUD_Lights"] = 0

  return packer.make_can_msg("ES_LKAS_Alert", 0, values)


def create_es_distance(packer, frame, es_distance_msg, bus, pcm_cancel_cmd, long_enabled = False, brake_cmd = False, cruise_throttle = 0):
  values = {s: es_distance_msg.get(s, 0) for s in [
    "CHECKSUM",
    "Signal1",
    "Cruise_Fault",
    "Cruise_Throttle",
    "Signal2",
    "Car_Follow",
    "Low_Speed_Follow",
    "Cruise_Soft_Disable",
    "Signal7",
    "Cruise_Brake_Active",
    "Distance_Swap",
    "Cruise_EPB",
    "Signal4",
    "Close_Distance",
    "Signal5",
    "Cruise_Cancel",
    "Cruise_Set",
    "Cruise_Resume",
    "Signal6",
  ]}

  values["COUNTER"] = frame % 0x10

  if long_enabled:
    if not es_distance_msg:
      # Empirical Ascent 2023 stock 0x221 defaults when EyeSight is disabled
      values["Signal1"] = 5
      values["Signal2"] = 1
      values["Signal4"] = 1
      values["Close_Distance"] = 255 * 0.019607

    values["Cruise_Throttle"] = cruise_throttle

    # Do not disable openpilot on Eyesight Soft Disable, if openpilot is controlling long
    values["Cruise_Soft_Disable"] = 0
    values["Cruise_Fault"] = 0

    values["Cruise_Brake_Active"] = brake_cmd

  if pcm_cancel_cmd:
    values["Cruise_Cancel"] = 1
    values["Cruise_Throttle"] = 1818 # inactive throttle

  return packer.make_can_msg("ES_Distance", bus, values)


def create_dashlights(packer, dashlights_msg, pcm_cancel_cmd):
  values = dict(dashlights_msg)
  if pcm_cancel_cmd:
    values["SEATBELT_FL"] = 1

  return packer.make_can_msg("Dashlights", CanBus.camera, values)


def create_es_lkas_state(packer, frame, es_lkas_state_msg, enabled, visual_alert, left_line, right_line, left_lane_depart, right_lane_depart):
  values = {s: es_lkas_state_msg.get(s, 0) for s in [
    "CHECKSUM",
    "LKAS_Alert_Msg",
    "Signal1",
    "LKAS_ACTIVE",
    "LKAS_Dash_State",
    "Signal2",
    "Backward_Speed_Limit_Menu",
    "LKAS_Left_Line_Enable",
    "LKAS_Left_Line_Light_Blink",
    "LKAS_Right_Line_Enable",
    "LKAS_Right_Line_Light_Blink",
    "LKAS_Left_Line_Visible",
    "LKAS_Right_Line_Visible",
    "LKAS_Alert",
    "Signal3",
  ]}

  values["COUNTER"] = frame % 0x10

  # Filter the stock LKAS "Keep hands on wheel" alert
  if values["LKAS_Alert_Msg"] == 1:
    values["LKAS_Alert_Msg"] = 0

  # Filter the stock LKAS sending an audible alert when it turns off LKAS
  if values["LKAS_Alert"] == 27:
    values["LKAS_Alert"] = 0

  # Filter the stock LKAS sending an audible alert when "Keep hands on wheel" alert is active (2020+ models)
  if values["LKAS_Alert"] == 28 and values["LKAS_Alert_Msg"] == 7:
    values["LKAS_Alert"] = 0

  # Filter the stock LKAS sending an audible alert when "Keep hands on wheel OFF" alert is active (2020+ models)
  if values["LKAS_Alert"] == 30:
    values["LKAS_Alert"] = 0

  # Filter the stock LKAS sending "Keep hands on wheel OFF" alert (2020+ models)
  if values["LKAS_Alert_Msg"] == 7:
    values["LKAS_Alert_Msg"] = 0

  # Show Keep hands on wheel alert for openpilot steerRequired alert
  if visual_alert == VisualAlert.steerRequired:
    values["LKAS_Alert_Msg"] = 1

  # Ensure we don't overwrite potentially more important alerts from stock (e.g. FCW)
  if visual_alert == VisualAlert.ldw and values["LKAS_Alert"] == 0:
    if left_lane_depart:
      values["LKAS_Alert"] = 12  # Left lane departure dash alert
    elif right_lane_depart:
      values["LKAS_Alert"] = 11  # Right lane departure dash alert

  if enabled:
    values["LKAS_ACTIVE"] = 1  # Show LKAS lane lines
    values["LKAS_Dash_State"] = 2  # Green enabled indicator
  else:
    values["LKAS_Dash_State"] = 0  # LKAS Not enabled

  values["LKAS_Left_Line_Visible"] = int(left_line)
  values["LKAS_Right_Line_Visible"] = int(right_line)

  return packer.make_can_msg("ES_LKAS_State", CanBus.main, values)


def create_es_dashstatus(packer, frame, dashstatus_msg, enabled, long_enabled, long_active, lead_visible):
  values = {s: dashstatus_msg.get(s, 0) for s in [
    "CHECKSUM",
    "PCB_Off",
    "LDW_Off",
    "Signal1",
    "Cruise_State_Msg",
    "LKAS_State_Msg",
    "Signal2",
    "Cruise_Soft_Disable",
    "Cruise_Status_Msg",
    "Signal3",
    "Cruise_Distance",
    "Signal4",
    "Conventional_Cruise",
    "Signal5",
    "Cruise_Disengaged_Dash",
    "Cruise_Activated_Dash",
    "Signal6",
    "Cruise_Set_Speed",
    "Cruise_Fault",
    "Cruise_On",
    "Display_Own_Car",
    "Brake_Lights",
    "Car_Follow",
    "Signal7",
    "Far_Distance",
    "Cruise_State",
  ]}

  values["COUNTER"] = frame % 0x10

  if long_enabled:
    values["Cruise_State"] = 0
    # TODO: Cruise_Activated_dash should respect gas pressed and standstill stock behavior
    values["Cruise_Activated_Dash"] = enabled
    values["Cruise_Disengaged_Dash"] = 0
    values["Car_Follow"] = int(lead_visible)

    values["PCB_Off"] = 1 # AEB is not preserved, so show the PCB_Off on dash
    values["LDW_Off"] = 0
    values["Cruise_Fault"] = 0

  # Filter stock LKAS disabled and Keep hands on steering wheel OFF alerts
  if values["LKAS_State_Msg"] in (2, 3):
    values["LKAS_State_Msg"] = 0

  return packer.make_can_msg("ES_DashStatus", CanBus.main, values)


def create_es_brake(packer, frame, es_brake_msg, long_enabled, long_active, brake_value, bus=CanBus.main):
  values = {s: es_brake_msg.get(s, 0) for s in [
    "CHECKSUM",
    "Signal1",
    "Brake_Pressure",
    "AEB_Status",
    "Cruise_Brake_Lights",
    "Cruise_Brake_Fault",
    "Cruise_Brake_Active",
    "Cruise_Activated",
    "Signal3",
  ]}

  values["COUNTER"] = frame % 0x10

  if long_enabled:
    values["Cruise_Brake_Fault"] = 0
    values["Cruise_Activated"] = long_active

    values["Brake_Pressure"] = brake_value

    values["Cruise_Brake_Active"] = brake_value > 0
    values["Cruise_Brake_Lights"] = brake_value >= 70

  return packer.make_can_msg("ES_Brake", bus, values)


def create_es_status(packer, frame, es_status_msg, long_enabled, long_active, cruise_rpm, brake_lights=False, bus=CanBus.main):
  values = {s: es_status_msg.get(s, 0) for s in [
    "CHECKSUM",
    "Signal1",
    "Cruise_Fault",
    "Cruise_RPM",
    "Cruise_Activated",
    "Brake_Lights",
    "Cruise_Hold",
    "Signal3",
  ]}

  values["COUNTER"] = frame % 0x10

  if long_enabled:
    values["Cruise_RPM"] = cruise_rpm
    values["Cruise_Fault"] = 0

    values["Cruise_Activated"] = long_active
    values["Brake_Lights"] = brake_lights

  return packer.make_can_msg("ES_Status", bus, values)


def create_es_infotainment(packer, frame, es_infotainment_msg, visual_alert):
  # Filter stock LKAS disabled and Keep hands on steering wheel OFF alerts
  values = {s: es_infotainment_msg.get(s, 0) for s in [
    "CHECKSUM",
    "LKAS_State_Infotainment",
    "LKAS_Blue_Lines",
    "Signal1",
    "Signal2",
  ]}

  values["COUNTER"] = frame % 0x10

  if values["LKAS_State_Infotainment"] in (3, 4):
    values["LKAS_State_Infotainment"] = 0

  # Show Keep hands on wheel alert for openpilot steerRequired alert
  if visual_alert == VisualAlert.steerRequired:
    values["LKAS_State_Infotainment"] = 3

  # Show Obstacle Detected for fcw
  if visual_alert == VisualAlert.fcw:
    values["LKAS_State_Infotainment"] = 2

  return packer.make_can_msg("ES_Infotainment", CanBus.main, values)


def create_es_highbeamassist(packer, frame=0, hba_available=True, high_beam_req=False):
  # Empirical Ascent 2023 0x22A payload (bus 2->0, 20 Hz):
  # byte 0 = Subaru checksum, byte 1 = (HBA_Available << 5) | (frame & 0xF),
  # byte 2 = 0x3C when requesting high beams vs 0x0C standby, bytes 3..7 = 00 80 FF 7F 00
  data = bytearray([
    0x00,
    (0x20 if hba_available else 0x00) | (frame & 0x0F),
    0x3C if (hba_available and high_beam_req) else 0x0C,
    0x00,
    0x80,
    0xFF,
    0x7F,
    0x00,
  ])
  data[0] = (0x2A + 0x02 + sum(data[1:])) & 0xFF
  return (0x22A, bytes(data), CanBus.main)


def create_es_lkas_alert_neutral(packer, frame=0):
  values = {
    "COUNTER": frame % 0x10,
    "Signal1": 0,
    "LKAS_Alert": 0,
    "LKAS_Alert_Msg": 0,
    "LKAS_HUD_Lights": 0,
    "ACC_Lead_LED": 0,
    "Signal2": 0,
  }
  return packer.make_can_msg("ES_LKAS_Alert", CanBus.main, values)


def create_es_static_1(packer, frame=0):
  # Empirical Ascent 2023 3-camera EyeSight 0x325 keep-alive: byte1_hi=0x70, byte2=0xC0
  data = bytearray([0x00, 0x70 | (frame & 0x0F), 0xC0, 0x00, 0x00, 0x00, 0x00, 0x00])
  data[0] = (0x25 + 0x03 + sum(data[1:])) & 0xFF
  return (0x325, bytes(data), CanBus.main)


def create_es_static_2(packer, frame=0, brake_value=0):
  # Empirical Ascent 2023 0x121 (bus 2->0, 50 Hz): mirrors Brake_Pressure in bytes 4..5 (LE)
  # with standard Subaru additive checksum, byte1 = 0x80 | (frame & 0xF), byte2 = 0x01.
  bp = max(0, min(600, int(brake_value)))
  data = bytearray([
    0x00,
    0x80 | (frame & 0x0F),
    0x01,
    0x00,
    bp & 0xFF,
    (bp >> 8) & 0xFF,
    0x00,
    0x00,
  ])
  data[0] = (0x21 + 0x01 + sum(data[1:])) & 0xFF
  return (0x121, bytes(data), CanBus.main)


def create_es_distance_22c(frame, long_active, brake_cmd, cruise_throttle, pcm_cancel_cmd=False, bus=CanBus.alt):
  # Empirical Ascent 2023 3-camera EyeSight 0x22C (bus 1, 20 Hz): redundant mirror of 0x221 (ES_Distance)
  # with standard Subaru additive checksum (no SecOC).
  throttle = 1818 if pcm_cancel_cmd else (int(cruise_throttle) & 0x1FFF)
  data = bytearray([
    0x00,
    0x70 | (frame & 0x0F),
    throttle & 0xFF,
    ((throttle >> 8) & 0x1F) | 0x20,
    0x80 | (0x10 if brake_cmd else 0x00),
    0xFF,
    0x00,
    (0x90 if long_active else 0x00) | (0x01 if pcm_cancel_cmd else 0x00),
  ])
  data[0] = (0x2C + 0x02 + sum(data[1:])) & 0xFF
  return (0x22C, bytes(data), bus)


def create_es_lkas_keepalive(frame=0):
  # Empirical Ascent 2023 0x122 (ES_LKAS, 50 Hz) idle keep-alive while EyeSight is disabled:
  # byte0 = Subaru checksum, byte1 = 0x20 | (frame & 0xF), bytes[2..7] = 0 (zero torque / steer_req=0)
  data = bytearray([0x00, 0x20 | (frame & 0x0F), 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
  data[0] = (0x22 + 0x01 + sum(data[1:])) & 0xFF
  return (0x122, bytes(data), CanBus.main)


def create_es_ascent_keepalives():
  # Empirical Ascent 2023 3-camera EyeSight 10 Hz bus-2 idle keep-alives (CAN_FINDINGS.md)
  return [
    (0x324, b"\x00\x00\x00\x00\x00\x00\x00\x00", CanBus.main),
    (0x326, b"\x00\x00\x00\x00\x00\x00\x00\x00", CanBus.main),
    (0x327, b"\x00\x00\x00\x00\x00\x00\x00\x00", CanBus.main),
    (0x3C5, b"\x00\x00\x00\x10\x40\x00\x00\x00", CanBus.main),
    (0x3C6, b"\x00\x00\x00\x00\x00\x0a\x0a\x0a", CanBus.main),
  ]


# *** Subaru Pre-global ***

def subaru_preglobal_checksum(packer, values, addr, checksum_byte=7):
  dat = packer.make_can_msg(addr, 0, values)[1]
  return (sum(dat[:checksum_byte]) + sum(dat[checksum_byte+1:])) % 256


def create_preglobal_steering_control(packer, frame, apply_torque, steer_req):
  values = {
    "COUNTER": frame % 0x08,
    "LKAS_Command": apply_torque,
    "LKAS_Active": steer_req,
  }
  values["Checksum"] = subaru_preglobal_checksum(packer, values, "ES_LKAS")

  return packer.make_can_msg("ES_LKAS", CanBus.main, values)


def create_preglobal_es_distance(packer, cruise_button, es_distance_msg):
  values = {s: es_distance_msg[s] for s in [
    "Cruise_Throttle",
    "Signal1",
    "Car_Follow",
    "Signal2",
    "Cruise_Brake_Active",
    "Distance_Swap",
    "Standstill",
    "Signal3",
    "Close_Distance",
    "Signal4",
    "Standstill_2",
    "Cruise_Fault",
    "Signal5",
    "COUNTER",
    "Signal6",
    "Cruise_Button",
    "Signal7",
  ]}

  values["Cruise_Button"] = cruise_button
  values["Checksum"] = subaru_preglobal_checksum(packer, values, "ES_Distance")

  return packer.make_can_msg("ES_Distance", CanBus.main, values)


def subaru_checksum(address: int, sig, d: bytearray) -> int:
  s = 0
  addr = address
  while addr:
    s += addr & 0xFF
    addr >>= 8
  for i in range(1, len(d)):
    s += d[i]
  return s & 0xFF
