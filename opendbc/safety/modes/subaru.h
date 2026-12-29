#ifndef SAFETY_MODES_SUBARU_H
#define SAFETY_MODES_SUBARU_H

#include "opendbc/safety/declarations.h"

#define SUBARU_STEERING_LIMITS_GENERATOR(steer_max, rate_up, rate_down)               \
  {                                                                                   \
    .max_torque = (steer_max),                                                        \
    .max_rt_delta = 940,                                                              \
    .max_rate_up = (rate_up),                                                         \
    .max_rate_down = (rate_down),                                                     \
    .driver_torque_multiplier = 50,                                                   \
    .driver_torque_allowance = 60,                                                    \
    .type = TorqueDriverLimited,                                                      \
    /* the EPS will temporary fault if the steering rate is too high, so we cut the   \
       the steering torque every 7 frames for 1 frame if the steering rate is high */ \
    .min_valid_request_frames = 7,                                                    \
    .max_invalid_request_frames = 1,                                                  \
    .min_valid_request_rt_interval = 144000,  /* 10% tolerance */                     \
    .has_steer_req_tolerance = true,                                                  \
  }

#define MSG_SUBARU_Brake_Status          0x13cU
#define MSG_SUBARU_CruiseControl         0x240U
#define MSG_SUBARU_Throttle              0x40U
#define MSG_SUBARU_Steering_Torque       0x119U
#define MSG_SUBARU_Steering_2            0x11aU
#define MSG_SUBARU_Wheel_Speeds          0x13aU

#define MSG_SUBARU_ES_LKAS               0x122U
#define MSG_SUBARU_ES_LKAS_ANGLE         0x124U
#define MSG_SUBARU_ES_Brake              0x220U
#define MSG_SUBARU_ES_Distance           0x221U
#define MSG_SUBARU_ES_Status             0x222U
#define MSG_SUBARU_ES_HighBeamAssist     0x22AU
#define MSG_SUBARU_ES_Distance_2         0x22CU
#define MSG_SUBARU_ES_DashStatus         0x321U
#define MSG_SUBARU_ES_LKAS_State         0x322U
#define MSG_SUBARU_ES_Infotainment       0x323U
#define MSG_SUBARU_ES_ASCENT_324         0x324U
#define MSG_SUBARU_ES_STATIC_1           0x325U
#define MSG_SUBARU_ES_ASCENT_326         0x326U
#define MSG_SUBARU_ES_ASCENT_327         0x327U
#define MSG_SUBARU_Dashlights            0x390U
#define MSG_SUBARU_ES_LKAS_Alert         0x3C4U
#define MSG_SUBARU_ES_ASCENT_3C5         0x3C5U
#define MSG_SUBARU_ES_ASCENT_3C6         0x3C6U
#define MSG_SUBARU_ES_STATIC_2           0x121U
#define MSG_SUBARU_ES_UDS_Request        0x787U
#define MSG_SUBARU_ES_UDS_Response       0x78FU

#define SUBARU_BTN_CANCEL                1U
#define SUBARU_BTN_SET                   2U
#define SUBARU_BTN_RESUME                4U

#define SUBARU_MAIN_BUS 0U
#define SUBARU_ALT_BUS  1U
#define SUBARU_CAM_BUS  2U

#define SUBARU_BASE_TX_MSGS(alt_bus, lkas_msg) \
  {(lkas_msg),                   SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_DashStatus,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_LKAS_State,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_Infotainment,   SUBARU_MAIN_BUS, 8, .check_relay = true},  \

#define SUBARU_COMMON_TX_MSGS(alt_bus) \
  {MSG_SUBARU_ES_Distance, (alt_bus), 8, .check_relay = false}, \

#define SUBARU_COMMON_LONG_TX_MSGS(alt_bus) \
  {MSG_SUBARU_ES_Distance,       (alt_bus),       8, .check_relay = false}, \
  {MSG_SUBARU_ES_Distance_2,     (alt_bus),       8, .check_relay = false}, \
  {MSG_SUBARU_ES_Brake,          (alt_bus),       8, .check_relay = false}, \
  {MSG_SUBARU_ES_Status,         (alt_bus),       8, .check_relay = false}, \

#define SUBARU_GEN2_LONG_ADDITIONAL_TX_MSGS() \
  {MSG_SUBARU_ES_UDS_Request,    SUBARU_CAM_BUS,  8, .check_relay = false}, \
  {MSG_SUBARU_ES_LKAS,           SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_HighBeamAssist, SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_STATIC_1,       SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_STATIC_2,       SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_ASCENT_324,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_ASCENT_326,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_ASCENT_327,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_ASCENT_3C5,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_ASCENT_3C6,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \

#define SUBARU_COMMON_RX_CHECKS(alt_bus, cruise_msg, cruise_bus)                                                                                 \
  {.msg = {{MSG_SUBARU_Throttle,        SUBARU_MAIN_BUS, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MSG_SUBARU_Steering_Torque, SUBARU_MAIN_BUS, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_Wheel_Speeds,    (alt_bus),       8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_Brake_Status,    (alt_bus),       8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{(cruise_msg),               (cruise_bus),    8, 20U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define SUBARU_LKAS_ANGLE_RX_CHECKS(alt_bus, cruise_bus) \
  SUBARU_COMMON_RX_CHECKS(alt_bus, MSG_SUBARU_ES_Status, cruise_bus) \
  {.msg = {{MSG_SUBARU_Steering_2,      SUBARU_MAIN_BUS, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

static uint32_t subaru_get_checksum(const CANPacket_t *msg) {
  return (uint8_t)msg->data[0];
}

static uint8_t subaru_get_counter(const CANPacket_t *msg) {
  return (uint8_t)(msg->data[1] & 0xFU);
}

static bool subaru_transmission_rpm_checks(int desired_transmission_rpm, const LongitudinalLimits limits) {
  bool transmission_rpm_valid = get_longitudinal_allowed() && !safety_max_limit_check(desired_transmission_rpm, limits.max_transmission_rpm, limits.min_transmission_rpm);
  bool transmission_rpm_inactive = desired_transmission_rpm == limits.inactive_transmission_rpm;
  return !(transmission_rpm_valid || transmission_rpm_inactive);
}

static uint32_t subaru_compute_checksum(const CANPacket_t *msg) {
  uint32_t len = GET_LEN(msg);
  uint8_t checksum = (uint8_t)(msg->addr) + (uint8_t)((unsigned int)(msg->addr) >> 8U);
  for (uint32_t i = 1U; i < len; i++) {
    checksum += (uint8_t)msg->data[i];
  }
  return checksum;
}

static void subaru_rx_hook(const CANPacket_t *msg) {
  const unsigned int alt_main_bus = safety_setup.subaru_gen2 ? SUBARU_ALT_BUS : SUBARU_MAIN_BUS;

  if (msg_matches(msg, MSG_SUBARU_Steering_Torque, SUBARU_MAIN_BUS)) {
    int torque_driver_new = -1 * to_signed((GET_BYTES_LE(msg, 0, 4) >> 16) & 0x7FFU, 11);
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  if (msg_matches(msg, MSG_SUBARU_Steering_2, SUBARU_MAIN_BUS)) {
    int angle_meas_new = -1 * to_signed(GET_BYTES_LE(msg, 3, 3) & 0x1FFFFU, 17);
    update_sample(&safety.angle_meas, angle_meas_new);
  }

  // enter controls on rising edge of ACC, exit controls on ACC off
  // For 3-camera Ascent longitudinal (DISABLE_EYESIGHT), use EyeSight UDS DID 0x1530 cruise buttons
  if (safety_setup.subaru_lkas_angle && safety_setup.subaru_longitudinal) {
    if (msg_matches(msg, MSG_SUBARU_ES_UDS_Response, SUBARU_CAM_BUS) &&
        (GET_BYTES_LE(msg, 0, 4) == 0x30156204U)) {
      uint8_t button = msg->data[4] & 0x7U;
      bool set = ((button & SUBARU_BTN_SET) == 0U) && ((safety.cruise_button_prev & SUBARU_BTN_SET) != 0U);
      bool res = ((button & SUBARU_BTN_RESUME) == 0U) && ((safety.cruise_button_prev & SUBARU_BTN_RESUME) != 0U);
      if ((set || res) && ((button & SUBARU_BTN_CANCEL) == 0U)) {
        enter_controls();
      }
      if ((button & SUBARU_BTN_CANCEL) != 0U) {
        exit_controls();
      }
      safety.cruise_button_prev = button;
    }
  } else if (safety_setup.subaru_lkas_angle && (msg->addr == MSG_SUBARU_ES_Status)) {
    bool cruise_engaged = GET_BIT(msg, 29U);
    pcm_cruise_check(cruise_engaged);
  } else if (!safety_setup.subaru_lkas_angle && msg_matches(msg, MSG_SUBARU_CruiseControl, alt_main_bus)) {
    bool cruise_engaged = GET_BIT(msg, 41U);
    pcm_cruise_check(cruise_engaged);
  } else {
    // non-cruise messages handled below
  }

  // update vehicle moving with any non-zero wheel speed
  if (msg_matches(msg, MSG_SUBARU_Wheel_Speeds, alt_main_bus)) {
    uint32_t fr = (GET_BYTES_LE(msg, 1, 3) >> 4) & 0x1FFFU;
    uint32_t rr = (GET_BYTES_LE(msg, 3, 3) >> 1) & 0x1FFFU;
    uint32_t rl = (GET_BYTES_LE(msg, 4, 3) >> 6) & 0x1FFFU;
    uint32_t fl = (GET_BYTES_LE(msg, 6, 2) >> 3) & 0x1FFFU;

    safety.vehicle_moving = (fr | rr | rl | fl) != 0U;

    uint32_t speed_sum = fr + rr + rl + fl;
    UPDATE_VEHICLE_SPEED((float)speed_sum / 4.0f * 0.057f * KPH_TO_MS);
  }

  if (msg_matches(msg, MSG_SUBARU_Brake_Status, alt_main_bus)) {
    safety.brake_pressed = GET_BIT(msg, 62U);
  }

  if (msg_matches(msg, MSG_SUBARU_Throttle, SUBARU_MAIN_BUS)) {
    safety.gas_pressed = msg->data[4] != 0U;
  }
}

static bool subaru_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits SUBARU_STEERING_LIMITS      = SUBARU_STEERING_LIMITS_GENERATOR(2047, 50, 70);
  const TorqueSteeringLimits SUBARU_GEN2_STEERING_LIMITS = SUBARU_STEERING_LIMITS_GENERATOR(1000, 40, 40);

  const LongitudinalLimits SUBARU_LONG_LIMITS = {
    .min_gas = 808,       // appears to be engine braking
    .max_gas = 3400,      // approx  2 m/s^2 when maxing cruise_rpm and cruise_throttle
    .inactive_gas = 1818,  // this is zero acceleration
    .max_brake = 600,     // approx -3.5 m/s^2

    .min_transmission_rpm = 0,
    .max_transmission_rpm = 3600,
  };

  bool tx = true;
  bool violation = false;

  // angle steer cmd checks
  if (msg->addr == MSG_SUBARU_ES_LKAS_ANGLE) {
    const AngleSteeringLimits SUBARU_ANGLE_STEERING_LIMITS = {
      .max_angle = 19000,  // 190 deg, EPS stops following and faults above ~200
      .angle_deg_to_can = 100.0f,
      .frequency = 50U,
    };

    // NOTE: Ascent 2023 geometry (wheelbase 2.89 m, empirical steer_ratio 16.5)
    // referenced also at get_safety_CP() in carcontroller.py
    const AngleSteeringParams SUBARU_STEERING_PARAMS = {
      .slip_factor = -0.0005803744645408156,  // calc_slip_factor(VM)
      .steer_ratio = 16.5,
      .wheelbase = 2.89,
    };

    int desired_angle = -1 * to_signed(GET_BYTES_LE(msg, 5, 3) & 0x1FFFFU, 17);
    bool steer_req = GET_BIT(msg, 12U);

    violation = steer_angle_cmd_checks_vm(desired_angle, steer_req, SUBARU_ANGLE_STEERING_LIMITS, SUBARU_STEERING_PARAMS);
  }

  // steer cmd checks (or neutral 0x122 keep-alive when angle LKAS + DISABLE_EYESIGHT is active)
  if (msg->addr == MSG_SUBARU_ES_LKAS) {
    if (safety_setup.subaru_lkas_angle) {
      bool zero_payload = (GET_BYTES_LE(msg, 2, 4) == 0U) && (GET_BYTES_LE(msg, 6, 2) == 0U);
      bool csum_ok = (subaru_get_checksum(msg) == subaru_compute_checksum(msg));
      violation |= !(zero_payload && csum_ok);
    } else {
      int desired_torque = -1 * to_signed((GET_BYTES_LE(msg, 0, 4) >> 16) & 0x1FFFU, 13);

      bool steer_req = GET_BIT(msg, 29U);

      const TorqueSteeringLimits limits = safety_setup.subaru_gen2 ? SUBARU_GEN2_STEERING_LIMITS : SUBARU_STEERING_LIMITS;
      violation = steer_torque_cmd_checks(desired_torque, steer_req, limits);
    }
  }

  // Speed-dependent throttle ceiling: full 3400 up to 20 m/s, linearly tapered down to 2800 at 35 m/s
  int max_gas = SUBARU_LONG_LIMITS.max_gas;
  int speed_ms = safety.vehicle_speed.max / (int)VEHICLE_SPEED_FACTOR;
  if (speed_ms > 20) {
    int clamped = (speed_ms > 35) ? 35 : speed_ms;
    max_gas = 3400 - ((clamped - 20) * 40);
  }
  const LongitudinalLimits long_limits = {
    .min_gas = SUBARU_LONG_LIMITS.min_gas,
    .max_gas = max_gas,
    .inactive_gas = SUBARU_LONG_LIMITS.inactive_gas,
    .max_brake = SUBARU_LONG_LIMITS.max_brake,
    .min_transmission_rpm = SUBARU_LONG_LIMITS.min_transmission_rpm,
    .max_transmission_rpm = SUBARU_LONG_LIMITS.max_transmission_rpm,
  };

  if (msg->addr == MSG_SUBARU_ES_LKAS_Alert) {
    violation |= (subaru_get_checksum(msg) != subaru_compute_checksum(msg));
  }

  if (msg->addr == MSG_SUBARU_ES_HighBeamAssist) {
    violation |= (subaru_get_checksum(msg) != subaru_compute_checksum(msg));
  }

  // check es_brake brake_pressure limits
  if (msg->addr == MSG_SUBARU_ES_Brake) {
    int es_brake_pressure = (int)GET_BYTES_LE(msg, 2, 2);
    violation |= longitudinal_brake_checks(es_brake_pressure, long_limits);
  }

  // check es_distance cruise_throttle limits
  if (msg->addr == MSG_SUBARU_ES_Distance) {
    uint32_t cruise_throttle = GET_BYTES_LE(msg, 2, 2) & 0x1FFFU;
    bool cruise_cancel = GET_BIT(msg, 56U);

    if (safety_setup.subaru_longitudinal) {
      violation |= longitudinal_gas_checks((int)cruise_throttle, long_limits);
    } else {
      // If openpilot is not controlling long, only allow ES_Distance for cruise cancel requests,
      // (when Cruise_Cancel is true, and Cruise_Throttle is inactive)
      violation = (cruise_throttle != (uint32_t)SUBARU_LONG_LIMITS.inactive_gas) || !cruise_cancel;
    }
  }

  // check es_distance_2 (0x22C) mirror checksum and cruise_throttle limits
  if (msg->addr == MSG_SUBARU_ES_Distance_2) {
    uint32_t cruise_throttle = GET_BYTES_LE(msg, 2, 2) & 0x1FFFU;
    violation |= (subaru_get_checksum(msg) != subaru_compute_checksum(msg));
    violation |= longitudinal_gas_checks((int)cruise_throttle, long_limits);
  }

  // check es_status transmission_rpm limits
  if (msg->addr == MSG_SUBARU_ES_Status) {
    uint32_t rpm_raw = GET_BYTES_LE(msg, 2, 2) & 0x1FFFU;
    violation |= subaru_transmission_rpm_checks((int)rpm_raw, long_limits);
  }

  if (msg->addr == MSG_SUBARU_ES_UDS_Request) {
    // tester present ('\x02\x3E\x80\x00\x00\x00\x00\x00') keeps eyesight disabled
    bool is_tester_present = (GET_BYTES_LE(msg, 0, 4) == 0x00803E02U) && (GET_BYTES_LE(msg, 4, 4) == 0x0U);
    // reading ES button data by identifier (b'\x03\x22\x15\x30\x00\x00\x00\x00') (DID 0x1530)
    bool is_button_rdbi = (GET_BYTES_LE(msg, 0, 4) == 0x30152203U) && (GET_BYTES_LE(msg, 4, 4) == 0x0U);
    violation |= !(is_tester_present || is_button_rdbi);
  }

  if (violation) {
    tx = false;
  }

  return tx;
}

static safety_config subaru_init(uint16_t param) {
  static const CanMsg SUBARU_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_TX_MSGS(SUBARU_MAIN_BUS)
  };

  static const CanMsg SUBARU_GEN2_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_ALT_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_TX_MSGS(SUBARU_ALT_BUS)
  };

  const uint16_t SUBARU_PARAM_GEN2 = 1;

  safety_setup.subaru_gen2 = GET_FLAG(param, SUBARU_PARAM_GEN2);

  // TODO: re-enable once more work is done on the limits
  // revert this in the PR that re-enables Subaru longitudinal: https://github.com/commaai/opendbc/pull/3689

  safety_config ret;
  if (safety_setup.subaru_gen2) {
    static const RxCheck subaru_gen2_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_ALT_BUS, MSG_SUBARU_CruiseControl, SUBARU_ALT_BUS)
    };
    ret = BUILD_SAFETY_CFG(subaru_gen2_rx_checks, SUBARU_GEN2_TX_MSGS);
  } else {
    static const RxCheck subaru_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_MAIN_BUS, MSG_SUBARU_CruiseControl, SUBARU_MAIN_BUS)
    };
    ret = BUILD_SAFETY_CFG(subaru_rx_checks, SUBARU_TX_MSGS);
  }

#ifdef ALLOW_DEBUG
  const uint16_t SUBARU_PARAM_LONGITUDINAL = 2;
  const uint16_t SUBARU_PARAM_LKAS_ANGLE = 8;
  const uint16_t SUBARU_PARAM_ASCENT_LKAS_ALERT = 16;
  safety_setup.subaru_lkas_angle = GET_FLAG(param, SUBARU_PARAM_LKAS_ANGLE);
  safety_setup.subaru_ascent_lkas_alert = GET_FLAG(param, SUBARU_PARAM_ASCENT_LKAS_ALERT) && safety_setup.subaru_lkas_angle && safety_setup.subaru_gen2;
  safety_setup.subaru_longitudinal = GET_FLAG(param, SUBARU_PARAM_LONGITUDINAL) && safety_setup.subaru_ascent_lkas_alert;
  if (safety_setup.subaru_lkas_angle) {
    static const CanMsg SUBARU_LKAS_ANGLE_TX_MSGS[] = {
      SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS_ANGLE)
      {MSG_SUBARU_Dashlights, SUBARU_CAM_BUS, 8, .check_relay = true},  // an open seatbelt cancels cruise
    };
    static const CanMsg SUBARU_LKAS_ANGLE_GEN2_ALERT_TX_MSGS[] = {
      SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS_ANGLE)
      {MSG_SUBARU_Dashlights, SUBARU_CAM_BUS, 8, .check_relay = true},  // an open seatbelt cancels cruise
      {MSG_SUBARU_ES_LKAS_Alert, SUBARU_MAIN_BUS, 8, .check_relay = true},
    };
    static const CanMsg SUBARU_LKAS_ANGLE_GEN2_ALERT_LONG_TX_MSGS[] = {
      SUBARU_BASE_TX_MSGS(SUBARU_ALT_BUS, MSG_SUBARU_ES_LKAS_ANGLE)
      SUBARU_COMMON_LONG_TX_MSGS(SUBARU_ALT_BUS)
      SUBARU_GEN2_LONG_ADDITIONAL_TX_MSGS()
      {MSG_SUBARU_ES_LKAS_Alert, SUBARU_MAIN_BUS, 8, .check_relay = true},
    };
    static const RxCheck subaru_lkas_angle_rx_checks[] = {
      SUBARU_LKAS_ANGLE_RX_CHECKS(SUBARU_MAIN_BUS, SUBARU_CAM_BUS)
    };
    static const RxCheck subaru_lkas_angle_gen2_rx_checks[] = {
      SUBARU_LKAS_ANGLE_RX_CHECKS(SUBARU_ALT_BUS, SUBARU_ALT_BUS)
    };
    static const RxCheck subaru_lkas_angle_gen2_long_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_ALT_BUS, MSG_SUBARU_CruiseControl, SUBARU_ALT_BUS)
      {.msg = {{MSG_SUBARU_Steering_2, SUBARU_MAIN_BUS, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{MSG_SUBARU_ES_UDS_Response, SUBARU_CAM_BUS, 8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    };
    if (safety_setup.subaru_longitudinal) {
      ret = BUILD_SAFETY_CFG(subaru_lkas_angle_gen2_long_rx_checks, SUBARU_LKAS_ANGLE_GEN2_ALERT_LONG_TX_MSGS);
    } else if (safety_setup.subaru_ascent_lkas_alert) {
      ret = BUILD_SAFETY_CFG(subaru_lkas_angle_gen2_rx_checks, SUBARU_LKAS_ANGLE_GEN2_ALERT_TX_MSGS);
    } else {
      ret = safety_setup.subaru_gen2 ? BUILD_SAFETY_CFG(subaru_lkas_angle_gen2_rx_checks, SUBARU_LKAS_ANGLE_TX_MSGS) :
                                       BUILD_SAFETY_CFG(subaru_lkas_angle_rx_checks, SUBARU_LKAS_ANGLE_TX_MSGS);
    }
  }
#endif
  return ret;
}

static const safety_hooks subaru_hooks = {
  .init = subaru_init,
  .rx = subaru_rx_hook,
  .tx = subaru_tx_hook,
  .get_counter = subaru_get_counter,
  .get_checksum = subaru_get_checksum,
  .compute_checksum = subaru_compute_checksum,
};

#endif  // SAFETY_MODES_SUBARU_H
