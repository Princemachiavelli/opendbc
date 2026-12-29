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
#define MSG_SUBARU_ES_Distance           0x221U
#define MSG_SUBARU_ES_Status             0x222U
#define MSG_SUBARU_ES_DashStatus         0x321U
#define MSG_SUBARU_ES_LKAS_State         0x322U
#define MSG_SUBARU_ES_Infotainment       0x323U
#define MSG_SUBARU_Dashlights            0x390U
#define MSG_SUBARU_ES_LKAS_Alert         0x3C4U

#define SUBARU_MAIN_BUS 0U
#define SUBARU_ALT_BUS  1U
#define SUBARU_CAM_BUS  2U

#define SUBARU_SNG_TX_LEASE_US 25000U
#define SUBARU_SNG_MIN_PEDAL   5U
#define SUBARU_SNG_MAX_PEDAL   15U

#define SUBARU_BASE_TX_MSGS(alt_bus, lkas_msg) \
  {(lkas_msg),                   SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_DashStatus,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_LKAS_State,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_Infotainment,   SUBARU_MAIN_BUS, 8, .check_relay = true},  \

#define SUBARU_COMMON_TX_MSGS(alt_bus) \
  {MSG_SUBARU_ES_Distance, (alt_bus), 8, .check_relay = false}, \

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

static uint32_t subaru_compute_checksum(const CANPacket_t *msg) {
  uint32_t len = GET_LEN(msg);
  uint8_t checksum = (uint8_t)(msg->addr) + (uint8_t)((unsigned int)(msg->addr) >> 8U);
  for (uint32_t i = 1U; i < len; i++) {
    checksum += (uint8_t)msg->data[i];
  }
  return checksum;
}

static bool subaru_mads_enabled(void) {
  return safety_setup.subaru_sng &&
         (((unsigned int)safety_setup.alternative_experience & ALT_EXP_ALWAYS_ON_LATERAL) != 0U);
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
  // when MADS (always-on lateral) is active on SNG, Cruise_On from ES_DashStatus owns controls_allowed
  if (safety_setup.subaru_lkas_angle && (msg->addr == MSG_SUBARU_ES_Status)) {
    bool cruise_engaged = GET_BIT(msg, 29U);
    if (subaru_mads_enabled()) {
      safety.cruise_engaged_prev = cruise_engaged;
    } else {
      pcm_cruise_check(cruise_engaged);
    }
  }
  if (subaru_mads_enabled() && msg_matches(msg, MSG_SUBARU_ES_DashStatus, SUBARU_CAM_BUS)) {
    bool cruise_main = GET_BIT(msg, 49U) && !GET_BIT(msg, 48U);
    if (!cruise_main) {
      exit_controls();
    } else if (!safety.cruise_main_prev || safety.heartbeat_engaged) {
      enter_controls();
    } else {
      // cruise main remains on without active openpilot heartbeat (e.g. parked)
    }
    safety.cruise_main_prev = cruise_main;
  }
  if (!safety_setup.subaru_lkas_angle && msg_matches(msg, MSG_SUBARU_CruiseControl, alt_main_bus)) {
    bool cruise_engaged = GET_BIT(msg, 41U);
    pcm_cruise_check(cruise_engaged);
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
    if (safety_setup.subaru_sng) {
      safety.subaru_sng_last_throttle[0] = (uint8_t)(msg->data[1] & 0xF0U);
      safety.subaru_sng_last_throttle[1] = msg->data[2];
      safety.subaru_sng_last_throttle[2] = (uint8_t)(msg->data[3] & 0x9FU);
      safety.subaru_sng_last_throttle[3] = msg->data[5];
      safety.subaru_sng_last_throttle[4] = msg->data[6];
      safety.subaru_sng_last_throttle[5] = msg->data[7];
      safety.subaru_sng_throttle_valid = true;
    }
  }

  if (safety_setup.subaru_sng && msg_matches(msg, MSG_SUBARU_ES_Distance, alt_main_bus)) {
    uint8_t close_dist = msg->data[5];
    if (safety.vehicle_moving || !safety.controls_allowed || !safety.cruise_engaged_prev) {
      safety.subaru_sng_lead_departing = false;
      safety.subaru_sng_prev_close_dist = 0U;
    } else {
      if ((safety.subaru_sng_prev_close_dist > 25U) && (close_dist > safety.subaru_sng_prev_close_dist) &&
          (close_dist > 125U) && (close_dist < 245U)) {
        safety.subaru_sng_lead_departing = true;
      }
      safety.subaru_sng_prev_close_dist = close_dist;
    }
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

  // steer cmd checks
  if (msg->addr == MSG_SUBARU_ES_LKAS) {
    int desired_torque = -1 * to_signed((GET_BYTES_LE(msg, 0, 4) >> 16) & 0x1FFFU, 13);

    bool steer_req = GET_BIT(msg, 29U);

    const TorqueSteeringLimits limits = safety_setup.subaru_gen2 ? SUBARU_GEN2_STEERING_LIMITS : SUBARU_STEERING_LIMITS;
    violation = steer_torque_cmd_checks(desired_torque, steer_req, limits);
  }

  if (msg->addr == MSG_SUBARU_ES_LKAS_Alert) {
    violation |= (subaru_get_checksum(msg) != subaru_compute_checksum(msg));
  }

  // Gen2 SNG bus-2 Throttle pulse check: standstill + lead departing + bounded pedal/tap fields
  if (msg->addr == MSG_SUBARU_Throttle) {
    bool sng_ok = safety.controls_allowed && safety.cruise_engaged_prev && !safety.vehicle_moving &&
                  !safety.brake_pressed && !safety.gas_pressed &&
                  safety.subaru_sng_throttle_valid && safety.subaru_sng_lead_departing;
    bool csum_ok = (subaru_get_checksum(msg) == subaru_compute_checksum(msg));
    bool pedal_ok = (msg->data[4] >= SUBARU_SNG_MIN_PEDAL) && (msg->data[4] <= SUBARU_SNG_MAX_PEDAL);
    uint32_t tx_rpm = GET_BYTES_LE(msg, 2, 2) & 0x1FFFU;
    uint32_t rx_rpm = (uint32_t)safety.subaru_sng_last_throttle[1] |
                      (((uint32_t)safety.subaru_sng_last_throttle[2] & 0x1FU) << 8U);
    bool rpm_ok = ((tx_rpm + 100U) >= rx_rpm) && (tx_rpm <= (rx_rpm + 100U));
    bool bytes_ok = ((msg->data[1] & 0xF0U) == safety.subaru_sng_last_throttle[0]) &&
                    rpm_ok &&
                    ((msg->data[3] & 0x80U) == (safety.subaru_sng_last_throttle[2] & 0x80U)) &&
                    (msg->data[5] <= 40U) &&
                    (msg->data[6] <= 40U) &&
                    ((msg->data[7] & 0xF0U) == 0U) &&
                    ((msg->data[7] & 0x0FU) == (safety.subaru_sng_last_throttle[5] & 0x0FU));
    if (sng_ok && csum_ok && pedal_ok && bytes_ok) {
      safety.subaru_sng_tx_ts = safety_ts;
    } else {
      violation = true;
    }
  }

  // check es_distance cruise_throttle limits
  if (msg->addr == MSG_SUBARU_ES_Distance) {
    uint32_t cruise_throttle = GET_BYTES_LE(msg, 2, 2) & 0x1FFFU;
    bool cruise_cancel = GET_BIT(msg, 56U);

    // If openpilot is not controlling long, only allow ES_Distance for cruise cancel requests,
    // (when Cruise_Cancel is true, and Cruise_Throttle is inactive)
    violation = (cruise_throttle != (uint32_t)SUBARU_LONG_LIMITS.inactive_gas) || !cruise_cancel;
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
  const uint16_t SUBARU_PARAM_LKAS_ANGLE = 8;
  const uint16_t SUBARU_PARAM_ASCENT_LKAS_ALERT = 16;
  const uint16_t SUBARU_PARAM_SNG = 32;
  safety_setup.subaru_lkas_angle = GET_FLAG(param, SUBARU_PARAM_LKAS_ANGLE);
  safety_setup.subaru_ascent_lkas_alert = GET_FLAG(param, SUBARU_PARAM_ASCENT_LKAS_ALERT) && safety_setup.subaru_lkas_angle && safety_setup.subaru_gen2;
  safety_setup.subaru_sng = GET_FLAG(param, SUBARU_PARAM_SNG) && safety_setup.subaru_ascent_lkas_alert;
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
    static const CanMsg SUBARU_LKAS_ANGLE_GEN2_ALERT_SNG_TX_MSGS[] = {
      SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS_ANGLE)
      {MSG_SUBARU_Dashlights, SUBARU_CAM_BUS, 8, .check_relay = true},  // an open seatbelt cancels cruise
      {MSG_SUBARU_ES_LKAS_Alert, SUBARU_MAIN_BUS, 8, .check_relay = true},
      {MSG_SUBARU_Throttle, SUBARU_CAM_BUS, 8, .check_relay = true, .disable_static_blocking = true},
    };
    static const RxCheck subaru_lkas_angle_rx_checks[] = {
      SUBARU_LKAS_ANGLE_RX_CHECKS(SUBARU_MAIN_BUS, SUBARU_CAM_BUS)
    };
    static const RxCheck subaru_lkas_angle_gen2_rx_checks[] = {
      SUBARU_LKAS_ANGLE_RX_CHECKS(SUBARU_ALT_BUS, SUBARU_ALT_BUS)
    };
    static const RxCheck subaru_lkas_angle_gen2_sng_rx_checks[] = {
      SUBARU_LKAS_ANGLE_RX_CHECKS(SUBARU_ALT_BUS, SUBARU_ALT_BUS)
      {.msg = {{MSG_SUBARU_ES_Distance, SUBARU_ALT_BUS, 8, 20U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{MSG_SUBARU_ES_DashStatus, SUBARU_CAM_BUS, 8, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    };
    if (safety_setup.subaru_sng) {
      ret = BUILD_SAFETY_CFG(subaru_lkas_angle_gen2_sng_rx_checks, SUBARU_LKAS_ANGLE_GEN2_ALERT_SNG_TX_MSGS);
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

static bool subaru_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;
  if (safety_setup.subaru_sng && (bus_num == (int)SUBARU_MAIN_BUS) && (addr == (int)MSG_SUBARU_Throttle)) {
    uint32_t elapsed = safety_get_ts_elapsed(safety_ts, safety.subaru_sng_tx_ts);
    if ((safety.subaru_sng_tx_ts != 0U) && (elapsed < SUBARU_SNG_TX_LEASE_US) && !safety.gas_pressed && !safety.brake_pressed) {
      block_msg = true;
    }
  }
  return block_msg;
}

static const safety_hooks subaru_hooks = {
  .init = subaru_init,
  .rx = subaru_rx_hook,
  .tx = subaru_tx_hook,
  .fwd = subaru_fwd_hook,
  .get_counter = subaru_get_counter,
  .get_checksum = subaru_get_checksum,
  .compute_checksum = subaru_compute_checksum,
};

#endif  // SAFETY_MODES_SUBARU_H
