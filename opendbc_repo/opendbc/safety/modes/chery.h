#pragma once

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/longitudinal.h"
#include "opendbc/safety/modes/defaults.h"

// Chery (Jaecoo J7 PHEV, etc.) — TX whitelist for LANE_KEEP; cruise engagement gates safety.controls_allowed
// via HUD on camera bus (matches chery_general_pt.dbc + CarState cruise parsing).
#define CHERY_LANE_KEEP    0x345U
#define CHERY_TIGGO22_LK   0x220U
#define CHERY_STEER_STATUS 0x307U  // STEER_STATUS — Tiggo 2022-24 cam->PT drop + PT spoof
#define CHERY_LKAS_INFO    0x394U
#define CHERY_HUD          0x387U
#define CHERY_LKA_STATUS   0x3A5U  // Tiggo 2022-24 ACC enable (TIGGO_8_ACC_ENABLE)
#define CHERY_TIGGO22_METER 0x305U  // Tiggo 2022-24 cluster SET_SPEED / DISTANCE_BAR
#define CHERY_PCM_BUTTONS  0x360U
#define CHERY_OMODA_SAFETY_PARAM          1U
#define CHERY_OMODA_NO_TORQUE_SPOOF_PARAM 2U
#define CHERY_ICAUR_SAFETY_PARAM          4U
#define CHERY_NATIVE_HUD_FWD_PARAM        8U
#define CHERY_TIGGO22_SAFETY_PARAM       16U  // HUD on bus 1 (2022-24), 0x220 LKAS on bus 2
#define CHERY_JETOUR_SAFETY_PARAM        32U
#define CHERY_T1_PT107                   0x107U
#define CHERY_T1_PT160                   0x160U
#define CHERY_T1_ACC                     0x3A2U
#define CHERY_T1_ACC_WIN                 60000U
#define CHERY_T1_ANGLE_ZERO                7801
#define CHERY_T1_ANGLE_STEP                60
#define CHERY_T1_ANGLE_START              250

static int chery_t1_angle(const CANPacket_t *msg) {
  const uint32_t raw = ((uint32_t)msg->data[0] << 6U) | ((uint32_t)msg->data[1] >> 2U);
  return (int)raw - CHERY_T1_ANGLE_ZERO;
}

static bool chery_t1_steering_ok(int ang) {
  static const AngleSteeringLimits limits = {.max_angle = 3600, .angle_deg_to_can = 10.0f, .frequency = 50U};
  static const struct lookup_t speed_limits = {{4.4444f, 5.5556f, 6.9444f}, {360.0f, 250.0f, 160.0f}};
  static const struct lookup_t high_speed_limits = {{6.9444f, 8.3333f, 8.3333f}, {160.0f, 120.0f, 120.0f}};
  const float speed = ((float)safety.vehicle_speed.min / VEHICLE_SPEED_FACTOR) - 1.0f;
  const float max_angle = safety_interpolate((speed < 6.9444f) ? speed_limits : high_speed_limits, speed) * limits.angle_deg_to_can + 1.0f;
  const int max_raw = (int)max_angle;
  bool bad = !safety.controls_allowed || safety_max_limit_check(ang, max_raw, -max_raw);
  if (safety.chery_t1_lk_active) {
    bad = bad || safety_max_limit_check(ang, safety.desired_angle_last + CHERY_T1_ANGLE_STEP, safety.desired_angle_last - CHERY_T1_ANGLE_STEP);
  } else {
    bad = bad || safety_max_limit_check(ang, safety.angle_meas.max + CHERY_T1_ANGLE_START, safety.angle_meas.min - CHERY_T1_ANGLE_START);
  }
  const bool rt_bad = rt_angle_rate_limit_check(limits);
  bad = bad || rt_bad;
  safety.chery_t1_lk_active = !bad;
  safety.desired_angle_last = ang;
  return !bad;
}
// PT-side messages that carry driver-torque / steering-input info. We block them
// from forwarding to the camera bus *while safety.controls_allowed* (cruise engaged) and
// feed the camera our own spoofed copies instead, so the hands-on-wheel detector
// sees pinned "driver-on-wheel" torque values.
#define CHERY_EPS            0x1D3U  // DRIVER_TORQUE, STEERING_ANGLE — spoofed on bus 2
#define CHERY_WHEELSPEED_2   0x313U  // 787 — WHEEL_FL / WHEEL_FR for standstill pre-arm
#define CHERY_WHEELSPEED_1   0x316U  // 790 — WHEEL_BL / WHEEL_BR
#define CHERY_ICAUR_WHEELSPEED_A 0x222U  // 546 — iCaur FL/FR on PT bus 0
#define CHERY_GAS              0xFAU    // GAS_PEDAL_PRESSURE (Omoda / Tiggo PT)
#define CHERY_OMODA_BRAKE      0x2E9U   // Omoda/Tiggo brake pressure
#define CHERY_OMODA_BRAKE_RAW_MIN 5U
#define CHERY_OMODA_BRAKE_RAW_MAX 0x35U

static void chery_rx_hook(const CANPacket_t *msg) {
  if (safety_setup.chery_jetour_safety && (msg->bus == 0U)) {
    if ((msg->addr == CHERY_EPS) && (GET_LEN(msg) >= 2U)) {
      update_sample(&safety.angle_meas, chery_t1_angle(msg));
    }
    if ((msg->addr == CHERY_WHEELSPEED_2) && (GET_LEN(msg) >= 4U)) {
      const uint32_t fl = ((uint32_t)msg->data[0] << 8U) | msg->data[1];
      const uint32_t fr = ((uint32_t)msg->data[2] << 8U) | msg->data[3];
      const float speed = ((float)fl + (float)fr) * 0.5f * 0.01f * KPH_TO_MS;
      safety.chery_ws_fl_raw = (uint16_t)fl;
      safety.chery_ws_fr_raw = (uint16_t)fr;
      safety.chery_vehicle_stopped = (fl < 100U) && (fr < 100U);
      safety.vehicle_moving = speed > (0.01f / 0.891f);
      UPDATE_VEHICLE_SPEED(speed);
    }
  }
  // Tiggo 8 Pro 2022-24: match CarState — ACC enable is LKA_STATUS (0x3A5) on PT.
  // TIGGO_8_ACC_ENABLE flickers low at standstill while ACC still holds; latch for
  // pcm_cruise_check so safety.controls_allowed stays aligned with CarState cruise latch.
  if (safety_setup.chery_tiggo22_safety && (msg->addr == CHERY_TIGGO22_METER) &&
      (msg->bus == 0U) && (GET_LEN(msg) >= 4U)) {
    safety.chery_tiggo22_set_speed = msg->data[0];           // SET_SPEED 7|8@0+
    safety.chery_tiggo22_distance_bar = msg->data[2] & 0x3U;  // DISTANCE_BAR 17|2@0+
    if ((safety.chery_tiggo22_distance_bar == 3U) || (safety.chery_tiggo22_set_speed == 0U)) {
      safety.chery_tiggo22_acc_latched = false;
      pcm_cruise_check(false);
    }
  }

  if (safety_setup.chery_tiggo22_safety && (msg->addr == CHERY_LKA_STATUS) &&
      (msg->bus == 0U) && (GET_LEN(msg) >= 3U)) {
    const bool acc_enable_raw = ((msg->data[2] >> 4U) & 1U) != 0U;
    const bool acc_off_meter = (safety.chery_tiggo22_distance_bar == 3U);
    const bool real_disengage = acc_off_meter || (safety.chery_tiggo22_set_speed == 0U);
    bool acc_effective = acc_enable_raw;

    if (acc_enable_raw) {
      safety.chery_tiggo22_acc_latched = true;
    } else if (real_disengage) {
      safety.chery_tiggo22_acc_latched = false;
    } else if (safety.chery_vehicle_stopped && safety.chery_tiggo22_acc_latched) {
      acc_effective = true;
    } else if (!safety.chery_vehicle_stopped) {
      safety.chery_tiggo22_acc_latched = acc_enable_raw;
    } else {
      /* no action */
    }
    pcm_cruise_check(acc_effective);
  }

  if (!safety_setup.chery_tiggo22_safety && (msg->addr == CHERY_HUD) && (GET_LEN(msg) >= 5U)) {
    const bool hud_bus_ok = (msg->bus == 2U) || (safety_setup.chery_omoda_safety && (msg->bus == 0U));
    if (hud_bus_ok) {
      const uint8_t cruise_mode = (uint8_t)((msg->data[4] >> 2) & 0x7U);
      const uint8_t cruise_state = (uint8_t)(cruise_mode & 0x3U);
      const bool cruise_engaged = safety_setup.chery_jetour_safety ?
        ((cruise_mode == 3U) || (cruise_mode == 5U) || (cruise_mode == 6U) || (cruise_mode == 7U)) :
        (cruise_state == 3U);
      pcm_cruise_check(cruise_engaged);
    }
  }

  if (!safety_setup.chery_icaur_safety && !safety_setup.chery_jetour_safety && (msg->bus == 0U) && (GET_LEN(msg) >= 4U)) {
    if (msg->addr == CHERY_WHEELSPEED_2) {
      safety.chery_ws_fl_raw = (uint16_t)(((uint16_t)msg->data[0] << 8U) | msg->data[1]);
      safety.chery_ws_fr_raw = (uint16_t)(((uint16_t)msg->data[2] << 8U) | msg->data[3]);
      safety.chery_vehicle_stopped = (safety.chery_ws_fl_raw < 100U) && (safety.chery_ws_fr_raw < 100U);  // < 1 kph
    } else if (msg->addr == CHERY_WHEELSPEED_1) {
      safety.chery_ws_bl_raw = (uint16_t)(((uint16_t)msg->data[0] << 8U) | msg->data[1]);
      safety.chery_ws_br_raw = (uint16_t)(((uint16_t)msg->data[2] << 8U) | msg->data[3]);
    } else {
      /* no action */
    }
    if ((msg->addr == CHERY_WHEELSPEED_2) || (msg->addr == CHERY_WHEELSPEED_1)) {
      const float speed = ((float)safety.chery_ws_fl_raw + (float)safety.chery_ws_fr_raw +
                           (float)safety.chery_ws_bl_raw + (float)safety.chery_ws_br_raw) * 0.01f * KPH_TO_MS * 0.25f;
      safety.vehicle_moving = speed > (0.01f / 0.832f);
      UPDATE_VEHICLE_SPEED(speed);
    }
  }

  // iCaur: ICAUR_WHEELSPEED_A 0x222 — 13-bit motorola FL/FR (byteN + top5 of byteN+1).
  if (safety_setup.chery_icaur_safety && (msg->addr == CHERY_ICAUR_WHEELSPEED_A) && (msg->bus == 0U) && (GET_LEN(msg) >= 4U)) {
    const uint16_t fl = ((uint16_t)msg->data[0] << 5U) | ((uint16_t)msg->data[1] >> 3U);
    const uint16_t fr = ((uint16_t)msg->data[2] << 5U) | ((uint16_t)msg->data[3] >> 3U);
    safety.chery_vehicle_stopped = (fl < 480U) && (fr < 480U);  // ~ old 8-bit byte < 15
  }

  if ((msg->bus == 0U) && (GET_LEN(msg) >= 7U) && (msg->addr == CHERY_GAS) &&
      (safety_setup.chery_omoda_safety || safety_setup.chery_tiggo22_safety)) {
    // chery_general_pt.dbc: Tiggo/Omoda 0xFA byte6 bits 5-0, scale 0.01 — match carstate > 0.01.
    safety.gas_pressed = ((msg->data[6] & 0x3FU) > 1U);
  }

  if ((msg->bus == 0U) && (GET_LEN(msg) >= 3U) && (msg->addr == CHERY_OMODA_BRAKE) &&
      (safety_setup.chery_omoda_safety || safety_setup.chery_tiggo22_safety)) {
  // BRAKE_PRESSURE 16|8@1+ -> byte 2 raw; same thresholds as carstate OMODA_BRAKE_*.
    const uint8_t brake_raw = msg->data[2];
    safety.brake_pressed = (brake_raw > CHERY_OMODA_BRAKE_RAW_MIN) && (brake_raw <= CHERY_OMODA_BRAKE_RAW_MAX);
  }

  // PT EPS (0x1D3): mirror DBC STEERING_ANGLE (0.1, -780.1) for angle carstate tests.
  if (!safety_setup.chery_jetour_safety && (msg->addr == CHERY_EPS) && (msg->bus == 0U) && (GET_LEN(msg) >= 3U)) {
    const uint16_t angle_raw = (uint16_t)((GET_BYTES_BE(msg, 0, 2) >> 2) & 0x3FFFU);
    const int angle_meas_new = (int)angle_raw - 7801;  // STEERING_ANGLE scale 0.1, offset -780.1
    update_sample(&safety.angle_meas, angle_meas_new);
  }
}

static bool chery_cam_torque_spoof_active(void) {
  return safety.controls_allowed || safety.chery_vehicle_stopped;
}

#define CHERY_RX_LINE(addr, bus, len, freq) \
  {.msg = {{(addr), (bus), (len), (freq), .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}}

static safety_config chery_init(uint16_t param) {
  static const RxCheck chery_rx_checks_j7[] = {
    CHERY_RX_LINE(CHERY_HUD, 2U, 8U, 20U),
    CHERY_RX_LINE(CHERY_WHEELSPEED_2, 0U, 8U, 50U),
  };
  static const RxCheck chery_rx_checks_jetour[] = {
    CHERY_RX_LINE(CHERY_HUD, 2U, 8U, 20U),
    CHERY_RX_LINE(CHERY_WHEELSPEED_2, 0U, 8U, 50U),
    CHERY_RX_LINE(CHERY_EPS, 0U, 8U, 100U),
  };
  static const RxCheck chery_rx_checks_omoda[] = {
    CHERY_RX_LINE(CHERY_HUD, 0U, 8U, 20U),
    CHERY_RX_LINE(CHERY_WHEELSPEED_2, 0U, 8U, 50U),
    CHERY_RX_LINE(CHERY_WHEELSPEED_1, 0U, 8U, 50U),
    CHERY_RX_LINE(CHERY_EPS, 0U, 8U, 50U),
    CHERY_RX_LINE(CHERY_GAS, 0U, 8U, 50U),
    CHERY_RX_LINE(CHERY_OMODA_BRAKE, 0U, 8U, 50U),
  };
  static const RxCheck chery_rx_checks_icaur[] = {
    CHERY_RX_LINE(CHERY_HUD, 2U, 8U, 20U),
    CHERY_RX_LINE(CHERY_ICAUR_WHEELSPEED_A, 0U, 8U, 50U),
  };
  static const RxCheck chery_rx_checks_tiggo22[] = {
    // LKA_STATUS on PT gates safety.controls_allowed (must be in rx_checks or rx_hook never runs).
    CHERY_RX_LINE(CHERY_LKA_STATUS, 0U, 8U, 20U),
    CHERY_RX_LINE(CHERY_TIGGO22_METER, 0U, 8U, 20U),
    CHERY_RX_LINE(CHERY_WHEELSPEED_2, 0U, 8U, 50U),
    CHERY_RX_LINE(CHERY_WHEELSPEED_1, 0U, 8U, 50U),
    CHERY_RX_LINE(CHERY_GAS, 0U, 8U, 50U),
    CHERY_RX_LINE(CHERY_OMODA_BRAKE, 0U, 8U, 50U),
  };
  static const CanMsg CHERY_JETOUR_TX_MSGS[] = {
    {CHERY_LANE_KEEP, 0, 8, .check_relay = false},
    {CHERY_LKAS_INFO, 0, 8, .check_relay = false},
    {CHERY_LKAS_INFO, 2, 8, .check_relay = false},
    {CHERY_EPS, 2, 8, .check_relay = false},
    {CHERY_GAS, 2, 8, .check_relay = false},
    {CHERY_T1_PT107, 2, 32, .check_relay = false},
    {CHERY_T1_PT160, 2, 8, .check_relay = false},
    {CHERY_T1_ACC, 0, 8, .check_relay = false},
  };
  static const CanMsg CHERY_TX_MSGS[] = {
    {CHERY_LANE_KEEP, 0, 8, .check_relay = false},
    {CHERY_TIGGO22_LK, 0, 8, .check_relay = false},
    {CHERY_LKAS_INFO, 0, 8, .check_relay = false},
    {CHERY_LKAS_INFO, 2, 8, .check_relay = false},  // mirror our spoof to cam while we block PT->cam fwd
    {CHERY_HUD, 0, 8, .check_relay = false},
    {CHERY_STEER_STATUS, 0, 8, .check_relay = false},  // Tiggo 2022-24 PT keepalive while cam 0x307 is blocked
    {CHERY_EPS, 2, 8, .check_relay = false},  // EPS spoof on cam bus (DRIVER_TORQUE forced high)
    {CHERY_PCM_BUTTONS, 0, 6, .check_relay = false},
    {CHERY_PCM_BUTTONS, 2, 6, .check_relay = false},  // camera leg (panda doesn't forward our TX 0->2)
  };
  exit_controls();
  safety_setup.chery_omoda_safety = (param & CHERY_OMODA_SAFETY_PARAM) != 0U;
  safety_setup.chery_omoda_no_torque_spoof = (param & CHERY_OMODA_NO_TORQUE_SPOOF_PARAM) != 0U;
  safety_setup.chery_icaur_safety = (param & CHERY_ICAUR_SAFETY_PARAM) != 0U;
  safety_setup.chery_native_hud_fwd = (param & CHERY_NATIVE_HUD_FWD_PARAM) != 0U;
  safety_setup.chery_tiggo22_safety = (param & CHERY_TIGGO22_SAFETY_PARAM) != 0U;
  safety_setup.chery_jetour_safety = (param & CHERY_JETOUR_SAFETY_PARAM) != 0U;
  safety.chery_t1_acc_seen = false;
  safety.chery_t1_acc_ts = 0U;
  safety.chery_t1_gas_tap_seen = false;
  safety.chery_t1_gas_tap_ts = 0U;
  safety.chery_t1_gas_tap_win = 50000U;
  safety.chery_t1_lk_active = false;
  safety.chery_vehicle_stopped = true;
  safety.chery_tiggo22_acc_latched = false;
  safety.chery_tiggo22_set_speed = 0U;
  safety.chery_tiggo22_distance_bar = 3U;
  safety_config cfg = BUILD_SAFETY_CFG(chery_rx_checks_j7, CHERY_TX_MSGS);
  if (safety_setup.chery_jetour_safety) {
    cfg = BUILD_SAFETY_CFG(chery_rx_checks_jetour, CHERY_JETOUR_TX_MSGS);
  } else if (safety_setup.chery_omoda_safety) {
    cfg = BUILD_SAFETY_CFG(chery_rx_checks_omoda, CHERY_TX_MSGS);
  } else if (safety_setup.chery_icaur_safety) {
    cfg = BUILD_SAFETY_CFG(chery_rx_checks_icaur, CHERY_TX_MSGS);
  } else if (safety_setup.chery_tiggo22_safety) {
    cfg = BUILD_SAFETY_CFG(chery_rx_checks_tiggo22, CHERY_TX_MSGS);
  } else {
    /* Keep the default J7 configuration. */
  }
  return cfg;
}

static bool chery_tx_hook(const CANPacket_t *msg) {
  bool tx = true;
  if (safety_setup.chery_jetour_safety && (msg->addr == CHERY_LANE_KEEP) && (msg->bus == 0U)) {
    if ((msg->data[1] & 0x2U) != 0U) {
      tx = chery_t1_steering_ok(chery_t1_angle(msg));
    } else {
      safety.chery_t1_lk_active = false;
    }
  }
  if (safety_setup.chery_jetour_safety && (msg->bus == 2U) &&
      ((msg->addr == CHERY_GAS) || (msg->addr == CHERY_T1_PT107) || (msg->addr == CHERY_T1_PT160))) {
    tx = safety.controls_allowed && safety.chery_vehicle_stopped;
    if (tx) {
      safety.chery_t1_gas_tap_ts = safety_ts;
      if (msg->addr == CHERY_GAS) {
        safety.chery_t1_gas_tap_win = ((msg->data[7] & 0x80U) != 0U) ? 50000U : 15000U;
      }
      safety.chery_t1_gas_tap_seen = true;
    }
  }
  if (safety_setup.chery_jetour_safety && (msg->addr == CHERY_T1_ACC) && (msg->bus == 0U)) {
    const uint16_t acc_raw = (uint16_t)(((uint16_t)msg->data[0] << 3U) | ((uint16_t)msg->data[1] >> 5U));
    static const LongitudinalLimits CHERY_T1_LONG_LIMITS = {
      .max_accel = 1400,  // +2.0 m/s²
      .min_accel = 0,     // -5.0 m/s², including stock braking requests
      .inactive_accel = -1,  // No inactive value in the unsigned wire encoding.
    };
    tx = !longitudinal_accel_checks((int)acc_raw, CHERY_T1_LONG_LIMITS);
    if (tx) {
      safety.chery_t1_acc_ts = safety_ts;
      safety.chery_t1_acc_seen = true;
    }
  }
  return tx;
}

static bool chery_fwd_hook(int bus_num, int addr) {
  bool block = false;

  // cam -> PT: block frames we re-emit on PT ourselves. LKA_STATUS (0x3A5) is
  // left to forward — the cluster uses it for the LKA-engaged indicator and
  // blocking the whole frame caused a meter error in testing.
  if (bus_num == 2) {
    // Tiggo 2022-24: passthrough cam 0x220/0x307 when OP is not engaged.
    // While engaged, block so CarController can TX our LKAS / STEER_STATUS.
    if (safety_setup.chery_tiggo22_safety && ((addr == (int)CHERY_TIGGO22_LK) ||
                                 (addr == (int)CHERY_STEER_STATUS))) {
      block = safety.controls_allowed;
    } else if ((addr == (int)CHERY_T1_ACC) && safety_setup.chery_jetour_safety &&
               get_longitudinal_allowed() && safety.chery_t1_acc_seen &&
               (safety_get_ts_elapsed(safety_ts, safety.chery_t1_acc_ts) < CHERY_T1_ACC_WIN)) {
      block = true;
    } else if (addr == (int)CHERY_LANE_KEEP) {
      block = true;
    } else if ((addr == (int)CHERY_HUD) && !safety_setup.chery_omoda_safety &&
               !safety_setup.chery_icaur_safety && !safety_setup.chery_native_hud_fwd) {
      // Jaecoo: CarController re-emits a cleaned copy of the camera HUD on PT.
      block = true;
    } else if ((addr == (int)CHERY_LKAS_INFO) && !safety_setup.chery_omoda_no_torque_spoof) {
      block = true;
    } else {
      /* no action */
    }
  } else if (bus_num == 0) {
    // PT -> cam blocking gates our bus-2 torque spoof so the cam sees our copy.
    // EPS is blocked while spoof is active; LKAS_INFO only while cruise is engaged.
    if (safety_setup.chery_jetour_safety &&
        ((addr == (int)CHERY_GAS) || (addr == (int)CHERY_T1_PT107) || (addr == (int)CHERY_T1_PT160)) &&
        safety.chery_t1_gas_tap_seen &&
        (safety_get_ts_elapsed(safety_ts, safety.chery_t1_gas_tap_ts) < safety.chery_t1_gas_tap_win)) {
      block = true;
    } else if ((addr == (int)CHERY_EPS) && chery_cam_torque_spoof_active() &&
        !safety_setup.chery_omoda_no_torque_spoof) {
      block = true;
    } else if ((addr == (int)CHERY_LKAS_INFO) && safety.controls_allowed &&
               !safety_setup.chery_omoda_no_torque_spoof) {
      block = true;
    } else {
      /* no action */
    }
  } else {
    /* no action */
  }
  return block;
}

const safety_hooks chery_hooks = {
  .init = chery_init,
  .rx = chery_rx_hook,
  .tx = chery_tx_hook,
  .fwd = chery_fwd_hook,
};
