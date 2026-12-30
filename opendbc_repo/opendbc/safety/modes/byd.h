#ifndef SAFETY_MODES_BYD_H
#define SAFETY_MODES_BYD_H

#include "opendbc/safety/declarations.h"

static uint8_t byd_get_counter(const CANPacket_t *msg) {
  // Speed uses the high nibble; cruise status uses the low nibble.
  return (msg->addr == 0x1F0U) ? (msg->data[6] >> 4) : (msg->data[6] & 0xFU);
}

static uint32_t byd_get_checksum(const CANPacket_t *msg) {
  return msg->data[7];
}

static uint32_t byd_compute_checksum(const CANPacket_t *msg) {
  uint8_t sum = 0;
  for (int i = 0; i < 7; i++) {
    sum += msg->data[i];
  }
  return 0xFFU - (uint32_t)sum;
}


#define BYD_STEERING_MODULE_ADAS 0x1E2U
#define BYD_ACC_MPC_STATE        0x316U
#define BYD_ACC_EPS_STATE        0x318U
#define BYD_ACC_CMD              0x32EU
#define BYD_PCM_BUTTONS          0x3B0U
#define BYD_STEERING_TORQUE      0x1FCU
#define BYD_STEER_ANGLE          287U
#define BYD_DRIVE_STATE          578U
#define BYD_PEDAL                834U
#define BYD_PCM_STOCK            944U
#define BYD_ACC_HUD_CAM          813U
#define BYD_ACC_CMD_CAM          814U
#define BYD_WHEEL_SPEED_PACKED   496U
#define BYD_WHEEL_SPEED_SEALION8 290U
// CarState uses the same threshold before wheel-speed calibration.
#define BYD_VEHICLE_MOVING_THRSLD 0.01f

#define BYD_RX_OPTS .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .max_counter = 0U

#define BYD_RX_LINE(ADDR, BUS, LEN, HZ) \
  {.msg = {{(ADDR), (BUS), (LEN), (HZ), BYD_RX_OPTS}, {0}, {0}}}

static void byd_pcm_cruise_from_hud_nibble(const CANPacket_t *msg) {
  const uint8_t state = (uint8_t)((msg->data[5] >> 4U) & 0xFU);
  const bool engaged = (state == 3U) || (state == 5U) || (state == 6U) || (state == 7U);
  safety.byd_cruise_engaged = engaged;
  pcm_cruise_check(engaged);
}

static void byd_pcm_cruise_from_hud_acc_state(const CANPacket_t *msg) {
  const uint8_t acc_state = (uint8_t)((msg->data[2] >> 3U) & 0x7U);
  const bool engaged = (acc_state == 3U) || (acc_state == 5U);
  safety.byd_cruise_engaged = engaged;
  pcm_cruise_check(engaged);
}

static void byd_update_pedal_gas_brake(const CANPacket_t *msg) {
  safety.gas_pressed = msg->data[0] > 0U;
  safety.byd_pedal_brake_pressed = msg->data[1] > 1U;
  safety.brake_pressed = safety.byd_drive_brake_pressed || safety.byd_pedal_brake_pressed;
}

static void byd_update_drive_state(const CANPacket_t *msg) {
  if (!safety.byd_pedal_gas) {
    safety.gas_pressed = ((msg->data[3] & 0x7FU) > 0U);
  }
  safety.byd_drive_brake_pressed = ((msg->data[4] >> 5U) & 1U) != 0U;
  safety.brake_pressed = safety.byd_drive_brake_pressed || (safety.byd_pedal_gas && safety.byd_pedal_brake_pressed);
}

static void byd_update_wheel_speed_sealion8(const CANPacket_t *msg) {
  const uint16_t fl_raw = (uint16_t)(GET_BYTES_LE(msg, 0, 2) & 0xFFFFU);
  const uint16_t fr_raw = (uint16_t)(GET_BYTES_LE(msg, 2, 2) & 0xFFFFU);
  const uint16_t bl_raw = (uint16_t)(GET_BYTES_LE(msg, 4, 2) & 0xFFFFU);
  const uint16_t br_raw = (uint16_t)(GET_BYTES_LE(msg, 6, 2) & 0xFFFFU);
  const uint32_t speed_raw_sum = (uint32_t)fl_raw + (uint32_t)fr_raw + (uint32_t)bl_raw + (uint32_t)br_raw;
  const float speed = ((float)speed_raw_sum / 4.0f) * 0.1f * (1.0f / 3.6f);
  safety.vehicle_moving = speed >= BYD_VEHICLE_MOVING_THRSLD;
  UPDATE_VEHICLE_SPEED(speed);
}

static void byd_update_wheel_speed_clean(const CANPacket_t *msg) {
  const uint16_t speed_kph_raw = (uint16_t)(GET_BYTES_LE(msg, 0, 2) & 0xFFFFU);
  const float speed = (float)speed_kph_raw * 0.1f * (1.0f / 3.6f);
  safety.vehicle_moving = speed >= BYD_VEHICLE_MOVING_THRSLD;
  UPDATE_VEHICLE_SPEED(speed);
}

static void byd_update_wheel_speed_packed(const CANPacket_t *msg) {
  const uint64_t bits = GET_BYTES_64_LE(msg, 0, 8);
  const uint16_t fl_raw = (uint16_t)(bits & 0xFFFU);
  const uint16_t fr_raw = (uint16_t)((bits >> 16) & 0xFFFU);
  const uint16_t bl_raw = (uint16_t)((bits >> 28) & 0xFFFU);
  const uint16_t br_raw = (uint16_t)((bits >> 40) & 0xFFFU);
  const float speed = ((float)fl_raw + (float)fr_raw + (float)bl_raw + (float)br_raw) * 0.1f * (1.0f / 3.6f) * 0.25f;
  safety.vehicle_moving = speed >= BYD_VEHICLE_MOVING_THRSLD;
  UPDATE_VEHICLE_SPEED(speed * safety.byd_packed_wheel_speed_factor);
}

static void byd_rx_hook(const CANPacket_t *msg) {
  const int bus = (int)msg->bus;
  const int addr = (int)msg->addr;

  if (bus == 0) {
    if (addr == (int)BYD_STEER_ANGLE) {
      const uint32_t angle_meas_raw = GET_BYTES_LE(msg, 0, 2) & 0xFFFFU;
      update_sample(&safety.angle_meas, to_signed((int)angle_meas_raw, 16));
    }

    if (safety.byd_pedal_gas && (addr == (int)BYD_PEDAL)) {
      byd_update_pedal_gas_brake(msg);
    }
    if (addr == (int)BYD_DRIVE_STATE) {
      byd_update_drive_state(msg);
    }

    if (safety.byd_sealion8_dmi && (addr == (int)BYD_WHEEL_SPEED_SEALION8)) {
      byd_update_wheel_speed_sealion8(msg);
    } else if (!safety.byd_sealion8_dmi && (addr == (int)BYD_WHEEL_SPEED_PACKED)) {
      if (safety.byd_steering_torque_spoof) {
        byd_update_wheel_speed_packed(msg);
      } else {
        byd_update_wheel_speed_clean(msg);
      }
    } else {
      /* no action */
    }

    if (safety.byd_mpc_lka_engage && (addr == (int)BYD_ACC_EPS_STATE)) {
      const uint32_t torque_high = msg->data[2] & 0x0FU;
      const uint32_t torque_low = msg->data[1];
      const uint32_t torque_raw = (torque_high << 8U) | torque_low;
      update_sample(&safety.torque_meas, to_signed((int)torque_raw, 12));
    }

    if (addr == (int)BYD_PCM_STOCK) {
      const bool set_pressed = (((msg->data[0] >> 3U) & 1U) != 0U);
      const bool res_pressed = (((msg->data[0] >> 4U) & 1U) != 0U);
      const bool icc_pressed = (((msg->data[0] >> 6U) & 1U) != 0U);
      const bool acc_pressed = (((msg->data[2] >> 3U) & 1U) != 0U);
      const bool cancel_pressed = (((msg->data[2] >> 3U) & 1U) != 0U);
      if (set_pressed || res_pressed || icc_pressed || acc_pressed) {
        enter_controls();
      }
      if (cancel_pressed) {
        exit_controls();
      }
    }
  }

  if (safety.byd_sealion8_dmi) {
    if ((bus == 0) && (addr == (int)BYD_ACC_HUD_CAM)) {
      byd_pcm_cruise_from_hud_nibble(msg);
    }
  } else if (safety.byd_mpc_lka_engage) {
    if ((bus == 0) && (addr == (int)BYD_ACC_HUD_CAM)) {
      byd_pcm_cruise_from_hud_acc_state(msg);
    }
  } else if (safety.byd_alt_engage) {
    if (addr == (int)BYD_ACC_HUD_CAM) {
      byd_pcm_cruise_from_hud_nibble(msg);
    }
  } else {
    if (addr == (int)BYD_ACC_HUD_CAM) {
      byd_pcm_cruise_from_hud_acc_state(msg);
    } else if (addr == (int)BYD_ACC_CMD_CAM) {
      const bool controllable = (msg->data[5] & 0x10U) != 0U;
      const bool requested = (msg->data[5] & 0x08U) != 0U;
      // Atto 3 can report controllable while cruise is only on standby.
      const bool engaged = controllable && (!safety.byd_pedal_gas ||
                           (!safety.brake_pressed && (requested || safety.cruise_engaged_prev)));
      pcm_cruise_check(engaged);
    } else {
      /* no action */
    }
  }

  if (safety.byd_relax_controls && safety.byd_cruise_engaged) {
    enter_controls();
  }
}

static bool byd_tx_pcm_buttons_violation(const CANPacket_t *msg) {
  const bool set_pressed = ((msg->data[0] >> 3U) & 1U) != 0U;
  const bool res_pressed = ((msg->data[0] >> 4U) & 1U) != 0U;
  const bool lkas_pressed = ((msg->data[0] >> 6U) & 1U) != 0U;
  const bool dec_distance_pressed = (msg->data[1] & 0x80U) != 0U;
  const bool inc_distance_pressed = (msg->data[2] & 0x01U) != 0U;
  const bool acc_on_pressed = ((msg->data[2] >> 3U) & 1U) != 0U;
  const bool cancel_only = acc_on_pressed && !set_pressed && !res_pressed && !lkas_pressed &&
                           !dec_distance_pressed && !inc_distance_pressed;
  return set_pressed || res_pressed || lkas_pressed || dec_distance_pressed || inc_distance_pressed ||
         (acc_on_pressed && !safety.byd_cruise_engaged && !(safety.byd_stock_long && cancel_only));
}

static bool byd_tx_hook(const CANPacket_t *msg) {
  const int addr = (int)msg->addr;
  const int bus = (int)msg->bus;
  bool violation = false;

  if (addr == (int)BYD_PCM_BUTTONS) {
    violation = byd_tx_pcm_buttons_violation(msg);
  } else if (safety.byd_mpc_lka_engage && (bus == 0) && (addr == (int)BYD_ACC_MPC_STATE)) {
    static const TorqueSteeringLimits BYD_MPC_LKA_STEERING_LIMITS = {
      .max_torque = 300,
      .max_rate_up = 9,
      .max_rate_down = 9,
      .max_torque_error = 80,
      .max_rt_delta = 113,
      .type = TorqueMotorLimited,
    };
    const uint32_t torque_high = msg->data[3] & 0x07U;
    const uint32_t torque_low = msg->data[2];
    const uint32_t torque_raw = (torque_high << 8U) | torque_low;
    const int desired_torque = to_signed((int)torque_raw, 11);
    const bool steer_req = ((msg->data[3] >> 4) & 1U) != 0U;
    violation = steer_torque_cmd_checks(desired_torque, steer_req, BYD_MPC_LKA_STEERING_LIMITS);
  } else if (addr == (int)BYD_STEERING_MODULE_ADAS) {
    const uint32_t desired_angle_raw = GET_BYTES_LE(msg, 3, 2) & 0xFFFFU;
    const int desired_angle = to_signed((int)desired_angle_raw, 16);
    const bool lka_active = ((msg->data[2] >> 5) & 1U) != 0U;
    static const AngleSteeringLimits BYD_STEERING_LIMITS = {
      .max_angle = 3900,
      .angle_deg_to_can = 10.f,
      .frequency = 50U,
    };
    static const AngleSteeringParams BYD_STEERING_PARAMS = {
      .slip_factor = -0.0006247065693306035f,
      .steer_ratio = 16.f,
      .wheelbase = 2.72f,
    };
    if (!lka_active && safety.byd_steering_torque_spoof) {
      // Camera LKA sends angle 0 when STEER_REQ is clear; do not require
      // inactive commands to track measured wheel angle (Seal 6 golden routes).
      violation = desired_angle != 0;
      safety.desired_angle_last = safety.angle_meas.values[0];
    } else {
      violation = steer_angle_cmd_checks_vm(desired_angle, lka_active, BYD_STEERING_LIMITS, BYD_STEERING_PARAMS);
    }
  } else if (addr == (int)BYD_ACC_CMD) {
    if (safety.byd_stock_long) {
      violation = true;
    } else {
      static const LongitudinalLimits BYD_LONG_LIMITS = {
        .max_accel = 135,
        .min_accel = 20,
        .inactive_accel = 100,
      };
      violation = longitudinal_accel_checks((int)msg->data[0], BYD_LONG_LIMITS);
    }
  } else {
    /* no action */
  }
  return !violation;
}

static bool byd_fwd_hook(int bus_num, int addr) {
  bool block = false;

  if (safety.byd_mpc_lka_engage) {
    if ((bus_num == 0) && (addr == (int)BYD_ACC_EPS_STATE)) {
      block = true;
    } else if ((bus_num == 2) && ((addr == (int)BYD_ACC_MPC_STATE) || (addr == (int)BYD_ACC_CMD))) {
      block = true;
    } else {
      /* no action */
    }
  } else if (bus_num == 0) {
    block = (addr == (int)BYD_STEERING_TORQUE) && safety.byd_steering_torque_spoof;
  } else if (bus_num == 2) {
    const bool is_lkas_msg = (addr == (int)BYD_STEERING_MODULE_ADAS) || (addr == (int)BYD_ACC_MPC_STATE);
    const bool is_acc_msg = (addr == (int)BYD_ACC_CMD);
    block = is_lkas_msg || (is_acc_msg && !safety.byd_stock_long && !safety.byd_sealion8_dmi);
  } else {
    /* no action */
  }
  return block;
}

static void byd_reset_param_flags(void) {
  safety.byd_alt_engage = false;
  safety.byd_steering_torque_spoof = false;
  safety.byd_mpc_lka_engage = false;
  safety.byd_relax_controls = false;
  safety.byd_stock_long = false;
  safety.byd_sealion8_dmi = false;
  safety.byd_pedal_gas = false;
  safety.byd_cruise_engaged = false;
}

#define BYD_TX_STEER {0x1E2, 0, 8, .check_relay = true}
#define BYD_TX_LKAS {0x316, 0, 8, .check_relay = true}
#define BYD_TX_ACC {0x32E, 0, 8, .check_relay = false}
#define BYD_TX_PT_BUTTONS {0x3B0, 0, 8, .check_relay = false}
#define BYD_TX_CAM_BUTTONS {0x3B0, 2, 8, .check_relay = false}
#define BYD_TX_CAM_TORQUE {0x1FC, 2, 8, .check_relay = false}

static safety_config byd_init(uint16_t param) {
  byd_reset_param_flags();

  static const CanMsg BYD_TX_MSGS[] = {
    BYD_TX_STEER, BYD_TX_LKAS, BYD_TX_ACC, BYD_TX_PT_BUTTONS, BYD_TX_CAM_BUTTONS, BYD_TX_CAM_TORQUE,
  };
  static const CanMsg BYD_TX_MSGS_NO_TORQUE_SPOOF[] = {
    BYD_TX_STEER, BYD_TX_LKAS, BYD_TX_ACC, BYD_TX_PT_BUTTONS,
  };
  static const CanMsg BYD_TX_MSGS_STOCK_LONG[] = {
    BYD_TX_STEER, BYD_TX_LKAS, BYD_TX_PT_BUTTONS, BYD_TX_CAM_BUTTONS, BYD_TX_CAM_TORQUE,
  };
  static const CanMsg BYD_TX_MSGS_SEALION8_DMI[] = {
    BYD_TX_STEER, BYD_TX_LKAS, BYD_TX_ACC, BYD_TX_PT_BUTTONS, BYD_TX_CAM_TORQUE,
  };
  static const CanMsg BYD_MPC_LKA_TX_MSGS[] = {
    BYD_TX_LKAS,
    {0x318, 2, 8, .check_relay = false},
  };

  static const RxCheck byd_rx_checks[] = {
    BYD_RX_LINE(287, 0, 5, 100U),
    BYD_RX_LINE(496, 0, 8, 50U),
    BYD_RX_LINE(508, 0, 8, 50U),
    BYD_RX_LINE(834, 0, 8, 50U),
    BYD_RX_LINE(578, 0, 8, 50U),
    BYD_RX_LINE(944, 0, 8, 20U),
    BYD_RX_LINE(813, 2, 8, 50U),
    BYD_RX_LINE(814, 2, 8, 50U),
  };

  static const RxCheck byd_rx_checks_sealion8_dmi[] = {
    BYD_RX_LINE(287, 0, 5, 100U),
    BYD_RX_LINE(290, 0, 8, 50U),
    BYD_RX_LINE(508, 0, 8, 50U),
    BYD_RX_LINE(834, 0, 8, 50U),
    BYD_RX_LINE(944, 0, 8, 20U),
    BYD_RX_LINE(813, 0, 8, 50U),
  };

  static const RxCheck byd_rx_checks_mpc_lka[] = {
    BYD_RX_LINE(287, 0, 5, 100U),
    BYD_RX_LINE(496, 0, 8, 50U),
    BYD_RX_LINE(834, 0, 8, 50U),
    BYD_RX_LINE(944, 0, 8, 20U),
    BYD_RX_LINE(792, 0, 8, 50U),
    BYD_RX_LINE(813, 0, 8, 50U),
    BYD_RX_LINE(790, 2, 8, 50U),
  };

  safety_config cfg = BUILD_SAFETY_CFG(byd_rx_checks, BYD_TX_MSGS_NO_TORQUE_SPOOF);

  // Match the physical wheel speed calibration in the BYD camera LKA profiles.
  safety.byd_packed_wheel_speed_factor = 1.0f;
  if (param == 2U) {
    safety.byd_packed_wheel_speed_factor = 0.6336f;
  } else if ((param == 1U) || (param == 3U) || (param == 7U)) {
    safety.byd_packed_wheel_speed_factor = 0.66f;
  }

  if (param == 1U) {
    safety.byd_steering_torque_spoof = true;
    safety.byd_pedal_gas = true;
    cfg = BUILD_SAFETY_CFG(byd_rx_checks, BYD_TX_MSGS);
  } else if (param == 2U) {
    safety.byd_alt_engage = true;
    safety.byd_steering_torque_spoof = true;
    safety.byd_pedal_gas = true;
    safety.byd_relax_controls = true;
    safety.byd_stock_long = true;
    cfg = BUILD_SAFETY_CFG(byd_rx_checks, BYD_TX_MSGS_STOCK_LONG);
  } else if ((param == 3U) || (param == 7U)) {
    safety.byd_alt_engage = true;
    safety.byd_steering_torque_spoof = true;
    safety.byd_pedal_gas = true;
    cfg = BUILD_SAFETY_CFG(byd_rx_checks, BYD_TX_MSGS);
  } else if (param == 5U) {
    safety.byd_alt_engage = true;
    safety.byd_steering_torque_spoof = true;
    safety.byd_stock_long = true;
    cfg = BUILD_SAFETY_CFG(byd_rx_checks, BYD_TX_MSGS_STOCK_LONG);
  } else if (param == 6U) {
    safety.byd_sealion8_dmi = true;
    safety.byd_steering_torque_spoof = true;
    cfg = BUILD_SAFETY_CFG(byd_rx_checks_sealion8_dmi, BYD_TX_MSGS_SEALION8_DMI);
  } else if (param == 4U) {
    safety.byd_mpc_lka_engage = true;
    safety.byd_relax_controls = true;
    cfg = BUILD_SAFETY_CFG(byd_rx_checks_mpc_lka, BYD_MPC_LKA_TX_MSGS);
  } else {
    /* no action */
  }
  return cfg;
}



const safety_hooks byd_hooks = {
  .init = byd_init,
  .rx = byd_rx_hook,
  .tx = byd_tx_hook,
  .fwd = byd_fwd_hook,
  .get_counter = byd_get_counter,
  .get_checksum = byd_get_checksum,
  .compute_checksum = byd_compute_checksum,
};

#endif  // SAFETY_MODES_BYD_H
