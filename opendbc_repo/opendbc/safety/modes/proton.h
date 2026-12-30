#pragma once

#include "opendbc/safety/declarations.h"


#define PROTON_ACC_CMD         0x1A1U  // 417
#define PROTON_ADAS_LKAS       0x1B0U  // 432
#define PROTON_ACC_BUTTONS     0x283U  // 643
#define PROTON_PCM_BUTTONS     0x1A3U  // 419
#define PROTON_GAS_PEDAL       0x084U  // 132
#define PROTON_PARKING_BRAKE   0x125U  // 293
#define PROTON_WHEEL_SPEED     0x122U  // 290
#define PROTON_STEERING_TORQUE 0x150U  // 336
#define PROTON_MAX_STEER_SEEN  599

#define PROTON_ACC_TX_BLOCK_MAX 3U
// ~100 ms at nominal 50 Hz ACC_CMD before treating stock cruise as disengaged (avoids brief bus glitches).
#define PROTON_PCM_DISENGAGE_FRAMES 5U

// safety_param bits (match opendbc.car.proton.values.ProtonSafetyFlags)
#define PROTON_SAFETY_PARAM_STOCK_ACC 1U
#define PROTON_SAFETY_PARAM_IGNORE_IGNITION_LINE 2U

static uint8_t proton_get_counter(const CANPacket_t *msg) {
  uint8_t counter = 0U;
  if (msg->addr == PROTON_ACC_CMD) {
    counter = msg->data[5] & 0xFU;
  } else if (msg->addr == PROTON_ADAS_LKAS) {
    counter = msg->data[6] & 0xFU;
  } else if (msg->addr == PROTON_PCM_BUTTONS) {
    counter = msg->data[6] & 0xFU;
  } else {
    /* no action */
  }
  return counter;
}

static uint32_t proton_get_checksum(const CANPacket_t *msg) {
  return msg->data[7];
}

static uint32_t proton_compute_checksum(const CANPacket_t *msg) {
  static const uint8_t PROTON_CRC8_LUT_8H2F[256] = {
      0U, 47U, 94U,113U,188U,147U,226U,205U, 87U,120U,  9U, 38U,235U,196U,181U,154U,
    174U,129U,240U,223U, 18U, 61U, 76U, 99U,249U,214U,167U,136U, 69U,106U, 27U, 52U,
    115U, 92U, 45U,  2U,207U,224U,145U,190U, 36U, 11U,122U, 85U,152U,183U,198U,233U,
    221U,242U,131U,172U, 97U, 78U, 63U, 16U,138U,165U,212U,251U, 54U, 25U,104U, 71U,
    230U,201U,184U,151U, 90U,117U,  4U, 43U,177U,158U,239U,192U, 13U, 34U, 83U,124U,
     72U,103U, 22U, 57U,244U,219U,170U,133U, 31U, 48U, 65U,110U,163U,140U,253U,210U,
    149U,186U,203U,228U, 41U,  6U,119U, 88U,194U,237U,156U,179U,126U, 81U, 32U, 15U,
     59U, 20U,101U, 74U,135U,168U,217U,246U,108U, 67U, 50U, 29U,208U,255U,142U,161U,
    227U,204U,189U,146U, 95U,112U,  1U, 46U,180U,155U,234U,197U,  8U, 39U, 86U,121U,
     77U, 98U, 19U, 60U,241U,222U,175U,128U, 26U, 53U, 68U,107U,166U,137U,248U,215U,
    144U,191U,206U,225U, 44U,  3U,114U, 93U,199U,232U,153U,182U,123U, 84U, 37U, 10U,
     62U, 17U, 96U, 79U,130U,173U,220U,243U,105U, 70U, 55U, 24U,213U,250U,139U,164U,
      5U, 42U, 91U,116U,185U,150U,231U,200U, 82U,125U, 12U, 35U,238U,193U,176U,159U,
    171U,132U,245U,218U, 23U, 56U, 73U,102U,252U,211U,162U,141U, 64U,111U, 30U, 49U,
    118U, 89U, 40U,  7U,202U,229U,148U,187U, 33U, 14U,127U, 80U,157U,178U,195U,236U,
    216U,247U,134U,169U,100U, 75U, 58U, 21U,143U,160U,209U,254U, 51U, 28U,109U, 66U,
  };
  int len = GET_LEN(msg);
  uint8_t crc = 0xFFU;
  for (int i = 0; i < (len - 1); i++) {
    crc ^= msg->data[i];
    crc = PROTON_CRC8_LUT_8H2F[crc];
  }
  return (uint8_t)(crc ^ 0xFFU);
}

static void proton_rx_hook(const CANPacket_t *msg) {
  const int bus = (int)msg->bus;
  const int addr = (int)msg->addr;

  if ((bus == 0) && (addr == (int)PROTON_GAS_PEDAL)) {
    // Match carstate: GAS_PEDAL.APPS_1 > 0.01 (scale 0.004).
    safety.gas_pressed = (msg->data[2] > 2U);
  }
  if ((bus == 0) && (addr == (int)PROTON_PARKING_BRAKE)) {
    safety.brake_pressed = GET_BIT(msg, 1U);  // PARKING_BRAKE.BRAKE_PRESSED
  }

  if ((bus == 0) && (addr == (int)PROTON_WHEEL_SPEED) && (GET_LEN(msg) >= 4U)) {
    // WHEELSPEED_F/B 7|16@0+ and 23|16@0+ (kph); match carstate parse_wheel_speeds + standstill vEgoRaw < 0.01.
    const uint16_t wf = (uint16_t)(((uint16_t)msg->data[0] << 8U) | msg->data[1]);
    const uint16_t wb = (uint16_t)(((uint16_t)msg->data[2] << 8U) | msg->data[3]);
    const float speed = ((float)wf + (float)wf + (float)wb + (float)wb) * 0.007f * KPH_TO_MS * 0.25f;
    safety.vehicle_moving = speed >= 0.01f;
    UPDATE_VEHICLE_SPEED(speed);
  }

  // Driver input path for enable/cancel semantics.
  if ((bus == 0) && (addr == (int)PROTON_ACC_BUTTONS)) {
    bool res_btn = GET_BIT(msg, 3U);      // RES_BUTTON
    bool set_btn = GET_BIT(msg, 4U);      // SET_BUTTON
    bool cancel_btn = GET_BIT(msg, 15U);  // CRUISE_BTN

    if (res_btn || set_btn) {
      enter_controls();
    }
    if (cancel_btn) {
      exit_controls();
    }
  }

  // Stock cruise from ACC_REQ / STANDSTILL_REQ; debounce disengage after we have seen stock engaged
  // so brief drops do not clear controls_allowed.
  if ((bus == 2) && (addr == (int)PROTON_ACC_CMD)) {
    bool stock_engaged = GET_BIT(msg, 36U) || GET_BIT(msg, 38U);  // ACC_REQ || STANDSTILL_REQ
    if (stock_engaged) {
      safety.proton_pcm_saw_stock_engaged = true;
      safety.proton_pcm_stock_off_count = 0U;
    } else if (safety.proton_pcm_saw_stock_engaged && (safety.proton_pcm_stock_off_count < 255U)) {
      safety.proton_pcm_stock_off_count++;
    } else {
      /* no action */
    }

    bool pcm_engaged =
      stock_engaged ||
      (safety.proton_pcm_saw_stock_engaged && (safety.proton_pcm_stock_off_count < PROTON_PCM_DISENGAGE_FRAMES));
    pcm_cruise_check(pcm_engaged);
  }
}

static bool proton_tx_hook(const CANPacket_t *msg) {
  bool violation = false;
  const int addr = (int)msg->addr;

  if (addr == (int)PROTON_ADAS_LKAS) {
    bool steer_req = GET_BIT(msg, 12U);    // LKAS_ENGAGED1
    bool line_active = GET_BIT(msg, 25U);  // LKAS_LINE_ACTIVE
    if (steer_req != line_active) {
      violation = true;
    }

    // When steer request is inactive, command must be zero.
    uint32_t steer_cmd = (GET_BYTES_LE(msg, 4, 2) >> 5) & 0x7FFU;  // STEER_CMD
    if (!steer_req && (steer_cmd != 0U)) {
      violation = true;
    }

    if (steer_cmd > (uint32_t)PROTON_MAX_STEER_SEEN) {
      violation = true;
    }

    // After device sends LKAS, block camera LKA for one short step (stops both sources clashing).
    safety.proton_lka_tx_block_frames = PROTON_ACC_TX_BLOCK_MAX;
  }

  if (addr == (int)PROTON_ACC_CMD) {
    bool acc_req = GET_BIT(msg, 36U);         // ACC_REQ
    bool cruise_disabled = GET_BIT(msg, 12U); // CRUISE_DISABLED

    if (acc_req && cruise_disabled) {
      violation = true;
    }

    // After device sends ACC_CMD, block camera ACC for one short step (stops both sources clashing).
    safety.proton_acc_tx_block_frames = PROTON_ACC_TX_BLOCK_MAX;
  }

  if (addr == (int)PROTON_STEERING_TORQUE) {
    safety.proton_tq_tx_block_frames = PROTON_ACC_TX_BLOCK_MAX;
  }

  return !violation;
}

static bool proton_fwd_hook(int bus_num, int addr) {
  bool block = false;

  if (bus_num == 0) {
    bool is_tq_msg = (addr == (int)PROTON_STEERING_TORQUE) && (safety.proton_tq_tx_block_frames > 0U);
    if (is_tq_msg) {
      safety.proton_tq_tx_block_frames--;
    }
    block = is_tq_msg;
  } else if (bus_num == 2) {
    // Block camera LKA only for the brief window after device LKAS transmit; then allow stock again.
    bool is_lka_msg = (addr == (int)PROTON_ADAS_LKAS) && (safety.proton_lka_tx_block_frames > 0U);
    if ((addr == (int)PROTON_ADAS_LKAS) && (safety.proton_lka_tx_block_frames > 0U)) {
      safety.proton_lka_tx_block_frames--;
    }
    // Block camera ACC only for the brief window after device ACC_CMD transmit; then allow stock again.
    bool is_acc_msg = (addr == (int)PROTON_ACC_CMD) && (safety.proton_acc_tx_block_frames > 0U);
    if ((addr == (int)PROTON_ACC_CMD) && (safety.proton_acc_tx_block_frames > 0U)) {
      safety.proton_acc_tx_block_frames--;
    }
    block = is_lka_msg || is_acc_msg;
  } else {
    /* no action */
  }
  return block;
}

static safety_config proton_init(uint16_t param) {
  safety_setup.ignore_ignition_line = ((param & PROTON_SAFETY_PARAM_IGNORE_IGNITION_LINE) != 0U);
  // Sticky copies PROTON_SAFETY_PARAM_IGNORE_IGNITION_LINE for SOM bootkick after SILENT clears ignore_ignition_line on powered panda.
  safety_setup.ignore_ignition_line_sticky = safety_setup.ignore_ignition_line;
  safety.proton_acc_tx_block_frames = 0U;
  safety.proton_lka_tx_block_frames = 0U;
  safety.proton_tq_tx_block_frames = 0U;
  safety.proton_pcm_stock_off_count = 0U;
  safety.proton_pcm_saw_stock_engaged = false;
  exit_controls();

  static const CanMsg PROTON_TX_MSGS[] = {
    {PROTON_ADAS_LKAS, 0, 8, .check_relay = true, .disable_static_blocking = true},
    {PROTON_ACC_CMD, 0, 8, .check_relay = true, .disable_static_blocking = true},
    {PROTON_ACC_BUTTONS, 2, 8, .check_relay = false},
    {PROTON_STEERING_TORQUE, 2, 8, .check_relay = false},
  };

  static const RxCheck proton_rx_checks[] = {
    // Core control path.
    {.msg = {{PROTON_ACC_CMD, 2, 8, 40U, .max_counter = 15U, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{PROTON_ADAS_LKAS, 2, 8, 40U, .max_counter = 15U, .ignore_quality_flag = true}, {0}, {0}}},

    // Button frames can be irregular; use the openpilot 1.0 minimum liveness frequency (1 s timeout).
    {.msg = {{PROTON_ACC_BUTTONS, 0, 8, 10U, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{PROTON_PCM_BUTTONS, 2, 8, 10U, .max_counter = 15U, .ignore_quality_flag = true}, {0}, {0}}},

    // Additional liveness anchors used by control state.
    {.msg = {{PROTON_GAS_PEDAL, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{PROTON_PARKING_BRAKE, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{PROTON_WHEEL_SPEED, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  };

  return BUILD_SAFETY_CFG(proton_rx_checks, PROTON_TX_MSGS);
}

const safety_hooks proton_hooks = {
  .init = proton_init,
  .rx = proton_rx_hook,
  .tx = proton_tx_hook,
  .fwd = proton_fwd_hook,
  .get_counter = proton_get_counter,
  .get_checksum = proton_get_checksum,
  .compute_checksum = proton_compute_checksum,
};