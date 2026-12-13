#pragma once

#include "opendbc/safety/declarations.h"

// FlexRay box <-> comma CAN-FD link

#define FLEXRAY_BOX_HEARTBEAT       0x1FFFF000U
#define FLEXRAY_BOX_CMD             0x1FFFF010U
#define FLEXRAY_BOX_HOST_HEARTBEAT  0x1FFFF012U
#define FLEXRAY_BOX_HEARTBEAT_LEN   8U
#define FLEXRAY_BOX_CMD_LEN         64U
#define FLEXRAY_BOX_HOST_HB_LEN     12U
#define FLEXRAY_BOX_PROTO_MAJOR     1U
// 1 Hz once the FlexRay box hears the comma; tolerate two missed beats.
#define FLEXRAY_BOX_HEARTBEAT_MAX_AGE_US 2500000U

// Forwarded frame ID: tag << 19 | source << 17 | frame_id << 6 | cycle
#define FLEXRAY_BOX_FWD_TAG_SINGLE  1U
#define FLEXRAY_BOX_SRC_INJECTED    2U

// Commands the comma may send while driving
#define FLEXRAY_BOX_CMD_INJECTOR_ENABLE     0x02U
#define FLEXRAY_BOX_CMD_CHANNEL_CONFIGURE   0x03U
#define FLEXRAY_BOX_CMD_SUBSCRIBE           0x05U
#define FLEXRAY_BOX_CMD_SET_DATA_RATE       0x08U
#define FLEXRAY_BOX_DATA_RATE_MAX           1U
#define FLEXRAY_BOX_CMD_GET_INVENTORY       0x0BU
// todo tgf 12/10/26: everything else stays an offroad operation for now:
//   GET_STATUS, CHANNEL_UNCONFIGURE, ENTER_MITM, ENTER_BYPASS, REBOOT, SET_LOG

static bool flexray_box_heartbeat_seen = false;
static uint32_t flexray_box_heartbeat_ts = 0U;

static void flexray_box_reset(void) {
  flexray_box_heartbeat_seen = false;
  flexray_box_heartbeat_ts = 0U;
}

// CRC-8/SAE-J1850: poly 0x1D, init 0xFF, xorout 0xFF, not reflected.
static uint8_t flexray_box_crc8(const uint8_t *dat, uint8_t len) {
  uint8_t crc = 0xFFU;
  for (uint8_t i = 0U; i < len; i++) {
    crc ^= dat[i];
    for (uint8_t b = 0U; b < 8U; b++) {
      if ((crc & 0x80U) != 0U) {
        crc = (uint8_t)((uint8_t)(crc << 1U) ^ 0x1DU);
      } else {
        crc = (uint8_t)(crc << 1U);
      }
    }
  }
  return (uint8_t)(crc ^ 0xFFU);
}

// Call for every frame on the FlexRay box bus
// Only a well-formed heartbeat from a FlexRay box speaking our protocol renews presence
static void flexray_box_rx(const CANPacket_t *msg) {
  if ((msg->addr == FLEXRAY_BOX_HEARTBEAT) && (GET_LEN(msg) == FLEXRAY_BOX_HEARTBEAT_LEN) &&
      ((msg->data[0] >> 4U) == FLEXRAY_BOX_PROTO_MAJOR) &&
      (flexray_box_crc8(msg->data, 7U) == msg->data[7])) {
    flexray_box_heartbeat_seen = true;
    flexray_box_heartbeat_ts = microsecond_timer_get();
  }
}

static bool flexray_box_alive(void) {
  return flexray_box_heartbeat_seen &&
         (safety_get_ts_elapsed(microsecond_timer_get(), flexray_box_heartbeat_ts) <= FLEXRAY_BOX_HEARTBEAT_MAX_AGE_US);
}

// A forwarded single-frame copy of FlexRay frame_id as received on the bus (not the injected copy)
static bool flexray_box_genuine_frame(const CANPacket_t *msg, uint32_t frame_id, uint32_t len) {
  const uint32_t addr = msg->addr;
  return ((addr >> 19U) == FLEXRAY_BOX_FWD_TAG_SINGLE) && (((addr >> 17U) & 0x3U) != FLEXRAY_BOX_SRC_INJECTED) &&
         (((addr >> 6U) & 0x7FFU) == frame_id) && (GET_LEN(msg) == len);
}

// CMD frame: [proto_ver][cmd][seq][arg_len][args...]
static bool flexray_box_cmd_allowed(const CANPacket_t *msg) {
  const uint8_t cmd = msg->data[1];
  const bool known = (cmd == FLEXRAY_BOX_CMD_INJECTOR_ENABLE) || (cmd == FLEXRAY_BOX_CMD_CHANNEL_CONFIGURE) ||
                     (cmd == FLEXRAY_BOX_CMD_SUBSCRIBE) || (cmd == FLEXRAY_BOX_CMD_GET_INVENTORY);
  const bool data_rate = (cmd == FLEXRAY_BOX_CMD_SET_DATA_RATE) && (msg->data[3] >= 1U) &&
                         (msg->data[4] <= FLEXRAY_BOX_DATA_RATE_MAX);
  return ((msg->data[0] >> 4U) == FLEXRAY_BOX_PROTO_MAJOR) && (known || data_rate);
}
