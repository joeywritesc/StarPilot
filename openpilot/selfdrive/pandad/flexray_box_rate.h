#pragma once

// Keeps panda bus 1's CAN-FD data rate matched to a FlexRay box's link rate. The first valid heartbeat sets the rate
// once, which also switches the panda's bus 1 to CAN-FD.
//
// The FlexRay box boots at 2M (the panda default). card's FlexRayBoxSession (opendbc/car/flexray_box.py) asks it for 5M
// with CMD SET_DATA_RATE; the FlexRay box ACKs at the old rate and then switches, so the panda has to follow right after
// the ACK. The FlexRay box falls back to 2M by itself (bus-off, comma quiet for 1 s, no BRS frame within 3 s of a switch)
// and reports its rate in every heartbeat.
//
// Nothing happens without a valid FlexRay box heartbeat (CRC-8) or an ACK to a SET_DATA_RATE that this
// comma sent on bus 1, so no other car's bus 1 configuration is ever touched.

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace flexray_box {

constexpr uint32_t kHeartbeat = 0x1FFFF000U;
constexpr uint32_t kCmd = 0x1FFFF010U;
constexpr uint32_t kCmdAck = 0x1FFFF011U;
constexpr uint8_t kCmdSetDataRate = 0x08U;
constexpr uint8_t kProtoMajor = 1U;
constexpr long kBus = 1;  // first panda's bus 1
constexpr uint16_t kDefaultKbps = 2000U;
constexpr uint16_t kRateKbps[] = {2000U, 5000U};  // by the FlexRay box's rate code
constexpr uint64_t kHeartbeatTimeoutNs = 2500000000ULL;  // 1 Hz once the FlexRay box hears the comma; two misses
// A heartbeat queued before the FlexRay box switched can still arrive after its ACK; ignore a disagreeing one this long.
constexpr uint64_t kSwitchHoldoffNs = 500000000ULL;

inline uint8_t crc8_j1850(const uint8_t *d, size_t n) {
  uint8_t crc = 0xFFU;
  for (size_t i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x80U) ? static_cast<uint8_t>((crc << 1) ^ 0x1DU) : static_cast<uint8_t>(crc << 1);
    }
  }
  return static_cast<uint8_t>(crc ^ 0xFFU);
}

class RateFollower {
public:
  // From the send thread: every frame the comma transmits.
  void on_send(uint32_t address, const uint8_t *dat, size_t len, long src) {
    if (address == kCmd && src == kBus && len >= 5U && (dat[0] >> 4) == kProtoMajor && dat[1] == kCmdSetDataRate &&
        dat[3] >= 1U && dat[4] < (sizeof(kRateKbps) / sizeof(kRateKbps[0]))) {
      // valid bit | seq | rate code
      requested_.store(0x10000U | (static_cast<uint32_t>(dat[2]) << 8) | dat[4]);
    }
  }

  // From the receive thread: every received frame. Returns the data rate (kbps) bus 1 must be set to now,
  // or 0 for no change. The caller applies it, then calls applied().
  uint16_t on_recv(uint32_t address, const uint8_t *dat, size_t len, long src, uint64_t now_ns) {
    if (src != kBus) return 0U;
    if (address == kCmdAck && len >= 3U && dat[0] == kCmdSetDataRate && dat[2] == 0U) {
      const uint32_t req = requested_.load();
      if ((req & 0x10000U) != 0U && ((req >> 8) & 0xFFU) == dat[1]) {
        requested_.store(0U);
        switch_ns_ = now_ns;
        return want(kRateKbps[req & 0xFFU]);
      }
    } else if (address == kHeartbeat && len == 8U && (dat[0] >> 4) == kProtoMajor && crc8_j1850(dat, 7U) == dat[7]) {
      flexray_box_seen_ = true;
      heartbeat_ns_ = now_ns;
      const uint8_t code = dat[6] >> 4;
      if (code < (sizeof(kRateKbps) / sizeof(kRateKbps[0])) && (now_ns - switch_ns_) >= kSwitchHoldoffNs) {
        return want(kRateKbps[code]);
      }
    }
    return 0U;
  }

  // Once per receive loop: back to the default if the FlexRay box went away while the panda wasn't at it.
  uint16_t poll(uint64_t now_ns) {
    if (flexray_box_seen_ && panda_kbps_ != kDefaultKbps && panda_kbps_ != 0U && (now_ns - heartbeat_ns_) > kHeartbeatTimeoutNs) {
      return want(kDefaultKbps);
    }
    return 0U;
  }

  // reapply the rate the panda was set to since the panda clears canfd_enabled on a harness orientation change
  uint16_t on_canfd_state(bool canfd_enabled, uint64_t now_ns) const {
    const bool alive = flexray_box_seen_ && (now_ns - heartbeat_ns_) <= kHeartbeatTimeoutNs;
    return (!canfd_enabled && alive) ? panda_kbps_ : 0U;
  }

  void applied(uint16_t kbps) { panda_kbps_ = kbps; }
  uint16_t panda_kbps() const { return panda_kbps_; }  // 0 = never set (the panda's own default)

private:
  uint16_t want(uint16_t kbps) const {
    // Unknown (0): set it once anyway. A pandad restart doesn't reset the panda, which may still be at 5M.
    return kbps == panda_kbps_ ? 0U : kbps;
  }

  std::atomic<uint32_t> requested_{0U};
  bool flexray_box_seen_ = false;
  uint64_t heartbeat_ns_ = 0U;
  uint64_t switch_ns_ = 0U;
  uint16_t panda_kbps_ = 0U;
};

}  // namespace flexray_box
