// flexray_box::RateFollower: panda bus 1 follows the FlexRay box's CAN-FD data rate.
#include "selfdrive/pandad/flexray_box_rate.h"

#include <cassert>
#include <cstdio>
#include <vector>

using namespace flexray_box;

namespace {
constexpr uint64_t MS = 1000000ULL;

std::vector<uint8_t> heartbeat(uint8_t rate_code, uint8_t counter = 0U, uint8_t major = kProtoMajor) {
  std::vector<uint8_t> d = {static_cast<uint8_t>((major << 4) | 2U), 0, 2, 0, 1, 0x0D,
                            static_cast<uint8_t>((counter & 0x0FU) | (rate_code << 4))};
  d.push_back(crc8_j1850(d.data(), 7U));
  return d;
}

std::vector<uint8_t> set_rate_cmd(uint8_t seq, uint8_t code) {
  std::vector<uint8_t> d(64, 0U);
  d[0] = 0x12U; d[1] = kCmdSetDataRate; d[2] = seq; d[3] = 1U; d[4] = code;
  return d;
}

std::vector<uint8_t> ack(uint8_t cmd, uint8_t seq, uint8_t status) { return {cmd, seq, status}; }

uint16_t recv(RateFollower &f, uint32_t addr, const std::vector<uint8_t> &d, uint64_t now, long src = kBus) {
  const uint16_t k = f.on_recv(addr, d.data(), d.size(), src, now);
  if (k != 0U) f.applied(k);
  return k;
}

void test_nothing_without_a_flexray_box() {
  RateFollower f;
  // Other cars' bus 1 traffic, including the same IDs with bad CRCs or another bus
  auto bad = heartbeat(1U);
  bad[7] ^= 1U;
  assert(recv(f, kHeartbeat, bad, 0) == 0U);
  assert(recv(f, kHeartbeat, heartbeat(1U), 0, 0) == 0U);
  assert(recv(f, kHeartbeat, heartbeat(1U, 0U, 2U), 0) == 0U);
  assert(recv(f, kCmdAck, ack(kCmdSetDataRate, 1U, 0U), 0) == 0U);  // an ACK we never asked for
  assert(f.poll(10000 * MS) == 0U && f.panda_kbps() == 0U);
}

void test_handshake_and_fallback() {
  RateFollower f;
  uint64_t t = 1000 * MS;
  assert(recv(f, kHeartbeat, heartbeat(0U), t) == kDefaultKbps);  // first heartbeat pins the panda to 2M once
  assert(recv(f, kHeartbeat, heartbeat(0U), t += 1000 * MS) == 0U);

  const auto cmd = set_rate_cmd(7U, 1U);
  f.on_send(kCmd, cmd.data(), cmd.size(), kBus);
  assert(recv(f, kCmdAck, ack(kCmdSetDataRate, 6U, 0U), t += 10 * MS) == 0U);  // wrong seq
  assert(recv(f, kCmdAck, ack(kCmdSetDataRate, 7U, 0U), t += 10 * MS) == 5000U);
  assert(recv(f, kHeartbeat, heartbeat(0U), t += 100 * MS) == 0U);  // queued before the switch
  assert(recv(f, kHeartbeat, heartbeat(1U), t += 900 * MS) == 0U);
  assert(f.panda_kbps() == 5000U);

  // FlexRay box fell back (bus-off, comma quiet): its heartbeat says 2M
  assert(recv(f, kHeartbeat, heartbeat(0U), t += 1000 * MS) == 2000U);

  // A refused SET_DATA_RATE changes nothing
  const auto cmd2 = set_rate_cmd(8U, 1U);
  f.on_send(kCmd, cmd2.data(), cmd2.size(), kBus);
  assert(recv(f, kCmdAck, ack(kCmdSetDataRate, 8U, 4U), t += 10 * MS) == 0U);
}

void test_heartbeat_alone_is_enough() {
  RateFollower f;
  uint64_t t = 1000 * MS;
  // The ACK was lost but the FlexRay box switched: its heartbeat brings the panda along
  assert(recv(f, kHeartbeat, heartbeat(1U), t) == 5000U);
  // FlexRay box gone at 5M: back to the default once the heartbeat is stale
  assert(f.poll(t + kHeartbeatTimeoutNs) == 0U);
  const uint16_t k = f.poll(t + kHeartbeatTimeoutNs + 1U);
  assert(k == kDefaultKbps);
  f.applied(k);
  assert(f.poll(t + 100 * kHeartbeatTimeoutNs) == 0U);
}

void test_send_filter() {
  RateFollower f;
  auto cmd = set_rate_cmd(3U, 1U);
  f.on_send(kCmd, cmd.data(), cmd.size(), 0);  // other bus
  assert(recv(f, kCmdAck, ack(kCmdSetDataRate, 3U, 0U), 0) == 0U);
  cmd[4] = 2U;  // no such rate code
  f.on_send(kCmd, cmd.data(), cmd.size(), kBus);
  assert(recv(f, kCmdAck, ack(kCmdSetDataRate, 3U, 0U), 0) == 0U);
}

void test_canfd_restore() {
  RateFollower f;
  uint64_t t = 1000 * MS;
  // No FlexRay box: a classic bus 1 (another car) is left alone
  assert(f.on_canfd_state(false, t) == 0U);

  assert(recv(f, kHeartbeat, heartbeat(1U), t) == 5000U);
  assert(f.on_canfd_state(true, t) == 0U);
  // The panda dropped CAN-FD (can_init_all): put the same rate back while the FlexRay box is alive
  assert(f.on_canfd_state(false, t + 100 * MS) == 5000U);
  // FlexRay box gone: nothing to restore
  assert(f.on_canfd_state(false, t + kHeartbeatTimeoutNs + 1U) == 0U);
}
}  // namespace

int main() {
  test_nothing_without_a_flexray_box();
  test_handshake_and_fallback();
  test_heartbeat_alone_is_enough();
  test_send_filter();
  test_canfd_restore();
  printf("test_flexray_box_rate: OK\n");
  return 0;
}
