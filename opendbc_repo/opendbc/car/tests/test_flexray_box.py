"""FlexRay box link helper (opendbc/car/flexray_box.py)"""
import dataclasses
import struct

import pytest

from opendbc.can.dbc import DBC
from opendbc.car import flexray_box as fb

BUS = 1
CONFIG = fb.FlexRayBoxConfig(
  bus=BUS,
  routes=(fb.FlexRayRoute(14, 0x03, 0, source=fb.SRC_ECU), fb.FlexRayRoute(10, 0x03, 0)),
  channels=(fb.InjectionChannel(10, 8, fb.SOURCE_MASK_FR2, fb.DIRECTION_TO_FR1, 0x03, 0, gate_byte_offset=0, gate_mask=0x80,
                                gate_expect=0x80),),
)
SEC = 1_000_000_000


def hb_packet(nanos, counter=0, **kwargs):
  return (nanos, [(fb.CANID_HEARTBEAT, fb.build_heartbeat(counter, **kwargs), BUS)])


def test_crc8_check_value():
  assert fb.crc8_j1850(b"123456789") == 0x4B


def test_heartbeat_round_trip():
  hb = fb.parse_heartbeat(fb.build_heartbeat(5, mitm=True, injector=True, forward_all=True, fw_version=(1, 2, 3)))
  assert hb is not None
  assert (hb.proto_major, hb.proto_minor, hb.fw_version, hb.counter) == (1, fb.PROTO_MINOR, (1, 2, 3), 5)
  assert hb.mitm and hb.injector and hb.forward_all and hb.comma_alive


@pytest.mark.parametrize('mutate', ('crc', 'short', 'long', 'major'))
def test_heartbeat_rejected(mutate):
  data = bytearray(fb.build_heartbeat(proto_major=2 if mutate == 'major' else fb.PROTO_MAJOR))
  if mutate == 'crc':
    data[7] ^= 0x01
  elif mutate == 'short':
    data = data[:7]
  elif mutate == 'long':
    data += b'\x00'
  assert fb.parse_heartbeat(bytes(data)) is None


def test_forward_id_round_trip():
  for source in range(4):
    for frame_id in (1, 10, 14, 2047):
      for cycle in (0, 33, 63):
        assert fb.decode_forward_id(fb.forward_id(source, frame_id, cycle)) == (fb.FWD_TAG_SINGLE, source, frame_id, cycle)
  assert fb.forward_id(1, 14, 4) == 0x00080000 | (1 << 17) | (14 << 6) | 4


@pytest.mark.parametrize('address', (0x0A, 0x7FF, fb.CANID_HEARTBEAT, fb.CANID_CMD_ACK))
def test_non_forward_ids(address):
  assert fb.decode_forward_id(address) is None


def test_route_forwarded():
  payload = bytes(range(32))
  frames = [
    (fb.forward_id(fb.SRC_ECU, 14, 4), payload, BUS),        # routed
    (fb.forward_id(fb.SRC_BYPASS, 10, 8), payload, BUS),     # routed (bypass is genuine)
    (fb.forward_id(fb.SRC_INJECTED, 10, 8), payload, BUS),   # our own injected copy: dropped
    (fb.forward_id(fb.SRC_ECU, 14, 5), payload, BUS),        # outside the cycle filter: dropped
    (fb.forward_id(fb.SRC_ECU, 20, 0), payload, BUS),        # no route: dropped
    (fb.forward_id(fb.SRC_ECU, 14, 0, fb.FWD_TAG_SEGMENTED), payload, BUS),  # segmented: dropped
    (fb.forward_id(fb.SRC_ECU, 14, 0), payload, 0),          # other bus: untouched
    (fb.CANID_HEARTBEAT, fb.build_heartbeat(), BUS),         # control block: untouched
    (0x58, bytes(8), 2),
  ]
  [(nanos, out)] = fb.route_forwarded([(7, frames)], CONFIG)
  assert nanos == 7
  assert out == [(14, payload, BUS), (10, payload, BUS), frames[6], frames[7], frames[8]]


def test_config_limits_and_subscribe_args():
  assert CONFIG.subscribe_args() == bytes([fb.SUB_MODE_REPLACE, 2]) + struct.pack("<HBBHBB", 14, 3, 0, 10, 3, 0)
  with pytest.raises(ValueError):
    fb.FlexRayBoxConfig(bus=BUS, routes=tuple(fb.FlexRayRoute(i) for i in range(15)))


def test_channel_args_match_schema_v2():
  args = CONFIG.channels[0].args()
  assert args == bytes([0x20, 12]) + struct.pack("<HHBBBBBBBB", 10, 8, 0x04, 0, 3, 0, 1, 0, 0x80, 0x80)
  assert fb.InjectionChannel(10, 8, 0x08, 1, 0, 0).args()[2 + 8] == 0  # gate disabled


def test_channel_args_use_schema_v3_only_with_a_payload_id():
  ch = fb.InjectionChannel(32, 31, fb.SOURCE_MASK_FR2, fb.DIRECTION_TO_FR1, 0x03, 1, payload_id=2000)
  args = ch.args()
  assert args[:2] == bytes([0x30, 14])
  assert struct.unpack_from("<H", args, 2 + 12)[0] == 2000
  assert ch.tx_id == 2000
  assert fb.InjectionChannel(32, 31, fb.SOURCE_MASK_FR2, fb.DIRECTION_TO_FR1, 0x03, 1).tx_id == 32  # payload_id 0 -> target_id


def test_config_rejects_duplicate_payload_ids():
  with pytest.raises(ValueError):
    fb.FlexRayBoxConfig(bus=BUS, routes=(fb.FlexRayRoute(32), fb.FlexRayRoute(10)), channels=(
      fb.InjectionChannel(32, 31, fb.SOURCE_MASK_FR2, fb.DIRECTION_TO_FR1, 0x03, 1, payload_id=2000),
      fb.InjectionChannel(10, 8, fb.SOURCE_MASK_FR2, fb.DIRECTION_TO_FR1, 0x03, 1, payload_id=2000),
    ))


def test_config_rejects_overlapping_channels_on_one_target():
  with pytest.raises(ValueError):
    fb.FlexRayBoxConfig(bus=BUS, routes=(fb.FlexRayRoute(32),), channels=(
      # cycle % 8 == 2 (2, 10, 18, ...) and cycle % 2 == 0 (0, 2, 4, ...) share cycle 2, 10, 18, ...
      fb.InjectionChannel(32, 31, fb.SOURCE_MASK_FR2, fb.DIRECTION_TO_FR1, 0x07, 2, payload_id=2000),
      fb.InjectionChannel(32, 31, fb.SOURCE_MASK_FR2, fb.DIRECTION_TO_FR1, 0x01, 0, payload_id=2001),
    ))


def test_config_allows_disjoint_channels_on_one_target():
  cfg = fb.FlexRayBoxConfig(bus=BUS, routes=(fb.FlexRayRoute(32),), channels=(
    fb.InjectionChannel(32, 31, fb.SOURCE_MASK_FR2, fb.DIRECTION_TO_FR1, 0x07, 2, payload_id=2000),
    fb.InjectionChannel(32, 31, fb.SOURCE_MASK_FR2, fb.DIRECTION_TO_FR1, 0x03, 1, payload_id=2001),
  ))
  assert len(cfg.channels) == 2


def test_route_forwarded_matches_whichever_of_two_routes_fits_the_cycle():
  """Two FlexRayRoute entries for the same frame_id (a multi-phase frame like 32): a cycle is forwarded if either
  one matches, not just the first configured."""
  cfg = fb.FlexRayBoxConfig(bus=BUS, routes=(fb.FlexRayRoute(32, 0x07, 2, source=fb.SRC_VEHICLE),
                                             fb.FlexRayRoute(32, 0x03, 1, source=fb.SRC_VEHICLE)))
  payload = bytes(range(32))
  frames = [
    (fb.forward_id(fb.SRC_VEHICLE, 32, 2), payload, BUS),   # matches the first route (cycle % 8 == 2)
    (fb.forward_id(fb.SRC_VEHICLE, 32, 5), payload, BUS),   # matches the second route (cycle % 4 == 1)
    (fb.forward_id(fb.SRC_VEHICLE, 32, 3), payload, BUS),   # matches neither: dropped
  ]
  [(_, out)] = fb.route_forwarded([(0, frames)], cfg)
  assert out == [(32, payload, BUS), (32, payload, BUS)]


def test_build_cmd():
  cmd = fb.build_cmd(fb.CMD_SUBSCRIBE, 0x1FF, b'\x01\x02')
  assert len(cmd) == fb.CMD_LEN
  assert cmd[:6] == bytes([fb.PROTO_VERSION, fb.CMD_SUBSCRIBE, 0xFF, 2, 1, 2])
  with pytest.raises(ValueError):
    fb.build_cmd(fb.CMD_SUBSCRIBE, 0, bytes(61))


def test_monitor_presence_and_timeout():
  m = fb.FlexRayBoxMonitor(BUS)
  assert not m.present
  m.update([hb_packet(SEC)])
  assert m.present and m.heartbeat.counter == 0
  m.update([(SEC + fb.HEARTBEAT_TIMEOUT_NS, [])])
  assert m.present
  m.update([(SEC + fb.HEARTBEAT_TIMEOUT_NS + 1, [])])
  assert not m.present


def test_monitor_ignores_bad_frames_and_other_buses():
  m = fb.FlexRayBoxMonitor(BUS)
  bad = bytearray(fb.build_heartbeat())
  bad[7] ^= 1
  m.update([(1, [(fb.CANID_HEARTBEAT, bytes(bad), BUS), (fb.CANID_HEARTBEAT, fb.build_heartbeat(), 0),
                 (fb.CANID_CMD_ACK, b'\x05\x01', BUS)])])
  assert m.heartbeat is None and m.pop_acks() == []


def test_monitor_reset_detection_and_acks():
  m = fb.FlexRayBoxMonitor(BUS)
  m.update([hb_packet(1, 14), hb_packet(2, 15), hb_packet(3, 0)])
  assert m.resets == 0  # +1 with wrap
  m.update([hb_packet(4, 0)])
  assert m.resets == 1  # restarted counter
  m.update([(5, [(fb.CANID_CMD_ACK, bytes([fb.CMD_SUBSCRIBE, 7, fb.ACK_OK, 9]), BUS)])])
  assert m.pop_acks() == [fb.CmdAck(fb.CMD_SUBSCRIBE, 7, fb.ACK_OK, b'\x09')]
  assert m.pop_acks() == []


class Harness:
  """Drives a FlexRayBoxSession against a simulated FlexRay box at 100 Hz."""

  def __init__(self, want_injector=False, mitm=True, ack_status=fb.ACK_OK, inventory=None, config=CONFIG):
    self.session = fb.FlexRayBoxSession(config)
    self.monitor = fb.FlexRayBoxMonitor(BUS)
    self.frame = 0
    self.counter = 0
    self.want_injector = want_injector
    self.mitm = mitm
    self.injector = False
    self.forward_all = True
    self.ack_status = ack_status
    self.respond = True
    self.alive = True
    self.cmds = []
    self.sends = []
    self.fr_active = True
    self.data_rate = fb.DATA_RATE_2M
    # Simulated FlexRay box inventory: {source: [InventoryEntry]}; None = firmware without GET_INVENTORY
    self.inventory = GOOD_INVENTORY if inventory is None else inventory
    self.extra_frames = []  # delivered with the next step, e.g. injected-frame echoes
    self.inventory_split = 0  # deliver a GET_INVENTORY reply's frames from this one on (ACK included) a step later

  def step(self, n=1):
    sends = self.sends
    for _ in range(n):
      nanos = self.frame * 10_000_000
      frames, self.extra_frames = self.extra_frames, []
      if self.alive and self.frame % 10 == 0:
        frames.append((fb.CANID_HEARTBEAT, fb.build_heartbeat(self.counter, mitm=self.mitm, injector=self.injector,
                                                              forward_all=self.forward_all, fr_active=self.fr_active,
                                                              data_rate=self.data_rate), BUS))
        self.counter = (self.counter + 1) & 0xF
      for address, dat, _ in sends:
        if address == fb.CANID_CMD and self.respond and dat[1] == fb.CMD_GET_INVENTORY:
          reply = self._inventory_reply(dat)
          split = self.inventory_split or len(reply)
          frames += reply[:split]
          self.extra_frames += reply[split:]
        elif address == fb.CANID_CMD and self.respond:
          frames.append((fb.CANID_CMD_ACK, bytes([dat[1], dat[2], self.ack_status]), BUS))
          if self.ack_status == fb.ACK_OK:
            self._apply(dat)
      self.monitor.update([(nanos, frames)])
      sends = self.session.update(self.frame, self.monitor, self.want_injector)
      self.cmds += [dat for address, dat, _ in sends if address == fb.CANID_CMD]
      self.frame += 1
    self.sends = sends
    return sends

  def _apply(self, dat):
    if dat[1] == fb.CMD_SUBSCRIBE:
      self.forward_all = False
    elif dat[1] == fb.CMD_INJECTOR_ENABLE:
      self.injector = bool(dat[4])
    elif dat[1] == fb.CMD_SET_DATA_RATE:
      self.data_rate = dat[4]

  def _inventory_reply(self, dat):
    """Like the FlexRay box: up to 8 INVENTORY frames of 3 entries for IDs >= start_id, then the ACK."""
    if self.inventory == 'unsupported':
      return [(fb.CANID_CMD_ACK, bytes([dat[1], dat[2], fb.ACK_UNKNOWN_CMD]), BUS)]
    source, start = dat[4], struct.unpack_from("<H", dat, 5)[0]
    entries = sorted((e for e in self.inventory.get(source, []) if e.frame_id >= start), key=lambda e: e.frame_id)
    pages = [entries[i:i + 3] for i in range(0, len(entries), 3)] or [[]]
    out = [(fb.CANID_INVENTORY, fb.build_inventory(source, page, last=i == len(pages) - 1), BUS) for i, page in enumerate(pages[:8])]
    next_start = entries[24].frame_id if len(entries) > 24 else 0
    out.append((fb.CANID_CMD_ACK, bytes([dat[1], dat[2], fb.ACK_OK]) + struct.pack("<HH", next_start, len(entries)), BUS))
    return out

  def cmd_codes(self):
    return [c[1] for c in self.cmds]


ALL_CYCLES = (1 << 64) - 1
GOOD_INVENTORY = {
  fb.SRC_VEHICLE: [fb.InventoryEntry(8, 16, 0, fb.cycle_set(0x03, 0), ALL_CYCLES & ~fb.cycle_set(0x03, 0)),  # trigger
                   fb.InventoryEntry(10, 16, 0, fb.cycle_set(0x03, 0) | fb.cycle_set(0x03, 1), 0)] +
                  [fb.InventoryEntry(fid, 8, 0, ALL_CYCLES, 0) for fid in range(100, 140)],  # pages on the vehicle side
  fb.SRC_ECU: [fb.InventoryEntry(14, 16, 0, ALL_CYCLES, 0), fb.InventoryEntry(30, 16, 0, fb.cycle_set(1, 0), fb.cycle_set(1, 1))],
}


def test_session_host_heartbeat_every_100ms():
  h = Harness()
  h.alive = False
  beats = []
  for _ in range(50):
    beats += [s for s in h.step() if s[0] == fb.CANID_HOST_HEARTBEAT]
  assert len(beats) == 5
  assert all(len(b[1]) == fb.HOST_HEARTBEAT_LEN and b[2] == BUS for b in beats)
  assert [b[1][0] for b in beats] == [1, 2, 3, 4, 5]
  assert h.cmds == []  # nothing but liveness until the FlexRay box is present


def test_session_subscribes_once():
  h = Harness()
  h.step(300)
  assert h.cmd_codes() == [fb.CMD_SUBSCRIBE]
  assert h.cmds[0][4:4 + h.cmds[0][3]] == CONFIG.subscribe_args()
  assert not h.forward_all and h.session.subscribed


def test_session_resubscribes_after_flexray_box_reset_or_forward_all():
  h = Harness()
  h.step(50)
  h.counter = 0  # FlexRay box rebooted: counter restarts
  h.step(50)
  assert h.cmd_codes() == [fb.CMD_SUBSCRIBE, fb.CMD_SUBSCRIBE]
  h.forward_all = True  # rebooted into default-ALL without a visible counter jump
  h.step(50)
  assert h.cmd_codes() == [fb.CMD_SUBSCRIBE] * 3


def test_session_retries_after_timeout_with_backoff():
  h = Harness()
  h.respond = False
  h.step(fb.CMD_ACK_TIMEOUT + fb.CMD_RETRY_BACKOFF)  # sent at frame 0, timed out at 20, retried at 120
  assert len(h.cmds) == 1
  h.step(2)
  assert len(h.cmds) == 2


def test_session_backs_off_on_refusal():
  h = Harness(ack_status=5)  # REFUSED
  h.step(fb.CMD_RETRY_BACKOFF)
  assert len(h.cmds) == 1
  h.step(5)
  assert len(h.cmds) == 2


def test_session_ignores_mismatched_ack():
  h = Harness()
  h.respond = False
  h.step(1)
  h.monitor.update([(0, [(fb.CANID_CMD_ACK, bytes([fb.CMD_SUBSCRIBE, 99, fb.ACK_OK]), BUS)])])
  h.step(1)
  assert h.session.pending is not None and not h.session.subscribed


def test_session_injector_sequence():
  h = Harness(want_injector=True)
  h.step(100)
  assert h.cmd_codes() == [fb.CMD_SUBSCRIBE, fb.CMD_CHANNEL_CONFIGURE, fb.CMD_INJECTOR_ENABLE]
  assert h.injector
  h.want_injector = False
  h.step(20)
  assert h.cmd_codes()[-1] == fb.CMD_INJECTOR_ENABLE and h.cmds[-1][4] == 0 and not h.injector
  h.injector = True  # e.g. stale state after a comma restart
  h.step(20)
  assert not h.injector


def test_session_injector_waits_for_mitm():
  h = Harness(want_injector=True, mitm=False)
  h.step(200)
  assert fb.CMD_INJECTOR_ENABLE not in h.cmd_codes()
  h.mitm = True
  h.step(20)
  assert h.cmd_codes()[-1] == fb.CMD_INJECTOR_ENABLE


def test_session_reasserts_after_flexray_box_disappears():
  h = Harness(want_injector=True)
  h.step(100)
  h.alive = False
  h.step(300)
  assert not h.session.subscribed and h.session.channels_configured == 0
  h.alive = True
  h.injector = False
  h.step(100)
  assert h.cmd_codes()[3:] == [fb.CMD_SUBSCRIBE, fb.CMD_CHANNEL_CONFIGURE, fb.CMD_INJECTOR_ENABLE]


def test_monitor_counts_injected_echoes():
  m = fb.FlexRayBoxMonitor(BUS)
  m.update([(0, [(fb.forward_id(fb.SRC_INJECTED, 10, 0), bytes(32), BUS), (fb.forward_id(fb.SRC_INJECTED, 10, 4), bytes(32), BUS),
                 (fb.forward_id(fb.SRC_VEHICLE, 10, 0), bytes(32), BUS), (fb.forward_id(fb.SRC_INJECTED, 10, 0), bytes(32), 0)])])
  assert m.injected == {10: 2}


def test_injected_for_counts_only_one_channels_cycles():
  """Two channels on the same target_id (different phases of one multiplexed frame): injected_for must count only
  the echoes in that channel's own cycles, not the other channel's."""
  m = fb.FlexRayBoxMonitor(BUS)
  phase_a = fb.InjectionChannel(32, 31, fb.SOURCE_MASK_FR2, fb.DIRECTION_TO_FR1, 0x07, 2, payload_id=2000)
  phase_b = fb.InjectionChannel(32, 31, fb.SOURCE_MASK_FR2, fb.DIRECTION_TO_FR1, 0x03, 1, payload_id=2001)
  m.update([(0, [(fb.forward_id(fb.SRC_INJECTED, 32, 2), bytes(32), BUS),   # phase A cycle
                 (fb.forward_id(fb.SRC_INJECTED, 32, 10), bytes(32), BUS),  # phase A cycle
                 (fb.forward_id(fb.SRC_INJECTED, 32, 5), bytes(32), BUS)])])  # phase B cycle
  assert m.injected_for(phase_a) == 2
  assert m.injected_for(phase_b) == 1


def test_note_payload_splice_watch_is_keyed_by_payload_id():
  """Two channels sharing a target_id, each with its own payload_id, must not share splice-watch state: one
  channel stalling must not be masked by the other's echoes, and vice versa."""
  cfg = fb.FlexRayBoxConfig(bus=BUS, routes=(fb.FlexRayRoute(32),), channels=(
    fb.InjectionChannel(32, 31, fb.SOURCE_MASK_FR2, fb.DIRECTION_TO_FR1, 0x07, 2, payload_id=2000),
    fb.InjectionChannel(32, 31, fb.SOURCE_MASK_FR2, fb.DIRECTION_TO_FR1, 0x03, 1, payload_id=2001),
  ))
  session = fb.FlexRayBoxSession(cfg)
  m = fb.FlexRayBoxMonitor(BUS)
  m.heartbeat = fb.parse_heartbeat(fb.build_heartbeat(injector=True))
  # phase A (2000) gets echoed every time; phase B (2001) never does
  for frame in range(fb.SPLICE_TIMEOUT + 10):
    session.note_payload(frame, m, 32, bytes(32), payload_id=2000)
    session.note_payload(frame, m, 32, bytes(32), payload_id=2001)
    m.update([(frame, [(fb.forward_id(fb.SRC_INJECTED, 32, 2), bytes(32), BUS)])])
  assert 2000 not in session.splices_stalled
  assert 2001 in session.splices_stalled


ASDM_GATE_OPEN = bytes([0xC0]) + bytes(31)
ASDM_GATE_CLOSED = bytes([0x40]) + bytes(31)


def run_payloads(h, frames, payload=ASDM_GATE_OPEN, echo=False, step=2):
  """Send a mirrored payload for frame 10 every `step` frames, optionally echoed back like a splicing FlexRay box."""
  for _ in range(frames // step):
    h.session.note_payload(h.frame, h.monitor, 10, payload)
    if echo:
      h.extra_frames.append((fb.forward_id(fb.SRC_INJECTED, 10, 0), payload, BUS))
    h.step(step)


def injecting_harness():
  h = Harness(want_injector=True)
  h.step(100)
  assert h.injector
  return h


def test_splice_watchdog_flags_payloads_that_are_never_spliced(monkeypatch):
  errors = []
  monkeypatch.setattr(fb.carlog, 'error', lambda msg, *args: errors.append(msg % args))
  h = injecting_harness()
  run_payloads(h, fb.SPLICE_TIMEOUT - 4)
  assert not h.session.splices_stalled
  run_payloads(h, 10)
  assert h.session.splices_stalled == {10}
  run_payloads(h, 300)
  assert len(errors) == 1 and 'frame 10' in errors[0]  # once per stall
  run_payloads(h, 4, echo=True)
  assert not h.session.splices_stalled


@pytest.mark.parametrize("case", ["splicing", "gate closed", "injector off", "gaps between payloads"])
def test_splice_watchdog_quiet_when_no_splice_is_expected_or_missing(case):
  h = injecting_harness()
  if case == "injector off":
    h.want_injector = False
    h.step(20)
    assert not h.injector
  for _ in range(4):
    if case == "gaps between payloads":
      run_payloads(h, fb.SPLICE_TIMEOUT // 2)
      h.step(fb.SPLICE_PAYLOAD_GAP + 1)
    else:
      run_payloads(h, fb.SPLICE_TIMEOUT, payload=ASDM_GATE_CLOSED if case == "gate closed" else ASDM_GATE_OPEN,
                   echo=case == "splicing")
  assert not h.session.splices_stalled


def test_inventory_frame_round_trip():
  entries = [fb.InventoryEntry(20, 16, 0, ALL_CYCLES, 0), fb.InventoryEntry(2047, 127, fb.INVENTORY_LEN_CHANGED, 1, 1 << 63)]
  data = fb.build_inventory(fb.SRC_ECU, entries)
  assert len(data) == 64
  assert fb.parse_inventory(data) == (fb.SRC_ECU, entries)
  assert fb.parse_inventory(data[:2]) is None
  assert fb.parse_inventory(bytes([0, 0, 4]) + bytes(61)) is None


def test_cycle_set():
  assert fb.cycle_set(0, 0) == ALL_CYCLES
  assert fb.cycle_set(0x03, 0) == sum(1 << c for c in range(0, 64, 4))
  assert fb.cycle_set(0x3F, 5) == 1 << 5


def test_session_takes_inventory_once_after_mitm_and_traffic():
  h = Harness()
  h.fr_active = False
  h.step(fb.INVENTORY_DELAY + 100)
  assert fb.CMD_GET_INVENTORY not in h.cmd_codes()  # bus asleep: the inventory would be empty
  h.fr_active = True
  h.step(fb.INVENTORY_DELAY - 10)
  assert fb.CMD_GET_INVENTORY not in h.cmd_codes()
  h.step(50)
  inv_cmds = [c for c in h.cmds if c[1] == fb.CMD_GET_INVENTORY]
  # vehicle side: 42 IDs = 24 + 18 (two pages), then the ECU side in one
  assert [(c[4], struct.unpack_from("<H", c, 5)[0]) for c in inv_cmds] == [(0, 0), (0, 122), (1, 0)]
  inv = h.session.inventory
  assert inv is not None and len(inv[fb.SRC_VEHICLE]) == 42 and set(inv[fb.SRC_ECU]) == {14, 30}
  assert h.session.inventory_check == fb.InventoryCheck((), True)
  h.step(1000)
  assert len([c for c in h.cmds if c[1] == fb.CMD_GET_INVENTORY]) == 3  # never on a timer

  h.counter = 0  # FlexRay box reset: taken again
  h.step(fb.INVENTORY_DELAY + 50)
  assert len([c for c in h.cmds if c[1] == fb.CMD_GET_INVENTORY]) == 6


def test_session_inventory_page_split_across_updates():
  # Seen on a drive: 7 INVENTORY frames in one CAN read, the 8th and the ACK in the next
  h = Harness(want_injector=True)
  h.inventory_split = 7
  h.step(fb.INVENTORY_DELAY + 100)
  inv = h.session.inventory
  assert inv is not None and len(inv[fb.SRC_VEHICLE]) == 42 and set(inv[fb.SRC_ECU]) == {14, 30}
  assert h.session.inventory_check == fb.InventoryCheck((), True) and h.injector


def test_session_inventory_ignores_frames_outside_a_get_inventory():
  h = Harness()
  h.step(50)
  stray = (fb.CANID_INVENTORY, fb.build_inventory(fb.SRC_VEHICLE, [fb.InventoryEntry(999, 8, 0, ALL_CYCLES, 0)]), BUS)
  h.extra_frames.append(stray)
  h.step(fb.INVENTORY_DELAY + 100)
  assert 999 not in h.session.inventory[fb.SRC_VEHICLE]


def test_session_inventory_waits_for_mitm():
  h = Harness(mitm=False)
  h.step(fb.INVENTORY_DELAY + 100)
  assert fb.CMD_GET_INVENTORY not in h.cmd_codes()
  h.mitm = True
  h.step(fb.INVENTORY_DELAY + 50)
  assert h.session.inventory is not None


def test_session_inventory_unsupported_firmware():
  h = Harness(inventory='unsupported')
  h.step(fb.INVENTORY_DELAY + 300)
  assert h.cmd_codes().count(fb.CMD_GET_INVENTORY) == 1
  assert h.session.inventory == {} and h.session.inventory_check is None and h.session.injection_allowed


def test_session_inventory_retries_a_lost_page():
  h = Harness()
  h.step(fb.INVENTORY_DELAY + 1)
  h.respond = False
  h.step(fb.CMD_ACK_TIMEOUT + fb.CMD_RETRY_BACKOFF)
  h.respond = True
  h.step(50)
  assert h.session.inventory_check == fb.InventoryCheck((), True)


TRIGGER_8 = fb.InventoryEntry(8, 16, 0, ALL_CYCLES, 0)


def as_inventory(by_source):
  return {src: {e.frame_id: e for e in entries} for src, entries in by_source.items()}


@pytest.mark.parametrize('inventory, problem', [
  ({fb.SRC_VEHICLE: [TRIGGER_8, fb.InventoryEntry(10, 16, 0, ALL_CYCLES, 0)]}, "route 14: not received on source (1,)"),
  ({fb.SRC_VEHICLE: [TRIGGER_8, fb.InventoryEntry(10, 16, 0, ALL_CYCLES, 0), fb.InventoryEntry(14, 16, 0, ALL_CYCLES, 0)]},
   "route 14: not received on source (1,) (seen on [0])"),
  ({fb.SRC_VEHICLE: [TRIGGER_8, fb.InventoryEntry(10, 16, 0, ALL_CYCLES, 0)],
    fb.SRC_ECU: [fb.InventoryEntry(14, 16, 0, fb.cycle_set(1, 1), ALL_CYCLES)]},
   "route 14: no data in the subscribed cycles (mask 0x3 base 0)"),
])
def test_inventory_route_problems(inventory, problem):
  check = fb.check_inventory(CONFIG, as_inventory(inventory))
  assert check.problems == (problem,) and check.injection_ok


@pytest.mark.parametrize('vehicle', [
  [],                                                        # target missing
  [fb.InventoryEntry(10, 16, 0, fb.cycle_set(0x07, 0), 0)],  # data in only half the spliced cycles
])
def test_injection_target_problems_keep_the_injector_off(vehicle):
  inventory = {fb.SRC_VEHICLE: [fb.InventoryEntry(8, 16, 0, ALL_CYCLES, 0)] + vehicle,
               fb.SRC_ECU: [fb.InventoryEntry(14, 16, 0, ALL_CYCLES, 0), fb.InventoryEntry(10, 16, 0, ALL_CYCLES, 0)]}
  assert not fb.check_inventory(CONFIG, as_inventory(inventory)).injection_ok
  h = Harness(want_injector=True, inventory=inventory)
  h.step(100)
  assert h.injector  # allowed until the inventory says otherwise
  h.step(fb.INVENTORY_DELAY + 50)
  assert not h.session.injection_allowed and not h.injector
  assert h.cmd_codes()[-1] == fb.CMD_INJECTOR_ENABLE and h.cmds[-1][4] == 0


TARGET_10 = fb.InventoryEntry(10, 16, 0, ALL_CYCLES, 0)
ECU_14 = fb.InventoryEntry(14, 16, 0, ALL_CYCLES, 0)


@pytest.mark.parametrize('vehicle, ecu, problem', [
  ([TARGET_10], [ECU_14], 'injection target 10: trigger 8 not seen in every injected cycle'),
  ([fb.InventoryEntry(8, 16, 0, fb.cycle_set(0x07, 4), 0), TARGET_10], [ECU_14],
   'injection target 10: trigger 8 not seen in every injected cycle'),
  ([fb.InventoryEntry(8, 16, 0, ALL_CYCLES, 0), fb.InventoryEntry(9, 16, 0, 0, fb.cycle_set(0x03, 0)), TARGET_10], [ECU_14],
   'injection target 10: frames [9] come between trigger 8 and it'),
])
def test_injection_trigger_problems_keep_the_injector_off(vehicle, ecu, problem):
  check = fb.check_inventory(CONFIG, as_inventory({fb.SRC_VEHICLE: vehicle, fb.SRC_ECU: ecu}))
  assert problem in check.problems and not check.injection_ok


def test_injection_trigger_on_either_side_or_with_null_frames():
  # A trigger in null frames, or from the other side, still ends in the slot before; a frame between on the other side
  # doesn't matter (the FlexRay box only injects in place of a frame from the target's side)
  for vehicle, ecu in (([fb.InventoryEntry(8, 16, 0, 0, ALL_CYCLES), TARGET_10], [ECU_14]),
                       ([TARGET_10], [fb.InventoryEntry(8, 16, 0, ALL_CYCLES, 0), fb.InventoryEntry(9, 16, 0, ALL_CYCLES, 0), ECU_14])):
    check = fb.check_inventory(CONFIG, as_inventory({fb.SRC_VEHICLE: vehicle, fb.SRC_ECU: ecu}))
    assert check.injection_ok, check.problems


def test_injection_trigger_must_come_first():
  config = dataclasses.replace(CONFIG, channels=(dataclasses.replace(CONFIG.channels[0], trigger_id=12),))
  inventory = {fb.SRC_VEHICLE: [TARGET_10, fb.InventoryEntry(12, 16, 0, ALL_CYCLES, 0)], fb.SRC_ECU: [ECU_14]}
  check = fb.check_inventory(config, as_inventory(inventory))
  assert 'injection target 10: trigger 12 is not in an earlier slot' in check.problems and not check.injection_ok


CONFIG_5M = dataclasses.replace(CONFIG, data_rate=fb.DATA_RATE_5M)


def test_session_keeps_2m_by_default():
  h = Harness()
  h.step(300)
  assert fb.CMD_SET_DATA_RATE not in h.cmd_codes()


def test_session_negotiates_5m_after_subscribing():
  h = Harness(config=CONFIG_5M)
  h.step(300)
  assert h.cmd_codes() == [fb.CMD_SUBSCRIBE, fb.CMD_SET_DATA_RATE]
  assert h.cmds[1][3:5] == bytes([1, fb.DATA_RATE_5M]) and h.data_rate == fb.DATA_RATE_5M
  h.step(fb.RATE_RETRY_BACKOFF)
  assert h.cmd_codes().count(fb.CMD_SET_DATA_RATE) == 1  # the FlexRay box stays at 5M: asked once


def test_session_retries_5m_after_fallback_with_a_limit():
  h = Harness(config=CONFIG_5M)
  h.step(100)
  h.data_rate = fb.DATA_RATE_2M  # the FlexRay box fell back (e.g. no BRS frame from the comma within 3 s)
  h.step(fb.RATE_RETRY_BACKOFF - 150)
  assert h.cmd_codes().count(fb.CMD_SET_DATA_RATE) == 1
  h.step(100)
  assert h.cmd_codes().count(fb.CMD_SET_DATA_RATE) == 2
  for _ in range(3):
    h.data_rate = fb.DATA_RATE_2M
    h.step(fb.RATE_RETRY_BACKOFF + 50)
  assert h.cmd_codes().count(fb.CMD_SET_DATA_RATE) == fb.RATE_MAX_ATTEMPTS
  h.counter = 0  # a FlexRay box reset starts a new session
  h.data_rate = fb.DATA_RATE_2M
  h.step(100)
  assert h.cmd_codes().count(fb.CMD_SET_DATA_RATE) == fb.RATE_MAX_ATTEMPTS + 1


def test_session_switches_rate_after_setting_up_injection():
  h = Harness(config=CONFIG_5M, want_injector=True)
  h.step(200)
  assert h.cmd_codes() == [fb.CMD_SUBSCRIBE, fb.CMD_CHANNEL_CONFIGURE, fb.CMD_INJECTOR_ENABLE, fb.CMD_SET_DATA_RATE]


def test_session_waits_for_pandad_after_a_rate_switch():
  h = Harness(config=CONFIG_5M)
  while fb.CMD_SET_DATA_RATE not in h.cmd_codes():
    h.step()
  assert h.cmd_codes() == [fb.CMD_SUBSCRIBE, fb.CMD_SET_DATA_RATE]
  h.session.subscribed = False  # something to send
  h.step(fb.RATE_SETTLE - 5)
  assert h.cmd_codes() == [fb.CMD_SUBSCRIBE, fb.CMD_SET_DATA_RATE]
  h.step(10)
  assert h.cmd_codes()[-1] == fb.CMD_SUBSCRIBE


def test_dbc_layout_matches_helper():
  dbc = DBC('volvo_flexray_generated')
  ext = 0x80000000
  for name, address, size in (('FLEXRAY_BOX_HEARTBEAT', fb.CANID_HEARTBEAT, fb.HEARTBEAT_LEN),
                              ('FLEXRAY_BOX_CMD', fb.CANID_CMD, fb.CMD_LEN),
                              ('FLEXRAY_BOX_CMD_ACK', fb.CANID_CMD_ACK, 8),
                              ('FLEXRAY_BOX_INVENTORY', fb.CANID_INVENTORY, 64),
                              ('FLEXRAY_BOX_HOST_HEARTBEAT', fb.CANID_HOST_HEARTBEAT, fb.HOST_HEARTBEAT_LEN)):
    msg = dbc.name_to_msg[name]
    assert (msg.address, msg.size) == (address | ext, size)
