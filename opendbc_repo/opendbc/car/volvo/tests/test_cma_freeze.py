"""After openpilot freezes while steering, the CMA/SPA relay continues with the newest stock
frame of each message instead of sending everything it missed at once.

Panda hands each stock message back to the car 25-100 ms after openpilot's last replacement, so
after a longer freeze the car already has the newer part of what openpilot missed. Sending it all
again repeats old counters in one burst, and panda has no reason to block any of it.
"""
from collections import Counter, defaultdict

import pytest
from opendbc.car import structs
from opendbc.car.volvo.carstate import MAX_WAITING_FRAMES, newest_after_freeze
from opendbc.car.volvo.tests.test_cma import CMA, interface, packet, sources
from opendbc.car.volvo.tests.test_cma_stock_relay import CYCLE_NS, LCA_2, LCA_5, _counters, _stock_frames
from opendbc.safety.tests.libsafety import libsafety_py

LCA, PSCM, PSCM_RELATED, LCA_3, LCA_4 = 0x58, 0x16, 0x17, 0x57, 0x90
RELAYED = {LCA: 0, PSCM: 2, PSCM_RELATED: 2, LCA_3: 0, LCA_2: 0, LCA_5: 0, LCA_4: 0}  # address: stock bus
START = 100  # cycle the freeze starts


class Freeze:
  """Real interface and panda safety. openpilot misses `cycles` 10 ms cycles while steering.
  sent: what openpilot sent, given: the stock frames it had to replace, per cycle it ran.
  through: how many stock frames of each address panda passed to the car during the freeze."""

  def __init__(self, identity, cycles, *, active=True, phase=0):
    cp, ci = interface(identity)
    lib = libsafety_py.libsafety
    lib.set_alternative_experience(0)
    assert lib.set_safety_hooks(cp.safetyConfigs[0].safetyModel.raw, cp.safetyConfigs[0].safetyParam) == 0
    lib.init_tests()
    base = [msg for msg in sources(identity) if msg[0] not in (LCA_2, LCA_5)]
    cc = structs.CarControl.new_message()
    start = START + phase
    self.resumed = start + cycles
    self.sent, self.given, self.through = {}, {}, defaultdict(int)
    pending, stock = [], 0
    for cycle in range(self.resumed + 60):
      now = cycle * CYCLE_NS
      # stock rates: LCA_3 2 of every 3 cycles, LCA_4 about 29 Hz, LCA_2 and LCA_5 50 Hz, the rest 100 Hz
      skip = {address for address, due in ((LCA_3, cycle % 3 != 1), (LCA_4, cycle % 10 in (0, 3, 7))) if not due}
      incoming = [msg for msg in base if msg[0] not in skip]
      if cycle % 2 == 0:
        incoming += _stock_frames(stock)
        stock += 1
      lib.set_timer(now // 1000)
      for msg in incoming:
        assert lib.safety_rx_hook(packet(msg))
        if start <= cycle <= self.resumed and RELAYED.get(msg[0]) == msg[2]:
          self.through[msg[0]] += lib.safety_fwd_hook(msg[2], msg[0]) != -1
      lib.safety_tick()
      lib.set_controls_allowed(True)
      pending.append((1_000_000_000 + now, incoming))
      if start <= cycle < self.resumed:
        continue
      cc.latActive = active and cycle >= 20
      cc.actuators.steeringAngleDeg = 0.0 if cycle < start else 60.0
      assert not ci.update(pending).steerFaultTemporary
      self.given[cycle] = [msg for _, frames in pending for msg in frames if RELAYED.get(msg[0]) == msg[2]]
      pending = []
      _, self.sent[cycle] = ci.apply(cc.as_reader(), 1_000_000_000 + now)
      for msg in self.sent[cycle]:
        assert lib.safety_tx_hook(packet(msg)), (cycle, hex(msg[0]), msg[1].hex())

  def copies(self, cycle):
    return Counter(msg[0] for msg in self.sent[cycle])

  def waiting(self, cycle):
    return Counter(msg[0] for msg in self.given[cycle])


@pytest.mark.parametrize('identity', CMA)
@pytest.mark.parametrize('phase', range(6))
@pytest.mark.parametrize('cycles', [3, 4, 5, 6, 8, 10, 15, 50])
def test_old_frames_are_dropped_only_once_panda_lets_stock_through(identity, cycles, phase):
  run = Freeze(identity, cycles, phase=phase)
  waiting, copies = run.waiting(run.resumed), run.copies(run.resumed)
  for address in RELAYED:
    if waiting[address] <= MAX_WAITING_FRAMES:
      assert copies[address] == waiting[address]
    else:
      assert copies[address] == 1
      # the car wasn't left without this message: panda had already handed it back
      assert run.through[address] > 0


@pytest.mark.parametrize('identity', CMA)
@pytest.mark.parametrize('cycles', [15, 50, 100])
def test_only_the_newest_frame_goes_out_after_a_long_freeze(identity, cycles):
  run = Freeze(identity, cycles)
  assert run.copies(run.resumed) == dict.fromkeys(RELAYED, 1)
  assert _counters(run.sent[run.resumed]) == tuple(c[-1:] for c in _counters(run.given[run.resumed]))


@pytest.mark.parametrize('identity', CMA)
@pytest.mark.parametrize('cycles', [0, 1, 2])
def test_a_short_delay_still_replaces_every_frame_in_order(identity, cycles):
  run = Freeze(identity, cycles)
  assert run.copies(run.resumed) == run.waiting(run.resumed)
  assert _counters(run.sent[run.resumed]) == _counters(run.given[run.resumed])


@pytest.mark.parametrize('identity', CMA)
@pytest.mark.parametrize('cycles', [10, 50])
def test_every_frame_is_replaced_again_right_after(identity, cycles):
  run = Freeze(identity, cycles)
  after = [cycle for cycle in run.sent if cycle > run.resumed]
  assert len(after) == 59
  for cycle in after:
    assert run.copies(cycle) == run.waiting(cycle)
    assert _counters(run.sent[cycle]) == _counters(run.given[cycle])


@pytest.mark.parametrize('identity', CMA)
def test_nothing_is_sent_after_a_freeze_when_not_steering(identity):
  assert not any(Freeze(identity, 50, active=False).sent.values())


def test_newest_after_freeze():
  assert newest_after_freeze([]) == []
  assert newest_after_freeze([1, 2, 3]) == [1, 2, 3]
  assert newest_after_freeze([1, 2, 3, 4]) == [4]
