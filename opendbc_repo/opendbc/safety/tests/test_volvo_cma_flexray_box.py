#!/usr/bin/env python3
"""
Volvo CMA/SPA with the FlexRay box on bus 1 (safetyParam 16, VOLVO_FLAG_FLEXRAY_BOX).
Modes: opendbc/safety/modes/volvo_cma.h with the car-agnostic opendbc/safety/modes/flexray_box.h.

Bus 1 carries no front_1 frames. Cruise comes from forwarded FlexRay frame 14 while the FlexRay box's
heartbeat is fresh; the comma may send the host heartbeat, a limited set of FlexRay box commands and the
ASDM_MUX accel request (bounded, only with controls allowed).
Companion to: opendbc/car/flexray_box.py, opendbc/car/volvo/carstate.py.
"""
import unittest

from opendbc.car import flexray_box as fb
from opendbc.car.structs import CarParams
from opendbc.car.volvo.interface import SAFETY_VOLVO
from opendbc.car.volvo.tests.test_cma import checksummed_lca_2, sources
from opendbc.car.volvo.values import VolvoSafetyFlags
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py

FLEXRAY_BOX_BUS = 1
ASDM_MUX = 0x0A
HEARTBEAT_MAX_AGE_US = 2500000  # FLEXRAY_BOX_HEARTBEAT_MAX_AGE_US
CRUISE_MAX_AGE_US = 250000      # VOLVO_FLEXRAY_BOX_CRUISE_MAX_AGE_US
ACCEL_MIN, ACCEL_MAX = -448, 256  # VOLVO_ASDM_ACCEL_MIN/MAX
# exactly what FlexRayBoxSession sends; GET_STATUS and CHANNEL_UNCONFIGURE stay offroad tools
ALLOWED_CMDS = (fb.CMD_INJECTOR_ENABLE, fb.CMD_CHANNEL_CONFIGURE, fb.CMD_SUBSCRIBE, fb.CMD_GET_INVENTORY, fb.CMD_SET_DATA_RATE)


def asdm(raw, base=bytes(32)):
  d = bytearray(base)
  value = raw & 0x3FF
  d[8] = value >> 2
  d[9] = (d[9] & 0x3F) | ((value & 0x3) << 6)
  return bytes(d)


class TestVolvoCMAFlexRayBox(unittest.TestCase):
  PARAM = VolvoSafetyFlags.FLEXRAY_BOX.value

  def setUp(self):
    self.flexray = CANPackerSafety('volvo_flexray_generated')
    self.mid = CANPackerSafety('volvo_mid_1')
    self.safety = libsafety_py.libsafety
    self.safety.set_alternative_experience(0)
    self.assertEqual(self.safety.set_safety_hooks(SAFETY_VOLVO, self.PARAM), 0)
    self.safety.init_tests()
    self.now = 0
    self.counter = 0

  def _rx(self, address, data, bus=FLEXRAY_BOX_BUS):
    self.safety.set_timer(self.now)
    return self.safety.safety_rx_hook(libsafety_py.make_CANPacket(address, bus, data))

  def _tx(self, address, data, bus=FLEXRAY_BOX_BUS):
    return self.safety.safety_tx_hook(libsafety_py.make_CANPacket(address, bus, data))

  def _heartbeat(self, data=None):
    self._rx(fb.CANID_HEARTBEAT, fb.build_heartbeat(self.counter) if data is None else data)
    self.counter += 1

  def _cruise(self, enabled, source=fb.SRC_ECU, frame_id=14, cycle=0, tag=fb.FWD_TAG_SINGLE, length=32):
    data = self.flexray.make_can_msg('VCU_STATUS', FLEXRAY_BOX_BUS, {'CRUISE_ENABLED': int(enabled)})[1]
    self._rx(fb.forward_id(source, frame_id, cycle, tag), data[:length])

  def _speed(self):
    self._rx(0x60, self.mid.make_can_msg('SPEED', 0, {'SPEED': 3000})[1], bus=0)

  def _engage(self):
    self._heartbeat()
    self._cruise(False)
    self._cruise(True)
    self.assertTrue(self.safety.get_controls_allowed())

  def _cmd(self, cmd, major=fb.PROTO_MAJOR):
    data = bytearray(fb.build_cmd(cmd, 1, b'\x01'))
    data[0] = (major << 4) | fb.PROTO_MINOR
    return self._tx(fb.CANID_CMD, bytes(data))

  # ---- mode selection ----

  def test_unknown_param_falls_back_to_no_output(self):
    self.assertEqual(self.safety.set_safety_hooks(SAFETY_VOLVO, self.PARAM + 1), -1)
    self.assertEqual(self.safety.get_current_safety_mode(), CarParams.SafetyModel.noOutput)

  def test_only_flexray_box_mode_routes_bus_1_to_the_obd_pins(self):
    # FlexRay box rev1's link is on the harness's OBD CAN pins; the panda switches bus 1 there for this mode only
    self.assertTrue(self.safety.get_obd_can_routing())
    for param in (0, VolvoSafetyFlags.C1.value, VolvoSafetyFlags.EUCD.value):
      self.assertEqual(self.safety.set_safety_hooks(SAFETY_VOLVO, param), 0)
      self.assertFalse(self.safety.get_obd_can_routing())
    self.assertEqual(self.safety.set_safety_hooks(SAFETY_VOLVO, self.PARAM), 0)
    self.assertTrue(self.safety.get_obd_can_routing())

  def test_rx_checks_need_no_front_1(self):
    # Every SPA RX check except ECM_1/BUS1_CRUISE_CONTROL, which never arrive on a FlexRay box car
    for frame in range(150):
      self.now = frame * 10000
      for address, data, bus in sources('POLESTAR_2', frame=frame):
        if bus != FLEXRAY_BOX_BUS:
          self._rx(address, data, bus)
      if frame % 100 == 0:
        self.safety.safety_tick()
    self.assertTrue(self.safety.safety_config_valid())
    self.assertFalse(self.safety.safety_test_toyota_rx_summary_invalid())  # safety_rx_checks_invalid, any mode

  def test_front_1_frames_ignored(self):
    pt = CANPackerSafety('volvo_front_1_spa')
    self._heartbeat()
    self._rx(*pt.make_can_msg('BUS1_CRUISE_CONTROL', FLEXRAY_BOX_BUS, {'CRUISE_CONTROL_SPA_ENABLED': 0})[:2])
    self._rx(*pt.make_can_msg('BUS1_CRUISE_CONTROL', FLEXRAY_BOX_BUS, {'CRUISE_CONTROL_SPA_ENABLED': 1})[:2])
    self.assertFalse(self.safety.get_controls_allowed())

  # ---- heartbeat ----

  def test_cruise_needs_heartbeat(self):
    self._cruise(True)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_invalid_heartbeats(self):
    good = fb.build_heartbeat()
    bad_crc = bytearray(good)
    bad_crc[7] ^= 0x01
    wrong_major = fb.build_heartbeat(proto_major=2)
    for data in (bytes(bad_crc), wrong_major, good[:7] + b'\x00' * 5, good[:6]):
      self.setUp()
      self._heartbeat(data)
      self._cruise(True)
      self.assertFalse(self.safety.get_controls_allowed(), data.hex())

  def test_heartbeat_on_other_bus_ignored(self):
    self._rx(fb.CANID_HEARTBEAT, fb.build_heartbeat(), bus=0)
    self._cruise(True)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_heartbeat_expiry(self):
    self._heartbeat()
    self.now = HEARTBEAT_MAX_AGE_US
    self._cruise(True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.setUp()
    self._heartbeat()
    self.now = HEARTBEAT_MAX_AGE_US + 1
    self._cruise(True)
    self.assertFalse(self.safety.get_controls_allowed())

  # ---- cruise from FlexRay ----

  def test_cruise_edges(self):
    self._engage()
    self._cruise(True)
    self.assertTrue(self.safety.get_controls_allowed())
    self._cruise(False)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_cruise_every_cycle_and_genuine_source(self):
    for source in (fb.SRC_VEHICLE, fb.SRC_ECU, fb.SRC_BYPASS):
      for cycle in (0, 5, 63):
        self.setUp()
        self._heartbeat()
        self._cruise(True, source=source, cycle=cycle)
        self.assertTrue(self.safety.get_controls_allowed(), (source, cycle))

  def test_cruise_ignores_other_frames(self):
    for kwargs in ({'source': fb.SRC_INJECTED}, {'frame_id': 15}, {'frame_id': 14 + 2048 // 2}, {'tag': fb.FWD_TAG_SEGMENTED},
                   {'length': 24}, {'length': 8}):
      self.setUp()
      self._heartbeat()
      self._cruise(True, **kwargs)
      self.assertFalse(self.safety.get_controls_allowed(), kwargs)

  def test_stale_cruise_frame_disengages_on_speed(self):
    self._engage()
    self.now = CRUISE_MAX_AGE_US
    self._heartbeat()
    self._speed()
    self.assertTrue(self.safety.get_controls_allowed())
    self.now = CRUISE_MAX_AGE_US + 1
    self._speed()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_stale_heartbeat_disengages_on_speed(self):
    self._engage()
    for t in range(0, HEARTBEAT_MAX_AGE_US + 1, 100000):
      self.now = t
      self._cruise(True)
      self._speed()
    self.assertTrue(self.safety.get_controls_allowed())
    self.now = HEARTBEAT_MAX_AGE_US + 10000
    self._cruise(True)
    self._speed()
    self.assertFalse(self.safety.get_controls_allowed())
    # Back with cruise still on: a new rising edge, as the host sees it
    self._heartbeat()
    self._cruise(True)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_speed_without_flexray_box_mode_leaves_controls(self):
    self.assertEqual(self.safety.set_safety_hooks(SAFETY_VOLVO, 0), 0)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self._speed()
    self.assertTrue(self.safety.get_controls_allowed())

  # ---- TX ----

  def test_host_heartbeat_allowed(self):
    self.assertTrue(self._tx(fb.CANID_HOST_HEARTBEAT, bytes(12)))
    self.assertFalse(self._tx(fb.CANID_HOST_HEARTBEAT, bytes(12), bus=0))
    self.assertFalse(self._tx(fb.CANID_HOST_HEARTBEAT, bytes(8)))

  def test_cmd_opcodes(self):
    for cmd in range(0x100):
      self.assertEqual(self._cmd(cmd), cmd in ALLOWED_CMDS, hex(cmd))
    self.assertFalse(self._cmd(fb.CMD_SUBSCRIBE, major=2))
    self.assertFalse(self._tx(fb.CANID_CMD, fb.build_cmd(fb.CMD_SUBSCRIBE, 0)[:48]))

  def test_set_data_rate_codes(self):
    for code in range(0x100):
      self.assertEqual(self._tx(fb.CANID_CMD, fb.build_cmd(fb.CMD_SET_DATA_RATE, 1, bytes([code]))), code <= 1, code)
    self.assertFalse(self._tx(fb.CANID_CMD, fb.build_cmd(fb.CMD_SET_DATA_RATE, 1)))  # no argument

  def test_asdm_needs_controls_and_fresh_flexray_box(self):
    self.assertFalse(self._tx(ASDM_MUX, asdm(0)))
    self._engage()
    self.assertTrue(self._tx(ASDM_MUX, asdm(0)))
    self.assertFalse(self._tx(ASDM_MUX, asdm(0), bus=0))
    self.now = CRUISE_MAX_AGE_US + 1
    self.safety.set_timer(self.now)
    self.assertFalse(self._tx(ASDM_MUX, asdm(0)))

  def test_asdm_accel_bounds(self):
    self._engage()
    base = bytes(range(32))  # bits around the request must not matter
    for raw in range(-512, 512):
      self.assertEqual(self._tx(ASDM_MUX, asdm(raw, base)), ACCEL_MIN <= raw <= ACCEL_MAX, raw)

  def test_flexray_box_tx_not_allowed_without_flexray_box_mode(self):
    self.assertEqual(self.safety.set_safety_hooks(SAFETY_VOLVO, 0), 0)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(fb.CANID_HOST_HEARTBEAT, bytes(12)))
    self.assertFalse(self._tx(fb.CANID_CMD, fb.build_cmd(fb.CMD_SUBSCRIBE, 0)))
    self.assertFalse(self._tx(ASDM_MUX, asdm(0)))

  def test_lateral_replacements_still_allowed(self):
    # The FlexRay box mode keeps the SPA lateral TX list; LCA_2 is one of the replaced frames.
    self._engage()
    address, data, _ = checksummed_lca_2()
    self.assertTrue(self._tx(address, data, bus=2))


if __name__ == "__main__":
  unittest.main()
