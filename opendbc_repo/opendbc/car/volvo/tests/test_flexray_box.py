"""SPA / Polestar 2 with the FlexRay box on bus 1: detection, CarState from FlexRay, the FlexRay box
session and the dev ASDM injection path, run through CarInterface and the native safety mode together."""
import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car import flexray_box as fb
from opendbc.car import car_helpers
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.volvo.discovery import NORMAL_BUS_LAYOUT
from opendbc.car.volvo.interface import CarInterface
from opendbc.car.volvo.tests.test_cma import CMA, packet, sources
from opendbc.car.volvo.tests.test_selected_discovery import VIN, VolvoCan, discover
from opendbc.car.volvo.values import CAR, FLEXRAY_BOX_BUS, CarControllerParams, VolvoFlags, VolvoSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py

FLEXRAY = CANPacker('volvo_flexray_generated')
GENUINE_ASDM = {
  'ENABLE_BIT': 1, 'ENABLE_BIT_2': 1, 'ASDM_ACCEL_DECEL_REQUEST': -50 / 128, 'ASDM_ACCEL_DECEL_AUX_A': -40, 'PADDING': 1,
  'ASDM_ACCEL_DECEL_AUX_B': 60, 'FORWARDED_BYTES_1': 0x540000 | 0x4321, 'FORWARDED_BYTES_2': 0x0, 'FORWARDED_BYTES_3': 0x1_2345_6789,
  'FORWARDED_BYTES_4': 0x12345678, 'FORWARDED_BYTES_5': 0x0102030405AB, 'FORWARDED_BYTES_6': 0xA0B0C0D0E0F0,
  'FORWARDED_BYTES_7': 0x78, 'TAIL_CHECKSUM': 156, 'FORWARDED_BYTES_8': 0x00, 'TAIL_COUNTER': 7,
}
# Genuine ASDM tail checksum (byte 29) for each tail counter (byte 31), with bytes 28/30 = 0x78/0x00 (route 00000052)
ASDM_TAIL_CHECKSUMS = (104, 245, 79, 210, 38, 187, 1, 156, 244, 105, 211, 78, 186, 39, 157)


def flexray_box_fingerprint():
  fp = gen_empty_fingerprint()
  fp[FLEXRAY_BOX_BUS][fb.CANID_HEARTBEAT] = fb.HEARTBEAT_LEN
  return fp


def flexray_box_interface(identity, alpha=False):
  cls = interfaces[identity]
  cp = cls.get_params(identity, flexray_box_fingerprint(), [], alpha, False, False)
  return cp, cls(cp)


def flexray(name, values, cycle, source=fb.SRC_ECU):
  _, data, _ = FLEXRAY.make_can_msg(name, FLEXRAY_BOX_BUS, values)
  frame_id = {'VCU_STATUS_0E': 14, 'VCU_STATUS_1C': 28, 'ASDM': 10, 'SWM': 20, 'LIGHTS': 30}[name]
  return fb.forward_id(source, frame_id, cycle), data, FLEXRAY_BOX_BUS


def flexray_box_sources(identity, frame, *, cruise=True, heartbeat=True, cruise_frame=True, counter=None, blinker=None,
                        pedal=None, lamps=None, asdm_step=2, speed=None):
  """bus 0/2 as on any SPA car; bus 1 is the FlexRay box: a 10 Hz heartbeat and forwarded frames 14, 10 and 20 at 50 Hz.
  blinker: None = no SWM frame, else 'left', 'right' or '' (SWM present, no indication).
  pedal: None = no VCU_STATUS_1C frame, else the accelerator pedal position in percent.
  lamps: None = no LIGHTS frame, else (left, right) turn signal lamp state.
  asdm_step: forward ASDM every this many frames (its own clock, independent of the others).
  speed: None = the default SPEED frame, else raw SPEED counts (m/s = counts * SPEED_TO_MS)."""
  result = [m for m in sources(identity, frame=frame) if m[2] != FLEXRAY_BOX_BUS]
  if speed is not None:
    mid = CANPacker('volvo_mid_1')
    result = [mid.make_can_msg('SPEED', 0, {'SPEED': speed}) if m[0] == mid.make_can_msg('SPEED', 0, {})[0] else m for m in result]
  if heartbeat and frame % 10 == 0:
    result.append((fb.CANID_HEARTBEAT, fb.build_heartbeat((frame // 10) if counter is None else counter), FLEXRAY_BOX_BUS))
  if frame % 2 == 0:
    cycle = (frame * 2) % 64  # cycle % 4 == 0, as subscribed
    if cruise_frame:
      result.append(flexray('VCU_STATUS_0E', {'CRUISE_ENABLED': int(cruise)}, cycle))
    if pedal is not None:
      result.append(flexray('VCU_STATUS_1C', {'ACCEL_PEDAL': pedal}, cycle))
  if frame % asdm_step == 0:
    result.append(flexray('ASDM', GENUINE_ASDM, (frame * 4) % 64))  # cycle % 4 == 0, as subscribed
  if frame % 2 == 0:
    cycle = (frame * 2) % 64
    if blinker is not None:
      result.append(flexray('SWM', {'LEFT_SIGNAL_ACTIVE': int(blinker == 'left'), 'RIGHT_SIGNAL_ACTIVE': int(blinker == 'right')},
                            cycle, source=fb.SRC_VEHICLE))
    if lamps is not None:
      result.append(flexray('LIGHTS', {'LEFT_SIGNAL_LAMP': int(lamps[0]), 'RIGHT_SIGNAL_LAMP': int(lamps[1])}, cycle,
                            source=fb.SRC_VEHICLE))
  return result


def start_safety(cp):
  lib = libsafety_py.libsafety
  lib.set_alternative_experience(0)
  assert lib.set_safety_hooks(cp.safetyConfigs[0].safetyModel.raw, cp.safetyConfigs[0].safetyParam) == 0
  lib.init_tests()
  return lib


def run(ci, lib, cc, frames, start=0, **kwargs):
  """Steps host and panda together at 100 Hz; returns (states, TX frames) and asserts panda accepts every TX."""
  states, sent = [], []
  identity = ci.CP.carFingerprint
  for frame in range(start, start + frames):
    now = 1_000_000_000 + frame * 10_000_000
    incoming = flexray_box_sources(identity, frame, **kwargs)
    lib.set_timer(frame * 10000)
    for msg in incoming:
      assert lib.safety_rx_hook(packet(msg))
    if frame % 100 == 0:
      lib.safety_tick()
    states.append(ci.update([(now, incoming)]))
    _, output = ci.apply(cc.as_reader(), now)
    for msg in output:
      assert lib.safety_tx_hook(packet(msg)), (frame, hex(msg[0]))
    sent += output
  return states, sent


def car_control(enabled=True):
  cc = structs.CarControl.new_message()
  cc.enabled = enabled
  cc.actuators.steeringAngleDeg = 0
  return cc


@pytest.mark.parametrize('identity', CMA)
def test_detection_sets_flags_and_safety_param(identity):
  cp, _ = flexray_box_interface(identity)
  assert cp.flags == VolvoFlags.FLEXRAY_BOX
  assert cp.safetyConfigs[0].safetyParam == VolvoSafetyFlags.FLEXRAY_BOX
  assert cp.alphaLongitudinalAvailable and not cp.openpilotLongitudinalControl

  cp_dev, _ = flexray_box_interface(identity, alpha=True)
  assert cp_dev.flags == VolvoFlags.FLEXRAY_BOX | VolvoFlags.FLEXRAY_INJECT_DEV
  assert cp_dev.openpilotLongitudinalControl and cp_dev.longitudinalActuatorDelay == 0.5
  assert list(cp_dev.longitudinalTuning.kiV) == [0.]

  cls = interfaces[identity]
  plain = cls.get_params(identity, gen_empty_fingerprint(), [], True, False, False)
  assert plain.flags == 0 and plain.safetyConfigs[0].safetyParam == 0 and not plain.alphaLongitudinalAvailable


@pytest.mark.parametrize('identity', ('VOLVO_V40', 'VOLVO_V60'))
def test_other_platforms_ignore_the_heartbeat(identity):
  cp, _ = flexray_box_interface(identity)
  assert cp.flags == 0
  assert cp.safetyConfigs[0].safetyParam in (VolvoSafetyFlags.C1, VolvoSafetyFlags.EUCD)


def test_parsers_follow_the_flag():
  _, ci = flexray_box_interface('POLESTAR_2')
  assert Bus.adas in ci.can_parsers and Bus.pt not in ci.can_parsers
  cls = interfaces['POLESTAR_2']
  plain = cls(cls.get_params('POLESTAR_2', gen_empty_fingerprint(), [], False, False, False))
  assert Bus.pt in plain.can_parsers and Bus.adas not in plain.can_parsers


@pytest.mark.parametrize('identity', CMA)
def test_cruise_from_flexray_engages_host_and_panda(identity):
  cp, ci = flexray_box_interface(identity)
  lib = start_safety(cp)
  states, sent = run(ci, lib, car_control(), 50, cruise=False)
  assert not states[-1].cruiseState.enabled and not lib.get_controls_allowed()

  states, sent = run(ci, lib, car_control(), 250, start=50)
  assert all(s.canValid for s in states[50:])
  assert states[-1].cruiseState.enabled and not states[-1].gasPressed
  assert lib.get_controls_allowed()

  addresses = {m[0] for m in sent}
  assert fb.CANID_HOST_HEARTBEAT in addresses and fb.CANID_CMD in addresses
  assert 0x0A not in addresses  # no injection without the dev flag
  assert all(m[2] == FLEXRAY_BOX_BUS for m in sent if m[0] in (fb.CANID_HOST_HEARTBEAT, fb.CANID_CMD))


def test_cruise_off_disengages():
  cp, ci = flexray_box_interface('POLESTAR_2')
  lib = start_safety(cp)
  run(ci, lib, car_control(), 100)
  assert lib.get_controls_allowed()
  states, _ = run(ci, lib, car_control(), 10, start=100, cruise=False)
  assert not states[-1].cruiseState.enabled and not lib.get_controls_allowed()


def test_heartbeat_loss_disengages_host_and_panda():
  cp, ci = flexray_box_interface('POLESTAR_2')
  lib = start_safety(cp)
  run(ci, lib, car_control(), 100)
  states, _ = run(ci, lib, car_control(), 240, start=100, heartbeat=False)
  assert states[-1].cruiseState.enabled and lib.get_controls_allowed()  # within the 2.5 s window
  states, _ = run(ci, lib, car_control(), 30, start=340, heartbeat=False)
  assert not states[-1].cruiseState.enabled
  assert not lib.get_controls_allowed()

  # Heartbeat back with cruise still on: a fresh rising edge on both sides, as with any cruise flicker.
  states, _ = run(ci, lib, car_control(), 30, start=370)
  assert states[-1].cruiseState.enabled and lib.get_controls_allowed()


def test_cruise_frame_loss_disengages_host_and_panda():
  cp, ci = flexray_box_interface('POLESTAR_2')
  lib = start_safety(cp)
  run(ci, lib, car_control(), 100)
  states, _ = run(ci, lib, car_control(), 20, start=100, cruise_frame=False)
  assert states[-1].cruiseState.enabled and lib.get_controls_allowed()
  states, _ = run(ci, lib, car_control(), 10, start=120, cruise_frame=False)
  assert not states[-1].cruiseState.enabled and states[-1].canValid
  assert not lib.get_controls_allowed()


def test_can_valid_and_session_starts_before_the_flexray_box_forwards():
  # The FlexRay box forwards nothing until SUBSCRIBE, and card only sends it once CAN is valid: no deadlock.
  cp, ci = flexray_box_interface('POLESTAR_2')
  lib = start_safety(cp)
  states, sent = run(ci, lib, car_control(enabled=False), 100, cruise_frame=False)
  assert all(s.canValid for s in states[20:]) and not any(s.canTimeout for s in states[20:])
  assert not any(s.cruiseState.enabled for s in states)
  addresses = {m[0] for m in sent}
  assert fb.CANID_HOST_HEARTBEAT in addresses and fb.CANID_CMD in addresses


def test_blinkers_from_flexray_swm():
  cp, ci = flexray_box_interface('POLESTAR_2')
  lib = start_safety(cp)
  states, _ = run(ci, lib, car_control(), 50, blinker='')
  assert not states[-1].leftBlinker and not states[-1].rightBlinker
  states, _ = run(ci, lib, car_control(), 10, start=50, blinker='left')
  assert states[-1].leftBlinker and not states[-1].rightBlinker
  states, _ = run(ci, lib, car_control(), 10, start=60, blinker='right')
  assert states[-1].rightBlinker and not states[-1].leftBlinker
  assert all(s.canValid for s in states)

  # A stale SWM frame (subscription lost, FlexRay box gone) must not leave a blinker latched on
  states, _ = run(ci, lib, car_control(), 20, start=70)
  assert states[-1].rightBlinker  # within 250 ms
  states, _ = run(ci, lib, car_control(), 10, start=90)
  assert not states[-1].rightBlinker and states[-1].canValid
  states, _ = run(ci, lib, car_control(), 10, start=100, blinker='left', heartbeat=False)
  states, _ = run(ci, lib, car_control(), 260, start=110, blinker='left', heartbeat=False)
  assert not states[-1].leftBlinker


def test_signal_lamps_from_flexray_lights():
  cp, ci = flexray_box_interface('POLESTAR_2')
  lib = start_safety(cp)
  run(ci, lib, car_control(), 50)
  assert ci.CS.signal_lamps is None  # no LIGHTS frame yet
  run(ci, lib, car_control(), 10, start=50, blinker='left', lamps=(True, False))
  assert ci.CS.signal_lamps == (True, False)
  # The lamp flashes while SWM holds the indication: leftBlinker follows SWM, not the lamp
  states, _ = run(ci, lib, car_control(), 10, start=60, blinker='left', lamps=(False, False))
  assert ci.CS.signal_lamps == (False, False) and states[-1].leftBlinker
  run(ci, lib, car_control(), 10, start=70, blinker='', lamps=(True, True))
  assert ci.CS.signal_lamps == (True, True)

  # Stale LIGHTS or a missing FlexRay box: unknown, not latched
  run(ci, lib, car_control(), 30, start=80, blinker='')
  assert ci.CS.signal_lamps is None
  run(ci, lib, car_control(), 10, start=110, lamps=(True, False))
  assert ci.CS.signal_lamps == (True, False)
  run(ci, lib, car_control(), 270, start=120, lamps=(True, False), heartbeat=False)
  assert ci.CS.signal_lamps is None


def test_lights_subscribed_on_the_vehicle_side():
  from opendbc.car.volvo.values import FLEXRAY_BOX_CONFIG, FLEXRAY_LIGHTS
  assert FLEXRAY_BOX_CONFIG.route_map[FLEXRAY_LIGHTS].source == fb.SRC_VEHICLE


def test_gas_from_flexray_vcu_status_1c():
  cp, ci = flexray_box_interface('POLESTAR_2')
  lib = start_safety(cp)
  states, _ = run(ci, lib, car_control(), 50, pedal=0)
  assert not states[-1].gasPressed
  states, _ = run(ci, lib, car_control(), 10, start=50, pedal=0.75)
  assert not states[-1].gasPressed
  states, _ = run(ci, lib, car_control(), 10, start=60, pedal=20)
  assert states[-1].gasPressed and states[-1].canValid

  # A stale VCU_STATUS_1C frame must not leave gas latched on
  states, _ = run(ci, lib, car_control(), 30, start=70)
  assert not states[-1].gasPressed


def test_gas_subscribed():
  from opendbc.car.volvo.values import FLEXRAY_BOX_CONFIG, FLEXRAY_VCU_STATUS_1C
  assert FLEXRAY_VCU_STATUS_1C in FLEXRAY_BOX_CONFIG.route_map


def test_blinkers_subscribed():
  from opendbc.car.volvo.values import FLEXRAY_BOX_CONFIG, FLEXRAY_SWM
  assert FLEXRAY_SWM in FLEXRAY_BOX_CONFIG.route_map


def test_injected_copy_does_not_count_as_cruise():
  cp, _ = flexray_box_interface('POLESTAR_2')
  lib = start_safety(cp)
  for frame in range(50):
    lib.set_timer(frame * 10000)
    for msg in [(fb.CANID_HEARTBEAT, fb.build_heartbeat(frame), FLEXRAY_BOX_BUS),
                flexray('VCU_STATUS_0E', {'CRUISE_ENABLED': 1}, 0, source=fb.SRC_INJECTED)]:
      lib.safety_rx_hook(packet(msg))
  assert not lib.get_controls_allowed()


def test_dev_injection_copies_genuine_asdm():
  cp, ci = flexray_box_interface('POLESTAR_2', alpha=True)
  lib = start_safety(cp)
  _, sent = run(ci, lib, car_control(enabled=False), 20)  # openpilot engages after panda allows controls
  assert not any(m[0] == 0x0A for m in sent)
  _, sent = run(ci, lib, car_control(), 200, start=20)
  asdm = [m for m in sent if m[0] == 0x0A]
  assert len(asdm) == 100  # 50 Hz
  _, genuine, _ = FLEXRAY.make_can_msg('ASDM', FLEXRAY_BOX_BUS, GENUINE_ASDM)
  for _, data, bus in asdm:
    assert bus == FLEXRAY_BOX_BUS and len(data) == 32
    # everything the FlexRay box splices is the genuine frame, request included, but for the next frame's tail counter
    assert data[8:29] == genuine[8:29] and data[30] == genuine[30]
    assert (data[31], data[29]) == (8, ASDM_TAIL_CHECKSUMS[8])
  # Nothing ACKs here, so the session keeps retrying SUBSCRIBE before configuring the channel
  # (the full sequence is covered in opendbc/car/tests/test_flexray_box.py).
  assert {m[1][1] for m in sent if m[0] == fb.CANID_CMD} == {fb.CMD_SUBSCRIBE}


@pytest.mark.parametrize('seed', range(5))
def test_asdm_dbc_covers_every_payload_bit(seed):
  # The FlexRay box sends the whole frame from the comma's payload: a bit the DBC doesn't cover would go out as 0
  import random
  from opendbc.can import CANParser
  rng = random.Random(seed)
  raw = bytes(rng.randrange(256) for _ in range(32)) if seed else bytes([0xFF] * 32)
  cp = CANParser('volvo_flexray_generated', [('ASDM', float('nan'))], FLEXRAY_BOX_BUS)
  cp.update([(1, [(10, raw, FLEXRAY_BOX_BUS)])])
  _, packed, _ = FLEXRAY.make_can_msg('ASDM', FLEXRAY_BOX_BUS, dict(cp.vl['ASDM']))
  assert packed == raw


def test_asdm_tail_checksum_delta_matches_genuine_frames():
  from opendbc.car.volvo.helpers import asdm_tail_checksum_delta
  for a, crc_a in enumerate(ASDM_TAIL_CHECKSUMS):
    for b, crc_b in enumerate(ASDM_TAIL_CHECKSUMS):
      assert crc_a ^ asdm_tail_checksum_delta(a, b) == crc_b


@pytest.mark.parametrize('counter', range(15))
def test_asdm_payload_carries_the_next_tail_counter(counter):
  from opendbc.car.volvo.volvocan import create_asdm_message
  genuine = GENUINE_ASDM | {'TAIL_COUNTER': counter, 'TAIL_CHECKSUM': ASDM_TAIL_CHECKSUMS[counter]}
  _, data, _ = create_asdm_message(FLEXRAY, genuine, 0.5, FLEXRAY_BOX_BUS)
  following = (counter + 1) % 15  # 14 wraps to 0
  assert (data[31], data[29]) == (following, ASDM_TAIL_CHECKSUMS[following])
  assert (data[28], data[30]) == (0x78, 0x00)


def test_asdm_payload_forwards_the_tail_counter_high_nibble():
  from opendbc.car.volvo.volvocan import create_asdm_message
  genuine = GENUINE_ASDM | {'FORWARDED_BYTES_8': 0x05A, 'TAIL_COUNTER': 3, 'TAIL_CHECKSUM': ASDM_TAIL_CHECKSUMS[3]}
  _, data, _ = create_asdm_message(FLEXRAY, genuine, 0.5, FLEXRAY_BOX_BUS)
  assert (data[30], data[31]) == (0x05, 0xA4)  # the counter is only the low nibble of byte 31


def test_asdm_payload_leaves_an_unexpected_tail_counter_alone():
  from opendbc.car.volvo.volvocan import create_asdm_message
  _, data, _ = create_asdm_message(FLEXRAY, GENUINE_ASDM | {'TAIL_COUNTER': 15, 'TAIL_CHECKSUM': 0x42}, 0.5, FLEXRAY_BOX_BUS)
  assert (data[31], data[29]) == (15, 0x42)


@pytest.mark.parametrize('asdm_step', (1, 3, 5))
def test_dev_injection_sends_one_payload_per_genuine_asdm_frame(asdm_step):
  cp, ci = flexray_box_interface('POLESTAR_2', alpha=True)
  lib = start_safety(cp)
  run(ci, lib, car_control(enabled=False), 20, asdm_step=asdm_step)
  sent_frames = []
  for frame in range(20, 320):
    _, sent = run(ci, lib, car_control(), 1, start=frame, asdm_step=asdm_step)
    if any(m[0] == 0x0A for m in sent):
      sent_frames.append(frame)
  assert sent_frames == [f for f in range(20, 320) if f % asdm_step == 0]  # in the update the frame arrived, never twice


@pytest.mark.parametrize('alpha', (False, True))
def test_flexray_long_set_speed_latches_at_engagement(alpha):
  from opendbc.car.volvo.values import FLEXRAY_LONG_MIN_SET_SPEED
  cp, ci = flexray_box_interface('POLESTAR_2', alpha=alpha)
  lib = start_safety(cp)
  # Never engaged: no set speed yet (0 reads as unset), so OP long doesn't plan
  states, _ = run(ci, lib, car_control(enabled=False), 40, cruise=False, speed=5000)
  assert states[-1].cruiseState.speed == 0
  engage_v = states[-1].vEgo
  assert engage_v > FLEXRAY_LONG_MIN_SET_SPEED

  # Latched at the engaging update and held, even as the car then slows toward the stop
  states, _ = run(ci, lib, car_control(), 10, start=40, speed=5000)
  slowing, _ = run(ci, lib, car_control(), 30, start=50, speed=1000)
  engaged = [s for s in states + slowing if s.cruiseState.enabled]
  assert len(engaged) > 30 and engaged[-1].vEgo < engage_v / 2
  assert all(s.cruiseState.speed == pytest.approx(engage_v if alpha else 0) for s in engaged)


def test_flexray_long_set_speed_floor_at_low_speed():
  from opendbc.car.volvo.values import FLEXRAY_LONG_MIN_SET_SPEED
  cp, ci = flexray_box_interface('POLESTAR_2', alpha=True)
  lib = start_safety(cp)
  states, _ = run(ci, lib, car_control(enabled=False), 40, cruise=False, speed=200)
  assert 0 < states[-1].vEgo < FLEXRAY_LONG_MIN_SET_SPEED  # crawling: engaging here would leave OP nothing to plan to
  states, _ = run(ci, lib, car_control(), 2, start=40, speed=200)
  assert states[-1].cruiseState.speed == pytest.approx(FLEXRAY_LONG_MIN_SET_SPEED)
  assert FLEXRAY_LONG_MIN_SET_SPEED == pytest.approx(4.4704)  # 10 mph


@pytest.mark.parametrize('op_accel, expected', ((-2.0, -2.0), (1.5, GENUINE_ASDM['ASDM_ACCEL_DECEL_REQUEST'])))
def test_long_active_brakes_harder_but_never_accelerates_past_stock(op_accel, expected):
  cp, ci = flexray_box_interface('POLESTAR_2', alpha=True)
  lib = start_safety(cp)
  run(ci, lib, car_control(enabled=False), 20)
  cc = car_control()
  cc.longActive = True
  cc.actuators.accel = op_accel
  _, sent = run(ci, lib, cc, 20, start=20)
  asdm = [m for m in sent if m[0] == 0x0A]
  assert asdm
  from opendbc.can import CANParser
  parser = CANParser('volvo_flexray_generated', [('ASDM', float('nan'))], FLEXRAY_BOX_BUS)
  for _, data, _ in asdm:
    parser.update([(1, [(10, data, FLEXRAY_BOX_BUS)])])
    assert parser.vl['ASDM']['ASDM_ACCEL_DECEL_REQUEST'] == expected


def test_dev_injection_needs_engagement():
  cp, ci = flexray_box_interface('POLESTAR_2', alpha=True)
  lib = start_safety(cp)
  _, sent = run(ci, lib, car_control(enabled=False), 200)
  assert not any(m[0] == 0x0A for m in sent)


@pytest.mark.parametrize('accel', (0.0, 1.0, -1.5, -3.5, 2.0, 0.0078125))
def test_asdm_repack_is_byte_exact(accel):
  """The injected frame is rebuilt from the parsed signals, so the packed signals must tile frame 10 exactly:
  anything missing leaves zeroed bits, and any extra signal of another cycle index overlaps these and writes
  stale bits over the accel request (DBC frame 10 also describes index 1)."""
  from opendbc.can import CANParser
  from opendbc.car.volvo.volvocan import create_asdm_message
  parser = CANParser('volvo_flexray_generated', [('ASDM', float('nan'))], FLEXRAY_BOX_BUS)
  for genuine in (bytes(range(32)), bytes(range(255, 223, -1)), bytes(32), b'\xff' * 32):
    parser.update([(1, [(10, genuine, FLEXRAY_BOX_BUS)])])
    vl = dict(parser.vl['ASDM'])
    _, repacked, _ = create_asdm_message(FLEXRAY, vl, accel, FLEXRAY_BOX_BUS)
    parser.update([(2, [(10, repacked, FLEXRAY_BOX_BUS)])])
    assert parser.vl['ASDM']['ASDM_ACCEL_DECEL_REQUEST'] == accel
    # every byte but the accel request (8, 9), the tail checksum (29) and the tail counter (31) survives
    untouched = [i for i in range(32) if i not in (8, 9, 29, 31)]
    assert [repacked[i] for i in untouched] == [genuine[i] for i in untouched]


@pytest.mark.parametrize('accel, raw', ((-3.5, -448), (2.0, 256), (-5.0, -448), (3.0, 256), (0.0, 0)))
def test_asdm_clip_matches_safety_bounds(accel, raw):
  from opendbc.car.volvo.volvocan import create_asdm_message
  import numpy as np
  clipped = float(np.clip(accel, CarControllerParams.ASDM_ACCEL_MIN, CarControllerParams.ASDM_ACCEL_MAX))
  _, data, _ = create_asdm_message(FLEXRAY, GENUINE_ASDM, clipped, FLEXRAY_BOX_BUS)
  value = (data[8] << 2) | (data[9] >> 6)
  assert value - 1024 * (value >> 9) == raw


# ---- manually selected car: get_car() with a forced candidate still runs the CAN fingerprint ----

class FlexRayBoxCan(VolvoCan):
  """VolvoCan plus bus 1 as either the FlexRay box (rev1: on the CAN3/OBD pins, heartbeat every 10th read, i.e. 10 Hz at
  10 ms per read) or front_1 (the normal harness: on the CAN1 pins)."""
  def __init__(self, *, flexray_box, heartbeat_every=10):
    super().__init__()
    self.flexray_box = flexray_box
    self.heartbeat_every = heartbeat_every
    self.reads = 0
    self.obd = False

  def set_obd(self, enabled):
    self.obd = enabled

  def recv(self, wait_for_one=False):
    packets = super().recv(wait_for_one)
    if self.obd:
      if self.flexray_box and self.reads % self.heartbeat_every == 0:
        packets[0].append(CanData(fb.CANID_HEARTBEAT, fb.build_heartbeat(self.reads // self.heartbeat_every, comma_alive=False),
                                  FLEXRAY_BOX_BUS))
    elif not self.flexray_box:
      packets[0] += [CanData(address, bytes(8), FLEXRAY_BOX_BUS) for (bus, address) in NORMAL_BUS_LAYOUT if bus == FLEXRAY_BOX_BUS]
    self.reads += 1
    return packets


def cached_s60(flags=0):
  cp = CarInterface.get_non_essential_params(CAR.VOLVO_S60_RECHARGE)
  cp.carVin = VIN
  cp.carFw = [{'ecu': 'engine', 'address': 0x7E0, 'fwVersion': b'S60', 'brand': 'volvo', 'bus': 0}]
  cp.flags = flags
  return cp


@pytest.mark.parametrize('env_selection', (False, True), ids=('selected', 'FINGERPRINT_env'))
@pytest.mark.parametrize('flexray_box', (True, False), ids=('flexray_box', 'front_1'))
def test_selected_car_still_detects_the_flexray_box(flexray_box, env_selection):
  peer = FlexRayBoxCan(flexray_box=flexray_box)
  ci, callbacks = discover(peer, CAR.VOLVO_S60_RECHARGE, env_selection=env_selection)
  assert callbacks[-1] is flexray_box  # bus 1 stays on the OBD pins only with the FlexRay box
  assert ci.CP.carFingerprint == CAR.VOLVO_S60_RECHARGE
  assert ci.CP.fingerprintSource == car_helpers.CarParams.FingerprintSource.fixed
  assert bool(ci.CP.flags & VolvoFlags.FLEXRAY_BOX) == flexray_box
  assert ci.CP.safetyConfigs[0].safetyParam == (VolvoSafetyFlags.FLEXRAY_BOX if flexray_box else 0)
  assert (Bus.adas in ci.can_parsers) == flexray_box and (Bus.pt in ci.can_parsers) != flexray_box
  # Nothing goes out on the FlexRay box's bus during startup, so the FlexRay box keeps beating at 10 Hz.
  assert all(frame.src != FLEXRAY_BOX_BUS for frame in peer.sent)


@pytest.mark.parametrize('flexray_box', (True, False), ids=('flexray_box', 'front_1'))
def test_cached_params_do_not_carry_the_flexray_box_flag(flexray_box):
  """A cached CarParams skips the FW query but not the CAN fingerprint: the flag follows what is on bus 1 now."""
  peer = FlexRayBoxCan(flexray_box=flexray_box)
  ci, _ = discover(peer, CAR.VOLVO_S60_RECHARGE, cached=cached_s60(flags=0 if flexray_box else VolvoFlags.FLEXRAY_BOX.value))
  assert ci.CP.carFw  # the cache was used
  assert bool(ci.CP.flags & VolvoFlags.FLEXRAY_BOX) == flexray_box
  assert ci.CP.safetyConfigs[0].safetyParam == (VolvoSafetyFlags.FLEXRAY_BOX if flexray_box else 0)
