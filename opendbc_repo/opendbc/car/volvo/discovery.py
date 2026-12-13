"""Recognize recorded Polestar normal wiring before the generic OBD scan."""
import time

from opendbc.car.flexray_box import CANID_HEARTBEAT, HEARTBEAT_LEN
from opendbc.car.volvo.values import FLEXRAY_BOX_BUS

# Mirrored PT/camera and independent front-ECM sources select diagnostic wiring
# only. Live CAN fingerprinting still owns vehicle and control identity.
NORMAL_BUS_LAYOUT = {(bus, address): 8 for bus in (0, 2)
                     for address in (0x15, 0x16, 0x17, 0x45, 0x55, 0x58)}
NORMAL_BUS_LAYOUT.update({(1, address): 8 for address in (0x23, 0x35, 0x70, 0x116)})


def normal_bus_topology(fingerprint):
  return all(fingerprint.get(bus, {}).get(address) == size
             for (bus, address), size in NORMAL_BUS_LAYOUT.items())


FLEXRAY_BOX_PROBE_S = 0.3


def probe_flexray_box(can_recv, set_obd_multiplexing) -> bool:
  """The FlexRay box has its CAN-FD link on the CAN3 (OBD) pins, so panda bus 1 only sees it with OBD
  multiplexing on. Switches to the OBD pins and listens for a heartbeat. With one, bus 1 is left on the OBD pins
  for CAN fingerprinting and returns True; without one, switches back to the normal pins and returns False."""
  set_obd_multiplexing(True)
  can_recv()  # drop frames received on the normal pins before the switch
  deadline = time.monotonic() + FLEXRAY_BOX_PROBE_S
  found = False
  while not found and time.monotonic() < deadline:
    found = any(can.src == FLEXRAY_BOX_BUS and can.address == CANID_HEARTBEAT and len(can.dat) == HEARTBEAT_LEN
                for packets in can_recv(wait_for_one=True) for can in packets)
  if not found:
    set_obd_multiplexing(False)
  return found


# V60 (EUCD): camera FSM0/FSM1/FSM3 and the ECM's EngineData, mirrored on the PT and camera buses (route 00000004).
# Its engine FW answers on bus 0: the all-brand OBD scan switched bus 1, the ESR radar's, into a CAN2 error and
# interrupt storm that left the panda's interruptRateCan2 fault on for the whole drive.
V60_BUS_LAYOUT = {(bus, address): 8 for bus in (0, 2) for address in (0x51, 0x12A, 0x260, 0x270)}


def v60_bus_topology(fingerprint):
  return all(fingerprint.get(bus, {}).get(address) == size
             for (bus, address), size in V60_BUS_LAYOUT.items())
