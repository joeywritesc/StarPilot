from opendbc.car.volvo.values import VolvoFlags
from openpilot.cereal import messaging


def capable(cp):
  # Only the FlexRay box cars read the lamps
  return cp.brand == 'volvo' and bool(int(cp.flags) & VolvoFlags.FLEXRAY_BOX) and not cp.notCar


def compose(cp, parsed, state, message, *, car_state_stamp):
  if not capable(cp):
    return message
  if message is None:
    message = messaging.new_message('starpilotCarState', valid=bool(state.canValid), logMonoTime=car_state_stamp)
    message.starpilotCarState.sourceCarStateMonoTime = car_state_stamp
  lamps = getattr(parsed, 'signal_lamps', None)
  valid = (type(lamps) is tuple and len(lamps) == 2 and all(type(lamp) is bool for lamp in lamps) and
           bool(state.canValid) and not state.canTimeout)
  out = message.starpilotCarState
  out.signalLampsValid = valid
  out.leftSignalLamp = valid and lamps[0]
  out.rightSignalLamp = valid and lamps[1]
  return message
