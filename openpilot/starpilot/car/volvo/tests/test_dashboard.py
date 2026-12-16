from types import SimpleNamespace as NS

import pytest

from opendbc.car.structs import CarParams
from opendbc.car.volvo.values import VolvoFlags
from openpilot.cereal import messaging
from openpilot.starpilot.car.volvo.dashboard import compose

STAMP = 1_000_000_000
FLEXRAY = CarParams.new_message(brand='volvo', flags=int(VolvoFlags.FLEXRAY_BOX))
STATE = NS(canValid=True, canTimeout=False)


def lamps_of(message):
  out = message.starpilotCarState
  return out.signalLampsValid, out.leftSignalLamp, out.rightSignalLamp


@pytest.mark.parametrize("lamps", [(True, False), (False, True), (True, True), (False, False)])
def test_publishes_fresh_lamps(lamps):
  message = compose(FLEXRAY, NS(signal_lamps=lamps), STATE, None, car_state_stamp=STAMP)
  assert lamps_of(message) == (True, *lamps)
  assert message.logMonoTime == STAMP and message.starpilotCarState.sourceCarStateMonoTime == STAMP


@pytest.mark.parametrize("parsed, state", [
  (NS(signal_lamps=None), STATE),                                   # stale LIGHTS or no FlexRay box
  (NS(), STATE),
  (NS(signal_lamps=(1.0, 0.0)), STATE),                             # not bools
  (NS(signal_lamps=(True, False)), NS(canValid=False, canTimeout=False)),
  (NS(signal_lamps=(True, False)), NS(canValid=True, canTimeout=True)),
])
def test_unknown_lamps_are_invalid_and_dark(parsed, state):
  assert lamps_of(compose(FLEXRAY, parsed, state, None, car_state_stamp=STAMP)) == (False, False, False)


@pytest.mark.parametrize("cp", [CarParams.new_message(brand='volvo'), CarParams.new_message(brand='toyota', flags=int(VolvoFlags.FLEXRAY_BOX))])
def test_other_cars_are_untouched(cp):
  assert compose(cp, NS(signal_lamps=(True, False)), STATE, None, car_state_stamp=STAMP) is None
  existing = messaging.new_message('starpilotCarState')
  assert compose(cp, NS(signal_lamps=(True, False)), STATE, existing, car_state_stamp=STAMP) is existing
  assert not existing.starpilotCarState.signalLampsValid


def test_adds_to_an_existing_companion():
  existing = messaging.new_message('starpilotCarState', logMonoTime=STAMP)
  existing.starpilotCarState.sourceCarStateMonoTime = STAMP
  existing.starpilotCarState.lateralAuthorityUnavailable = True
  message = compose(FLEXRAY, NS(signal_lamps=(False, True)), STATE, existing, car_state_stamp=STAMP)
  assert message is existing and message.starpilotCarState.lateralAuthorityUnavailable
  assert lamps_of(message) == (True, False, True)
