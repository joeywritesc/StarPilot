from dataclasses import replace
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import pytest

from openpilot.starpilot.ui import onroad_border
from openpilot.starpilot.ui.appearance_preferences import OnroadAppearance
from openpilot.starpilot.ui.onroad_border import half_colors
from openpilot.starpilot.ui.onroad_state import AlertSize, BorderSignals, OnroadAlert
from openpilot.starpilot.ui.preview_shell import reference_onroad
from openpilot.starpilot.ui.runtime_snapshot import RuntimeSnapshotAdapter
from openpilot.starpilot.ui.runtime_app import visual_border_state
from openpilot.starpilot.ui.pip_sidecam import Signals
from openpilot.starpilot.ui.shell import ShellMode
from openpilot.starpilot.ui.tests.test_runtime_snapshot import NOW, vehicle_ui


def state(signals: BorderSignals | None, *, signal_enabled: bool = True, blindspot_enabled: bool = True):
  return replace(reference_onroad('onroad_engaged_no_camera'), camera_available=True,
                 border_signals=signals,
                 appearance=OnroadAppearance(show_signal_border=signal_enabled,
                                             show_blindspot_border=blindspot_enabled))


class TestOnroadBorder(unittest.TestCase):
  def test_visual_warning_joins_oem_border_without_requiring_oem_bsm(self):
    current = state(BorderSignals(False, True, False, False))
    visual = visual_border_state(current, Signals(True, False, False, False, False, True, False))
    self.assertEqual(visual.border_signals, BorderSignals(False, True, True, False))
    self.assertEqual(half_colors(visual, 0.1)[0], onroad_border.BLINDSPOT_RED)
    self.assertIs(visual_border_state(current, Signals(True, False, False, False, False)), current)

  def test_steady_red_blindspot_wins_over_blinker(self):
    current = state(BorderSignals(True, True, True, False))
    left, right = half_colors(current, 0.3)
    assert left is not None
    self.assertEqual((left.r, left.g, left.b, left.a), (201, 34, 49, 255))
    self.assertIsNone(right)  # 250 ms flicker is off; blindspot remains steady.
    self.assertEqual(half_colors(current, 0.1), (onroad_border.BLINDSPOT_RED, onroad_border.SIGNAL_YELLOW))

  def test_saved_switches_and_full_alert_preserve_visual_priority(self):
    signals = BorderSignals(True, False, True, False)
    self.assertEqual(half_colors(state(signals, signal_enabled=False), 0.1)[0], onroad_border.BLINDSPOT_RED)
    self.assertEqual(half_colors(state(signals, blindspot_enabled=False), 0.1)[0], onroad_border.SIGNAL_YELLOW)
    self.assertEqual(half_colors(state(signals, signal_enabled=False, blindspot_enabled=False), 0.1), (None, None))
    self.assertEqual(half_colors(replace(state(signals), alert=OnroadAlert(size=AlertSize.FULL)), 0.1), (None, None))
    self.assertEqual(half_colors(replace(state(signals), alert=OnroadAlert(size=AlertSize.SMALL, critical=True)), 0.1), (None, None))
    self.assertEqual(half_colors(state(None), 0.1), (None, None))

  def test_each_half_is_clipped_to_camera_content_and_draws_same_inset_border(self):
    from openpilot.starpilot.ui.status_edge import StatusEdge
    from openpilot.starpilot.ui import clip
    edge = StatusEdge()
    edge.failed = True
    rect, stroke = onroad_border.compact_border({})
    base = onroad_border.rl.Color(22, 127, 64, 255)
    halves = (onroad_border.BLINDSPOT_RED, None)
    with patch.object(onroad_border.rl, 'cpu', None, create=True), \
         patch.object(clip, 'begin_scissor_mode') as begin, \
         patch.object(clip, 'end_scissor_mode') as end, \
         patch.object(onroad_border.rl, 'is_window_ready', return_value=True), patch.object(edge, 'draw_solid') as draw:
      edge.draw(rect, 16, stroke, base, False, halves=halves)
    self.assertEqual([call.args for call in begin.call_args_list], [(0, 0, 238, 240), (238, 0, 238, 240)])
    self.assertEqual(end.call_count, 2)
    self.assertEqual([call.args[-1] for call in draw.call_args_list], [onroad_border.BLINDSPOT_RED, base])
    self.assertTrue(all(call.args[0] is rect and call.args[3] == stroke for call in draw.call_args_list))

  def test_compact_outer_arc_fits_the_road_at_every_galaxy_width(self):
    for doc, expected in (({}, 6), ({"borderWidth": 80}, 6), ({"borderWidth": 100}, 7)):
      self.assertEqual(onroad_border.compact_border(doc)[1], expected)
    for percent in range(50, 101, 5):
      rect, stroke = onroad_border.compact_border({"borderWidth": percent})
      outer_radius = min(rect.width, rect.height) * onroad_border.compact_roundness(stroke) / 2 + stroke
      self.assertAlmostEqual(outer_radius, 36.5333333, places=5)
      self.assertEqual((rect.x - stroke, rect.y - stroke, rect.x + rect.width + stroke, rect.y + rect.height + stroke),
                       (0, 0, 476, 240))

  def test_default_blink_timer_without_lamp_state(self):
    timed = state(BorderSignals(True, False, False, False))
    # 500 ms on, 500 ms off while the blinker is on
    self.assertEqual(half_colors(timed, 0.45)[0], onroad_border.SIGNAL_YELLOW)
    self.assertIsNone(half_colors(timed, 0.55)[0])
    self.assertEqual(half_colors(timed, 1.05)[0], onroad_border.SIGNAL_YELLOW)

  def test_lamp_state_drives_the_blink(self):
    for t in (0.05, 0.45, 0.55, 1.05):  # independent of the timer
      self.assertEqual(half_colors(state(BorderSignals(True, False, False, False, lamps=(True, False))), t),
                       (onroad_border.SIGNAL_YELLOW, None))
      self.assertEqual(half_colors(state(BorderSignals(True, False, False, False, lamps=(False, False))), t), (None, None))
    # hazards: both lamps; the last flash ends while the blinker still holds
    self.assertEqual(half_colors(state(BorderSignals(True, True, False, False, lamps=(True, True))), 0.55),
                     (onroad_border.SIGNAL_YELLOW, onroad_border.SIGNAL_YELLOW))
    self.assertEqual(half_colors(state(BorderSignals(False, False, False, False, lamps=(True, False))), 0.55)[0],
                     onroad_border.SIGNAL_YELLOW)
    self.assertIsNone(half_colors(state(BorderSignals(True, False, False, False, lamps=(True, False)), signal_enabled=False), 0.1)[0])

  def test_blindspot_warning_keeps_its_fast_flicker_over_lamp_state(self):
    current = state(BorderSignals(True, False, False, True, lamps=(True, False)))
    self.assertIsNone(half_colors(current, 0.3)[0])  # 250 ms flicker is off, though the lamp is lit
    self.assertEqual(half_colors(current, 0.1), (onroad_border.SIGNAL_YELLOW, onroad_border.BLINDSPOT_RED))

  def test_compact_turn_signal_icons_follow_lamp_state(self):
    drawn = []
    with patch.object(onroad_border, 'draw_turn_signal', side_effect=lambda x, y, d: drawn.append(d)):
      for signals, t in ((BorderSignals(True, False, False, False), 0.1), (BorderSignals(True, False, False, False), 0.5),
                         (BorderSignals(True, False, False, False, lamps=(True, False)), 0.5),
                         (BorderSignals(True, False, False, False, lamps=(False, False)), 0.1)):
        drawn.append(t)
        onroad_border.render_compact_turn_signals(replace(state(signals), alert=OnroadAlert(size=AlertSize.NONE)), t)
    self.assertEqual(drawn, [0.1, -1, 0.5, 0.5, -1, 0.1])

  def test_visual_warning_keeps_the_car_lamp_state(self):
    current = state(BorderSignals(True, False, False, False, lamps=(True, False)))
    visual = visual_border_state(current, Signals(True, False, False, False, False, True, False))
    self.assertEqual(visual.border_signals, BorderSignals(True, False, True, False, lamps=(True, False)))

  def test_stale_or_invalid_car_clears_visual_signal(self):
    ui = vehicle_ui(self.enterContext(TemporaryDirectory()),
                    openpilotLongitudinalControl=True, carFingerprint="OTHER", pcmCruise=False)
    car = ui.sm['carState']
    car.canValid = True
    car.canTimeout = False
    car.leftBlinker = True
    car.rightBlinker = False
    car.leftBlindspot = True
    car.rightBlindspot = False
    adapter = RuntimeSnapshotAdapter(ui)
    fresh = adapter.build(ShellMode.ONROAD, now_ns=NOW).onroad
    self.assertEqual(fresh.border_signals, BorderSignals(True, False, True, False))
    ui.sm.logMonoTime['carState'] = NOW - 1_000_000_000
    self.assertIsNone(adapter.build(ShellMode.ONROAD, now_ns=NOW).onroad.border_signals)
    ui.sm.logMonoTime['carState'] = NOW
    car.canValid = False
    self.assertIsNone(adapter.build(ShellMode.ONROAD, now_ns=NOW).onroad.border_signals)

  def test_snapshot_takes_fresh_valid_lamp_state_only(self):
    from types import SimpleNamespace as NS
    ui = vehicle_ui(self.enterContext(TemporaryDirectory()), brand='volvo', carFingerprint="POLESTAR_2", pcmCruise=True)
    car = ui.sm['carState']
    car.canValid = True
    car.canTimeout = False
    car.leftBlinker = True
    car.rightBlinker = False
    car.leftBlindspot = car.rightBlindspot = False
    adapter = RuntimeSnapshotAdapter(ui)

    def lamps():
      return adapter.build(ShellMode.ONROAD, now_ns=NOW).onroad.border_signals.lamps

    self.assertIsNone(lamps())  # no starpilotCarState: other cars keep the timer
    ui.sm.put('starpilotCarState', NS(signalLampsValid=True, leftSignalLamp=True, rightSignalLamp=False))
    self.assertEqual(lamps(), (True, False))
    ui.sm.put('starpilotCarState', NS(signalLampsValid=True, leftSignalLamp=False, rightSignalLamp=False))
    self.assertEqual(lamps(), (False, False))
    ui.sm.put('starpilotCarState', NS(signalLampsValid=False, leftSignalLamp=True, rightSignalLamp=False))
    self.assertIsNone(lamps())
    ui.sm.put('starpilotCarState', NS(signalLampsValid=True, leftSignalLamp=True, rightSignalLamp=False), age_ns=250_000_000)
    self.assertIsNone(lamps())  # stale


@pytest.mark.parametrize('viewport', [None, (2880, 1080)])
@pytest.mark.parametrize('width', [50, 75, 100])
def test_starport_border_follows_the_comma_border_width(viewport, width):
  from contextlib import ExitStack
  from pathlib import Path
  from unittest.mock import Mock
  from openpilot.starpilot.ui import onroad
  from openpilot.starpilot.ui.onroad_customization import default_document
  from openpilot.starpilot.ui.presentation import BitmapFonts, Profile
  document = default_document()
  document['borderWidth'] = width
  view = onroad.OnroadView(Mock(spec=BitmapFonts, profile=Profile.LARGE), Path('/unused'), projection_viewport=viewport)
  view.personality = view.unified_speed = view.current_speed = view.steering_wheel = view.torque_bar = view.cem_gauge = Mock()
  view.navigation = view.navigation_favorites = Mock()
  for name in ('_slc_actions', '_clock', '_driving_mode', '_weather', '_stopped_timer', '_traffic_badge', '_preview_badge'):
    setattr(view, name, Mock())
  scene = replace(reference_onroad('onroad_engaged_no_camera'), customization=document,
                  alert=OnroadAlert(size=AlertSize.FULL))
  with ExitStack() as stack:
    for name in ('draw_rectangle_rec', 'draw_rectangle_gradient_v', 'draw_rectangle_lines_ex', 'draw_rectangle_rounded_lines_ex',
                 'rl_push_matrix', 'rl_translatef', 'rl_pop_matrix'):
      stack.enter_context(patch.object(onroad.rl, name))
    for name in ('render_glow', 'render_corner_hint'):
      stack.enter_context(patch.object(onroad, name))
    stack.enter_context(patch.object(onroad.clip, 'begin_scissor_mode'))
    stack.enter_context(patch.object(onroad.clip, 'end_scissor_mode'))
    stack.enter_context(patch.object(view.alert, 'render', create=True))
    edge = stack.enter_context(patch.object(view.status_edge, 'draw'))
    view._large(scene)
  assert edge.call_args.args[2] == (30 * width + 50) // 100


@pytest.mark.parametrize('viewport', [None, (2880, 1080)])
def test_starport_shows_the_boost_border(viewport):
  from pathlib import Path
  from unittest.mock import Mock
  from openpilot.starpilot.ui import onroad
  from openpilot.starpilot.ui.presentation import BitmapFonts, Profile
  view = onroad.OnroadView(Mock(spec=BitmapFonts, profile=Profile.LARGE), Path('/unused'), projection_viewport=viewport)
  scene = replace(reference_onroad('onroad_engaged_no_camera'), extra_boost_mps2=.5, longitudinal_active=True)
  with patch.object(onroad, 'boost_display_allowed', return_value=True), patch.object(onroad, 'active_curve_curvature', return_value=None):
    for step in range(15):
      shown = view._boost_state(replace(scene, observed_ns=10**9 + step * 100_000_000), scene)
  assert shown.extra_boost_active
