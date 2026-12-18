"""Run on desktop: python -m unittest discover -s tests. No device access."""
from pathlib import Path
import runpy
import sys
import types
import tempfile
import unittest
from unittest.mock import Mock, patch


class Pin:
    OUT, IN = 1, 0
    board = types.SimpleNamespace(SW="PC13")

    def __init__(self, name, mode, value=0):
        self.name, self.level = name, value

    def value(self, value=None):
        if value is not None:
            self.level = value
        return self.level


class LocalLightTests(unittest.TestCase):
    def setUp(self):
        self.now = 0
        self.frames = []
        machine = types.SimpleNamespace(Pin=Pin, I2C=None, bitstream=self.frame)
        clock = types.SimpleNamespace(ticks_ms=lambda: self.now,
                                      ticks_add=lambda x, y: x + y,
                                      ticks_diff=lambda x, y: x - y)
        with patch.dict(sys.modules, machine=machine, time=clock):
            app = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'desklight_local.py'))
        self.env = app['control'].__globals__
        self.loop = self.env['_loop'] = app['LuxLoop'](2)
        self.env['state'].update(power=1, loop=1, target_lux=260)
        self.env['_mode'] = 'AUTO'
        self.env['print'] = lambda *args: None
        self.step(200, 40)
        self.assertFalse(self.loop.following)
        self.assertAlmostEqual(self.loop.u, 30, delta=2)

    def frame(self, pin, mode, timing, buf):
        self.frames.append((self.now, buf[3]))
        self.assertEqual(pin.name, 'PE11')
        self.assertEqual(len(buf), 240)
        self.assertFalse(any(buf[116:]))
        self.assertLessEqual(max(buf), 153)

    def advance(self, ms):
        end = self.now + ms
        while self.now < end:
            self.now = min(self.now + 20, end)
            self.env['update_fade'](self.now)

    def step(self, ambient, count, gain=2):
        levels = []
        for _ in range(count):
            self.advance(200)
            raw = None if ambient is None else ambient + gain * self.loop.u
            self.env['control'](self.now, raw)
            levels.append(round(self.loop.u, 1))
            self.assertTrue(0 <= self.loop.u <= 60)
        return levels

    def hold(self, ambient, gain=2, seconds=None):
        # t=0 through t=duration-200 ms: no writes to the strip.
        count = (seconds or self.env['CONFIRM_SECONDS']) * 5
        before = self.loop.u
        with patch.object(self.env['machine'], 'bitstream') as write:
            self.step(ambient, count, gain)
            write.assert_not_called()
        self.assertEqual(self.loop.u, before)

    def test_lcd_fade_updates_only_lower_rows(self):
        rows = []
        self.env['_lcd'] = types.SimpleNamespace(
            fill_screen=lambda color: rows.append(0), flush=lambda: None,
            fill_rectangle=lambda x, y, w, h, color: rows.append(y))
        self.env['time'].localtime = lambda: (2026, 12, 18, 12, 34, 56)
        self.env['_sample'] = (260, 20, 50)
        self.env['render_display']()
        self.assertIn(0, rows)
        rows.clear()
        self.env['state']['bri'] += 1
        self.env['render_display']()
        self.assertIsNotNone(self.env['_lcd'])
        self.assertGreaterEqual(min(rows), 97)
        self.assertIn(116, rows)

    def test_smooth_white_channel_and_no_rebound(self):
        self.hold(60)
        self.frames.clear()
        self.step(60, 9)
        up = [w for _, w in self.frames]
        self.assertEqual(up[-1], 153)
        self.assertGreater(len(set(up)), 35)
        self.assertTrue(all(0 <= b - a <= 2 for a, b in zip(up, up[1:])))
        self.assertLess(up[4] - up[0], up[15] - up[11])
        self.assertLess(up[-1] - up[-5], up[15] - up[11])
        self.frames.clear()
        self.step(3200, 11)
        down = [w for _, w in self.frames]
        self.assertEqual(down[-1], 0)
        self.assertGreater(len(set(down)), 60)
        self.assertTrue(all(0 <= a - b <= 3 for a, b in zip(down, down[1:])))

    def test_reverse_mid_fade_and_stop_on_missing_data(self):
        self.hold(60)
        self.step(60, 3)
        self.assertGreater(self.loop.speed, 0)
        self.step(3200, 1)
        peak = self.loop.u
        self.advance(100)
        self.assertLess(self.loop.u, peak)
        self.step(None, 1)
        frozen = self.loop.u
        self.advance(500)
        self.assertEqual(self.loop.u, frozen)
        self.assertEqual(self.loop.speed, 0)

    def test_late_frame_is_capped_and_off_cancels_fade(self):
        self.hold(60)
        self.step(60, 2)
        before = self.loop.u
        self.now += 400
        self.loop.fade(self.now)
        self.assertLessEqual(self.loop.u - before, 1.5)
        self.env['manual']()
        self.loop.fade(self.now + 500)
        self.assertEqual(self.env['state']['bri'], 0)
        self.assertEqual(self.frames[-1][1], 0)

    def test_shade_flashlight_release(self):
        self.hold(60)
        self.assertGreaterEqual(self.step(60, 7)[-1], 58)
        self.assertTrue(self.loop.following)
        self.assertEqual(self.step(4368, 11)[-1], 0)
        self.assertTrue(self.loop.following)
        self.assertAlmostEqual(self.step(200, 12)[-1], 30, delta=3)

    def test_flashlight_during_loss_and_probe(self):
        self.hold(17, gain=0)
        self.step(17, 15, gain=0)
        self.assertEqual(self.loop.ctrl_state, 'DECOUPLED')
        for _ in range(18):
            if self.loop.probe:
                break
            self.step(17, 1, gain=0)
        self.assertIsNotNone(self.loop.probe)
        self.assertTrue(self.loop.following)
        self.assertEqual(self.step(4368, 11)[-1], 0)
        self.assertIsNone(self.loop.probe)
        self.assertTrue(self.loop.following)
        self.assertGreaterEqual(self.step(100, 10)[-1], 55)

    def test_no_blind_boost_or_uncontrolled_recovery(self):
        self.hold(80)
        self.step(80, 9)
        self.assertLessEqual(max(self.step(0, 10, gain=0)[2:]), 40)
        self.assertEqual(self.loop.ctrl_state, 'HOLDING')
        self.assertEqual(self.step(960, 9)[-1], 0)
        self.step(80, 12)
        self.assertEqual(self.loop.u, 60)
        self.assertLessEqual(self.step(None, 9)[-1], 40)
        self.assertEqual(self.loop.ctrl_state, 'SENSOR_FAULT')
        self.assertIsNone(self.loop.waiting)
        self.step(200, 2)  # three valid frames to recover; then fresh confirmation
        self.hold(200, seconds=1)
        self.assertAlmostEqual(self.step(200, 20)[-1], 30, delta=2)

    def test_repeated_swings_and_steady_light(self):
        for _ in range(5):
            self.hold(17, gain=0)
            self.step(17, 16, gain=0)
            self.assertEqual(self.step(3700, 11)[-1], 0)
            self.assertAlmostEqual(self.step(200, 40)[-1], 30, delta=3)
        levels = self.step(200, 60)
        self.assertLess(max(levels) - min(levels), 2)

    def test_short_changes_cancel_and_reverse_restarts(self):
        for ambient in (70, 4300, 70):
            self.hold(ambient)
            self.assertTrue(self.env['loop_state']().endswith('_1S'))
            self.step(200, 1)
            self.assertIsNone(self.loop.waiting)
        self.hold(4300)
        self.hold(70)
        self.assertEqual(self.env['loop_state'](), 'DARK_1S')
        self.assertGreater(self.step(70, 2)[-1], 30)

    def test_short_wait_then_second_shadow_is_followed(self):
        before = self.loop.u
        self.hold(160, seconds=1)
        self.assertFalse(self.loop.long_wait)
        self.assertEqual(self.step(160, 3)[-1], round(before, 1))
        self.assertGreater(self.step(160, 2)[-1], 30)
        self.assertGreaterEqual(self.step(50, 6)[-1], 58)
        self.assertAlmostEqual(self.step(160, 20)[-1], 50, delta=2)

    def test_flashlight_motion_then_rearm(self):
        self.hold(3000)
        self.assertEqual(self.step(3000, 8)[-1], 0)
        for ambient in (220, 180, 230, 150, 250, 200):
            levels = self.step(ambient, 10)
            self.assertTrue(self.loop.following)
            self.assertIsNone(self.loop.waiting)
            self.assertAlmostEqual(levels[-1], (260 - ambient) / 2, delta=4)
        self.assertEqual(self.env['loop_state'](), 'FOLLOW')
        self.step(200, 18)
        self.assertFalse(self.loop.following)
        self.hold(4000)
        self.assertLess(self.step(4000, 3)[-1], 20)

    def test_moving_at_zero_then_stationary_and_release(self):
        self.hold(3000)
        self.step(3000, 8)
        for n in range(30):
            self.step(3000 - 20 * n, 1)
            self.assertTrue(self.loop.following)
        self.step(2420, 16)
        self.assertFalse(self.loop.following)
        self.assertIsNone(self.loop.waiting)
        self.hold(200)
        self.assertGreater(self.step(200, 2)[-1], 0)

    def test_gradual_ramp_uses_short_delay_even_if_total_is_large(self):
        self.env['CONFIRM_SECONDS'] = 10
        before = self.loop.u
        for ambient in range(212, 292, 10):
            self.step(ambient, 1)
            self.assertFalse(self.loop.long_wait)
            self.assertEqual(self.loop.u, before)
        self.assertLess(self.step(290, 2)[-1], before)
        self.assertTrue(self.loop.following)

    def test_small_fluctuations_do_not_flash_countdown(self):
        for raw in (255, 264, 256, 265, 260):
            self.hold(raw, gain=0, seconds=1)
            self.assertIsNone(self.loop.waiting)

    def test_rearm_after_saturation_keeps_limit_steady(self):
        self.hold(60)
        self.step(60, 56)
        self.assertFalse(self.loop.following)
        self.assertEqual(self.loop.u, 60)
        self.hold(60, seconds=10)
        self.assertIsNone(self.loop.waiting)
        self.hold(0, gain=0)
        self.step(0, 22, gain=0)
        self.assertEqual(self.loop.ctrl_state, 'HOLDING')
        self.assertLessEqual(self.loop.u, 40)
        self.assertIsNone(self.loop.waiting)

    def test_one_and_a_half_seconds_at_irregular_intervals(self):
        self.step(220, 1)
        start = self.now
        before = self.loop.u
        for offset in (270, 520, 821, 1066, 1299, 1499, 1710):
            self.now = start + offset
            self.env['control'](self.now, 280)
            if offset < 1500:
                self.assertEqual(self.loop.u, before)
        self.assertLess(self.loop.goal, before)
        self.advance(100)
        self.assertLess(self.loop.u, before)

    def test_new_flashlight_cannot_borrow_mild_drift_timer(self):
        self.hold(220, seconds=1)
        self.hold(3000)
        self.assertLess(self.step(3000, 3)[-1], 20)

    def test_one_missing_reading_breaks_continuity(self):
        self.hold(3000)
        self.step(None, 1)
        self.hold(3000)
        self.assertLess(self.step(3000, 3)[-1], 20)

    def press(self, key, count, long=False):
        for i in range(count):
            key.pin.value(1)
            key.poll(self.now)
            key.poll(self.now + 35)
            if long and i == count - 1:
                self.now += 900
                key.poll(self.now)
            key.pin.value(0)
            key.poll(self.now + 80)
            key.poll(self.now + 115)
            self.advance(200)
        self.now += 400
        key.poll(self.now)

    def test_ten_second_confirmation(self):
        self.env['CONFIRM_SECONDS'] = 10
        self.step(900, 1)
        self.assertEqual(self.env['loop_state'](), 'BRIGHT_10S')
        self.step(200, 1)
        self.hold(900)
        self.assertLess(self.step(900, 3)[-1], 20)

    def test_buttons_override_wait_and_hold_reuses_calibration(self):
        e = self.env
        key = e['Button']()
        self.hold(40, seconds=2)
        self.press(key, 2, long=True)  # pending short tap is cancelled
        self.assertIsNone(self.loop.waiting)
        self.assertEqual(e['_mode'], 'OFF')
        self.assertEqual(e['state']['bri'], 0)
        e['_gain_milli'] = 2000
        e['_sample'] = (200, None, None)
        self.press(key, 1, long=True)
        self.assertEqual(e['_mode'], 'BASE')
        for _ in range(3):
            self.now = e['_due']
            e['control'](self.now, 200)
        self.assertEqual(e['_mode'], 'AUTO')
        self.assertEqual(e['state']['target_lux'], 260)

    def test_hold_only_once_and_no_gain_requires_calibration(self):
        e = self.env
        key = e['Button']()
        key.pin.value(1)
        for elapsed in (0, 40, 900, 1900, 2900):
            key.poll(self.now + elapsed)
        self.assertEqual(e['_mode'], 'OFF')
        key.pin.value(0)
        for elapsed in (3000, 3040, 3600):
            key.poll(self.now + elapsed)
        self.assertEqual(e['_mode'], 'OFF')
        self.now += 4000
        self.press(key, 1, long=True)
        self.assertEqual(e['_mode'], 'WAIT')
        e['_sample'] = (200, None, None)
        e['control'](self.now, 200)
        self.assertEqual(e['_mode'], 'CAL')

    def storage(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.env['_PREF_PATH'] = str(Path(folder.name) / 'cfg')
        self.env['load_settings'](True)
        self.assertFalse(self.env['_auto_boot'])

    def save(self):
        self.advance(3000)
        self.env['save_if_due'](self.now)

    def sweep(self, base=200, gain=2):
        e = self.env
        e['_sample'] = (base, None, None)
        e['start_auto']()
        for level in e['STEPS']:
            for _ in range(3):
                self.now = e['_due']
                e['control'](self.now, base + gain * level)

    def test_boot_reuses_gain_not_yesterdays_room_light(self):
        self.storage()
        e = self.env
        self.sweep()
        self.assertEqual(e['state']['target_lux'], 260)
        self.save()
        e['load_settings'](True)
        self.assertTrue(e['_auto_boot'])
        e['start_auto'](False)
        self.assertEqual(e['_mode'], 'BASE')
        self.frames.clear()
        for raw in (0, 0, 0, 270, 271, 270):
            self.now = e['_due']
            e['control'](self.now, raw)
        self.assertEqual(e['_mode'], 'AUTO')
        self.assertEqual(e['state']['target_lux'], 330)
        self.assertFalse(self.frames)
        self.save()
        self.assertEqual(e['_seq'], 1)  # no writes for changing ambient light
        self.sweep(gain=0)
        self.assertEqual(e['_mode'], 'RETRY')
        self.assertEqual(e['_gain_milli'], 2000)

    def test_double_tap_fine_steps_from_auto_and_both_limits(self):
        e = self.env
        key = e['Button']()
        e['state']['bri'] = 53
        for expected in (58, 60, 55, 50, 45, 40, 35, 30, 25, 20, 15, 10, 5, 10):
            self.press(key, 2)
            self.assertEqual(e['_mode'], 'MANUAL')
            self.assertEqual(self.loop.goal, expected)
            self.assertEqual(e['_level'], expected)
        self.press(key, 1)
        self.assertEqual(self.loop.goal, 15)

    def test_multi_taps_only_change_brightness(self):
        e = self.env
        key = e['Button']()
        self.hold(3200, seconds=1)
        start = e['state']['bri']
        self.press(key, 4)
        self.assertEqual(self.loop.goal, start + 10)
        self.press(key, 3)
        self.assertEqual(self.loop.goal, 45)
        self.assertEqual(e['state']['target_lux'], 260)
        self.assertIsNone(e['TARGET_LUX'])
        self.assertEqual(e['CONFIRM_SECONDS'], 5)
        self.assertIsNone(self.loop.waiting)

    def test_double_tap_no_intermediate_preset(self):
        e = self.env
        key = e['Button']()
        with patch.dict(e, select_level=Mock()) as env:
            self.press(key, 2)
            env['select_level'].assert_called_once_with(e['state']['bri'] + 5)

    def test_preferences_restart_and_broken_newest_record(self):
        self.storage()
        e = self.env
        self.sweep()
        self.save()
        key = e['Button']()
        e.update(CONFIRM_SECONDS=10, TARGET_LUX=250)
        e['state']['bri'] = 32
        self.press(key, 2)
        e['save_if_due'](self.now + 1500)
        self.assertEqual(e['_seq'], 1)
        self.save()
        e['load_settings'](True)
        self.assertEqual(e['_saved'], (2000, 37, 10, 250, 0))
        self.assertFalse(e['_auto_boot'])
        e['manual']()
        self.press(key, 1)
        self.advance(2000)
        self.assertEqual(e['state']['bri'], 37)
        Path(e['_PREF_PATH'] + '0').write_bytes(b'2,2,2000,45')
        e['load_settings'](True)
        self.assertEqual(e['_saved'], (2000, 15, 5, 0, 1))
        Path(e['_PREF_PATH'] + '1').write_bytes(b'bad:0')
        e['load_settings'](True)
        self.assertFalse(e['_auto_boot'])
        self.assertEqual(e['_gain_milli'], 0)

    def test_ram_only_and_failed_save(self):
        e = self.env
        with patch('builtins.open', side_effect=OSError('read only')) as op:
            e['load_settings'](False)
            e['select_level'](45)
            self.save()
            op.assert_not_called()
            e['load_settings'](True)
            e['select_level'](30)
            self.save()
            self.assertEqual(e['_notice'], 'SAVE FAILED')
            self.assertEqual(e['state']['bri'], 30)

    def test_manual_change_and_gentle_off_then_emergency(self):
        e = self.env
        key = e['Button']()
        e['manual']()
        self.frames.clear()
        for level in (15, 30, 45, 60, 15):
            self.press(key, 1)
            self.advance(2000)
            self.assertEqual(e['state']['bri'], level)
        self.assertEqual(e['_mode'], 'MANUAL')
        e['select_level'](0)
        self.advance(2000)
        self.assertFalse(e['state']['power'])
        values = [w for _, w in self.frames]
        self.assertLessEqual(max(abs(a-b) for a, b in zip(values, values[1:])), 3)
        self.press(key, 1)
        self.assertEqual(self.loop.goal, 15)
        self.advance(300)
        self.assertGreater(e['state']['bri'], 0)
        self.press(key, 1, long=True)
        self.assertEqual(e['state']['bri'], 0)
        self.assertEqual(self.loop.goal, 0)

    def test_startup_bypass_and_fail_dark(self):
        e = self.env
        class Switch(Pin):
            held = True
            def value(self):
                return self.held
        machine = types.SimpleNamespace(Pin=Switch, bitstream=self.frame)
        calls = []
        def crash(persist):
            calls.append(persist)
            raise RuntimeError('stop')
        modules = dict(machine=machine, time=types.SimpleNamespace(sleep_ms=lambda _: None),
                       desklight_local=types.SimpleNamespace(main=crash))
        with patch.dict(sys.modules, **modules):
            boot = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'desklight_startup_example.py'))['boot']
            boot.__globals__['print'] = e['print']
            boot()
            self.assertEqual(calls, [])
            Switch.held = False
            with self.assertRaises(RuntimeError):
                boot()
            self.assertEqual(calls, [True])
            self.assertEqual(self.frames[-1][1], 0)


if __name__ == '__main__':
    unittest.main()
