"""Desktop simulation of the V3 firmware with the real V2.1 light controller."""
import binascii
import importlib
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest.mock import Mock, patch
from test_local_lux import Pin

ROOT = Path(__file__).resolve().parents[1]
PERIOD = 1 << 30


class Fixture:
    def __init__(self):
        self.now = 10000
        self.frames = []
        clock = types.SimpleNamespace(ticks_ms=lambda: self.now, time=lambda: 1800000000,
            ticks_add=lambda a, b: (a+b) % PERIOD, gmtime=time.gmtime,
            ticks_diff=lambda a, b: (a-b+PERIOD//2) % PERIOD - PERIOD//2)
        machine = types.SimpleNamespace(Pin=Pin, I2C=None, bitstream=self.write)
        with patch.dict(sys.modules, machine=machine, time=clock):
            for name in ('desklight_local', 'v3_link', 'desklight_v3'):
                sys.modules.pop(name, None)
            self.app = importlib.import_module('desklight_v3')
            self.net = sys.modules['v3_link']
        self.lamp = self.app.lamp
        self.lamp.print = self.net.print = lambda *a: None
        self.lamp._sample = (200, 24, 53)
        self.lamp._gain_milli = 2000
        self.link = self.net.Link()
        self.link.prefix = b'test/'
        self.link.lock = threading.Lock()
        self.ctl = self.app.Controller(self.link)
        self.online('abcd0123456789ef')
        self.ctl.service(self.now)
        self.id = 0

    def online(self, session):
        self.link.client = Mock()
        self.link.session = session
        self.link.synced = self.link.online = True

    def write(self, pin, mode, timing, buf):
        assert pin.name == 'PE11' and len(buf) == 240 and not any(buf[116:])
        assert max(buf) <= 153
        self.frames.append(buf[3])

    def advance(self, ms):
        for _ in range(ms//20):
            self.now = (self.now + 20) % PERIOD
            if self.now % 200 == 0:
                lux = 200 + 2*self.lamp._loop.u
                self.lamp._sample = (lux, 24, 53)
                self.lamp.control(self.now, lux)
            self.lamp.update_fade(self.now)
            self.ctl.service(self.now)

    def submit(self, data):
        self.link.receive(b'test/cmd', json.dumps(data).encode())
        self.ctl.service(self.now)
        self.link.flush()
        args = self.link.client.publish.call_args.args
        assert args[0] == b'test/status'
        return json.loads(args[1])

    def send(self, cmd, val, **extra):
        self.id += 1
        data = dict(v=3, cmd=cmd, val=val, cmd_id=str(self.id), session=self.link.session, stamp=self.now)
        data.update(extra)
        return self.submit(data)


class V3Tests(unittest.TestCase):
    def setUp(self):
        self.f = Fixture()
        self.l = self.f.lamp

    def test_report_manual_target_and_off(self):
        f = self.f
        report = f.send('report', 1, session=None)
        self.assertEqual((report['max_bri'], report['active_leds'], report['lux']), (60, 29, 200))
        self.assertIsNone(f.send('bri', 37)['error'])
        f.advance(2000)
        self.assertEqual(f.link.latest[1]['bri'], 37)
        start = len(f.frames)
        self.assertEqual(f.send('target_lux', 290)['loop'], 1)
        f.advance(4000)
        self.assertGreater(min(f.frames[start:]), 0)
        self.assertAlmostEqual(self.l.state['bri'], 45, delta=3)
        self.assertEqual(f.send('loop', 0)['phase'], 'MANUAL')
        self.assertEqual(f.send('power', 0)['power'], 0)
        self.assertFalse(f.frames[-1])
        self.assertEqual(f.send('power', 1)['phase'], 'BASE')
        f.advance(4000)
        self.assertEqual(self.l._mode, 'AUTO')
        self.assertEqual(self.l.state['target_lux'], 290)

    def test_v3_lux_bounds_and_legacy_target(self):
        self.l.TARGET_LUX = 608
        with patch.object(self.f.app, '_load_slots'):
            self.f.app.load_preferences()
        self.assertEqual(self.l.TARGET_LUX, 260)
        for value in (-1, 501):
            self.assertEqual(self.f.send('target_lux', value)['error'], 'range')
        for value in (1, 500):
            self.assertIsNone(self.f.send('target_lux', value)['error'])
            self.assertEqual(self.l.TARGET_LUX, value)
        off = self.f.send('target_lux', 0)
        self.assertEqual((off['power'], off['target_lux'], off['bri']), (0, 0, 0))
        self.assertEqual(self.l.TARGET_LUX, 500)

    def test_untrusted_or_old_commands_do_not_turn_on(self):
        f = self.f
        for params in ({'session':'old'}, {'stamp':0}, {'stamp':None}, {'stamp':11000}):
            self.assertEqual(f.send('bri', 60, **params)['error'], 'expired')
        for cmd, val in [('power', True), ('power', 2), ('bri', 61), ('bri', -1), ('bri', 1),
                         ('bri', []), ('target_lux', 2000), ('mode', {}), ('pomo', -4), ('other', 1)]:
            self.assertTrue(f.send(cmd, val)['error'])
        self.assertFalse(f.frames)
        self.l._gain_milli = 0
        self.assertEqual(f.send('power', 1)['error'], 'calibrate')
        self.assertEqual(self.l._mode, 'OFF')

    def test_duplicate_and_key_precedence(self):
        f = self.f
        f.send('bri', 35, cmd_id='test')
        self.assertEqual(f.send('bri', 60, cmd_id='test')['error'], 'duplicate')
        f.ctl.last_key = f.now
        self.assertEqual(f.send('bri', 60)['error'], 'local')
        self.assertEqual(self.l._level, 35)
        f.advance(300)
        self.l.Button().preset()
        f.advance(1500)
        self.assertEqual(f.link.latest[1]['bri'], 45)

    def test_limited_queue_and_malformed_input(self):
        f = self.f
        for raw in (b'bad', b'[]', b'{"v":2}', b'null', b'\xff', b'x'*321):
            f.link.receive(b'test/cmd', raw)
            f.ctl.service(f.now)
        f.link.receive(b'other/cmd', b'test')
        self.assertFalse(f.link.inbox or f.link.outbox)
        for i in range(20):
            f.link.receive(b'test/cmd', b'{}')
        self.assertEqual(len(f.link.inbox), 6)
        self.assertFalse(f.frames)

    def test_offline_fade_and_reconnect_latest_only(self):
        f = self.f
        f.send('bri', 25)
        f.link.receive(b'test/cmd', b'{}')
        old = f.link.session
        f.link.offline()
        f.advance(2400)
        self.assertEqual(self.l.state['bri'], 25)
        self.l.Button().adjust()
        f.advance(2000)
        self.assertIsNone(f.link.latest)
        self.assertFalse(f.link.inbox or f.link.outbox)
        f.online('new')
        f.ctl.service(f.now)
        self.assertEqual(f.link.latest[1]['bri'], 30)
        self.assertEqual(f.send('power', 0, session=old)['error'], 'expired')

    def test_scenes_focus_and_temperature_alert(self):
        f = self.f
        self.assertEqual(f.send('mode', 'night')['mode'], 'night')
        f.advance(2000)
        self.assertEqual(self.l.state['bri'], 30)
        self.assertEqual(f.send('auto_scene', 1)['auto_scene'], 1)
        self.assertEqual(f.send('pomo', 1)['pomo_rem'], 60)
        f.send('temp_th', 23.5)
        f.advance(1000)
        self.assertEqual(f.link.outbox.pop()[0], b'alert')
        f.advance(60000)
        self.assertEqual(f.ctl.remaining(f.now), 0)
        self.assertEqual(f.link.outbox.pop()[0], b'alert')

    def test_v2_preferences_are_read_only(self):
        with tempfile.TemporaryDirectory() as d:
            folder = Path(d)
            def mapped(name, mode):
                return open(folder / Path(name).name, mode)
            self.l.open = mapped
            with patch.object(os, 'listdir', lambda _: [x.name for x in folder.iterdir()]):
                self.l._persist = True
                self.l.changed()
                self.l.save_if_due(self.f.now, True)
                v2 = folder/'desklight_v2_1'
                original = v2.read_bytes()
                self.f.app.load_preferences()
                self.assertEqual(self.l._gain_milli, 2000)
                self.l.select_level(37)
                self.l.save_if_due(self.f.now, True)
                self.f.app.load_preferences()
                self.assertEqual(self.l._level, 37)
                self.assertEqual(v2.read_bytes(), original)
                (folder/'desklight_v3_1').write_bytes(b'broken')
                self.f.app.load_preferences()
                self.assertFalse(self.l._auto_boot)

    def test_transport_tls_and_resubscribe(self):
        f = self.f
        link = f.link
        link.offline()
        link.cfg = types.SimpleNamespace(MQTT_BROKER='test.local', MQTT_USER='lamp_user', MQTT_PASS='mock', CA_FILE='test')
        net, mqtt, ctx = Mock(), Mock(), Mock()
        modules = {'quectel':types.SimpleNamespace(Network=net), 'umqtt.simple':types.SimpleNamespace(MQTTClient=mqtt), 'ubinascii':binascii}
        with patch.dict(sys.modules, modules), patch.object(f.net,'sync_clock') as sync, patch.object(f.net,'verified_tls', return_value=ctx):
            link.connect()
            old = link.session
            self.assertTrue(link.online)
            self.assertEqual(mqtt.call_args.kwargs['port'], 8883)
            self.assertIs(mqtt.call_args.kwargs['ssl'], ctx)
            link.offline()
            link.connect()
            self.assertNotEqual(link.session, old)
            self.assertEqual(mqtt.return_value.subscribe.call_count, 2)
            self.assertEqual(sync.call_count, 2)
            link.offline()
            sync.side_effect = OSError('no NTP')
            with self.assertRaises(OSError):
                link.connect()
            self.assertFalse(link.online)
            self.assertEqual(mqtt.call_count, 2)
            link.failures = 2
            sync.side_effect = None
            link.connect()
            net.return_value.reconnect.assert_called_once()
            self.assertTrue(link.online)

    def test_staged_boot_and_tls_retry(self):
        f = self.f
        link = f.link
        link.offline()
        link.due = f.now
        link.cfg = types.SimpleNamespace(MQTT_BROKER='test.local', MQTT_USER='lamp_user', MQTT_PASS='mock', CA_FILE='test')
        mqtt = Mock()
        mqtt.return_value.connect.side_effect = [OSError('TLS'), None]
        modules = {'quectel':types.SimpleNamespace(Network=Mock()), 'umqtt.simple':types.SimpleNamespace(MQTTClient=mqtt), 'ubinascii':binascii}
        with patch.dict(sys.modules, modules), patch.object(f.net,'sync_clock',side_effect=[OSError('NTP'),None]) as sync, patch.object(f.net,'verified_tls'):
            for stage in ('NTP','OFFLINE','NTP','TLS','OFFLINE','NTP','TLS','ONLINE'):
                f.now = link.due
                link.poll(f.now)
                self.assertEqual(link.stage, stage)
            self.assertEqual([c.args[0] for c in sync.call_args_list], [0,1])
            self.assertTrue(link.online)

    def test_poll_bounds_motion_delay(self):
        f = self.f
        link = f.link
        link.due = link.connected_at = link.last_tx = f.now
        f.now += 2900
        link.poll(f.now, moving=True)
        link.client.publish.assert_not_called()
        f.now += 100
        link.poll(f.now, moving=True)
        link.client.publish.assert_called_once()
        link.offline()
        f.now += 3100
        with patch.object(link, 'connect') as connect:
            link.poll(f.now, moving=True)
            connect.assert_called_once()

    def test_main_poll_recovers_from_failed_attach(self):
        f = self.f
        link = f.link
        link.offline()
        link.due = f.now
        with patch.object(link, 'connect', side_effect=OSError('unavailable')) as start:
            link.poll(f.now, busy=True)
            start.assert_not_called()
            link.poll(f.now)
            self.assertEqual(link.stage, 'OFFLINE')
            f.now += 2999
            link.poll(f.now)
            start.assert_called_once()
            f.now += 1
            start.side_effect = lambda: f.online('new')
            link.poll(f.now)
            self.assertTrue(link.online)
            self.assertEqual(start.call_count, 2)
            link.stop()
            self.assertFalse(link.online)

    def test_v3_main_offline_startup_and_cleanup(self):
        f = self.f
        app = f.app
        clock = app.time
        path, color = self.l._PREF_PATH, self.l.WORK_RGBW
        clock.localtime = lambda: time.gmtime(1800000000)
        def sleep(ms):
            f.now += ms
            if f.now > 14500:
                raise KeyboardInterrupt
        clock.sleep_ms = sleep
        def load():
            self.l._PREF_PATH = app.PREF_PATH
            self.l._auto_boot = 1
        with patch.dict(sys.modules, cloud_config=types.SimpleNamespace(MQTT_PASS='')), \
             patch.object(app, 'load_preferences', load), \
             patch.multiple(self.l, init_display=Mock(), init_sensors=Mock(),
                            read_opt3001=lambda: 200+2*self.l._loop.u,
                            read_aht20=lambda: (24, 53)):
            with self.assertRaises(KeyboardInterrupt):
                app.main()
        self.assertEqual(self.l._PREF_PATH, path)
        self.assertEqual(self.l.WORK_RGBW, color)
        self.assertIs(self.l.time, clock)
        self.assertGreater(max(f.frames), 50)
        self.assertEqual(f.frames[-1], 0)

    def test_clock_wrap_and_pending_command_expiry(self):
        f = self.f
        f.now = 40
        self.assertIsNone(f.send('bri', 25, stamp=PERIOD-200)['error'])
        f.link.receive(b'test/cmd', json.dumps(dict(v=3, cmd='bri', val=60, cmd_id='old',
                       session=f.link.session, stamp=40)).encode())
        f.now += 1600
        f.ctl.service(f.now)
        self.assertEqual(f.link.outbox[-1][1]['error'], 'expired')
        self.assertEqual(self.l._level, 25)

    def test_tls_requires_trusted_ca_and_clock(self):
        import struct
        f = self.f
        tls = Mock()
        rtc = Mock()
        sock = Mock()
        msg = bytearray(48)
        msg[0], msg[1] = 36, 2
        msg[40:44] = struct.pack('!I', 1800000000+2208988800)
        sock.recv.side_effect = [bytes(48), bytes(msg)]
        socket = Mock()
        socket.getaddrinfo.return_value = [('test', 123)]
        socket.socket.return_value = sock
        modules = dict(tls=tls, usocket=socket, machine=types.SimpleNamespace(RTC=rtc))
        with patch.dict(sys.modules, modules), patch('builtins.open', __import__('unittest.mock').mock.mock_open(read_data=b'mock')):
            ctx = f.net.verified_tls('mock-ca.crt')
            self.assertIs(ctx.verify_mode, tls.CERT_REQUIRED)
            ctx.load_verify_locations.assert_called_once()
            f.net.sync_clock()
            self.assertEqual(sock.recv.call_count, 2)
            self.assertEqual(rtc.return_value.datetime.call_args.args[0][:3], time.gmtime(1800000000)[:3])

    def test_blank_password_no_network_thread(self):
        with patch.dict(sys.modules, cloud_config=types.SimpleNamespace(MQTT_PASS='')), patch('_thread.start_new_thread') as start:
            link = self.f.net.Link()
            link.start()
            start.assert_not_called()
            self.assertFalse(link.online)


if __name__ == '__main__':
    unittest.main()
