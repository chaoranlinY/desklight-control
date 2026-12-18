"""V3 entry point. Requires the unchanged desklight_local.py V2.1 and v3_link.py.
Run main() explicitly; no changes to boot.py/main.py or V2 settings.
"""
import gc
import json
import time
import desklight_local as lamp
from v3_link import Link

PREF_PATH = '/flash/desklight_v3_'
COLORS = {'work': (60, 40, 15, 255), 'morning': (0, 80, 160, 255),
          'night': (255, 110, 15, 180)}
LUX_MIN, LUX_MAX, LUX_DEFAULT = 1, 500, 260
BUSY = ('WAIT', 'BASE', 'CAL')


def load_preferences():
    _load_slots()
    if lamp.TARGET_LUX is not None and not LUX_MIN <= lamp.TARGET_LUX <= LUX_MAX:
        lamp.TARGET_LUX = LUX_DEFAULT
        lamp.changed()


def _load_slots():
    # Read V2 once for migration, but never save to its slots. A broken V3
    # record must fail dark, not silently re-enable an older V2 auto setting.
    import os
    lamp._PREF_PATH = PREF_PATH
    lamp.load_settings(True)
    if lamp._seq:
        return
    try:
        names = os.listdir('/flash')
    except OSError:
        return
    if 'desklight_v3_0' in names or 'desklight_v3_1' in names:
        return
    lamp._PREF_PATH = '/flash/desklight_v2_'
    try:
        lamp.load_settings(True)
    finally:
        lamp._PREF_PATH = PREF_PATH
    if lamp._seq:
        lamp._seq = 0
        lamp._saved = None
        lamp.changed()


def local_time():
    # The RTC stays in UTC for certificate checks. Scenes and H5 use UTC+8.
    return time.gmtime(time.time() + 8 * 3600)


class DisplayClock:
    # The unmodified V2 renderer reads lamp.time.localtime(). Only change its
    # view of the clock, never the RTC used by network certificate checks.
    def __init__(self, link):
        self.link = link

    def localtime(self):
        return local_time() if self.link.synced else time.localtime()

    def __getattr__(self, name):
        return getattr(time, name)


def display(link, previous):
    lamp.render_display()
    if not lamp._lcd or not lamp._last_rows:
        return None
    header = (link.stage, lamp._last_rows[0][0], lamp.CONFIRM_SECONDS)
    if header != previous:
        try:
            lcd = lamp._lcd
            lcd.fill_rectangle(80, 4, 80, 10, lamp._BG)
            text = '{} {}S'.format(link.stage, lamp.CONFIRM_SECONDS)
            lamp._text(lcd, 154 - len(text)*6, 5, text, lamp._MINT)
            lcd.flush()
        except Exception:
            lamp._lcd = None
    return header


class Controller:
    def __init__(self, link):
        self.link = link
        self.seq = 0
        self.last = self.last_send = self.session = None
        self.seen = []
        self.scene = 'work'
        self.schedule = False
        self.threshold = 38
        self.hot = False
        self.focus_end = None
        self.last_tick = None
        self.last_key = None

    def remaining(self, now):
        if self.focus_end is None:
            return 0
        return max(0, (time.ticks_diff(self.focus_end, now) + 999) // 1000)

    def set_scene(self, name):
        if name != self.scene:
            self.scene = name
            lamp.WORK_RGBW = COLORS[name]
            if lamp.state['power']:
                lamp.output(lamp._loop.u)

    def scheduled(self):
        hour = local_time()[3]
        self.set_scene('morning' if 6 <= hour < 10 else 'work' if 10 <= hour < 20 else 'night')

    def auto(self, target=None):
        if not lamp._gain_milli:
            return 'calibrate'
        if target is not None:
            lamp.TARGET_LUX = target
            lamp.changed()
        if lamp._mode == 'AUTO':
            if target is not None:
                lamp.state['target_lux'] = target
                loop = lamp._loop
                loop.cancel_wait()
                loop.following = True
                if loop.ctrl_state not in ('SENSOR_FAULT', 'DECOUPLED', 'HOLDING'):
                    loop._restart()
        elif lamp._mode == 'MANUAL' and (lamp.TARGET_LUX or lamp.state['target_lux']):
            # No black frame when switching back from a manual adjustment.
            previous = lamp._loop.u
            target = lamp.TARGET_LUX or lamp.state['target_lux']
            lamp._activate(0, lamp._gain_milli / 1000.0)
            lamp.state['target_lux'] = target
            lamp._loop.u = lamp._loop.goal = previous
            lamp._loop._reset_control()
        elif lamp._mode not in BUSY:
            lamp.start_auto(False)

    def execute(self, cmd, val, now):
        if cmd == 'report':
            return
        if cmd == 'mode':
            if type(val) is not str or val not in COLORS:
                return 'range'
            if lamp._mode in BUSY:
                return 'busy'
            self.schedule = False
            self.set_scene(val)
            if lamp._mode != 'AUTO':
                lamp.select_level(30 if val == 'night' else 60)
            return
        if cmd == 'temp_th':
            if type(val) not in (int, float) or not 15 <= val <= 50:
                return 'range'
            self.threshold = val
            return
        if type(val) is not int:
            return 'range'
        if cmd in ('power', 'loop', 'auto_scene') and val not in (0, 1):
            return 'range'
        if cmd == 'power':
            if not val:
                lamp.select_level(0, emergency=True)
            elif lamp._mode in ('OFF', 'RETRY', 'FADING'):
                return self.auto()
        elif cmd == 'bri':
            if val != 0 and not 5 <= val <= lamp.MAX_BRI:
                return 'range'
            self.schedule = False
            # Web slider already supplies intermediate frames. Apply each
            # accepted position before a synchronous 4G status publish.
            lamp.select_level(val, emergency=True)
        elif cmd == 'target_lux':
            if val == 0:
                self.schedule = False
                lamp.select_level(0, emergency=True)
                return
            if not LUX_MIN <= val <= LUX_MAX:
                return 'range'
            return self.auto(val)
        elif cmd == 'loop':
            if val:
                return self.auto()
            if lamp._mode == 'AUTO' or lamp._mode in BUSY:
                level = lamp.state['bri'] if lamp._mode == 'AUTO' else 0
                lamp.select_level(max(5, level) if level else 0, emergency=not level)
        elif cmd == 'auto_scene':
            self.schedule = bool(val)
            if self.schedule:
                if lamp._mode in BUSY:
                    self.schedule = False
                    return 'busy'
                self.scheduled()
                if not lamp.state['power']:
                    lamp.select_level(lamp._level)
        elif cmd == 'pomo':
            if not 0 <= val <= 1440:
                return 'range'
            self.focus_end = time.ticks_add(now, val * 60000) if val else None
        else:
            return 'unknown'

    def snapshot(self, now):
        self.seq += 1
        lux, temp, humi = lamp._sample
        phase = lamp._mode
        status = lamp.loop_state()
        t = local_time()
        target = lamp.state['target_lux']
        if phase != 'AUTO':
            target = lamp.TARGET_LUX or target or LUX_DEFAULT
        target = max(LUX_MIN, min(LUX_MAX, target or LUX_DEFAULT))
        if phase == 'OFF':
            target = 0
        data = {
            'v': 3, 'seq': self.seq, 'session': self.session, 'stamp': now,
            'ts': '{:04d}-{:02d}-{:02d} {:02d}:{:02d}:{:02d}'.format(*t[:6]),
            'ntp': int(self.link.synced), 'lux': lux, 'temp': temp, 'humi': humi,
            'power': lamp.state['power'], 'bri': lamp.state['bri'], 'loop': lamp.state['loop'],
            'mode': self.scene, 'phase': phase, 'loop_state': status, 'target_lux': target,
            'auto_scene': int(self.schedule), 'pomo_rem': self.remaining(now),
            'temp_th': self.threshold, 'max_bri': lamp.MAX_BRI, 'active_leds': lamp.SK6812_ACTIVE,
            'fault': int(lux is None or status in ('DECOUPLED', 'SENSOR_FAULT') or phase == 'RETRY'),
        }
        return data

    def handle(self, received, raw, now):
        try:
            d = json.loads(raw.decode())
        except (ValueError, TypeError, OverflowError, RuntimeError):
            return
        if not isinstance(d, dict) or d.get('v') != 3:
            return
        cid, cmd = d.get('cmd_id'), d.get('cmd')
        if type(cid) is not str or not 1 <= len(cid) <= 48 or type(cmd) is not str:
            return
        error = None
        if cmd != 'report':
            # Echo the device's tick stamp: phone clock skew doesn't matter.
            stamp = d.get('stamp')
            if (not self.session or d.get('session') != self.session or
                    type(stamp) is not int or not 0 <= stamp <= time.ticks_add(0, -1) or
                    not 0 <= time.ticks_diff(now, stamp) <= 9000 or
                    time.ticks_diff(now, received) > 1500):
                error = 'expired'
            elif cid in self.seen:
                error = 'duplicate'
            elif self.last_key is not None and time.ticks_diff(received, self.last_key) <= 0:
                error = 'local'
            else:
                self.seen.append(cid)
                if len(self.seen) > 16:
                    self.seen.pop(0)
                error = self.execute(cmd, d.get('val'), now)
        ack = self.snapshot(now)
        ack['cmd_id'], ack['error'] = cid, error
        self.link.submit(b'status', ack)

    def alert(self, text):
        self.link.submit(b'alert', dict(v=3, session=self.session, msg=text, level='warn'))

    def service(self, now, key_busy=False):
        if self.last_tick is None or time.ticks_diff(now, self.last_tick) >= 500:
            self.last_tick = now
            if self.schedule and lamp._mode not in BUSY:
                self.scheduled()
            if self.focus_end is not None and not self.remaining(now):
                self.focus_end = None
                lamp.notice('TAKE A BREAK')
                self.alert('专注结束，休息一下。')
            temp = lamp._sample[1]
            if temp is not None:
                if temp >= self.threshold and not self.hot:
                    self.alert('桌面温度超过设定值')
                    self.hot = True
                elif temp < self.threshold - 1:
                    self.hot = False
        if not self.link.online:
            self.session = None
            return
        if self.session != self.link.session:
            self.session = self.link.session
            self.seen, self.last_send = [], None
            if self.hot:
                self.alert('桌面温度超过设定值')
        if self.last_key is not None and time.ticks_diff(now, self.last_key) > 2000:
            self.last_key = None
        if not key_busy:
            packet = self.link.take()
            if packet and self.session == self.link.session:
                try:
                    self.handle(packet[0], packet[1], now)
                except (ValueError, OverflowError, TypeError, MemoryError) as exc:
                    gc.collect()
                    print('V3 dropped command', type(exc))
        signature = (lamp._mode, lamp.state['bri'], lamp.loop_state(), self.scene,
                     lamp.state['target_lux'], self.focus_end, self.hot)
        elapsed = 3000 if self.last_send is None else time.ticks_diff(now, self.last_send)
        if elapsed >= 3000 or (elapsed >= 300 and signature != self.last):
            self.link.submit(b'telemetry', self.snapshot(now))
            self.last_send, self.last = now, signature


def main():
    link = Link()
    ctl = Controller(link)
    tuning = (lamp.NORMAL_MS, lamp.LOOP_STEP_MS, lamp.FADE_UP, lamp.FADE_DOWN, lamp.FADE_ACCEL)
    previous_path, previous_color, clock = lamp._PREF_PATH, lamp.WORK_RGBW, lamp.time
    try:
        lamp.time = DisplayClock(link)
        lamp.NORMAL_MS, lamp.LOOP_STEP_MS = 750, 125
        lamp.FADE_UP, lamp.FADE_DOWN, lamp.FADE_ACCEL = 52.0, 58.0, 245.0
        lamp.state['target_lux'] = 0
        lamp.manual()
        lamp._sample = (None, None, None)
        lamp._uptime_ms = 0
        load_preferences()
        key = lamp.Button()
        if key.pin.value():
            return
        # Reserve the 40 KiB framebuffer budget for TLS on F413ZH.
        panel = lamp.Panel
        try:
            lamp.Panel = lambda device: device
            lamp.init_display()
        finally:
            lamp.Panel = panel
        lamp.init_sensors()
        gc.collect()
        if lamp._auto_boot:
            lamp.start_auto(False)
        link.start()
        last = display_at = climate_at = time.ticks_ms()
        scan_at = time.ticks_add(last, 3000)
        lux_at = time.ticks_add(last, 250)
        header = None
        while True:
            now = time.ticks_ms()
            lamp._uptime_ms = (lamp._uptime_ms + time.ticks_diff(now, last)) % 360000000
            last = now
            before = (lamp._mode, lamp._level)
            key.poll(now)
            if before != (lamp._mode, lamp._level):
                ctl.last_key = now
                ctl.schedule = False
                if lamp._mode in ('WAIT', 'CAL') and not lamp._gain_milli:
                    ctl.set_scene('work')
            busy = key.raw or key.down or key.tap is not None
            ctl.service(now, busy)
            lux, temp, humi = lamp._sample
            if time.ticks_diff(now, scan_at) >= 0 and lamp._mode != 'CAL':
                if lux is None or temp is None:
                    if lamp._i2c is None or temp is None:
                        lamp.init_sensors()
                    else:
                        lamp._opt_reinit()
                    lux_at = time.ticks_add(now, 250)
                scan_at = time.ticks_add(now, 3000)
            if time.ticks_diff(now, lux_at) >= 0:
                lux = lamp.read_opt3001()
                lamp._sample = (lux, temp, humi)
                lamp.control(now, lux)
                if lamp._mode == 'AUTO':
                    target = lamp.state['target_lux']
                    lamp.state['target_lux'] = max(LUX_MIN, min(LUX_MAX, target))
                lux_at = time.ticks_add(now, 100 if lamp._mode == 'CAL' else lamp.LOOP_STEP_MS)
            moving = lamp.update_fade(time.ticks_ms())
            if not busy and lamp._mode != 'CAL':
                lamp.save_if_due(now)
                late = time.ticks_diff(now, climate_at)
                if late >= 0 and (not moving or late >= 2000):
                    temp, humi = lamp.read_aht20()
                    lamp._sample = (lux, temp, humi)
                    climate_at = time.ticks_add(now, 2500)
            if not moving or time.ticks_diff(now, display_at) >= 0:
                header = display(link, header)
                display_at = time.ticks_add(now, 210)
            link.poll(time.ticks_ms(), busy or lamp._mode == 'CAL', moving or bool(lamp._loop.waiting) or lamp._mode in BUSY)
            time.sleep_ms(13 if moving else 15)
    finally:
        lamp.NORMAL_MS, lamp.LOOP_STEP_MS, lamp.FADE_UP, lamp.FADE_DOWN, lamp.FADE_ACCEL = tuning
        link.stop()
        lamp._PREF_PATH, lamp.WORK_RGBW, lamp.time = previous_path, previous_color, clock
        lamp._persist = False
        lamp.manual()
        lamp._last_rows = None
        lamp.render_display()


if __name__ == '__main__':
    main()
