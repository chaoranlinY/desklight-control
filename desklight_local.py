"""NUCLEO-F413ZH standalone desk light V2. F5 = RAM only; main(True) enables settings.
D5/PE11 -> LV1. B1: hold for OFF / AUTO, tap for presets, double for 5-point steps.
Start with OPT3001 under the lamp. Keep it still during calibration.
"""
import gc
import time
import machine
from machine import Pin, I2C

TARGET_LUX = None  # None: pick a reachable target after calibration
AUTO_FRACTION = 0.50  # reserve equal headroom for shade and extra daylight
CONFIRM_SECONDS = 5  # sudden steps only (5 or 10 seconds)
NORMAL_MS = 1500
SETTLE_MS = 3000
JUMP_FRACTION = 0.20  # one sample step relative to the calibrated target
MANUAL = (15, 30, 45, 60)
FINE_STEP = 5
_DEFAULTS = (0, 15, CONFIRM_SECONDS, TARGET_LUX or 0, 1)
SK6812_PIN = "PE11"
SK6812_TOTAL = 60
SK6812_ACTIVE = 29
MAX_BRI = 60
SK6812_TIMING = (400, 850, 800, 450)


WORK_RGBW = (60, 40, 15, 255)
state = {"power": 0, "bri": 0, "loop": 0, "target_lux": 0}
_frame = bytearray(SK6812_TOTAL * 4)
_led_pin = Pin(SK6812_PIN, Pin.OUT, value=0)
try:
    _board_led = Pin("LED_BLUE", Pin.OUT, value=0)
except Exception:
    _board_led = None


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def output(level):
    level = _clamp(level, 0, MAX_BRI)
    state["bri"] = int(level + 0.5)
    if _board_led is not None:
        _board_led.value(int(level > 0))
    r, g, b, w = WORK_RGBW
    pixel = bytes([int(channel * level / 100) for channel in (g, r, b, w)])
    # Bytes after LED 29 are never written and always remain zero.
    for i in range(0, SK6812_ACTIVE * 4, 4):
        _frame[i:i+4] = pixel
    machine.bitstream(_led_pin, 0, SK6812_TIMING, _frame)


def apply_light():
    output(_loop.u if state["power"] else 0)


# Local only: respond to large changes first, trim small errors with PI.
LOOP_STEP_MS = 200
FADE_UP = 38.0   # brightness percentage points per second
FADE_DOWN = 46.0
FADE_ACCEL = 180.0
LOOP_SAFE = 40.0
LOOP_K_INIT = 1.0
LOOP_K_MAX = 25.0


class LuxLoop:
    def __init__(self, k=LOOP_K_INIT):
        self.u = 0.0  # actual lamp output, never the pending setpoint
        self.goal = self.speed = 0.0
        self.fade_at = time.ticks_ms()
        self.k_gain = _clamp(float(k), 0.05, LOOP_K_MAX)
        self.k_limit = min(LOOP_K_MAX, self.k_gain * 4)
        self.kp, self.ki = 0.24, 0.95
        self.ctrl_state = "STARTUP"
        self.bad = self.good = 0
        self.last_retry = None
        self.lux_f = None
        self.hist = []
        self.lost_lux = None
        self.cancel_wait()
        self.following = True  # initial acquisition after calibration
        self._reset_control()

    def _reset_control(self):
        self.prev_err = None
        self.anchor = None
        self.prev_raw = None
        self.sample_u = self.u
        self.pending_k = None
        self.shade_count = 0
        self.probe_due = None
        self.probe = None

    def _restart(self):
        self._reset_control()
        self.hist = []
        self.ctrl_state = "STARTUP"

    def _drive(self, requested, rate=12.0):
        goal = _clamp(requested, self.u - rate, self.u + rate)
        self.goal = _clamp(goal, 0.0, float(MAX_BRI))
        if (self.goal - self.u) * self.speed <= 0:
            self.speed = 0.0
            self.fade_at = time.ticks_ms()

    def _safe_down(self, step):
        # Sensor protection cannot depend on a future animation frame.
        if self.u > LOOP_SAFE:
            self.u = max(LOOP_SAFE, self.u - step)
            apply_light()
        self._stop_fade()

    def _stop_fade(self):
        self.goal, self.speed = self.u, 0.0

    def fade(self, now):
        # Run between OPT samples. Never catch up a slow LCD/I2C frame in
        # one visible jump, or keep moving toward a superseded setpoint.
        distance = self.goal - self.u
        if not distance:
            return
        ms = time.ticks_diff(now, self.fade_at)
        if ms < 12:
            return
        self.fade_at = now
        dt = min(ms, 32) * 0.001
        limit = FADE_UP if distance > 0 else FADE_DOWN
        speed = min(limit, abs(self.speed) + FADE_ACCEL * dt, 2 + 6 * abs(distance))
        self.speed = speed if distance > 0 else -speed
        if speed * dt >= abs(distance):
            self.u, self.speed = self.goal, 0.0
        else:
            self.u += self.speed * dt
        apply_light()

    def cancel_wait(self):
        self._stop_fade()
        self.waiting = None
        self.following = False
        self.quiet_since = None
        self.last_light = None
        self.long_wait = False

    def wait_ms(self):
        return CONFIRM_SECONDS * 1000 if self.long_wait else NORMAL_MS

    def _confirm(self, now, raw, target, band):
        # Never lock out a reversal while the user is moving a light source.
        # Compare against a fixed anchor, not just the last frame: slow motion
        # can be small frame-to-frame even when its total excursion is large.
        error = target - raw
        covered = raw < 4 and target >= 4
        limited = (self.u <= 0 and error < 0) or (self.u >= MAX_BRI and error > 0)
        threshold = max(band, min(0.03 * target, 4 * self.k_gain))
        if self.following:
            settled = (abs(error) <= threshold or limited or (covered and self.u <= LOOP_SAFE))
            if not settled or self.probe or self.ctrl_state in ("VERIFY", "DECOUPLED"):
                self.quiet_since = None
                return True
            if (self.quiet_since is None or abs(raw - self.quiet_lux) > threshold
                    or abs(self.u - self.quiet_u) > 1):
                self.quiet_since, self.quiet_lux, self.quiet_u = now, raw, self.u
                return True
            if time.ticks_diff(now, self.quiet_since) < SETTLE_MS:
                return True
            self.following = False
            self._reset_control()
            self.hist = []
            self.ctrl_state = "HOLDING" if covered else ("SATURATED" if limited else "TRACKING")

        # Only a sudden step, not a large error accumulated by a slow ramp,
        # starts a long wait. No LED changes occur while armed or waiting.
        prev = self.last_light if self.last_light is not None else target
        self.last_light = raw
        if covered:
            change = "COVER"
        elif limited or abs(error) <= band:
            change = None
        else:
            change = "DARK" if error > 0 else "BRIGHT"
        if not change or (change != self.waiting and not covered and abs(error) <= threshold):
            self.waiting = None
            self.ctrl_state = "SATURATED" if limited else "TRACKING"
            return False
        if covered and self.ctrl_state == "HOLDING":
            self.waiting = None
            return False
        jump = max(4 * band, JUMP_FRACTION * target)
        sudden = covered or (prev - raw if error > 0 else raw - prev) >= jump
        if change != self.waiting or (sudden and not self.long_wait):
            self.waiting, self.wait_since, self.long_wait = change, now, sudden
            return False
        if time.ticks_diff(now, self.wait_since) < self.wait_ms():
            return False
        self.waiting = None
        self.following = True
        self.quiet_since = None
        self._restart()
        return True

    def _fault(self, now):
        self.cancel_wait()
        self.good = 0
        self.bad += 1
        self.lux_f = None
        self.hist = []
        self._reset_control()
        if self.bad < 3 and self.ctrl_state != "SENSOR_FAULT":
            return
        self.ctrl_state = "SENSOR_FAULT"
        self._safe_down(4)
        if self.last_retry is None or time.ticks_diff(now, self.last_retry) >= 2000:
            self.last_retry = now
            _opt_reinit()

    def _decouple(self):
        self.lost_lux = self.lux_f
        self._reset_control()
        self.ctrl_state = "DECOUPLED"
        self.hist = []
        self._safe_down(12)

    def _probe_step(self, now, raw):
        # 高-低-高各取三帧中值确认双向响应，不参与 PI 和 K 学习。
        lost = self.ctrl_state == "DECOUPLED"
        if self.probe is None:
            if self.probe_due is None:
                self.probe_due = time.ticks_add(now, 800 if lost else 2000)
            if time.ticks_diff(now, self.probe_due) < 0 or len(self.hist) < 3:
                return
            depth = min(self.u, 4.0 if lost else 5.0)
            if depth <= 0:
                return
            self.probe = (self.u, self.lux_f, min(2.0, depth * self.k_gain * 0.25), [])
            self._drive(self.u - depth)
            self.pending_k = self.anchor = None
            return
        high, before, threshold, samples = self.probe
        if self.u != self.goal:
            return  # do not count fade frames as settled probe readings
        samples.append(raw)
        if len(samples) == 3:
            self._drive(high)
            return
        if len(samples) < 6:
            return
        low = sorted(samples[:3])[1]
        after = sorted(samples[3:])[1]
        coupled = min(before, after) - low >= threshold
        self._reset_control()
        self.hist = []
        if coupled and (lost or self.ctrl_state == "VERIFY"):
            self.ctrl_state = "STARTUP"
        elif not coupled and not lost:
            self._decouple()
        else:
            self.probe_due = time.ticks_add(now, 2000 if lost else 8000)

    def _learn(self, raw, prev, du):
        if prev is None or abs(du) < 2:
            self.pending_k = None
            return
        k = (raw - prev) / du
        if not 0.05 <= k <= self.k_limit or abs(raw - prev) < 0.5:
            self.pending_k = None
            return
        old = self.pending_k
        if old is not None and abs(k - old) <= old * 0.25:
            self.k_gain = min(self.k_limit, 0.5 * self.k_gain + 0.25 * (k + old))
        self.pending_k = k

    def _response(self, raw):
        if self.anchor is None:
            self.anchor = (self.u, raw)
            return True
        start_u, start_lux = self.anchor
        du = self.u - start_u
        if abs(du) < 18:
            return True
        if du > 0 and raw - start_lux < min(3.0, du * self.k_gain * 0.25):
            return False
        self.anchor = (self.u, raw)
        return True

    def step(self, raw, dt_s=0.2):
        # A sample that needs no further change must stop the previous ramp.
        # Probe legs are the only requests that span multiple control cycles.
        self._step(raw, dt_s)
        if self.goal == self.u:
            self.speed = 0.0

    def _step(self, raw, dt_s):
        now = time.ticks_ms()
        if not self.probe:
            self.goal = self.u
        if raw is None:
            return self._fault(now)
        self.bad = 0
        if self.ctrl_state == "SENSOR_FAULT":
            self.good += 1
            if self.good < 3:
                return
            self.last_retry = None
            self._restart()

        target = float(state["target_lux"])
        band = max(0.5, min(0.04 * target, 3.0, self.k_gain * 4.0))
        if not self._confirm(now, raw, target, band):
            return
        # A probe must never restore its old high output into a flashlight.
        # Discard stale samples even if the probe or a fault masked the step.
        lost = self.ctrl_state == "DECOUPLED"
        if raw > target + (band if lost or self.probe else max(2 * band, 10 * self.k_gain)):
            self._restart()
            self.ctrl_state = "SATURATED" if not self.u else "TRACKING"
            return self._drive(self.u - (raw - target) * 0.85 / self.k_gain,
                               12.0 if lost else 22.0)

        # A completely covered photodiode cannot tell us how bright the desk is.
        # Never increase blindly; cancel probes and recover on valid light.
        if raw < 4 and target >= 4:
            self._restart()
            self.ctrl_state = "HOLDING"
            return self._safe_down(12)
        if self.ctrl_state == "HOLDING":
            self._restart()

        prev = self.prev_raw
        du = self.u - self.sample_u
        self.sample_u = self.u
        self.prev_raw = raw
        self.hist.append(raw)
        if len(self.hist) > 3:
            self.hist.pop(0)
        self.lux_f = sorted(self.hist)[1] if len(self.hist) == 3 else raw

        # When the obstruction clears, do not wait for another full probe.
        # Only allow upward correction again after a sustained recovery.
        if lost:
            recovered = (self.lost_lux is not None and
                         raw > self.lost_lux + max(12.0, target * 0.15))
            self.shade_count = self.shade_count + 1 if recovered else 0
            if raw >= target - band or self.shade_count >= 2:
                self._stop_fade()
                self._restart()
                self.lux_f = raw
                prev = None
            elif self.u > LOOP_SAFE:
                return self._safe_down(12)
            else:
                return self._probe_step(now, raw)
        if self.probe is not None:
            if raw < target - band:
                return self._probe_step(now, raw)
            self._stop_fade()
            self._restart()
            self.lux_f = raw
            prev = None

        # A new shadow during a rising command invalidates the response
        # baseline. Keep tracking; unchanged light must still trigger VERIFY.
        if (prev is not None and raw < target - band and
                prev - raw > max(3 * band, 10 * self.k_gain) and du >= 0):
            self.anchor = self.pending_k = self.prev_err = None
            self.hist = [raw]
            self.lux_f = raw
            self.ctrl_state = "TRACKING"
        self._learn(raw, prev, du)
        # Do not start a saturation probe when fresh illumination has returned.
        if raw >= target - band and self.lux_f < target - band:
            self.lux_f = raw
        err = target - self.lux_f
        if abs(err) <= band:
            self.ctrl_state = "TRACKING"
            self.prev_err = None
            self.anchor = None
            self.probe_due = None
            return
        if err > 0 and not self._response(raw):
            # A hand moving over the sensor can cancel actual lamp gain.
            # Confirm with a down/up pair before declaring optical loss.
            self.anchor = None
            self.ctrl_state = "VERIFY"
            self.probe_due = now
            return self._probe_step(now, raw)
        if self.u >= MAX_BRI and err > 0:
            self.ctrl_state = "SATURATED"
            self.prev_err = None
            return self._probe_step(now, raw)
        if self.ctrl_state == "VERIFY" and raw < target - band:
            return self._probe_step(now, raw)
        self.probe_due = None
        if self.u <= 0 and err < 0:
            self.ctrl_state = "SATURATED"
            self.prev_err = None
            return

        self.ctrl_state = "TRACKING"
        # Large deviations: use the measured optical gain directly. Raw and
        # median must agree so stale bright samples cannot delay recovery.
        raw_err = target - raw
        if raw_err * err <= 0 or abs(raw_err) <= band:
            self.prev_err = None
            return
        if min(abs(err), abs(raw_err)) > max(2 * band, 7 * self.k_gain):
            self.prev_err = None
            return self._drive(self.u + 0.68 * raw_err / self.k_gain, 15.0)
        last = 0.0 if self.prev_err is None else self.prev_err
        dt = _clamp(dt_s, 0.05, 1.0)
        delta = (self.kp * (err - last) + self.ki * err * dt) / self.k_gain
        self.prev_err = err
        # The median lags a moving lamp. Never reverse on a shrinking error
        # unless the latest reading also crossed the target.
        if delta * raw_err <= 0:
            return
        if self.anchor is not None and (self.u - self.anchor[0]) * delta < 0:
            self.anchor = (self.u, raw)
        self._drive(self.u + delta, 4.0)


_loop = LuxLoop()


def loop_state():
    if not state["loop"] or not state["power"]:
        return "OFF"
    if _loop.waiting:
        elapsed = time.ticks_diff(time.ticks_ms(), _loop.wait_since)
        left = max(1, (_loop.wait_ms() - elapsed + 999) // 1000)
        return "{}_{}S".format(_loop.waiting, left)
    if _loop.following and _loop.ctrl_state == "TRACKING":
        return "FOLLOW"
    return _loop.ctrl_state


_i2c = None
_has_opt3001 = False
_has_aht20 = False
_aht20_obj = None


def init_sensors():
    global _i2c, _has_opt3001, _has_aht20, _aht20_obj
    _has_opt3001 = _has_aht20 = False
    _aht20_obj = None
    try:
        _i2c = I2C(1, freq=100000)
        addrs = _i2c.scan()
        print("[I2C1] 扫描到设备:", [hex(a) for a in addrs])

        if 0x44 in addrs:
            _i2c.writeto_mem(0x44, 0x01, b"\xC6\x10")
            _has_opt3001 = True
            print("[I2C1] OPT3001 (0x44) 已就绪")
        if 0x38 in addrs:
            try:
                from ahtx0 import AHT20
                _aht20_obj = AHT20(_i2c)
            except Exception:
                _i2c.writeto(0x38, b"\xBE\x08\x00")
                time.sleep_ms(15)
            _has_aht20 = True
            print("[I2C1] AHT20 (0x38) 已就绪")
    except Exception as e:
        print("[I2C1] 初始化异常:", e)


def _opt_reinit():
    # 闭环失读时只重写 OPT3001 配置，不重扫整条总线。
    global _has_opt3001
    try:
        _i2c.writeto_mem(0x44, 0x01, b"\xC6\x10")
        _has_opt3001 = True
    except Exception:
        pass


def read_opt3001():
    if not _has_opt3001 or _i2c is None:
        return None
    try:
        raw = _i2c.readfrom_mem(0x44, 0x00, 2)
        val = (raw[0] << 8) | raw[1]
        exp = (val >> 12) & 0x0F
        if exp > 11:
            return None
        mant = val & 0x0FFF
        return round(0.01 * (1 << exp) * mant, 2)
    except Exception:
        return None


def read_aht20():
    if not _has_aht20 or _i2c is None:
        return None, None
    try:
        if _aht20_obj is not None:
            return round(_aht20_obj.temperature, 1), round(_aht20_obj.relative_humidity, 1)
        _i2c.writeto(0x38, b"\xAC\x33\x00")
        time.sleep_ms(80)
        d = _i2c.readfrom(0x38, 6)
        raw_h = ((d[1] << 12) | (d[2] << 4) | (d[3] >> 4))
        raw_t = (((d[3] & 0x0F) << 16) | (d[4] << 8) | d[5])
        return round(raw_t * 200.0 / 1048576.0 - 50.0, 1), round(raw_h * 100.0 / 1048576.0, 1)
    except Exception:
        return None, None


class Panel:
    # The built-in ST7735 fill_rectangle streams a command per scanline.
    # Batch the glyphs in RAM, then send just the changed bands over SPI.
    def __init__(self, device):
        import framebuf
        self.device = device
        gc.collect()
        self.buf = bytearray(160 * 128 * 2)
        self.fb = framebuf.FrameBuffer(self.buf, 160, 128, framebuf.RGB565)
        self.view = memoryview(self.buf)
        self.top, self.bottom = 128, 0

    def fill_rectangle(self, x, y, w, h, color):
        self.fb.fill_rect(x, y, w, h, self.device.fix_color(color))
        self.top = min(y, self.top)
        self.bottom = max(y + h, self.bottom)

    def fill_screen(self, color):
        self.fill_rectangle(0, 0, 160, 128, color)

    def flush(self):
        dev = self.device
        if self.top >= self.bottom:
            return
        dev.set_address_window(0, self.top, 159, self.bottom - 1)
        dev.write_command(dev.RAMWR)
        dev.dc.value(1)
        dev.cs.value(0)
        try:
            dev.spi.write(self.view[self.top*320:self.bottom*320])
        finally:
            dev.cs.value(1)
        self.top, self.bottom = 128, 0


_lcd = None
_spi = None
_sample = (None, None, None)
_last_rows = None


def init_display():
    global _lcd, _spi, _last_rows
    try:
        from st7735 import LCD
        _spi = machine.SPI(1, baudrate=10000000, polarity=0, phase=0)
        _lcd = LCD(_spi, dc_pin="F12", cs_pin="D14")
        _lcd.set_rotation(1)
        try:
            _lcd = Panel(_lcd)
        except (MemoryError, ImportError):
            print("LCD direct mode")
        _last_rows = None
    except Exception as exc:
        _lcd = None
        print("[LCD] 初始化失败，继续本地运行:", exc)


# 160x128 英文仪表。
_BG, _PANEL, _WHITE, _MUTED = 0x0862, 0x10E4, 0xF7DF, 0x9D57
_MINT, _AMBER, _BLUE, _RED = 0x4EF6, 0xFEB0, 0x569F, 0xFAAA
_MONTH = ("JAN","FEB","MAR","APR","MAY","JUN","JUL","AUG","SEP","OCT","NOV","DEC")
# 5 x 7 小字，每列从低位到高位排列。
_SMALL = (
    b"\x7e\x09\x09\x09\x7e\x7f\x49\x49\x49\x36\x3e\x41\x41\x41\x22"
    b"\x7f\x41\x41\x41\x3e\x7f\x49\x49\x49\x41\x7f\x09\x09\x09\x01"
    b"\x3e\x41\x49\x49\x7a\x7f\x08\x08\x08\x7f\x00\x41\x7f\x41\x00"
    b"\x20\x40\x41\x3f\x01\x7f\x08\x14\x22\x41\x7f\x40\x40\x40\x40"
    b"\x7f\x02\x0c\x02\x7f\x7f\x04\x08\x10\x7f\x3e\x41\x41\x41\x3e"
    b"\x7f\x09\x09\x09\x06\x3e\x41\x51\x21\x5e\x7f\x09\x19\x29\x46"
    b"\x26\x49\x49\x49\x32\x01\x01\x7f\x01\x01\x3f\x40\x40\x40\x3f"
    b"\x1f\x20\x40\x20\x1f\x7f\x20\x18\x20\x7f\x63\x14\x08\x14\x63"
    b"\x03\x04\x78\x04\x03\x61\x51\x49\x45\x43"
    b"\x3e\x41\x41\x41\x3e\x00\x42\x7f\x40\x00\x62\x51\x49\x49\x46"
    b"\x22\x41\x49\x49\x36\x18\x14\x12\x7f\x10\x27\x45\x45\x45\x39"
    b"\x3e\x49\x49\x49\x32\x01\x71\x09\x05\x03\x36\x49\x49\x49\x36"
    b"\x26\x49\x49\x49\x3e\x63\x13\x08\x64\x63\x00\x00\x36\x00\x00"
    b"\x08\x08\x08\x08\x08\x00\x00\x40\x00\x00"
)
_ALPHABET = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789%:-."


def _text(lcd, x, y, s, color):
    for ch in s:
        start = _ALPHABET.find(ch) * 5
        if start >= 0:
            for col in range(5):
                bits = _SMALL[start + col]
                row = 0
                while bits:
                    if bits & 1:
                        top = row
                        while bits & 1:
                            bits >>= 1
                            row += 1
                        lcd.fill_rectangle(x + col, y + top, 1, row - top, color)
                    else:
                        bits >>= 1
                        row += 1
        x += 6


# 8 x 13 圆角数字。时钟使用双倍尺寸，传感器数值使用原尺寸。
_NUM = (
    b"\x3c\x7e\xe7\xc3\xc3\xc3\xc3\xc3\xc3\xc3\xe7\x7e\x3c",
    b"\x18\x38\x78\x58\x18\x18\x18\x18\x18\x18\x18\x18\x18",
    b"\x3c\x7e\xe7\xc3\x03\x07\x0e\x1c\x38\x70\xe0\xff\xff",
    b"\x3c\x7e\xe7\x03\x07\x1e\x1e\x07\x03\xc3\xe7\x7e\x3c",
    b"\x06\x0e\x1e\x1e\x36\x36\x66\xc6\xff\xff\x06\x06\x06",
    b"\xff\xff\xc0\xc0\xfc\xfe\x07\x03\x03\xc3\xe7\x7e\x3c",
    b"\x3c\x7e\xe6\xc0\xdc\xfe\xe7\xc3\xc3\xc3\xe7\x7e\x3c",
    b"\xff\xff\x03\x06\x06\x0c\x0c\x18\x18\x30\x30\x60\x60",
    b"\x3c\x7e\xe7\xc3\xe7\x7e\x3c\x7e\xe7\xc3\xe7\x7e\x3c",
    b"\x3c\x7e\xe7\xc3\xc3\xc3\xe7\x7f\x3b\x03\x67\x7e\x3c",
)


def _bitmap(lcd, x, y, rows, color, scale=1):
    for bits in rows:
        col = 0
        while bits:
            if bits & 128:
                start = col
                while bits & 128:
                    bits = (bits << 1) & 255
                    col += 1
                lcd.fill_rectangle(x + start * scale, y, (col - start) * scale, scale, color)
            else:
                bits = (bits << 1) & 255
                col += 1
        y += scale


def _number(lcd, x, y, s, color, scale=1):
    for ch in s:
        if ch == ".":
            lcd.fill_rectangle(x, y + 11, 2, 2, color)
            x += 4
        elif ch == ":":
            for dy in (3, 9):
                lcd.fill_rectangle(x + scale, y + dy * scale, 2 * scale, 2 * scale, _MUTED)
            x += 6 * scale
        else:
            if ch == "-":
                lcd.fill_rectangle(x, y + 6 * scale, 8 * scale, 2 * scale, color)
            else:
                _bitmap(lcd, x, y, _NUM[int(ch)], color, scale)
            x += 10 * scale
    return x


_ICONS = (b"\x18\x24\x24\x24\x24\x5a\x5a\x42\x3c",
          b"\x10\x10\x38\x38\x7c\x7c\xfe\x7c\x38",
          b"\x10\x92\x38\x7c\xfe\x7c\x38\x92\x10")


def _metric(lcd, i, title, value, unit, color):
    cx = 28 + i * 52
    left = cx - (11 + len(title) * 6) // 2
    _bitmap(lcd, left, 58, _ICONS[i], color)
    _text(lcd, left + 11, 59, title, color)
    width = len(value) * 10 - 2 - (6 if "." in value else 0)
    extra = 12 if unit == "C" else (8 if unit else 0)
    end = _number(lcd, cx - (width + extra) // 2, 73, value, _WHITE)
    if unit == "C":
        _bitmap(lcd, end, 73, b"\x60\x90\x90\x60", _MUTED)
        end += 5
    if unit:
        _text(lcd, end + 1, 79, unit, _MUTED)


# 动效使用现有帧缓冲。滑动时仅保留起点、终点和起始时刻。
LCD_MOTION = True
_bar_from = _bar_to = _bar_ms = _bar_px = 0


def _ease(start, end, elapsed):
    # 500 ms 二次缓出，全程整数运算。
    left = max(0, 500 - max(0, elapsed))
    return end + (start - end) * left * left // 250000


def render_display():
    global _lcd, _last_rows, _bar_from, _bar_to, _bar_ms, _bar_px
    lcd = _lcd
    if lcd is None:
        return
    try:
        lux, temp, humi = _sample
        t = time.localtime()
        if 2024 <= t[0] <= 2099:
            date = "{:02d} {} {}".format(t[2], _MONTH[t[1]-1], t[0])
            clock = "{:02d}:{:02d}:{:02d}".format(t[3], t[4], t[5])
        else:
            sec = _uptime_ms // 1000
            date = "UPTIME"
            clock = "{:02d}:{:02d}:{:02d}".format(sec // 3600 % 100, sec // 60 % 60, sec % 60)
        level = state["bri"]
        hot = temp is not None and temp >= 38
        label = _mode
        detail = ""
        status = loop_state()
        if _mode == "AUTO":
            detail = "SET {} LX".format(state["target_lux"])
            if _loop.waiting:
                detail = status.replace("_", " ")
            elif status == "FOLLOW":
                detail = "FOLLOW"
            elif status == "DECOUPLED":
                detail = "NO RESPONSE"
            elif status == "HOLDING":
                detail = "COVERED"
            elif status == "SATURATED":
                detail = "MAX LIGHT" if level else "BRIGHT ROOM"
        if _notice and time.ticks_diff(_notice_until, time.ticks_ms()) > 0:
            detail = _notice
        if _mode == "BASE" and lux is not None and lux < 4:
            detail = "COVERED"
        if lux is None or status == "SENSOR_FAULT":
            detail = "NO OPT3001"
        elif _mode in ("OFF", "RETRY") and not detail:
            detail = "HOLD B1"
        elif hot:
            detail = "HIGH TEMP"
        body = (date, CONFIRM_SECONDS, label, detail, level, temp, humi, None if lux is None else int(lux + 0.5))
        first = _last_rows is None
        old = None if first else _last_rows[0]
        redraw = first or old != body
        tick = first or _last_rows[1] != clock
        now = time.ticks_ms()
        target = (146 * level + MAX_BRI // 2) // MAX_BRI
        if first or target != _bar_to:
            _bar_from, _bar_to, _bar_ms = _bar_px, target, now
        width = target
        if LCD_MOTION and _mode == "CAL" and _bar_px != target:
            width = _ease(_bar_from, target, time.ticks_diff(now, _bar_ms))
        if not (redraw or tick or width != _bar_px):
            return
        if first:
            lcd.fill_screen(_BG)
        if first or old[0] != date or old[1] != CONFIRM_SECONDS:
            lcd.fill_rectangle(0, 4, 160, 10, _BG)
            _text(lcd, 7, 5, date, _MUTED)
            header = "LOCAL {}S".format(CONFIRM_SECONDS)
            _text(lcd, 154 - len(header)*6, 5, header, _MINT)
        if first:
            lcd.fill_rectangle(2, 52, 156, 41, _PANEL)
            for x in (53, 105):
                lcd.fill_rectangle(x, 60, 1, 25, 0x21A7)
        if first or old[5] != temp:
            lcd.fill_rectangle(2, 53, 51, 39, _PANEL)
            t = "--" if temp is None else ("{:.1f}" if -9.94 <= temp < 99.95 else "{:.0f}").format(temp)
            _metric(lcd, 0, "TEMP", t, "C", _RED if hot else 0xFCED)
        if first or old[6] != humi:
            lcd.fill_rectangle(54, 53, 51, 39, _PANEL)
            rh = "--" if humi is None else ("{:.1f}" if humi < 99.95 else "{:.0f}").format(humi)
            _metric(lcd, 1, "HUM", rh, "%", _BLUE)
        if first or old[7] != body[7]:
            lcd.fill_rectangle(106, 53, 52, 39, _PANEL)
            k = lux is not None and lux >= 9999.5
            light = "--" if lux is None else ("{:.1f}".format(lux / 1000) if k else "{:.0f}".format(lux))
            _metric(lcd, 2, "LUX", light, "K" if k else "", _AMBER)
        if first or old[2:5] != body[2:5]:
            lcd.fill_rectangle(2, 97, 156, 12, _BG)
            _text(lcd, 7, 99, label + " " + str(level) + "%", _WHITE)
            _text(lcd, 154 - len(detail)*6, 99, detail, _RED if detail.startswith("NO ") else _MINT)
        if tick:
            lcd.fill_rectangle(9, 19, 142, 28, _BG)
            _number(lcd, 10, 20, clock[:5], _WHITE, 2)
            _number(lcd, 102, 20, clock[5:], _MINT, 2)
        if first or width != _bar_px:
            lcd.fill_rectangle(7, 116, 146, 4, _PANEL)
            if width:
                lcd.fill_rectangle(7, 116, width, 4, _MINT)
            _bar_px = width
        lcd.flush()
        _last_rows = (body, clock)
    except Exception as exc:
        _lcd = None
        print("LCD disabled:", exc)


# Non-blocking calibration: each level settles for 500 ms, then 3 independent samples.
STEPS = (0, 15, 30, 45, MAX_BRI, 0)
_mode = "OFF"
_uptime_ms = 0
_cal = []
_samples = []
_resample = False
_due = 0
_last_step = None


# Two small alternating records. Never persist raw room light, a live PI
# estimate, or intermediate fade levels. Only the successful sweep is saved.
_PREF_PATH = "/flash/desklight_v2_"
_persist = False
_seq = 0
_gain_milli, _level, _auto_boot = 0, MANUAL[0], 1
_saved = _DEFAULTS
_dirty_at = None
_notice, _notice_until = "", 0
_force_cal = False


def notice(text):
    global _notice, _notice_until
    _notice, _notice_until = text, time.ticks_add(time.ticks_ms(), 2400)
    print("LOCAL", text)


def _checksum(text):
    total = 1
    for ch in text:
        total = (total * 31 + ord(ch)) % 65521
    return total


def _record(slot):
    try:
        with open(_PREF_PATH + str(slot), "r") as f:
            line = f.read(100)
        text, check = line.split(":")
        if len(line) >= 100 or _checksum(text) != int(check):
            return None
        ver, n, k, level, delay, target, auto = [int(v) for v in text.split(",")]
        if (ver != 2 or not 0 < n < 100000000 or n % 2 != slot or
                (k != 0 and not 83 <= k <= 25000) or not FINE_STEP <= level <= MAX_BRI or
                delay not in (5, 10) or not 0 <= target <= 83000 or auto not in (0, 1)):
            return None
        return n, (k, level, delay, target, auto)
    except (OSError, ValueError, TypeError, OverflowError):
        return None


def load_settings(persist):
    global _persist, _seq, _gain_milli, _level, CONFIRM_SECONDS, TARGET_LUX
    global _auto_boot, _saved, _dirty_at
    _persist, _seq, _saved, _dirty_at = persist, 0, _DEFAULTS, None
    if persist:
        for slot in (0, 1):
            rec = _record(slot)
            if rec and rec[0] > _seq:
                _seq, _saved = rec
    _gain_milli, _level, CONFIRM_SECONDS, target, _auto_boot = _saved
    TARGET_LUX = target or None
    if persist and not _gain_milli:
        # An unattended boot without a trusted record must never sweep to 60%.
        _auto_boot = 0


def changed():
    global _dirty_at
    if _persist:
        _dirty_at = time.ticks_add(time.ticks_ms(), 2500)


def save_if_due(now, force=False):
    global _seq, _saved, _dirty_at
    if _dirty_at is None or (not force and time.ticks_diff(now, _dirty_at) < 0):
        return
    _dirty_at = None
    values = (_gain_milli, _level, CONFIRM_SECONDS, TARGET_LUX or 0, _auto_boot)
    if values == _saved:
        return
    n = _seq + 1
    text = ",".join(str(x) for x in (2, n) + values)
    try:
        with open(_PREF_PATH + str(n % 2), "w") as f:
            f.write(text + ":" + str(_checksum(text)))
        if _record(n % 2) != (n, values):
            raise OSError("verify")
        _seq, _saved = n, values
        print("LOCAL saved", n)
    except OSError:
        notice("SAVE FAILED")


def manual(level=0, label=None, soft=False):
    global _mode
    _loop.cancel_wait()
    state["loop"] = 0
    if soft:
        if _mode == "CAL":
            _loop.u = float(state["bri"])
        state["power"] = 1
        _mode = "MANUAL" if level else "FADING"
        _loop._drive(level, MAX_BRI)
    else:
        state["power"] = int(level > 0)
        _mode = label or ("MANUAL" if level else "OFF")
        _loop.u = _loop.goal = float(level)
        output(level)
    print("LOCAL", _mode, level, "%")


def select_level(level, emergency=False):
    global _level, _auto_boot
    if level:
        _level = level
    _auto_boot = 0
    manual(level, soft=not emergency)
    changed()
    if not level and _persist:
        save_if_due(time.ticks_ms(), force=True)


def update_fade(now):
    if _mode not in ("AUTO", "MANUAL", "FADING"):
        return False
    _loop.fade(now)
    if _mode == "FADING" and _loop.u == 0:
        manual()
    return _loop.u != _loop.goal


def start_auto(force=True):
    global _cal, _samples, _resample, _due, _force_cal
    _cal, _samples, _resample, _force_cal = [], [], False, force
    label = "CAL" if force or not _gain_milli else "BASE"
    manual(0, label if _sample[0] is not None else "WAIT")
    _due = time.ticks_add(time.ticks_ms(), 500)


def _activate(base, gain):
    global _loop, _mode, _last_step, _auto_boot
    _loop = LuxLoop(gain)
    adaptive_target = int(_clamp(base + AUTO_FRACTION * gain * MAX_BRI + 0.5, 1, 83000))
    state["target_lux"] = TARGET_LUX or adaptive_target
    state["power"] = state["loop"] = 1
    _mode, _last_step, _auto_boot = "AUTO", None, 1
    changed()
    print("AUTO base", base, "K", gain, "target", state["target_lux"])


def calibrate(now, lux):
    global _cal, _samples, _resample, _due, _gain_milli
    if lux is None:
        manual(0, "WAIT")
        return
    if time.ticks_diff(now, _due) < 0:
        return
    _samples.append(lux)
    if len(_samples) < 3:
        _due = time.ticks_add(now, 200)
        return
    low, value, high = sorted(_samples)
    _samples = []
    if _mode == "BASE":
        if value < 4 or high - low > max(3, 0.06 * value):
            _due = time.ticks_add(now, 300)
            return
        return _activate(value, _gain_milli / 1000.0)
    if not _cal and value < 4:
        manual(0, "RETRY")
        return
    print("CAL", STEPS[len(_cal)], "%", value, "lx")
    if high - low > max(3, 0.06 * value) or (0 < len(_cal) < 5 and value < _cal[-1] - 2):
        # A passing shadow must not invalidate an entire sweep. Retry this level once.
        if not _resample:
            _resample = True
            _due = time.ticks_add(now, 300)
            return
        print("Unstable light. Keep the sensor still; hold B1 to retry.")
        manual(0, "RETRY")
        return
    _resample = False
    _cal.append(value)
    if len(_cal) < len(STEPS):
        output(STEPS[len(_cal)])
        _due = time.ticks_add(time.ticks_ms(), 500)
        return
    base = (_cal[0] + _cal[-1]) / 2
    rise = _cal[-2] - base
    if base < 4 or abs(_cal[0] - _cal[-1]) > max(3, base * 0.05) or not 5 <= rise <= MAX_BRI * LOOP_K_MAX:
        print("Weak response or drifting light. Check lamp and sensor position.")
        manual(0, "RETRY")
        return
    _gain_milli = int(rise * 1000 / MAX_BRI + 0.5)
    _activate(base, _gain_milli / 1000.0)


def control(now, lux):
    global _last_step
    if _mode == "WAIT" and lux is not None:
        start_auto(_force_cal)
    elif _mode in ("CAL", "BASE"):
        calibrate(now, lux)
    elif _mode == "AUTO":
        elapsed = LOOP_STEP_MS if _last_step is None else time.ticks_diff(now, _last_step)
        if elapsed >= LOOP_STEP_MS:
            _last_step = now
            _loop.step(lux, elapsed / 1000.0)
            print("LOOP", loop_state(), lux, "lx", state["bri"], "%")


class Button:
    # STM32 board SW = PC13, active high. Holding cancels any pending tap.
    def __init__(self):
        self.pin = Pin(Pin.board.SW, Pin.IN)
        self.raw = self.down = False
        self.change = self.pressed = 0
        self.tap = None
        self.held = False
        self.step = FINE_STEP

    def preset(self):
        if _mode in ("OFF", "RETRY", "FADING"):
            return select_level(_level)
        current = _level if _mode == "MANUAL" else state["bri"]
        for level in MANUAL:
            if level > current:
                return select_level(level)
        select_level(MANUAL[0])

    def adjust(self):
        # During a fade, count from the requested level, not a transient frame.
        current = _level if _mode in ("MANUAL", "OFF", "RETRY", "FADING") else state["bri"]
        if current >= MAX_BRI:
            self.step = -FINE_STEP
        elif current <= FINE_STEP:
            self.step = FINE_STEP
        select_level(_clamp(current + self.step, FINE_STEP, MAX_BRI))

    def poll(self, now):
        raw = bool(self.pin.value())
        if raw != self.raw:
            self.raw, self.change = raw, now
        if raw != self.down and time.ticks_diff(now, self.change) >= 30:
            self.down = raw
            if raw:
                self.pressed, self.held = now, False
            elif not self.held:
                if self.tap is not None:
                    self.tap = None
                    return self.adjust()
                self.tap = now
        if self.down and not self.held and time.ticks_diff(now, self.pressed) >= 850:
            self.held, self.tap = True, None
            if _mode in ("OFF", "RETRY", "FADING"):
                return start_auto(False)
            return select_level(0, emergency=True)
        if self.tap is not None and not self.raw and not self.down and time.ticks_diff(now, self.tap) >= 350:
            self.tap = None
            self.preset()


def main(persist=False, recalibrate=False):
    global _sample, _uptime_ms, _mode
    last_tick = time.ticks_ms()
    _uptime_ms = 0
    try:
        manual()
        _sample = (None, None, None)
        load_settings(persist)
        key = Button()
        init_display()
        init_sensors()
        gc.collect()
        print("DISPLAY", type(_lcd), "free", gc.mem_free())
        print("LOCAL: hold = off/auto, tap = preset, double = +/-5%; Ctrl+C = stop")
        if key.pin.value():
            return
        if recalibrate or _auto_boot:
            start_auto(recalibrate)
        scan_at = time.ticks_add(time.ticks_ms(), 3000)
        lux_at = time.ticks_add(time.ticks_ms(), 250)
        display_at = climate_at = time.ticks_ms()
        while True:
            now = time.ticks_ms()
            _uptime_ms = (_uptime_ms + time.ticks_diff(now, last_tick)) % 360000000
            last_tick = now
            key.poll(now)
            lux, temp, humi = _sample
            if time.ticks_diff(now, scan_at) >= 0 and _mode != "CAL":
                if lux is None or temp is None:
                    if _i2c is None or temp is None:
                        init_sensors()
                    elif lux is None:
                        _opt_reinit()
                    lux_at = time.ticks_add(time.ticks_ms(), 250)
                scan_at = time.ticks_add(now, 3000)
            if time.ticks_diff(now, lux_at) >= 0:
                lux = read_opt3001()
                _sample = (lux, temp, humi)
                control(now, lux)
                lux_at = time.ticks_add(now, 100 if _mode == "CAL" else LOOP_STEP_MS)
            moving = update_fade(time.ticks_ms())
            if _mode != "CAL" and not key.down and key.tap is None:
                save_if_due(now)
            late = time.ticks_diff(now, climate_at)
            if (late >= 0 and (not moving or late >= 2000) and _mode != "CAL"
                    and not key.down and key.tap is None):
                temp, humi = read_aht20()
                _sample = (lux, temp, humi)
                climate_at = time.ticks_add(now, 2500)
            # Avoid a full LCD redraw for each individual LED fade frame.
            if not moving or time.ticks_diff(now, display_at) >= 0:
                render_display()
                display_at = time.ticks_add(now, 210)
            time.sleep_ms(13 if moving else 15)
    finally:
        manual()
        render_display()


if __name__ == "__main__":
    main()
