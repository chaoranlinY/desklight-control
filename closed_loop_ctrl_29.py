# -*- coding: utf-8 -*-
"""
29 珠独立闭环测试。NUCLEO-F413ZH，PA7，OPT3001 接 I2C1。
直接运行时依次做低功率阶跃标定、30 秒恒照度测试、灭灯。
只启用 DIN 起第 1～29 颗，原 60 珠灯带剩余像素始终写零。
在 Thonny 中单独运行，请勿和其他控灯程序同时驱动 PA7。
"""

import time
import machine
from machine import Pin, I2C

SK6812_PIN = "PA7"
SK6812_TOTAL = 60       # 保留整个物理灯带的帧长
SK6812_ACTIVE = 29
ZONE_EDGES = (10, 19)   # 按数据方向分为 10 / 9 / 10 颗
MAX_U = 60.0            # 试验亮度上限，不能替代供电电流和温升测量
SAFE_U = 40.0           # 失耦探测恢复时不超过下探前亮度
K_MAX = 25.0
STEP_MS = 500
SK6812_TIMING = (400, 850, 800, 450)
I2C_FREQ = 100000
OPT3001_ADDR = 0x44

SCENES = {
    "morning": (0, 80, 160, 255),
    "work": (60, 40, 15, 255),
    "night": (255, 110, 15, 180),
    "manual": (60, 40, 15, 255),  # 与 mqtt_ctrl.py 的手动色比相同
}

_led_pin = Pin(SK6812_PIN, Pin.OUT, value=0)
_buf = bytearray(SK6812_TOTAL * 4)


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def write_strip_dithered(u_pct, scene="work", zone_weights=None):
    """仅前 29 颗参与误差扩散，尾部缓冲从初始化起一直保持全零。"""
    if scene not in SCENES:
        raise ValueError("未知场景")
    u_pct = _clamp(float(u_pct), 0.0, MAX_U)
    if u_pct <= 0.01:
        for i in range(SK6812_TOTAL * 4):
            _buf[i] = 0
        _send()
        return

    base_r, base_g, base_b, base_w = SCENES[scene]
    scale = u_pct / 100.0

    # 误差扩散累加器（确保小数亮度均匀分散在整根灯杆上，无单端偏亮）
    acc_r = acc_g = acc_b = acc_w = 0.0

    for i in range(SK6812_ACTIVE):
        if zone_weights is not None:
            zw = zone_weights[0] if i < ZONE_EDGES[0] else (zone_weights[1] if i < ZONE_EDGES[1] else zone_weights[2])
            s = _clamp(scale * zw, 0.0, MAX_U / 100.0)
        else:
            s = scale

        fr = base_r * s
        fg = base_g * s
        fb = base_b * s
        fw = base_w * s

        ir = int(fr); acc_r += fr - ir
        if acc_r >= 1.0:
            ir += 1; acc_r -= 1.0

        ig = int(fg); acc_g += fg - ig
        if acc_g >= 1.0:
            ig += 1; acc_g -= 1.0

        ib = int(fb); acc_b += fb - ib
        if acc_b >= 1.0:
            ib += 1; acc_b -= 1.0

        iw = int(fw); acc_w += fw - iw
        if acc_w >= 1.0:
            iw += 1; acc_w -= 1.0

        idx = i * 4
        _buf[idx] = 255 if ig > 255 else ig
        _buf[idx + 1] = 255 if ir > 255 else ir
        _buf[idx + 2] = 255 if ib > 255 else ib
        _buf[idx + 3] = 255 if iw > 255 else iw

    _send()


def _send():
    machine.bitstream(_led_pin, 0, SK6812_TIMING, _buf)
    time.sleep_us(300)


def strip_off():
    write_strip_dithered(0.0)


# ==================== OPT3001 ====================
class OPT3001Driver:
    def __init__(self, i2c=None):
        self.i2c = i2c if i2c is not None else I2C(1, freq=I2C_FREQ)
        self.online = False
        self.init_sensor()

    def init_sensor(self):
        self.online = False
        try:
            # 自动量程、100 ms、连续模式。只访问 0x44，避免反复扫描整条总线。
            self.i2c.writeto_mem(OPT3001_ADDR, 1, b"\xc6\x10")
            self.online = True
        except OSError:
            pass
        return self.online

    def _reg(self, addr):
        b = self.i2c.readfrom_mem(OPT3001_ADDR, addr, 2)
        return (b[0] << 8) | b[1]

    def read_lux(self):
        if not self.online:
            return None
        try:
            # TI OPT3001 配置寄存器位 7 为 CRF，读配置会清除此位。
            cfg = self._reg(1)
            if not (cfg & 0x0080) or (cfg & 0x0100):
                return None
            raw = self._reg(0)
            exp = raw >> 12
            if exp <= 11:
                return round(0.01 * (1 << exp) * (raw & 0x0fff), 2)
        except OSError:
            pass
        return None


def _measure(sensor, pct, scene, weights=None):
    """静态标定和分区测试共用。等待旧积分窗口结束，读三个独立样本。"""
    write_strip_dithered(pct, scene, weights)
    time.sleep_ms(500)
    samples = []
    for i in range(3):
        if i:
            time.sleep_ms(200)
        v = sensor.read_lux()
        if v is None:
            raise OSError("OPT3001 样本无效，停止测试")
        samples.append(v)
    samples.sort()
    if samples[2] - samples[0] > max(3.0, 0.06 * samples[1]):
        raise ValueError("采样期间照度不稳定，请固定灯杆和测光点后重试")
    return samples[1]


def run_calibration(sensor=None, scene="work"):
    """返回 (K, 底光, 当前场景上限照度, None)。不再测四通道全亮。"""
    try:
        strip_off()
        if sensor is None:
            sensor = OPT3001Driver()
        if not sensor.online:
            raise OSError("OPT3001 未就绪")
        print("[CALIBRATING] 29 LEDs", scene)
        levels = []
        for i in range(5):
            pct = MAX_U * i / 4
            lux = _measure(sensor, pct, scene)
            print("  {:.1f}% -> {:.2f} lx".format(pct, lux))
            if levels and lux < levels[-1] - 2:
                raise ValueError("亮度上升但照度下降，请重新标定")
            levels.append(lux)
        base, top = levels[0], levels[-1]
        # 再测灭灯值，避免把其他光源的变化误当成灯带增益。
        end = _measure(sensor, 0, scene)
        if abs(end - base) > max(3.0, 0.05 * base):
            raise ValueError("标定前后环境光变化过大")
        base = (base + end) / 2
        if top - base < 5.0:
            raise ValueError("灯光响应不足，请检查灯带和测光点位置")
        k = (top - base) / MAX_U
        print("K={:.3f} lx/%, range={:.1f}..{:.1f} lx".format(k, base, top))
        return k, base, top, None
    finally:
        strip_off()


# ==================== 闭环 ====================
class ClosedLoopController:
    def __init__(self, sensor, target_lux=200.0, scene="work", init_k=1.0):
        if scene not in SCENES:
            raise ValueError("未知场景")
        self.sensor = sensor
        self.target_lux = float(_clamp(target_lux, 30, 1000))
        self.scene = scene
        self.zone_weights = None
        self.u = 0.0
        self.u_max = MAX_U
        self.safe_u = min(SAFE_U, MAX_U)
        self.k_gain = _clamp(float(init_k), 0.05, K_MAX)
        self.k_limit = min(K_MAX, self.k_gain * 4)
        self.kp, self.ki = 0.24, 0.40
        self.ctrl_state = "STARTUP"
        self.bad = self.good = 0
        self.last_retry = None
        self.lux_f = None
        self.hist = []
        self._reset_control()
        strip_off()

    def _reset_control(self):
        self.prev_err = None
        self.anchor = None
        self.prev_raw = None
        self.sample_u = self.u
        self.pending_k = None
        self.stable = 0
        self.probe_due = None
        self.probe = None

    def _restart(self):
        self._reset_control()
        self.hist = []
        self.ctrl_state = "STARTUP"

    def set_target(self, target_lux):
        self.target_lux = float(_clamp(target_lux, 30, 1000))
        self.prev_err = None
        if self.ctrl_state == "SATURATED":
            self._restart()

    def set_scene(self, scene):
        if scene not in SCENES:
            raise ValueError("未知场景")
        self.scene = scene
        write_strip_dithered(self.u, scene, self.zone_weights)
        if self.ctrl_state == "DECOUPLED":
            self._reset_control()
            self.hist = []
        elif self.ctrl_state != "SENSOR_FAULT":
            self._restart()

    def _drive(self, requested, rate=12.0):
        u = _clamp(requested, self.u - rate, self.u + rate)
        u = _clamp(u, 0.0, self.u_max)
        if u != self.u:
            write_strip_dithered(u, self.scene, self.zone_weights)
            self.u = u

    def _result(self):
        lux = self.lux_f
        err = None if lux is None else (self.target_lux - lux) * 100 / self.target_lux
        return lux, self.u, err, self.ctrl_state, self.k_gain

    def _fault(self, now):
        self.good = 0
        self.bad += 1
        self.lux_f = None
        self.hist = []
        if self.bad < 3 and self.ctrl_state != "SENSOR_FAULT":
            # 保留进行中的探测及其基准，避免短暂失读使低档成为新的基准。
            self.prev_raw = self.pending_k = self.anchor = self.prev_err = None
            self.stable = 0
            return self._result()
        self._reset_control()
        self.ctrl_state = "SENSOR_FAULT"
        self._drive(min(self.u, self.safe_u), 4)
        if self.last_retry is None or time.ticks_diff(now, self.last_retry) >= 2000:
            self.last_retry = now
            self.sensor.init_sensor()   # 只有后续读到有效数据才算恢复
        return self._result()

    def _decouple(self):
        self._reset_control()
        self.ctrl_state = "DECOUPLED"
        self.hist = []
        self._drive(min(self.u, self.safe_u))
        return self._result()

    def _probe_step(self, now, raw):
        # 高—低—高，三个阶段各取三帧中值，确认双向响应。
        # 整个过程不参与 PI 和 K 学习，失耦时绝不超过回落后的亮度。
        lost = self.ctrl_state == "DECOUPLED"
        if self.probe is None:
            if self.probe_due is None:
                self.probe_due = time.ticks_add(now, 2000)
            if time.ticks_diff(now, self.probe_due) < 0 or len(self.hist) < 3:
                return self._result()
            depth = min(self.u, 6.0 if lost else 10.0)
            if depth <= 0:
                return self._result()
            self.probe = (self.u, self.lux_f, min(2.0, depth * self.k_gain * 0.25), [])
            self._drive(self.u - depth)
            self.pending_k = self.anchor = None
            return self._result()

        high, before, threshold, samples = self.probe
        samples.append(raw)
        if len(samples) == 3:
            self._drive(high)
        if len(samples) < 6:
            return self._result()
        low = sorted(samples[:3])[1]
        after = sorted(samples[3:])[1]
        coupled = min(before, after) - low >= threshold
        self._reset_control()
        self.hist = []
        if coupled and lost:
            self.ctrl_state = "STARTUP"
        elif not coupled and not lost:
            return self._decouple()
        else:
            self.probe_due = time.ticks_add(now, 2000 if lost else 8000)
        return self._result()

    def _learn(self, raw, prev, du):
        # 原始采样与当时实际输出配对。两个独立阶跃的斜率接近才更新，
        # 避免用延迟的中值滤波差分或单次环境光变化估计 K。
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
        # 在一段连续增亮行程上判断失耦，低增益时按标定值缩小门槛。
        if self.anchor is None:
            self.anchor = (self.u, raw)
            return True
        start_u, start_lux = self.anchor
        du = self.u - start_u
        if abs(du) < 18:
            return True
        dl = raw - start_lux
        if du > 0 and dl < min(3.0, du * self.k_gain * 0.25):
            return False
        self.anchor = (self.u, raw)
        return True

    def step(self, dt_s=0.5):
        """每 500 ms 调用。返回 (照度, 亮度%, 误差%, 状态, K)，失读时照度和误差为 None。"""
        now = time.ticks_ms()
        raw = self.sensor.read_lux()
        if raw is None:
            return self._fault(now)
        self.bad = 0
        if self.ctrl_state == "SENSOR_FAULT":
            self.good += 1
            if self.good < 3:
                return self._result()
            self.last_retry = None
            self._restart()

        prev = self.prev_raw
        du = self.u - self.sample_u
        self.sample_u = self.u
        self.prev_raw = raw
        self.hist.append(raw)
        if len(self.hist) > 3:
            self.hist.pop(0)
        self.lux_f = sorted(self.hist)[1] if len(self.hist) == 3 else raw

        if self.probe is not None:
            return self._probe_step(now, raw)
        if self.ctrl_state == "DECOUPLED":
            if self.u > self.safe_u:
                self._drive(self.safe_u)
                return self._result()
            return self._probe_step(now, raw)

        # 冷启动允许暗室读数。仅在稳定运行后识别遮挡，持续遮挡有超时。
        if self.ctrl_state == "STARTUP":
            self.ctrl_state = "TRACKING"
        elif self.ctrl_state == "HOLDING":
            elapsed = time.ticks_diff(now, self.hold_start)
            if prev is not None and raw >= 4 and abs(raw - prev) < max(1.0, prev * 0.06):
                self.stable += 1
            else:
                self.stable = 0
            if elapsed >= 1200 and self.stable >= 3:
                self._restart()
            elif elapsed >= 5000:
                return self._decouple()
            return self._result()
        elif prev is not None and self.u > 0 and du >= 0 and (
                (prev > 30 and raw < prev * 0.45) or (prev >= 4 and raw < 4)):
            self._reset_control()
            self.ctrl_state = "HOLDING"
            self.hold_start = now
            return self._result()

        self._learn(raw, prev, du)
        err = self.target_lux - self.lux_f
        band = max(3.0, 0.04 * self.target_lux)
        if abs(err) <= band:
            self.ctrl_state = "TRACKING"
            self.prev_err = None
            self.anchor = None
            self.probe_due = None
            return self._result()

        # 先检查增亮响应，再判断上下限。到顶也能进入失耦保护。
        if not self._response(raw) and err > 0:
            return self._decouple()
        if self.u >= self.u_max and err > 0:
            self.ctrl_state = "SATURATED"
            self.prev_err = None
            return self._probe_step(now, raw)

        self.probe_due = None
        if self.u <= 0 and err < 0:
            self.ctrl_state = "SATURATED"
            self.prev_err = None
            return self._result()

        self.ctrl_state = "TRACKING"
        # 增量 PI。以实际限幅后的 u 为基准，无额外的积分累积。
        last = 0.0 if self.prev_err is None else self.prev_err
        dt = _clamp(dt_s, 0.05, 1.0)
        delta = (self.kp * (err - last) + self.ki * err * dt) / self.k_gain
        self.prev_err = err
        if self.anchor is not None and (self.u - self.anchor[0]) * delta < 0:
            self.anchor = (self.u, raw)
        rate = 12.0 if abs(err) > 0.2 * self.target_lux else 4.0
        self._drive(self.u + delta, rate)
        return self._result()


def run_zone_locate(sensor=None):
    """按 DIN 顺序测试三区。响应太弱或两区接近时返回 unknown 和均匀权重。"""
    try:
        strip_off()
        if sensor is None:
            sensor = OPT3001Driver()
        base = _measure(sensor, 0, "work")
        zones = (("left", (1, 0, 0), (1, 0.45, 0.25)),
                 ("center", (0, 1, 0), (0.35, 1, 0.35)),
                 ("right", (0, 0, 1), (0.25, 0.45, 1)))
        scores = []
        for name, weights, focus in zones:
            delta = _measure(sensor, MAX_U, "work", weights) - base
            print("[ZONE]", name, delta, "lx")
            scores.append((delta, name, focus))
        drift = abs(_measure(sensor, 0, "work") - base)
        scores.sort()
        best, name, focus = scores[-1]
        if best < 3 or best - scores[-2][0] < max(2, 0.15 * best, 2 * drift):
            return "unknown", (1, 1, 1)
        return name, focus
    finally:
        strip_off()


def run_closed_loop(target_lux=None, scene="work", duration_s=30):
    """先标定当前场景，再调节测光点的照度。duration_s=None 表示一直运行。"""
    try:
        strip_off()
        sensor = OPT3001Driver()
        k, base, top, _ = run_calibration(sensor, scene)
        if target_lux is None:
            target_lux = base + 0.65 * (top - base)
        ctrl = ClosedLoopController(sensor, target_lux, scene, k)
        print("Target: {:.1f} lx".format(ctrl.target_lux))
        if not base <= ctrl.target_lux <= top:
            print("[WARN] 目标超出当前标定范围，可能饱和")
        time.sleep_ms(500)
        start = time.ticks_ms()
        last = time.ticks_add(start, -STEP_MS)
        while True:
            now = time.ticks_ms()
            elapsed = time.ticks_diff(now, start) / 1000.0
            if duration_s is not None and elapsed >= duration_s:
                break
            lux, u, err, state, gain = ctrl.step(time.ticks_diff(now, last) / 1000.0)
            last = now
            print("{:.1f}s  {} lx  {:.1f}%  K={:.3f}  {}".format(
                elapsed, lux if lux is not None else "--", u, gain, state))
            wait = STEP_MS - time.ticks_diff(time.ticks_ms(), now)
            if wait > 0:
                time.sleep_ms(wait)
    finally:
        strip_off()


if __name__ == "__main__":
    run_closed_loop()
