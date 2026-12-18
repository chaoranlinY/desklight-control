# -*- coding: utf-8 -*-
"""
桌面光环境闭环系统 — 自适应恒照度闭环控制核心模块 & 独立测试脚本
运行环境：NUCLEO-F413ZH + OPT3001 (I2C1 0x44) + SK6812 RGBW 60珠 (PA7)

核心特性（专门适配“可升降旋转长臂灯架 + 桌面可移动 OPT3001”）：
1. 开环阶跃标定：自动测 0% / 25% / 50% / 75% / 100% + 四通道全满照度上限与光学增益 K
2. 五状态闭环机：TRACKING / HOLDING / SATURATED / DECOUPLED / SENSOR_FAULT
   - HOLDING：伸手调支架或拿起移动传感器导致照度骤变时冻结 1.2s，放稳后柔和恢复
   - DECOUPLED：横杆转偏或传感器被书遮挡（亮度推高 >=25% 而照度 Δ < 5 lux）时退出盲目满载并回落安全亮度
   - SATURATED：环境底光超目标或灯带达上限时冻结积分（抗饱和）
   - SENSOR_FAULT：I2C 线松脱自动保持安全亮度并每 2s 后台自愈重连
3. 在线自适应增益 K 归一化 PI + ±4% 死区 + 自适应护眼斜率限幅
4. SK6812 60 珠均匀空间抖动（Bresenham 误差扩散），低照度区实现等效 14-bit 无级细腻调光
5. 扩展彩蛋：长条灯带左/中/右三区自动定位（locate_zone）
"""

import time
import machine
from machine import Pin, I2C

# ==================== 1. 硬件参数配置 ====================
SK6812_PIN = "PA7"
SK6812_TOTAL = 60
SK6812_TIMING = (400, 850, 800, 450)
I2C_FREQ = 100000          # 100 kHz 兼顾抗长线干扰与响应速度
OPT3001_ADDR = 0x44

# 场景基础色温配比（优先高光效 W 通道，降低满载发热）
SCENES = {
    "morning":   (0,   80,  160, 255),  # 晨间冷白 ~5500K
    "work":      (60,  40,  15,  255),  # 工作自然白 ~4000K
    "night":     (255, 110, 15,  180),  # 夜间暖白 ~3000K
    "max_white": (255, 255, 255, 255),  # 四通道全满（极限照度）
}

# ==================== 2. SK6812 空间抖动无级调光驱动 ====================
_led_pin = Pin(SK6812_PIN, Pin.OUT, value=0)
_buf = bytearray(SK6812_TOTAL * 4)


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def write_strip_dithered(u_pct, scene="work", zone_weights=None):
    """
    将浮点亮度 u_pct (0.0 ~ 100.0) 通过均匀空间抖动输出到 60 颗 SK6812 RGBW 灯珠。
    zone_weights: 可选 3 元组 (w_left, w_mid, w_right)，默认全杆均匀 (1.0, 1.0, 1.0)
    """
    u_pct = _clamp(float(u_pct), 0.0, 100.0)
    if u_pct <= 0.01:
        for i in range(SK6812_TOTAL * 4):
            _buf[i] = 0
        machine.bitstream(_led_pin, 0, SK6812_TIMING, _buf)
        return

    base_r, base_g, base_b, base_w = SCENES.get(scene, SCENES["work"])
    scale = u_pct / 100.0

    # 误差扩散累加器（确保小数亮度均匀分散在整根灯杆上，无单端偏亮）
    acc_r = acc_g = acc_b = acc_w = 0.0

    for i in range(SK6812_TOTAL):
        if zone_weights is not None:
            zw = zone_weights[0] if i < 20 else (zone_weights[1] if i < 40 else zone_weights[2])
            s = _clamp(scale * zw, 0.0, 1.0)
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

    machine.bitstream(_led_pin, 0, SK6812_TIMING, _buf)


def strip_off():
    write_strip_dithered(0.0)


# ==================== 3. OPT3001 传感器驱动（带断线自愈） ====================
class OPT3001Driver:
    def __init__(self, i2c=None):
        self.i2c = i2c if i2c is not None else I2C(1, freq=I2C_FREQ)
        self.online = False
        self.fail_cnt = 0
        self.init_sensor()

    def init_sensor(self):
        try:
            addrs = self.i2c.scan()
            if OPT3001_ADDR in addrs:
                # 0xC610: 自动量程 + 100ms 积分(天然抑制50Hz工频频闪) + 连续转换
                self.i2c.writeto_mem(OPT3001_ADDR, 0x01, b"\xC6\x10")
                self.online = True
                self.fail_cnt = 0
                return True
        except Exception:
            pass
        self.online = False
        return False

    def read_lux(self):
        if not self.online:
            return None
        try:
            raw = self.i2c.readfrom_mem(OPT3001_ADDR, 0x00, 2)
            val = (raw[0] << 8) | raw[1]
            exp = (val >> 12) & 0x0F
            mant = val & 0x0FFF
            self.fail_cnt = 0
            return round(0.01 * (1 << exp) * mant, 2)
        except Exception:
            self.fail_cnt += 1
            if self.fail_cnt >= 3:
                self.online = False
            return None


# ==================== 4. 五状态自适应恒照度闭环控制器 ====================
class ClosedLoopController:
    def __init__(self, sensor, target_lux=200.0, scene="work", init_k=2.0):
        self.sensor = sensor
        self.target_lux = float(_clamp(target_lux, 30.0, 1000.0))
        self.scene = scene
        self.zone_weights = None

        # 控制输出与 PI 状态
        self.u = 30.0               # 当前浮点亮度百分比 0.0 ~ 100.0
        self.last_applied_u = -1.0
        self.u_min = 0.0
        self.u_max = 95.0           # 留 5% 热余量，保护 60 珠灯带长期运行
        self.safe_u = 40.0          # 异常/失耦回落安全亮度

        # 自适应光学增益 K (lux / %)
        self.k_gain = float(_clamp(init_k, 0.3, 25.0))
        self.kp = 0.45
        self.ki = 0.22              # 1/s
        self.integral = 0.0

        # 滤波与移动防抖缓存
        self.raw_hist = []          # 最近 3 帧原始照度（用于中值滤波）
        self.lux_f = None           # 滤波后照度
        self.prev_lux_f = None

        # 状态机: TRACKING / HOLDING / SATURATED / DECOUPLED / SENSOR_FAULT
        self.ctrl_state = "TRACKING"
        self.hold_until_ms = 0
        self.stable_cnt = 0

        # 在线 K 辨识 & 失耦监控
        self.prev_u = self.u
        self.push_start_u = None
        self.push_start_lux = None
        self.decoupled_lux_ref = None
        self.last_reinit_ms = 0

    def set_target(self, target_lux):
        self.target_lux = float(_clamp(target_lux, 30.0, 1000.0))
        # 切换目标时重置失耦参考，允许重新追踪
        if self.ctrl_state == "DECOUPLED":
            self.ctrl_state = "TRACKING"
            self.push_start_u = None

    def set_scene(self, scene):
        if scene in SCENES:
            self.scene = scene
            self.last_applied_u = -1.0  # 强制刷新色温

    def _median3(self, val):
        self.raw_hist.append(val)
        if len(self.raw_hist) > 3:
            self.raw_hist.pop(0)
        s = sorted(self.raw_hist)
        return s[len(s) // 2]

    def _apply_if_changed(self, force=False):
        if force or abs(self.u - self.last_applied_u) >= 0.05:
            write_strip_dithered(self.u, self.scene, self.zone_weights)
            self.last_applied_u = self.u

    def step(self, dt_s=0.5):
        """
        执行一步闭环控制（建议每 500 ms 调用一次）。
        返回 (lux_filtered, u_pct, err_pct, ctrl_state, k_gain)
        """
        now = time.ticks_ms()
        raw = self.sensor.read_lux()

        # --- 状态 1：传感器断线保护与每 2s 自愈 ---
        if raw is None:
            self.ctrl_state = "SENSOR_FAULT"
            self.u = self.safe_u
            self._apply_if_changed()
            if time.ticks_diff(now, self.last_reinit_ms) >= 2000:
                self.last_reinit_ms = now
                if self.sensor.init_sensor():
                    print("[CL] OPT3001 已重连自愈，恢复闭环！")
                    self.raw_hist = []
                    self.ctrl_state = "TRACKING"
            return None, self.u, 0.0, self.ctrl_state, self.k_gain

        # --- 中值滤波 + 一阶平滑 ---
        med = self._median3(raw)
        if self.lux_f is None:
            self.lux_f = med
            self.prev_lux_f = med
        else:
            # 突变大时提高新采样权重以加快恢复速度
            diff_ratio = abs(med - self.lux_f) / max(self.lux_f, 10.0)
            alpha = 0.75 if diff_ratio > 0.25 else 0.55
            self.prev_lux_f = self.lux_f
            self.lux_f = alpha * med + (1.0 - alpha) * self.lux_f

        err = self.target_lux - self.lux_f
        err_pct = (err / max(self.target_lux, 1.0)) * 100.0

        # --- 状态 2：手遮/移动拿取防抖检测 (HOLDING) ---
        # 条件：单帧骤降 >55%（且此前 >30 lux）或读数极低 (<4 lux 疑似被手指按住/倒扣)
        sudden_drop = (self.prev_lux_f > 30.0) and ((self.prev_lux_f - raw) / self.prev_lux_f > 0.55)
        if self.ctrl_state != "HOLDING" and (sudden_drop or raw < 4.0):
            self.ctrl_state = "HOLDING"
            self.hold_until_ms = time.ticks_add(now, 1200)
            self.stable_cnt = 0
            self.push_start_u = None
            return self.lux_f, self.u, err_pct, self.ctrl_state, self.k_gain

        if self.ctrl_state == "HOLDING":
            # 需等待至少 1.2s 且连续 3 帧波动 < 6%，确认手移开/传感器放稳
            frame_delta = abs(raw - self.prev_lux_f) / max(self.prev_lux_f, 10.0)
            if time.ticks_diff(now, self.hold_until_ms) >= 0 and raw >= 4.0 and frame_delta < 0.06:
                self.stable_cnt += 1
                if self.stable_cnt >= 3:
                    self.ctrl_state = "TRACKING"
                    self.lux_f = raw
                    self.prev_u = self.u
            else:
                self.stable_cnt = 0
            return self.lux_f, self.u, err_pct, self.ctrl_state, self.k_gain

        # --- 状态 3：失耦保护恢复检测 (DECOUPLED) ---
        if self.ctrl_state == "DECOUPLED":
            # 一旦传感器移回光斑下或移开遮挡（照度明显回升 >15 lux），自动恢复闭环
            if self.decoupled_lux_ref is not None and (self.lux_f - self.decoupled_lux_ref) > 15.0:
                self.ctrl_state = "TRACKING"
                self.push_start_u = None
                self.decoupled_lux_ref = None
            else:
                return self.lux_f, self.u, err_pct, self.ctrl_state, self.k_gain

        # --- 在线自适应更新光学增益 K ---
        du_prev = self.u - self.prev_u
        dlux_prev = self.lux_f - self.prev_lux_f
        if abs(du_prev) >= 5.0 and (du_prev * dlux_prev) > 0:
            k_inst = dlux_prev / du_prev
            if 0.3 <= k_inst <= 25.0:
                self.k_gain = round(0.75 * self.k_gain + 0.25 * k_inst, 3)

        # --- 失耦检测：亮度已连续推高 >=25%，但照度增幅 < 5 lux ---
        if err > 15.0 and self.u < self.u_max:
            if self.push_start_u is None:
                self.push_start_u = self.u
                self.push_start_lux = self.lux_f
            elif (self.u - self.push_start_u) >= 25.0:
                if (self.lux_f - self.push_start_lux) < 5.0:
                    self.ctrl_state = "DECOUPLED"
                    self.u = self.safe_u
                    self._apply_if_changed(force=True)
                    self.decoupled_lux_ref = self.lux_f
                    self.push_start_u = None
                    return self.lux_f, self.u, err_pct, self.ctrl_state, self.k_gain
                else:
                    # 有效响应，刷新监测起点
                    self.push_start_u = self.u
                    self.push_start_lux = self.lux_f
        else:
            self.push_start_u = None

        # --- 死区判定（±4%，最低 3 lux）防稳态微颤 ---
        deadband = max(3.0, 0.04 * self.target_lux)
        if abs(err) <= deadband:
            self.ctrl_state = "TRACKING"
            self.prev_u = self.u
            return self.lux_f, self.u, err_pct, self.ctrl_state, self.k_gain

        # --- 增益归一化抗饱和 PI ---
        # 将照度误差换算为等效百分比偏差 e_pct_u
        e_u = err / max(self.k_gain, 0.4)

        # 抗饱和：触顶仍要求增亮，或触底仍要求减暗时冻结积分
        sat_high = (self.u >= self.u_max - 0.05) and (e_u > 0)
        sat_low = (self.u <= self.u_min + 0.05) and (e_u < 0)

        if sat_high or sat_low:
            self.ctrl_state = "SATURATED"
        else:
            self.ctrl_state = "TRACKING"
            self.integral = _clamp(self.integral + e_u * dt_s, -40.0, 40.0)

        # 增量式平滑步进（比直接位置式更防突跳）
        delta_u = self.kp * e_u + self.ki * e_u * dt_s

        # 自适应护眼斜率限幅：大扰动快速拉回(<=12%/步)，小误差丝滑微调(<=4%/步)
        max_step = 12.0 if abs(err_pct) > 20.0 else 4.0
        delta_u = _clamp(delta_u, -max_step, max_step)

        self.prev_u = self.u
        self.u = _clamp(self.u + delta_u, self.u_min, self.u_max)
        self._apply_if_changed()

        return self.lux_f, self.u, err_pct, self.ctrl_state, self.k_gain


# ==================== 5. 独立标定 / 追光定位 / 闭环实测工具 ====================
def run_calibration(sensor=None, scene="work"):
    """
    开环阶跃标定：测 0% / 25% / 50% / 75% / 100% + max_white 100% 对应照度，
    返回 (k_gain, lux_base, lux_max_work, lux_max_all)
    """
    if sensor is None:
        sensor = OPT3001Driver()
    if not sensor.online:
        print("[CAL] 未检测到 OPT3001 (0x44)，请检查 I2C1 接线！")
        return 2.0, 0.0, 0.0, 0.0

    print("\n" + "=" * 54)
    print("开环光学阶跃标定（场景: {}，当前灯架高度实测）".format(scene))
    print("=" * 54)

    levels = (0, 25, 50, 75, 100)
    results = {}

    for pct in levels:
        write_strip_dithered(pct, scene)
        time.sleep_ms(600)
        # 连续读 3 次取中值
        vals = []
        for _ in range(3):
            v = sensor.read_lux()
            if v is not None:
                vals.append(v)
            time.sleep_ms(120)
        lux = sorted(vals)[len(vals) // 2] if vals else 0.0
        results[pct] = lux
        print("  亮度 {:3d}% -> 照度 {:7.2f} lux (净增 {:+6.2f} lux)".format(
            pct, lux, lux - results[0]
        ))

    # 额外测一次四通道全开极限上限
    write_strip_dithered(100, "max_white")
    time.sleep_ms(600)
    vals = [sensor.read_lux() for _ in range(3)]
    vals = [v for v in vals if v is not None]
    lux_all = sorted(vals)[len(vals) // 2] if vals else 0.0
    print("  四通道全满 100% -> 极限照度 {:7.2f} lux (净增 {:+6.2f} lux)".format(
        lux_all, lux_all - results[0]
    ))

    strip_off()
    net_100 = results[100] - results[0]
    k_gain = round(_clamp(net_100 / 100.0, 0.3, 25.0), 3)
    print("-" * 54)
    print("标定结论：底光 {:.2f} lx | 自然白满载 {:.2f} lx | 极限 {:.2f} lx".format(
        results[0], results[100], lux_all
    ))
    print("推荐光学增益 K = {:.3f} lux/%".format(k_gain))
    print("=" * 54)
    return k_gain, results[0], results[100], lux_all


def run_zone_locate(sensor=None):
    """
    长杆三分区追光定位测试：依次短暂点亮 左(0-19) / 中(20-39) / 右(40-59)，
    自动识别 OPT3001 当前位于灯杆的哪一侧。
    """
    if sensor is None:
        sensor = OPT3001Driver()
    if not sensor.online:
        print("[ZONE] OPT3001 不在线")
        return "center", (1.0, 1.0, 1.0)

    strip_off()
    time.sleep_ms(400)
    base = sensor.read_lux() or 0.0

    zones = [
        ("left",   (1.0, 0.0, 0.0)),
        ("center", (0.0, 1.0, 0.0)),
        ("right",  (0.0, 0.0, 1.0)),
    ]
    deltas = {}
    for name, w in zones:
        write_strip_dithered(80, "work", zone_weights=w)
        time.sleep_ms(380)
        lux = sensor.read_lux() or base
        deltas[name] = round(lux - base, 2)
        print("  [ZONE] {:6s} 区点亮增量: {:+6.2f} lux".format(name, deltas[name]))

    strip_off()
    best = max(deltas, key=lambda k: deltas[k])
    print("  => 判定传感器位于【{}】区下方".format(best))
    # 返回聚焦权重（主区 1.0，其余柔和补光 0.35）
    focus_map = {
        "left":   (1.0, 0.45, 0.25),
        "center": (0.35, 1.0, 0.35),
        "right":  (0.25, 0.45, 1.0),
    }
    return best, focus_map[best]


def run_closed_loop(target_lux=None, scene="work", duration_s=40):
    """独立闭环测试入口：先标定 6 秒，再跑 duration_s 秒实时恒照度闭环"""
    sensor = OPT3001Driver()
    k_gain, base_lux, max_work_lux, max_all_lux = run_calibration(sensor, scene)

    # 若未指定目标照度，自动选一个位于当前高度可调中段的合理目标
    if target_lux is None:
        target_lux = round(base_lux + (max_work_lux - base_lux) * 0.65, 0)
        target_lux = _clamp(target_lux, 30.0, 1000.0)

    print("\n>>> 启动恒照度闭环：目标 {:.1f} lux（持续 {} s，可用手遮挡或挪动传感器测试）<<<".format(
        target_lux, duration_s
    ))
    print("  时间(s) | 照度(lx) | 目标(lx) | 误差(%) | 亮度(%) | 增益K | 状态")
    print("-" * 72)

    ctrl = ClosedLoopController(sensor, target_lux=target_lux, scene=scene, init_k=k_gain)
    t0 = time.ticks_ms()
    dt_ms = 500

    try:
        while True:
            loop_start = time.ticks_ms()
            elapsed = time.ticks_diff(loop_start, t0) / 1000.0
            if duration_s is not None and elapsed >= duration_s:
                break

            lux, u, err_pct, st, k = ctrl.step(dt_s=dt_ms / 1000.0)
            lux_str = "{:7.1f}".format(lux) if lux is not None else "   None"
            print("  {:6.1f}  | {} | {:7.1f}  | {:+6.1f}% | {:6.2f}% | {:5.2f} | {}".format(
                elapsed, lux_str, ctrl.target_lux, err_pct, u, k, st
            ))

            cost = time.ticks_diff(time.ticks_ms(), loop_start)
            if cost < dt_ms:
                time.sleep_ms(dt_ms - cost)
    finally:
        strip_off()
        print("\n=== 闭环测试结束，已安全灭灯 ===")


if __name__ == "__main__":
    # 默认先跑 6 秒开环标定，再自动选当前高度合适目标跑 30 秒闭环验证
    run_closed_loop(target_lux=None, scene="work", duration_s=30)
