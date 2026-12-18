# -*- coding: utf-8 -*-
"""
29 珠常亮排查测试脚本（Thonny 直接运行）
- 遵守 DEC-007：PA7、GRBW、60 珠物理帧长，仅点亮 DIN 起第 1～29 颗，第 30～60 颗写零，亮度上限 60%。
- 每 0.5 秒自动重发一次数据帧：排查接线/电源时，只要接通就会立刻亮起。
- 同时尝试每秒打印一次 OPT3001 照度（未接传感器也不会报错）。
- 按 Thonny 红色停止键（或 Ctrl+C）退出时自动灭灯。
"""

import time
import machine
from machine import Pin, I2C

# ============== 可按需修改 ==============
BRIGHTNESS = 25          # 默认亮度百分比（安全限制 0 ~ 60）
SCENE = "work"           # 可选: "work" / "morning" / "night" / "red" / "white"
REFRESH_MS = 500         # 周期重发间隔（毫秒），便于动线时实时观察
# =======================================

SK6812_PIN = "PA7"
SK6812_TOTAL = 60
SK6812_ACTIVE = 29
MAX_PCT = 60.0
SK6812_TIMING = (400, 850, 800, 450)
OPT3001_ADDR = 0x44

SCENES = {
    "work":    (60,  40,  15,  255),
    "morning": (0,   80,  160, 255),
    "night":   (255, 110, 15,  180),
    "white":   (0,   0,   0,   255),
    "red":     (255, 0,   0,   0),
}

_pin = Pin(SK6812_PIN, Pin.OUT, value=0)
_buf = bytearray(SK6812_TOTAL * 4)


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def _send():
    machine.bitstream(_pin, 0, SK6812_TIMING, _buf)
    time.sleep_us(300)


def set_29(pct=BRIGHTNESS, scene=SCENE):
    """点亮前 29 颗，后 31 颗写零，亮度限制在 0~60%。"""
    pct = _clamp(float(pct), 0.0, MAX_PCT)
    for i in range(SK6812_TOTAL * 4):
        _buf[i] = 0
    if pct > 0.01:
        r0, g0, b0, w0 = SCENES.get(scene, SCENES["work"])
        s = pct / 100.0
        r = int(r0 * s)
        g = int(g0 * s)
        b = int(b0 * s)
        w = int(w0 * s)
        for i in range(SK6812_ACTIVE):
            idx = i * 4
            _buf[idx] = g
            _buf[idx + 1] = r
            _buf[idx + 2] = b
            _buf[idx + 3] = w
    _send()


def off():
    """立即熄灭全部 60 颗。"""
    set_29(0.0)


def _init_opt3001():
    try:
        i2c = I2C(1, freq=100000)
        if OPT3001_ADDR in i2c.scan():
            i2c.writeto_mem(OPT3001_ADDR, 0x01, b"\xc6\x10")
            return i2c
    except Exception:
        pass
    return None


def _read_lux(i2c):
    if i2c is None:
        return None
    try:
        _ = i2c.readfrom_mem(OPT3001_ADDR, 0x01, 2)
        raw = i2c.readfrom_mem(OPT3001_ADDR, 0x00, 2)
        val = (raw[0] << 8) | raw[1]
        exp = val >> 12
        if exp <= 11:
            return round(0.01 * (1 << exp) * (val & 0x0fff), 2)
    except Exception:
        pass
    return None


def run_steady(pct=BRIGHTNESS, scene=SCENE):
    pct = _clamp(float(pct), 0.0, MAX_PCT)
    i2c = _init_opt3001()
    print("=== 29 珠常亮测试启动 ===")
    print("亮度: {:.0f}% (上限 60%) | 场景: {} | 每 {} ms 自动刷新".format(pct, scene, REFRESH_MS))
    print("OPT3001:", "在线 (0x44)" if i2c else "未检测到（仅亮灯测试）")
    print("按 Stop / Ctrl+C 停止并自动灭灯...")
    step = 0
    try:
        while True:
            set_29(pct, scene)
            time.sleep_ms(REFRESH_MS)
            step += 1
            if step % 2 == 0:
                lux = _read_lux(i2c)
                print("[{:4d}s] 29珠 {:.0f}% | 照度: {} lx".format(
                    step // 2, pct, lux if lux is not None else "--"
                ))
    finally:
        off()
        print("=== 已停止并自动灭灯 ===")


if __name__ == "__main__":
    run_steady()
