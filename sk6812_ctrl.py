import machine

# ============== 快速配置区（改完按 F5 生效） ==============
PIN_NAME = 'PA7'
TOTAL_LEDS = 60          # 灯带物理总长度缓冲（用于熄灭多余灯珠）
LED_COUNT = 18          # 本次点亮的灯珠数量（0 ~ 60）
BRIGHTNESS = 40          # 总亮度百分比（0 ~ 100）
COLOR = 'off'        # 预设名: 'warm' / 'neutral' / 'cool' / 'max_white' /
                         #        'red' / 'green' / 'blue' / 'amber' / 'off'
                         # 或自定义四元组 (R, G, B, W)，每项 0~255，如 (255, 180, 50, 200)
# ========================================================

TIMING = (400, 850, 800, 450)  # SK6812 800 kHz 时序 (ns)
pin = machine.Pin(PIN_NAME, machine.Pin.OUT, value=0)

PRESETS = {
    'off':       (0,   0,   0,   0),
    'warm':      (255, 110, 15,  180),  # 暖白（约 3000K，适合夜间护眼）
    'neutral':   (60,  40,  15,  255),  # 自然白（约 4000K，适合日常阅读）
    'cool':      (0,   80,  160, 255),  # 冷白（约 5500K，适合专注工作）
    'max_white': (255, 255, 255, 255),  # 四通道全满（极限最大亮度）
    'amber':     (255, 90,  0,   0),    # 低蓝光琥珀色
    'red':       (255, 0,   0,   0),
    'green':     (0,   255, 0,   0),
    'blue':      (0,   0,   255, 0),
}


def _clamp(val, lo, hi):
    return lo if val < lo else (hi if val > hi else val)


def _send(buf):
    irq = machine.disable_irq()
    machine.bitstream(pin, 0, TIMING, buf)
    machine.enable_irq(irq)


def set_rgbw(r=0, g=0, b=0, w=0, count=LED_COUNT):
    """直接以原始值 (0~255) 设置前 count 颗灯珠颜色（GRBW 顺序）"""
    count = int(_clamp(count, 0, TOTAL_LEDS))
    r = int(_clamp(r, 0, 255))
    g = int(_clamp(g, 0, 255))
    b = int(_clamp(b, 0, 255))
    w = int(_clamp(w, 0, 255))

    buf = bytearray(TOTAL_LEDS * 4)
    for i in range(count):
        idx = i * 4
        buf[idx] = g
        buf[idx + 1] = r
        buf[idx + 2] = b
        buf[idx + 3] = w
    _send(buf)
    print('LEDs:', count, 'RGBW:', (r, g, b, w))


def set_light(count=LED_COUNT, brightness=BRIGHTNESS, color=COLOR):
    """按珠数、亮度百分比(0~100)、预设名或(R,G,B,W)调控灯光"""
    if isinstance(color, str):
        base = PRESETS.get(color.lower(), PRESETS['neutral'])
    else:
        base = color
    scale = _clamp(brightness, 0, 100) / 100.0
    r = int(base[0] * scale)
    g = int(base[1] * scale)
    b = int(base[2] * scale)
    w = int(base[3] * scale)
    set_rgbw(r, g, b, w, count=count)


def set_cct(kelvin=4000, brightness=60, count=LED_COUNT):
    """按色温 (2700K ~ 6500K) 与亮度百分比 (0~100) 平滑调光"""
    k = _clamp(kelvin, 2700, 6500)
    t = (k - 2700) / (6500 - 2700)  # 0.0=最暖, 1.0=最冷
    r = int(255 * (1.0 - t) * 0.85)
    g = int(120 * (1.0 - abs(t - 0.3)))
    b = int(200 * t)
    w = 255
    set_light(count=count, brightness=brightness, color=(r, g, b, w))
    print('CCT:', int(k), 'K, Brightness:', brightness, '%')


def off():
    """一键关灯"""
    set_rgbw(0, 0, 0, 0, count=0)


if __name__ == '__main__':
    set_light(count=LED_COUNT, brightness=BRIGHTNESS, color=COLOR)
