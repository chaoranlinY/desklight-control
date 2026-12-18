# -*- coding: utf-8 -*-
"""
桌面光环境闭环系统 — 联网控制 + 1.8 寸 LCD，未启用恒照度调节
运行前断电把 LV1 信号线从 D11 移到 D5。PA7 由屏幕独占。
运行环境：NUCLEO-F413ZH + QADP-EC200U-Arduino (UniKnect MicroPython)
已集成功能：
1. 4G 注网 + NTP 自动对时（每 6h 重校）+ LSE 外部晶振 RTC
2. OPT3001 (0x44) 照度 + QADP 板载 AHT20 (0x38) 温湿度同总线联合采集
3. SK6812 RGBW 60 珠灯带前 29 颗（PE11）+ 主板 LED_BLUE 联动调光与多场景模式
4. MQTT 定时遥测上报 + 队列化非阻塞远程下行控灯 + 端到端延迟回传
5. 断网 /flash/private_cache.jsonl 独立缓存与恢复自动补传
6. 按时间自动场景切换（晨间 06-10 / 工作 10-20 / 夜间 20-06）
7. 番茄钟用眼定时提醒（倒计时结束灯带柔和呼吸提醒 + 云端通知）
8. 灯具故障自检（开灯 3 秒照度未上升报警）+ 温度超限告警 + 可选 Webhook 手机推送
"""

import os
import time
import json
import struct
import machine
import usocket as socket
from machine import Pin, I2C, RTC
from quectel import Network
from umqtt.simple import MQTTClient

try:
    import urequests
except ImportError:
    urequests = None

# ==================== 1. 云端与告警配置 ====================
from cloud_config import MQTT_BROKER, MQTT_PORT, MQTT_USER, MQTT_PASS, CA_FILE, TOPIC_PREFIX
CLIENT_ID = b"example_lamp"
TOPIC_TELEMETRY = (TOPIC_PREFIX + "/telemetry").encode()
TOPIC_STATUS = (TOPIC_PREFIX + "/status").encode()
TOPIC_ALERT = (TOPIC_PREFIX + "/alert").encode()
TOPIC_CMD = (TOPIC_PREFIX + "/cmd").encode()

# 可选：填入企业微信群机器人或 Server 酱 Webhook URL，留空则仅推送到 H5 面板
WEBHOOK_URL = ""

REPORT_INTERVAL_MS = 10000      # 联调期 10 秒上报一次（正式演示可改 30000）
NTP_RESYNC_MS = 6 * 3600 * 1000 # 每 6 小时重校 NTP
ALERT_COOLDOWN_MS = 300000      # 同类告警 5 分钟冷却防刷屏
OFFLINE_CACHE_PATH = "/flash/private_cache.jsonl"
OFFLINE_CACHE_MAX = 60  # 10 分钟，预留重写副本所需闪存

# ==================== 2. 硬件引脚与场景配置 ====================
SK6812_PIN = "PE11"
SK6812_TOTAL = 60
SK6812_ACTIVE = 29
MAX_BRI = 60
MIN_RISE_LX = 1.0  # 现场 25% 档约 +1.9 lx，测点移动后需要重新核对
SK6812_TIMING = (400, 850, 800, 450)

SCENES = {
    "morning": {"name": "morning", "rgbw": (0, 80, 160, 255), "default_bri": MAX_BRI},
    "work":    {"name": "work",    "rgbw": (60, 40, 15, 255), "default_bri": MAX_BRI},
    "night":   {"name": "night",   "rgbw": (255, 110, 15, 180), "default_bri": 30},
    "manual":  {"name": "manual",  "rgbw": (60, 40, 15, 255), "default_bri": 50},
}

# ==================== 3. 全局状态 ====================
state = {
    "power": 0,
    "mode": "work",
    "bri": 50,
    "target_lux": 300,
    "auto_scene": 0,       # 1=按 RTC 时间自动切换场景
    "pomo_rem": 0,         # 番茄钟剩余秒数（0=未开启）
    "temp_th": 38.0,       # 温度告警阈值 (°C)
    "fault": 0,            # 0=正常, 1=灯具自检异常
    "seq": 0,
    "ntp_synced": False,
    "online": False,
}

_pomo_end_ms = 0
_fault_check_due_ms = 0
_fault_lux_before = None
_last_alert_ms = {}

# ==================== 4. SK6812 灯带驱动 ====================
_led_pin = Pin(SK6812_PIN, Pin.OUT, value=0)
try:
    _board_led = Pin("LED_BLUE", Pin.OUT, value=0)
except Exception:
    _board_led = None


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def _write_strip(r, g, b, w, cnt=SK6812_ACTIVE):
    buf = bytearray(SK6812_TOTAL * 4)
    cnt = int(_clamp(cnt, 0, SK6812_ACTIVE))
    for i in range(cnt):
        idx = i * 4
        buf[idx] = g
        buf[idx + 1] = r
        buf[idx + 2] = b
        buf[idx + 3] = w
    machine.bitstream(_led_pin, 0, SK6812_TIMING, buf)


def apply_light():
    if _board_led is not None:
        _board_led.value(1 if state["power"] else 0)
    if state["power"] and state["bri"] > 0:
        base = SCENES.get(state["mode"], SCENES["work"])["rgbw"]
        scale = _clamp(state["bri"], 0, MAX_BRI) / 100.0
        _write_strip(
            int(base[0] * scale),
            int(base[1] * scale),
            int(base[2] * scale),
            int(base[3] * scale),
        )
    else:
        _write_strip(0, 0, 0, 0, 0)


def blink_pomo_remind():
    """番茄钟到时：柔和暖白呼吸提醒 3 次，再恢复原状态"""
    for _ in range(3):
        if _board_led is not None:
            _board_led.value(1)
        _write_strip(153, 66, 9, 108)
        time.sleep_ms(350)
        service_display()
        if _board_led is not None:
            _board_led.value(0)
        _write_strip(20, 10, 0, 15)
        time.sleep_ms(350)
        service_display()
    apply_light()


# ==================== 5. I2C1 传感器（OPT3001 + AHT20） ====================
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


# ==================== 6. NTP 与 RTC ====================
NTP_SERVERS = ("time1.example.invalid", "time3.example.invalid", "time2.example.invalid", "time4.example.invalid")
TZ_OFFSET_SEC = 8 * 3600
_rtc = RTC()


def fmt_rtc_now():
    dt = _rtc.datetime()
    return "{:04d}-{:02d}-{:02d} {:02d}:{:02d}:{:02d}".format(
        dt[0], dt[1], dt[2], dt[4], dt[5], dt[6]
    )


def sync_rtc_ntp(timeout_s=5):
    query = bytearray(48)
    query[0] = 0x1B
    delta = 3155673600 if time.gmtime(0)[0] == 2000 else 2208988800

    for host in NTP_SERVERS:
        sock = None
        try:
            addr = socket.getaddrinfo(host, 123)[0][-1]
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.settimeout(timeout_s)
            sock.sendto(query, addr)
            msg = sock.recv(48)
            if len(msg) >= 48:
                val = struct.unpack("!I", msg[40:44])[0]
                if val > delta:
                    tm = time.gmtime(val - delta + TZ_OFFSET_SEC)
                    _rtc.datetime((tm[0], tm[1], tm[2], tm[6] + 1, tm[3], tm[4], tm[5], 0))
                    state["ntp_synced"] = True
                    print("[NTP] 对时成功:", fmt_rtc_now())
                    return True
        except Exception:
            pass
        finally:
            if sock:
                try:
                    sock.close()
                except Exception:
                    pass
    return False


# ==================== 7. 断网 /flash 缓存与补传 ====================
def _cache_trim(skip):
    # 固定内存逐行压缩。只在完整写出临时文件后替换。
    tmp = OFFLINE_CACHE_PATH + ".tmp"
    with open(OFFLINE_CACHE_PATH, "r") as src, open(tmp, "w") as out:
        for line in src:
            if skip:
                skip -= 1
            else:
                out.write(line)
    os.rename(tmp, OFFLINE_CACHE_PATH)


def cache_append(payload_str):
    try:
        with open(OFFLINE_CACHE_PATH, "a") as f:
            f.write(payload_str + "\n")
        with open(OFFLINE_CACHE_PATH, "r") as f:
            count = sum(1 for line in f)
        if count > OFFLINE_CACHE_MAX:
            _cache_trim(count - OFFLINE_CACHE_MAX)
    except OSError as e:
        print("[CACHE] 写入失败:", e)


def cache_flush_step(client, max_batch=3):
    sent = 0
    try:
        with open(OFFLINE_CACHE_PATH, "r") as f:
            for line in f:
                try:
                    client.publish(TOPIC_TELEMETRY, line.strip().encode())
                except Exception:
                    offline()
                    break
                sent += 1
                if sent >= max_batch:
                    break
        if sent:
            _cache_trim(sent)
    except OSError as e:
        if e.args[0] != 2:
            print("[CACHE] 补传异常:", e)


# ==================== 8. 告警推送（MQTT Alert + 可选 Webhook） ====================
_mqtt = None
_cmd_queue = []


def send_alert(alert_type, level, message, bypass_cooldown=False):
    now = time.ticks_ms()
    last = _last_alert_ms.get(alert_type)
    if (not bypass_cooldown) and (last is not None):
        if time.ticks_diff(now, last) < ALERT_COOLDOWN_MS:
            return
    _last_alert_ms[alert_type] = now

    body = {
        "type": alert_type,
        "level": level,
        "msg": message,
        "ts": fmt_rtc_now(),
    }
    print("[ALERT]", body)

    if _mqtt is not None and state["online"]:
        try:
            _mqtt.publish(TOPIC_ALERT, json.dumps(body).encode())
        except Exception as e:
            print("[ALERT] MQTT 发送失败:", e)
            offline()

    if WEBHOOK_URL and urequests is not None and state["online"]:
        try:
            # 兼容企业微信群机器人格式
            wh_data = {
                "msgtype": "text",
                "text": {"content": "[桌面光环境告警] {} ({})".format(message, body["ts"])},
            }
            resp = urequests.post(
                WEBHOOK_URL,
                data=json.dumps(wh_data).encode("utf-8"),
                headers={"Content-Type": "application/json"},
            )
            resp.close()
            print("[WEBHOOK] 推送成功")
        except Exception as e:
            print("[WEBHOOK] 推送失败:", e)


# ==================== 9. 业务任务：自动场景 / 番茄钟 / 故障自检 ====================
def schedule_fault_check(before):
    global _fault_check_due_ms, _fault_lux_before
    if _has_opt3001 and state["power"] and state["bri"] >= 20:
        _fault_lux_before = before
        _fault_check_due_ms = time.ticks_add(time.ticks_ms(), 3000)


def check_auto_scene():
    if not state["auto_scene"] or not state["power"]:
        return
    hour = _rtc.datetime()[4]
    if 6 <= hour < 10:
        target = "morning"
    elif 10 <= hour < 20:
        target = "work"
    else:
        target = "night"
    if state["mode"] != target:
        state["mode"] = target
        state["bri"] = SCENES[target]["default_bri"]
        apply_light()
        print("[AUTO_SCENE] 按时间切换为:", target)
        publish_status()


def check_pomodoro(now):
    global _pomo_end_ms
    if _pomo_end_ms == 0:
        return
    diff = time.ticks_diff(_pomo_end_ms, now)
    if diff <= 0:
        _pomo_end_ms = 0
        state["pomo_rem"] = 0
        print("[POMO] 番茄钟时间到！提醒休息眼睛")
        blink_pomo_remind()
        send_alert("pomo_done", "info", "番茄钟结束，请眺望远方休息 5 分钟！", bypass_cooldown=True)
        publish_status()
    else:
        state["pomo_rem"] = (diff + 999) // 1000


def check_lamp_fault(now):
    global _fault_check_due_ms, _fault_lux_before
    if _fault_check_due_ms == 0:
        return
    if time.ticks_diff(now, _fault_check_due_ms) >= 0:
        _fault_check_due_ms = 0
        if not state["power"] or _fault_lux_before is None:
            return
        lux_after = read_opt3001()
        if lux_after is not None:
            delta = lux_after - _fault_lux_before
            print("[SELF_CHECK] 开灯 3s 照度变化: {:.1f} -> {:.1f} (Δ={:.1f} lx)".format(
                _fault_lux_before, lux_after, delta
            ))
            if delta < MIN_RISE_LX:
                state["fault"] = 1
                send_alert(
                    "lamp_fault",
                    "error",
                    "灯具自检：开灯 3 秒照度增量不足（{:.1f} -> {:.1f} lx），请检查测光位置及供电".format(
                        _fault_lux_before, lux_after
                    ),
                )
            else:
                state["fault"] = 0
            publish_status()


# ==================== 10. MQTT 收发与指令处理 ====================
def build_telemetry():
    state["seq"] += 1
    service_display()
    lux, temp, humi = _sample
    if temp is not None and temp >= state["temp_th"]:
        send_alert(
            "temp_high",
            "warn",
            "桌面环境温度偏高：当前 {:.1f} °C（阈值 {:.1f} °C）".format(temp, state["temp_th"]),
        )
    return {
        "seq": state["seq"],
        "ts": fmt_rtc_now(),
        "ntp": state["ntp_synced"],
        "lux": lux,
        "temp": temp,
        "humi": humi,
        "power": state["power"],
        "mode": state["mode"],
        "bri": state["bri"],
        "max_bri": MAX_BRI,
        "active_leds": SK6812_ACTIVE,
        "target_lux": state["target_lux"],
        "auto_scene": state["auto_scene"],
        "pomo_rem": state["pomo_rem"],
        "temp_th": state["temp_th"],
        "fault": state["fault"],
    }


def publish_status(cmd_id=None):
    if _mqtt is None or not state["online"]:
        return
    ack = {
        "ts": fmt_rtc_now(),
        "power": state["power"],
        "mode": state["mode"],
        "bri": state["bri"],
        "max_bri": MAX_BRI,
        "active_leds": SK6812_ACTIVE,
        "target_lux": state["target_lux"],
        "auto_scene": state["auto_scene"],
        "pomo_rem": state["pomo_rem"],
        "temp_th": state["temp_th"],
        "fault": state["fault"],
    }
    if cmd_id is not None:
        ack["cmd_id"] = cmd_id
    try:
        _mqtt.publish(TOPIC_STATUS, json.dumps(ack).encode())
    except Exception as e:
        print("[MQTT] 状态回传失败:", e)
        offline()


def on_mqtt_msg(topic, msg):
    _cmd_queue.append(msg)


def process_cmd_queue():
    global _pomo_end_ms
    while _cmd_queue:
        raw_msg = _cmd_queue.pop(0)

        try:
            data = json.loads(raw_msg.decode())
            if not isinstance(data, dict):
                continue
            if data.get("cmd") in ("power", "auto_scene", "bri", "target_lux", "pomo"):
                data["val"] = int(data.get("val"))
                if data["cmd"] == "pomo" and data["val"] > 1440:
                    continue
            elif data.get("cmd") == "temp_th":
                data["val"] = float(data.get("val"))
            elif data.get("cmd") == "mode" and not isinstance(data.get("val"), str):
                continue
        except Exception as e:
            print("[CMD] JSON 解析失败:", e)
            continue

        cmd = data.get("cmd")
        val = data.get("val")
        cmd_id = data.get("cmd_id")
        before = read_opt3001() if not state["power"] and cmd in ("power", "mode", "bri", "auto_scene") else None

        if cmd == "power":
            was_off = (state["power"] == 0)
            state["power"] = 1 if int(val) else 0
            if state["power"] and state["auto_scene"]:
                check_auto_scene()
            apply_light()
            if was_off and state["power"]:
                schedule_fault_check(before)
            if not state["power"]:
                state["fault"] = 0
        elif cmd == "mode":
            if val in SCENES:
                was_off = (state["power"] == 0)
                state["auto_scene"] = 0
                state["mode"] = val
                state["bri"] = SCENES[val]["default_bri"]
                state["power"] = 1
                apply_light()
                if was_off:
                    schedule_fault_check(before)
        elif cmd == "bri":
            was_off = (state["power"] == 0)
            state["auto_scene"] = 0
            state["bri"] = int(_clamp(int(val), 0, MAX_BRI))
            state["power"] = 1 if state["bri"] > 0 else 0
            apply_light()
            if was_off and state["power"]:
                schedule_fault_check(before)
        elif cmd == "target_lux":
            state["target_lux"] = int(_clamp(int(val), 30, 1000))
        elif cmd == "auto_scene":
            state["auto_scene"] = 1 if int(val) else 0
            if state["auto_scene"]:
                state["power"] = 1
                check_auto_scene()
                apply_light()
                if before is not None:
                    schedule_fault_check(before)
        elif cmd == "pomo":
            mins = int(val)
            if mins > 0:
                _pomo_end_ms = time.ticks_add(time.ticks_ms(), mins * 60 * 1000)
                state["pomo_rem"] = mins * 60
                print("[POMO] 启动 {} 分钟番茄钟".format(mins))
            else:
                _pomo_end_ms = 0
                state["pomo_rem"] = 0
                print("[POMO] 已取消番茄钟")
        elif cmd == "temp_th":
            state["temp_th"] = round(float(val), 1)
        elif cmd == "report":
            payload = json.dumps(build_telemetry())
            try:
                _mqtt.publish(TOPIC_TELEMETRY, payload.encode())
                print("[MQTT] 立即上报:", payload)
            except Exception as e:
                print("[MQTT] 立即上报失败:", e)
                offline()

        if not state["power"]:
            state["fault"] = 0
        render_display()
        time.sleep_ms(50)
        publish_status(cmd_id=cmd_id)


def verified_tls():
    try:
        import tls
    except ImportError:
        import ssl as tls
    ctx = tls.SSLContext(tls.PROTOCOL_TLS_CLIENT)
    ctx.verify_mode = tls.CERT_REQUIRED
    with open(CA_FILE, "r") as f:
        pem = f.read()
    try:
        ctx.load_verify_locations(cadata=pem)
    except TypeError:
        import ubinascii
        der = ubinascii.a2b_base64("".join(pem.strip().splitlines()[1:-1]))
        ctx.load_verify_locations(cadata=der)
    return ctx


def connect_mqtt():
    global _mqtt
    if not MQTT_PASS or not state["ntp_synced"] or MQTT_PORT != 8883:
        raise ValueError("检查设备密码、时间、TLS 端口")
    import gc
    gc.collect()
    print("\n[MQTT] 正在连接 {}:{} ...".format(MQTT_BROKER, MQTT_PORT))
    _mqtt = MQTTClient(
        client_id=CLIENT_ID,
        server=MQTT_BROKER,
        port=MQTT_PORT,
        user=MQTT_USER.encode(),
        password=MQTT_PASS.encode(),
        ssl=verified_tls(),
        keepalive=60,
    )
    _mqtt.set_callback(on_mqtt_msg)
    _mqtt.connect()
    _mqtt.subscribe(TOPIC_CMD)
    state["online"] = True
    print("[MQTT] 连接成功！已订阅:", TOPIC_CMD.decode())
    time.sleep_ms(300)
    publish_status()


# ==================== 11. ST7735S 本地状态屏 ====================
_lcd = None
_spi = None
_sample = (None, None, None)
_sample_ms = None
_last_scan = None
_last_rows = None
_link = "BOOT"


def init_display():
    global _lcd, _spi, _last_rows
    try:
        from st7735 import LCD
        _spi = machine.SPI(1, baudrate=10000000, polarity=0, phase=0)
        _lcd = LCD(_spi, dc_pin="F12", cs_pin="D14")
        _lcd.set_rotation(1)
        _last_rows = None
    except Exception as exc:
        _lcd = None
        print("[LCD] 初始化失败，继续联网:", exc)


def sample_local():
    global _sample, _sample_ms, _last_scan
    now = time.ticks_ms()
    if _last_scan is None:
        _last_scan = now
    elif None in _sample and time.ticks_diff(now, _last_scan) >= 10000:
        _last_scan = now
        init_sensors()
        time.sleep_ms(250)
    lux = read_opt3001()
    temp, humi = read_aht20()
    _sample = (lux, temp, humi)
    _sample_ms = time.ticks_ms()


# 160x128 英文仪表。像素字体直接画入 ST7735 原有缓冲区，避免另建画布。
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
_focus_ms = None
_focus_px = 0


def _ease(start, end, elapsed):
    # 500 ms 二次缓出，全程整数运算。
    left = max(0, 500 - max(0, elapsed))
    return end + (start - end) * left * left // 250000


def _animate(lcd, now, level, footer, alarm, redraw, first):
    global _bar_from, _bar_to, _bar_ms, _bar_px, _focus_ms, _focus_px
    target = (146 * level + 50) // 100
    if first or target != _bar_to:
        _bar_from = 0 if first else _bar_px
        _bar_to = target
        _bar_ms = now
    if not footer:
        _focus_ms = None
        width = target
        if LCD_MOTION and _bar_px != target:
            width = _ease(_bar_from, target, time.ticks_diff(now, _bar_ms))
        if not redraw and width == _bar_px:
            return False
        _bar_px = width
        lcd.fill_rectangle(7, 116, 146, 4, _PANEL)
        if width:
            lcd.fill_rectangle(7, 116, width, 4, _MINT)
        return True

    _bar_px = target
    if alarm:
        _focus_ms = None
        if not redraw:
            return False
        lcd.fill_rectangle(2, 110, 156, 16, 0x3803)
    else:
        if _focus_ms is None:
            _focus_ms = now
            _focus_px = 0
        width = 78
        if LCD_MOTION and _focus_px < 78:
            width = _ease(0, 78, time.ticks_diff(now, _focus_ms))
        if not redraw and width == _focus_px:
            return False
        _focus_px = width
        if width:
            lcd.fill_rectangle(80 - width, 110, width * 2, 16, 0x0145)
    _text(lcd, 80 - 3 * len(footer), 114, footer, _RED if alarm else _MINT)
    return True


def render_display():
    global _lcd, _last_rows
    lcd = _lcd
    if lcd is None:
        return
    try:
        lux, temp, humi = _sample
        stamp = fmt_rtc_now()
        if "2024" <= stamp[:4] <= "2099":
            date = stamp[8:10] + " " + _MONTH[int(stamp[5:7])-1] + " " + stamp[:4]
            clock = stamp[11:19]
        else:
            date, clock = "SET TIME", "--:--:--"
        online = state["online"]
        link = "ONLINE" if online else {"LOCAL":"LOCAL", "OFFLINE":"OFFLINE",
                "STOPPED":"STOPPED"}.get(_link, "CONNECTING")
        level = state["bri"] if state["power"] else 0
        mode = state["mode"].upper() if level else "OFF"
        auto = "AUTO" if state["auto_scene"] else "MANUAL"
        rem = state["pomo_rem"]
        hot = temp is not None and temp >= state["temp_th"]
        alerts = []
        if hot:
            alerts.append("HIGH TEMP")
        if level and state["fault"]:
            alerts.append("LAMP")
        if lux is None:
            alerts.append("LUX")
        if temp is None or humi is None:
            alerts.append("CLIMATE")
        footer = " ".join(alerts) if alerts else ("FOCUS  {:02d}:{:02d}".format(rem // 60, rem % 60) if rem else "")
        body = (date, link, mode, level, auto, temp, humi, lux, footer, hot)
        first = _last_rows is None
        redraw = first or _last_rows[0] != body
        tick = first or _last_rows[1] != clock
        if redraw:
            lcd.fill_screen(_BG)
            _text(lcd, 7, 5, date, _MUTED)
            x = 154 - len(link) * 6
            tint = _MINT if online else _MUTED
            _text(lcd, x, 5, link, tint)
            lcd.fill_rectangle(2, 52, 156, 41, _PANEL)
            for x in (53, 105):
                lcd.fill_rectangle(x, 60, 1, 25, 0x21A7)
            t = "--" if temp is None else ("{:.1f}" if -9.94 <= temp < 99.95 else "{:.0f}").format(temp)
            rh = "--" if humi is None else ("{:.1f}" if humi < 99.95 else "{:.0f}").format(humi)
            k = lux is not None and lux >= 9999.5
            light = "--" if lux is None else ("{:.1f}".format(lux / 1000) if k else "{:.0f}".format(lux))
            _metric(lcd, 0, "TEMP", t, "C", _RED if hot else 0xFCED)
            _metric(lcd, 1, "HUM", rh, "%", _BLUE)
            _metric(lcd, 2, "LUX", light, "K" if k else "", _AMBER)
            y = 98 if footer else 101
            _text(lcd, 7, y, mode, _WHITE)
            if level:
                _text(lcd, 14 + 6 * len(mode), y, str(level) + "%", _MINT)
            if mode != auto:
                _text(lcd, 154 - 6 * len(auto), y, auto, _MUTED)
        changed = _animate(lcd, time.ticks_ms(), level, footer, bool(alerts), redraw, first)
        if not (redraw or tick or changed):
            return
        if redraw or tick:
            if not redraw:
                lcd.fill_rectangle(9, 19, 142, 28, _BG)
            _number(lcd, 10, 20, clock[:5], _WHITE, 2)
            _number(lcd, 102, 20, clock[5:], _MINT, 2)
            # 只复用时钟刷新，状态点不额外触发 SPI 传输。
            dot = _MUTED
            if online:
                dot = 0x2C90 if LCD_MOTION and clock[-1] in "13579" else _MINT
            _bitmap(lcd, 145 - len(link) * 6, 6, b"\x70\xf8\xf8\xf8\x70", dot)
        lcd.flush()
        if redraw or tick:
            _last_rows = (body, clock)
    except Exception as exc:
        _lcd = None
        print("[LCD] 刷新失败，继续联网:", exc)


def service_display():
    if _sample_ms is None or time.ticks_diff(time.ticks_ms(), _sample_ms) >= 1000:
        sample_local()
    render_display()


def offline():
    global _mqtt, _link
    state["online"] = False
    _link = "OFFLINE"
    client, _mqtt = _mqtt, None
    if client is not None:
        try:
            client.sock.close()
        except Exception:
            pass
    render_display()


def main():
    global _link
    apply_light()
    init_display()
    init_sensors()
    time.sleep_ms(250)
    if not MQTT_PASS:
        _link = "LOCAL"
        print("[LCD] 仅本地显示，未设置 device 密码，不联网")
        while True:
            service_display()
            time.sleep_ms(100)
    service_display()
    net = None
    last_try = None
    last_report = time.ticks_add(time.ticks_ms(), -REPORT_INTERVAL_MS)
    last_ntp = None
    last_scene_chk = time.ticks_ms()

    while True:
        now = time.ticks_ms()
        check_pomodoro(now)
        check_lamp_fault(now)
        if time.ticks_diff(now, last_scene_chk) >= 30000:
            last_scene_chk = now
            check_auto_scene()
        service_display()

        if not state["online"] and (last_try is None or time.ticks_diff(now, last_try) >= 15000):
            try:
                _link = "4G INIT"
                render_display()
                if net is None:
                    net = Network()
                    if net.init() is False:
                        raise OSError("4G 初始化失败")
                _link = "SIM CHECK"
                service_display()
                if not net.query_usim():
                    raise OSError("EC200U/SIM 未就绪")
                _link = "4G ATTACH"
                service_display()
                net.attach()
                if not state["ntp_synced"]:
                    _link = "NTP"
                    service_display()
                    if not sync_rtc_ntp(timeout_s=3):
                        raise OSError("NTP 对时失败，暂停 TLS")
                    last_ntp = time.ticks_ms()
                _link = "TLS"
                service_display()
                connect_mqtt()
                service_display()
            except Exception as exc:
                print("[NET] 连接失败:", exc)
                if _link == "4G INIT":
                    net = None
                offline()
            last_try = time.ticks_ms()

        if state["online"]:
            try:
                _mqtt.check_msg()
            except Exception as exc:
                print("[MQTT] 连接中断:", exc)
                offline()
                last_try = time.ticks_ms()
        if _cmd_queue:
            process_cmd_queue()
            render_display()

        now = time.ticks_ms()
        if state["online"] and (last_ntp is None or time.ticks_diff(now, last_ntp) >=
                                (NTP_RESYNC_MS if state["ntp_synced"] else 60000)):
            last_ntp = now
            sync_rtc_ntp(timeout_s=1)
            service_display()

        if time.ticks_diff(now, last_report) >= REPORT_INTERVAL_MS:
            last_report = now
            payload = json.dumps(build_telemetry())
            if state["online"]:
                try:
                    _mqtt.publish(TOPIC_TELEMETRY, payload.encode())
                    cache_flush_step(_mqtt, max_batch=3)
                except Exception as exc:
                    print("[MQTT] 上报失败:", exc)
                    offline()
                    last_try = time.ticks_ms()
                    cache_append(payload)
            else:
                cache_append(payload)
        time.sleep_ms(100)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("[SYS] 已停止")
    finally:
        state["power"] = 0
        apply_light()
        offline()
        _link = "STOPPED"
        state["online"] = False
        render_display()
