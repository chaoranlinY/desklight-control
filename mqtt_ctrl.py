# -*- coding: utf-8 -*-
"""
桌面光环境闭环系统 — 完整非闭环功能主控固件
运行环境：NUCLEO-F413ZH + QADP-EC200U-Arduino (UniKnect MicroPython)

已集成功能：
1. 4G 注网 + NTP 自动对时（每 6h 重校）+ LSE 外部晶振 RTC
2. OPT3001 (0x44) 照度 + QADP 板载 AHT20 (0x38) 温湿度同总线联合采集
3. SK6812 RGBW 60 珠灯带（PA7）+ 主板 LED_BLUE 联动调光与多场景模式
4. MQTT 定时遥测上报 + 队列化非阻塞远程下行控灯 + 端到端延迟回传
5. 断网 /flash/offline_cache.jsonl 环形缓存（600 条）与恢复自动补传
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
from umqtt.robust import MQTTClient

try:
    import urequests
except ImportError:
    urequests = None

# ==================== 1. 云端与告警配置 ====================
MQTT_BROKER = "mqtt.example.invalid"
MQTT_PORT = 1883
MQTT_USER = None
MQTT_PASS = None
CLIENT_ID = "lamp_" + str(time.ticks_ms() & 0xFFFF)

TOPIC_PREFIX = "example/lamp"
TOPIC_TELEMETRY = (TOPIC_PREFIX + "/telemetry").encode()
TOPIC_STATUS = (TOPIC_PREFIX + "/status").encode()
TOPIC_ALERT = (TOPIC_PREFIX + "/alert").encode()
TOPIC_CMD = (TOPIC_PREFIX + "/cmd").encode()

# 可选：填入企业微信群机器人或 Server 酱 Webhook URL，留空则仅推送到 H5 面板
WEBHOOK_URL = ""

REPORT_INTERVAL_MS = 10000      # 联调期 10 秒上报一次（正式演示可改 30000）
NTP_RESYNC_MS = 6 * 3600 * 1000 # 每 6 小时重校 NTP
ALERT_COOLDOWN_MS = 300000      # 同类告警 5 分钟冷却防刷屏
OFFLINE_CACHE_PATH = "/flash/offline_cache.jsonl"
OFFLINE_CACHE_MAX = 600

# ==================== 2. 硬件引脚与场景配置 ====================
SK6812_PIN = "PA7"
SK6812_TOTAL = 60
SK6812_ACTIVE = 60
SK6812_TIMING = (400, 850, 800, 450)

SCENES = {
    "morning": {"name": "morning", "rgbw": (0, 80, 160, 255), "default_bri": 70},
    "work":    {"name": "work",    "rgbw": (60, 40, 15, 255), "default_bri": 80},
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
    cnt = int(_clamp(cnt, 0, SK6812_TOTAL))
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
        scale = _clamp(state["bri"], 0, 100) / 100.0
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
        _write_strip(180, 90, 10, 100)
        time.sleep_ms(350)
        if _board_led is not None:
            _board_led.value(0)
        _write_strip(20, 10, 0, 15)
        time.sleep_ms(350)
    apply_light()


# ==================== 5. I2C1 传感器（OPT3001 + AHT20） ====================
_i2c = None
_has_opt3001 = False
_has_aht20 = False
_aht20_obj = None


def init_sensors():
    global _i2c, _has_opt3001, _has_aht20, _aht20_obj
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
def cache_append(payload_str):
    try:
        lines = []
        try:
            with open(OFFLINE_CACHE_PATH, "r") as f:
                lines = f.readlines()
        except OSError:
            pass
        lines.append(payload_str + "\n")
        if len(lines) > OFFLINE_CACHE_MAX:
            lines = lines[-OFFLINE_CACHE_MAX:]
        with open(OFFLINE_CACHE_PATH, "w") as f:
            for ln in lines:
                f.write(ln)
        print("[CACHE] 已缓存，积压 {} 条".format(len(lines)))
    except Exception as e:
        print("[CACHE] 写入失败:", e)


def cache_flush_step(client, max_batch=3):
    try:
        with open(OFFLINE_CACHE_PATH, "r") as f:
            lines = [ln.strip() for ln in f.readlines() if ln.strip()]
    except OSError:
        return
    if not lines:
        return
    sent = 0
    while sent < len(lines) and sent < max_batch:
        try:
            client.publish(TOPIC_TELEMETRY, lines[sent].encode())
            sent += 1
        except Exception:
            break
    if sent > 0:
        remain = lines[sent:]
        if remain:
            with open(OFFLINE_CACHE_PATH, "w") as f:
                for ln in remain:
                    f.write(ln + "\n")
        else:
            try:
                os.remove(OFFLINE_CACHE_PATH)
            except OSError:
                pass
        print("[CACHE] 补传 {} 条，剩余 {} 条".format(sent, len(remain)))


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
def schedule_fault_check():
    global _fault_check_due_ms, _fault_lux_before
    if _has_opt3001 and state["power"] and state["bri"] >= 20:
        _fault_lux_before = read_opt3001()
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
            if delta < 5.0:
                state["fault"] = 1
                send_alert(
                    "lamp_fault",
                    "error",
                    "灯具自检异常：开灯 3 秒照度未上升（{:.1f} -> {:.1f} lx），请检查灯带供电".format(
                        _fault_lux_before, lux_after
                    ),
                )
            else:
                state["fault"] = 0
            publish_status()


# ==================== 10. MQTT 收发与指令处理 ====================
def build_telemetry():
    state["seq"] += 1
    lux = read_opt3001()
    temp, humi = read_aht20()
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


def on_mqtt_msg(topic, msg):
    _cmd_queue.append(msg)


def process_cmd_queue():
    global _pomo_end_ms
    while _cmd_queue:
        raw_msg = _cmd_queue.pop(0)
        print("\n[CMD 收到]", raw_msg.decode())
        try:
            data = json.loads(raw_msg.decode())
        except Exception as e:
            print("[CMD] JSON 解析失败:", e)
            continue

        cmd = data.get("cmd")
        val = data.get("val")
        cmd_id = data.get("cmd_id")

        if cmd == "power":
            was_off = (state["power"] == 0)
            state["power"] = 1 if int(val) else 0
            if state["power"] and state["auto_scene"]:
                check_auto_scene()
            apply_light()
            if was_off and state["power"]:
                schedule_fault_check()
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
                    schedule_fault_check()
        elif cmd == "bri":
            was_off = (state["power"] == 0)
            state["auto_scene"] = 0
            state["bri"] = int(_clamp(int(val), 0, 100))
            state["power"] = 1 if state["bri"] > 0 else 0
            apply_light()
            if was_off and state["power"]:
                schedule_fault_check()
        elif cmd == "target_lux":
            state["target_lux"] = int(_clamp(int(val), 30, 1000))
        elif cmd == "auto_scene":
            state["auto_scene"] = 1 if int(val) else 0
            if state["auto_scene"]:
                state["power"] = 1
                check_auto_scene()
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

        time.sleep_ms(50)
        publish_status(cmd_id=cmd_id)


def connect_mqtt():
    global _mqtt
    print("\n[MQTT] 正在连接 {}:{} ...".format(MQTT_BROKER, MQTT_PORT))
    _mqtt = MQTTClient(
        client_id=CLIENT_ID,
        server=MQTT_BROKER,
        port=MQTT_PORT,
        user=MQTT_USER,
        password=MQTT_PASS,
        keepalive=60,
    )
    _mqtt.set_callback(on_mqtt_msg)
    _mqtt.connect()
    _mqtt.subscribe(TOPIC_CMD)
    state["online"] = True
    print("[MQTT] 连接成功！已订阅:", TOPIC_CMD.decode())
    time.sleep_ms(300)
    publish_status()


def main():
    print("=" * 56)
    print("桌面光环境闭环系统 — 完整非闭环功能固件启动")
    print("=" * 56)

    apply_light()
    init_sensors()

    print("\n[4G] 初始化并注网...")
    net = Network()
    net.init()
    net.query_usim()
    net.attach()
    print("[4G] 网络就绪！")

    sync_rtc_ntp()
    connect_mqtt()

    last_report = time.ticks_add(time.ticks_ms(), -REPORT_INTERVAL_MS)
    last_ntp = time.ticks_ms()
    last_scene_chk = time.ticks_ms()

    print("\n>>> 主循环运行中（遥测 {}s / 实时控灯 / 番茄钟 / 故障自检 / 断网缓存）<<<".format(
        REPORT_INTERVAL_MS // 1000
    ))

    while True:
        now = time.ticks_ms()

        # 1. 周期遥测上报 + 温度告警 + 断网补传
        if time.ticks_diff(now, last_report) >= REPORT_INTERVAL_MS:
            last_report = now
            payload = json.dumps(build_telemetry())
            if state["online"]:
                try:
                    _mqtt.publish(TOPIC_TELEMETRY, payload.encode())
                    print("[MQTT 上报成功]", payload)
                    cache_flush_step(_mqtt, max_batch=3)
                except Exception as e:
                    state["online"] = False
                    print("[MQTT] 上报失败，写入缓存:", e)
                    cache_append(payload)
            else:
                cache_append(payload)

        # 2. 非阻塞检查下行消息（只入队）
        try:
            _mqtt.check_msg()
            state["online"] = True
        except Exception as e:
            state["online"] = False
            print("[MQTT] 接收异常，尝试重连:", e)
            try:
                _mqtt.reconnect()
                _mqtt.subscribe(TOPIC_CMD)
                state["online"] = True
                print("[MQTT] 重连成功！")
            except Exception:
                time.sleep(2)

        # 3. 执行下行指令队列
        if _cmd_queue:
            process_cmd_queue()

        # 4. 番茄钟倒计时 & 开灯 3s 故障自检
        check_pomodoro(now)
        check_lamp_fault(now)

        # 5. 每 30 秒检查一次自动场景
        if time.ticks_diff(now, last_scene_chk) >= 30000:
            last_scene_chk = now
            check_auto_scene()

        # 6. 每 6 小时 NTP 重校
        if time.ticks_diff(now, last_ntp) >= NTP_RESYNC_MS:
            last_ntp = now
            sync_rtc_ntp()

        time.sleep_ms(100)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n[SYS] 用户停止程序")
        state["power"] = 0
        apply_light()
