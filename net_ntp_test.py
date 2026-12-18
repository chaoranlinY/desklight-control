# -*- coding: utf-8 -*-
"""
Step 1: EC200U 4G 注网 + NTP 自动对时 + STM32 RTC 验证脚本
运行环境：NUCLEO-F413ZH + QADP-EC200U-Arduino (UniKnect MicroPython)

运行前检查：
1. LTE 主天线已拧在 J101 (MAIN_ANT)
2. S501 拨在 ESIM（板载贴片卡）或 USIM（已插 Nano SIM 卡）
3. 扩展板 J401 已通电，并长按 PWRKEY >= 2s（STAT 灯常亮）
"""

import time
import struct
import usocket as socket
from machine import RTC
from quectel import Network

# NTP 服务器列表（域名 + 备用地址 兜底，防 DNS 超时）
NTP_SERVERS = (
    "time1.example.invalid",
    "time3.example.invalid",
    "time2.example.invalid",
    "time4.example.invalid",
)
TZ_OFFSET_SEC = 8 * 3600  # 北京时间 UTC+8


def get_ntp_delta():
    """自动适配 MicroPython Epoch（1970 或 2000）"""
    epoch_year = time.gmtime(0)[0]
    if epoch_year == 2000:
        return 3155673600  # 1900 -> 2000
    return 2208988800      # 1900 -> 1970


def fetch_ntp_time(timeout_s=5):
    """通过 UDP 123 获取 NTP 时间戳，返回 MicroPython 本地纪元秒数（已加 UTC+8）"""
    query = bytearray(48)
    query[0] = 0x1B  # LI=0, VN=3, Mode=3 (Client)
    delta = get_ntp_delta()

    for host in NTP_SERVERS:
        sock = None
        try:
            print("  -> 尝试 NTP 服务器:", host)
            addr = socket.getaddrinfo(host, 123)[0][-1]
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.settimeout(timeout_s)
            sock.sendto(query, addr)
            msg = sock.recv(48)
            if len(msg) >= 48:
                val = struct.unpack("!I", msg[40:44])[0]
                if val > delta:
                    return val - delta + TZ_OFFSET_SEC
        except Exception as e:
            print("     失败:", e)
        finally:
            if sock:
                try:
                    sock.close()
                except Exception:
                    pass
    return None


def sync_rtc():
    """从 NTP 同步北京时间到 STM32 板载 RTC"""
    ts = fetch_ntp_time()
    if ts is None:
        return False

    tm = time.gmtime(ts)
    # tm = (year, month, mday, hour, minute, second, weekday[0-6], yearday)
    # STM32 RTC.datetime = (year, month, day, weekday[1-7], hours, minutes, seconds, subseconds)
    rtc = RTC()
    rtc.datetime((tm[0], tm[1], tm[2], tm[6] + 1, tm[3], tm[4], tm[5], 0))
    return True


def fmt_rtc_now():
    dt = RTC().datetime()
    return "{:04d}-{:02d}-{:02d} {:02d}:{:02d}:{:02d}".format(
        dt[0], dt[1], dt[2], dt[4], dt[5], dt[6]
    )


def main():
    print("=" * 48)
    print("Step 1: 4G 注网 + NTP 自动对时测试")
    print("=" * 48)

    # 1. 初始化并注网
    print("\n[1/4] 初始化 4G 模组 (net.init)...")
    net = Network()
    ret = net.init()
    print("  net.init() =>", ret)

    print("\n[2/4] 检测 SIM / eSIM 卡 (net.query_usim)...")
    ret = net.query_usim()
    print("  net.query_usim() =>", ret)

    print("\n[3/4] 注册 4G 网络 (net.attach)...")
    ret = net.attach()
    print("  net.attach() =>", ret)

    # 2. NTP 对时写入 RTC
    print("\n[4/4] 正在通过 NTP 同步北京时间...")
    t0 = time.ticks_ms()
    ok = sync_rtc()
    cost_ms = time.ticks_diff(time.ticks_ms(), t0)

    if ok:
        print("  NTP 对时成功！耗时 {} ms".format(cost_ms))
        print("\n开始验证板载 RTC 走时（连续打印 5 秒）：")
        for _ in range(5):
            print("  当前北京时间:", fmt_rtc_now())
            time.sleep(1)
        print("\n=== Step 1 全部通过！===")
    else:
        print("  NTP 对时失败，请检查上面 [2/4] 和 [3/4] 是否注网成功。")


if __name__ == "__main__":
    main()
