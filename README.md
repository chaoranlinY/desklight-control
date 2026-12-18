# 桌面光环境闭环系统

面向 UniKnect Gen1 Pro / NUCLEO-F413ZH 的 MicroPython 灯光控制器。通过 OPT3001 采集照度，控制 SK6812 灯带，支持本地按键、LCD 和 MQTT 网页控制。

## 本地运行

当前版本采用 D5 和 29 颗灯珠。核对接线和独立供电后，在板端运行 desklight_local.py 的 main()。旧版驱动和实验脚本的引脚、灯珠数量可能不同。

## V3 联网

1. 在仓库外建立部署副本，放入 desklight_local.py、desklight_v3.py 和 v3_link.py。
2. 将 cloud_config.example.py 复制为 cloud_config.py，填写独立设备账号、密码、主题和 MQTT 主机，按 CA_FILE 放置可信 CA 证书。保留 TLS 校验。
3. 替换 v3_link.py 中的校时占位地址。在 desklight_v3.html 中替换 WSS 地址、panel_user 和 example/lamp，使用独立控制账号，密码在网页运行时输入。网页通过 jsDelivr 加载 MQTT.js。
4. 先运行 desklight_v3.main() 验证。需要自启时备份原 main.py，再将 desklight_v3_startup.py 复制为 main.py。按住 B1 复位可跳过自启。

所有 .invalid 地址均为占位符。请勿提交部署副本、凭据或证书。

## 离线测试

- python -B -m unittest discover -s tests
- node tests/test_v3_panel.js（需要 Playwright、Chrome 和 Python）

测试使用模拟设备和网络，无法验证真实硬件、证书链或服务可用性。
