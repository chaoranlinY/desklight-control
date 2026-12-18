"""DeskLight V3: single-owner 4G/MQTTS worker, no LED or sensor access."""
import gc
import json
import os
import time


class Link:
    def __init__(self):
        self.phase = 0
        self.server = 0
        self.clock_at = None
        self.failures = 0
        self.last_tx = None
        self.retry = 3
        self.due = self.connected_at = None
        self.running = True
        self.online = False
        self.synced = False
        self.session = None
        self.lock = None
        self.net = self.client = None
        self.inbox = []
        self.outbox = []
        self.latest = None
        self.stage = 'LOCAL'

    def start(self):
        try:
            import cloud_config as cfg
            if not cfg.MQTT_PASS:
                print('V3 LOCAL: device password not configured')
                return
            if cfg.MQTT_PORT != 8883 or not cfg.MQTT_BROKER or not cfg.MQTT_USER:
                raise ValueError('private TLS configuration')
            os.stat(cfg.CA_FILE)
            import _thread
            self.cfg = cfg
            self.prefix = (cfg.TOPIC_PREFIX + '/').encode()
            self.lock = _thread.allocate_lock()
            self.stage = '4G'
            self.due = time.ticks_ms()
        except Exception as exc:
            self.stage = 'LOCAL'
            print('V3 LOCAL: check cloud_config, CA, _thread', type(exc))

    def stop(self):
        self.running = False
        if self.lock:
            self.offline()

    def receive(self, topic, msg):
        # Callback runs during check_msg(). Never touch hardware here.
        if topic != self.prefix + b'cmd' or not 0 < len(msg) <= 320:
            return
        with self.lock:
            if self.online and len(self.inbox) < 6:
                self.inbox.append((time.ticks_ms(), msg))

    def take(self):
        if self.online:
            with self.lock:
                if self.inbox:
                    return self.inbox.pop(0)

    def submit(self, topic, data):
        if not self.online:
            return
        with self.lock:
            if not self.online or data.get('session') != self.session:
                return
            if topic == b'telemetry':
                self.latest = (topic, data)  # replace, never replay stale readings
            elif len(self.outbox) < 8:
                self.outbox.append((topic, data))

    def flush(self):
        with self.lock:
            if self.outbox:
                item = self.outbox.pop(0)
            else:
                item, self.latest = self.latest, None
        if item:
            # check_msg can restore blocking mode. Put a bound on writes if
            # the vendor TLS stream supports timeouts.
            sock = self.client.sock
            if hasattr(sock, 'settimeout'):
                sock.settimeout(6)
            self.client.publish(self.prefix + item[0], json.dumps(item[1]).encode())
            self.last_tx = time.ticks_ms()

    def offline(self):
        with self.lock:
            self.online = False
            self.session = self.latest = None
            self.inbox, self.outbox = [], []
        client, self.client = self.client, None
        if client:
            try:
                client.sock.close()
            except Exception:
                pass

    def connect(self):
        from quectel import Network
        from umqtt.simple import MQTTClient
        import ubinascii
        staged = getattr(self, '_step', False)
        if self.phase == 0:
            self.stage = '4G'
            if self.net is None:
                net = Network()
                if net.init() is False:
                    raise OSError('init')
                self.net = net
            if self.failures >= 2 and hasattr(self.net, 'reconnect'):
                self.stage = 'RELINK'
                self.failures = 0
                self.net.reconnect()
                self.stage = '4G'
            if not self.net.query_usim() or self.net.attach() is False:
                raise OSError('SIM/attach')
            self.phase = 1
            self.stage = 'NTP'
            if staged:
                return False
        if self.phase == 1:
            age = time.ticks_diff(time.ticks_ms(), self.clock_at) if self.clock_at is not None else -1
            if not staged or not 0 <= age < 120000:
                try:
                    if staged:
                        sync_clock(self.server)
                    else:
                        sync_clock()
                except Exception:
                    self.phase = 0
                    self.server = (self.server + 1) % 3
                    raise
                self.clock_at = time.ticks_ms()
                self.synced = True
                self.failures = 0
                self.retry = 3
            self.phase = 2
            self.stage = 'TLS'
            if staged:
                return False
        self.phase = 0
        if not self.running:
            return
        gc.collect()
        cfg = self.cfg
        self.client = MQTTClient(client_id=b'example_lamp_v3', server=cfg.MQTT_BROKER,
                                 port=8883, user=cfg.MQTT_USER.encode(),
                                 password=cfg.MQTT_PASS.encode(), keepalive=45,
                                 ssl=verified_tls(cfg.CA_FILE))
        self.client.set_callback(self.receive)
        try:
            self.client.connect(timeout=10)
        except TypeError:
            # Earlier vendor builds lack the timeout keyword.
            if getattr(self.client, 'sock', None) is not None:
                raise
            self.client.connect()
        if not self.running:
            return
        self.stage = 'MQTT'
        self.client.subscribe(self.prefix + b'cmd')
        # New nonce for every connection: old commands cannot turn the lamp on.
        self.session = ubinascii.hexlify(os.urandom(8)).decode()
        if self.running:
            self.stage = 'ONLINE'
            self.online = True
            print('V3 ONLINE: subscribed')

    def poll(self, now, busy=False, moving=False):
        # Keep the vendor modem and TLS stack on the main interpreter.
        if not self.running or self.due is None or time.ticks_diff(now, self.due) < 0:
            return
        if busy or (moving and not self.online and time.ticks_diff(now, self.due) < 3000):
            return
        try:
            if not self.online:
                self._step = True
                if self.connect() is False:
                    self.due = time.ticks_add(time.ticks_ms(), 500 if self.phase == 1 else 150)
                    return
                self.connected_at = time.ticks_ms()
                self.last_tx = None
                self.failures = 0
            else:
                self.client.check_msg()
                # Never let continuous auto fades starve the 8 s UI watchdog.
                if (not moving or self.outbox or self.last_tx is None or
                        time.ticks_diff(now, self.last_tx) >= 3000):
                    self.flush()
                if time.ticks_diff(now, self.connected_at) >= 15000:
                    self.retry = 3
            self.due = time.ticks_add(time.ticks_ms(), 50)
        except Exception as exc:
            print('V3 retry', self.stage, type(exc), self.retry)
            self.failures += 1
            self.phase = 0
            if self.stage in ('4G', 'RELINK') or self.failures >= 2:
                self.net = None
            self.offline()
            self.stage = 'OFFLINE'
            gc.collect()
            self.due = time.ticks_add(time.ticks_ms(), self.retry * 1000)
            self.retry = min(30, self.retry * 2)


def verified_tls(path):
    try:
        import tls
    except ImportError:
        import ssl as tls
    context = tls.SSLContext(tls.PROTOCOL_TLS_CLIENT)
    context.verify_mode = tls.CERT_REQUIRED
    with open(path, 'rb') as f:
        pem = f.read()
    try:
        context.load_verify_locations(cadata=pem)
    except TypeError:
        # The bundled UniKnect mqtt_simplex example uses positional CA bytes.
        context.load_verify_locations(pem)
    return context


def sync_clock(server=None):
    import usocket as socket
    import struct
    from machine import RTC
    delta = 3155673600 if time.gmtime(0)[0] == 2000 else 2208988800
    query = bytearray(48)
    query[0] = 0x1B
    hosts = ('time1.example.invalid', 'time2.example.invalid', 'time3.example.invalid')
    for host in (hosts if server is None else (hosts[server],)):
        sock = None
        try:
            addr = socket.getaddrinfo(host, 123)[0][-1]
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.settimeout(3)
            sock.sendto(query, addr)
            msg = sock.recv(48)
            if len(msg) < 48 or msg[0] & 7 != 4 or msg[0] >> 6 == 3 or not 1 <= msg[1] <= 15:
                continue
            seconds = struct.unpack('!I', msg[40:44])[0] - delta
            if seconds < 0:
                continue
            t = time.gmtime(seconds)
            if t[0] < 2025:
                continue
            RTC().datetime((t[0], t[1], t[2], t[6]+1, t[3], t[4], t[5], 0))
            return
        except OSError:
            pass
        finally:
            if sock:
                sock.close()
    raise OSError('NTP')
