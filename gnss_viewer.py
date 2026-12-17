#!/usr/bin/env python3
"""
gnss_viewer.py (v5) - live dashboard for the S32K312 board:
    GNSS + CAN (0x400, 0x401, 0x163) + IMU (accel XYZ, gyro XYZ) + SD card + 4G/MQTT (SIM7600G-H) + cloud

v6 = v5 + CAN shows EVERY ID the vehicle sends (main.c v14): the CAN table fills itself with each new ID
     (11-bit and 29-bit), sorted by ID, with DLC, data, frames per 5 s (rate), age and a change mark.
     --can-ids is now only an optional watch list (those IDs are always shown and reported when missing).
v5 = v4 + reads the main.c v13 CAN lines (CANROW / CANST), SD light = LOG.CSV + CAN.CSV,
     gyro unit auto (mdps when the accel is in mg, as main.c prints it).
v4 = v3 + IMU + new layout. Every component is INDEPENDENT:
  * GNSS, CAN, IMU, SD, 4G, MQTT and the cloud each have their own state, their own "last seen" time
    and their own screen section. Each message and each screen section is handled inside its own
    try/except, so a fault in one part is written to the Timeline and the other parts keep running.
  * IMU has its own fast refresh (10x per second); the rest refreshes once per second.

Screen (top to bottom):
  1. PIPELINE  Board -> [GNSS | CAN | IMU] -> SD -> 4G -> MQTT -> [publish GNSS | CAN | IMU] -> [cloud GNSS | CAN | IMU]
               the three sensor paths run side by side, so you see which one stops and where.
  2. CARDS     GNSS | CAN | IMU (bars + 10 s charts + tilt)
  3. BOTTOM    4G / MQTT / per-stream delivery   |   tabs: Timeline, Board console, Cloud messages, Last JSON
               The TIMELINE logs every change of every pipeline light with the time, so you can see
               what happened at what point.

Board console lines it reads (LPUART3 -> USB-TTL -> COM port, 115200):
    GNSS poll=.. fix=.. sats=.. lat=.. lon=.. alt=.. kmh=.. crs=.. date=.. time=.. hdop=.. ...
    NET  sim=READY csq=21 reg=1 pdp=1 ip=10.45.3.7
    MQTT state=CONNECTED broker=... pub_ok=120 pub_err=0 last=0 lost=0
    JSON {...}  /  PUB poll=.. res=0                GNSS payload / publish result
    CANJSON {...}  /  PUBCAN poll=.. res=0          CAN payload / publish result
    IMU t=12345 ax=0.012 ay=-0.004 az=0.998 gx=0.15 gy=-0.32 gz=0.05      <- IMU (new)
        accel in g, gyro in deg/s (other units: --imu-acc-unit / --imu-gyro-unit).
        Key names are flexible: ax / acc_x / accX / AccelX ..., gx / gyro_x / gyrX ...,
        "acc=0.01,-0.02,0.99 gyro=0.1,0.2,0.3" and "ax:0.01" also work.
    IMUJSON {...}  /  PUBIMU poll=.. res=0          optional, only if the firmware publishes IMU
    CANROW 4990,400,8,11 22 33 44 55 66 77 88      main.c v13: one line per stored CAN frame (every 5 s)
    CANST stored=.. rx=.. ids=.. sample=.. full=..   main.c v14: ends each 5 s CAN sample (also with 0 rows)
    # ...                                           board status lines (shown in the Timeline)
Cloud topics (v5.2, same as main.c v13.5): ADHR/vehicles/EV-001/telemetry, .../can, .../imu

Install once:   pip install pyserial paho-mqtt
Run:            python gnss_viewer.py
                python gnss_viewer.py --port COM17 --broker broker.hivemq.com
                python gnss_viewer.py --demo                   (fake data, no hardware)
Independence tests (demo with one part broken, everything else must keep working):
                python gnss_viewer.py --demo-no-gps
                python gnss_viewer.py --demo-no-can
                python gnss_viewer.py --demo-no-imu
                python gnss_viewer.py --demo-no-net
                (they can be combined, e.g. --demo-no-gps --demo-no-net)
"""

import argparse
import collections
import os
import csv
import datetime as dt
import json
import math
import queue
import random
import re
import threading
import time
import tkinter as tk
import webbrowser
from tkinter import ttk, filedialog

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

try:
    import paho.mqtt.client as mqtt
except ImportError:
    mqtt = None

BAUD_DEFAULT = 115200
BROKER_DEFAULT = "broker.hivemq.com"
PORT_DEFAULT = 1883
TOPIC_GNSS_DEFAULT = "ADHR/vehicles/EV-001/telemetry"   # v5.2: = MQTT_TOPIC     in main.c
TOPIC_CAN_DEFAULT = "ADHR/vehicles/EV-001/can"          # v5.2: = MQTT_CAN_TOPIC in main.c (was the cause: CAN never subscribed)
TOPIC_IMU_DEFAULT = "ADHR/vehicles/EV-001/imu"          # v5.2: = MQTT_IMU_TOPIC in main.c v13.5
CAN_IDS_DEFAULT = ""                     # v6: optional watch list (hex, e.g. "400,401,163"); empty = just show every ID
CAN_PERIOD_S = 5                         # firmware samples CAN every 5 s
IMU_CHART_S = 10                         # seconds shown in the IMU charts
IMU_ACC_RANGE_G = 2.0                    # bar full scale, accel
IMU_GYRO_RANGE_DPS = 250.0               # bar full scale, gyro
IST = dt.timezone(dt.timedelta(hours=5, minutes=30))

# ---- look
UI, MONO = "Segoe UI", "Consolas"
BG, CARD_BG, BORDER = "#eef1f5", "#ffffff", "#d5dbe3"
TEXT, MUTED = "#1f2933", "#6b7785"
GREEN, ORANGE, RED, GREY = "#2e7d32", "#ef6c00", "#c62828", "#8a94a0"
AX_COL = {"x": "#e53935", "y": "#43a047", "z": "#1e88e5"}
ACCENT = {"gnss": "#1e88e5", "can": "#8e24aa", "imu": "#00897b", "net": "#f4511e"}

REG_TEXT = {"0": "not registered", "1": "registered (home)", "2": "searching...",
            "3": "registration denied", "4": "unknown", "5": "registered (roaming)"}
COMPASS = ["N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE",
           "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW"]
GNSS_CSV_FIELDS = ["pc_received", "dev", "poll", "fix", "lat", "lon", "alt_m", "speed_kmh", "course_deg",
                   "utc", "ist", "hdop", "upd", "last_update"]
CAN_CSV_FIELDS = ["pc_received", "dev", "poll", "sample_time_ms", "sample_utc",
                  "ts_ms", "utc", "id", "dlc", "cnt", "data"]                      # v6: + cnt (frames in 5 s)
IMU_CSV_FIELDS = ["pc_received", "source", "t_ms", "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps", "temp"]
STREAMS = ("gnss", "can", "imu")
# ONE CSV file for all three streams: "stream" says which one a row is; columns of other streams stay empty
LOG_CSV_FIELDS = ["pc_received", "stream"] + [f for f in GNSS_CSV_FIELDS[1:]] + \
                 [f for f in CAN_CSV_FIELDS[1:] if f not in GNSS_CSV_FIELDS] + \
                 [f for f in IMU_CSV_FIELDS[1:]]


# ------------------------------------------------------------------ helpers
def parse_kv(text):
    """'a=1 b=2' -> {'a': '1', 'b': '2'}"""
    out = {}
    for item in text.split():
        if "=" in item:
            k, v = item.split("=", 1)
            out[k] = v
    return out


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def fmt_age(a):
    if a is None:
        return "never"
    if a < 1.5:
        return "now"
    if a < 120:
        return f"{a:.0f} s ago"
    return f"{a / 60:.0f} min ago"


def csq_to_dbm(csq):
    c = num(csq)
    if c is None or c == 99:
        return None
    return -113 + 2 * c


def signal_bars(csq):
    c = num(csq)
    if c is None or c == 99:
        return "no signal"
    bars = 0 if c < 2 else 1 if c < 10 else 2 if c < 15 else 3 if c < 20 else 4
    return "▂▄▆█"[:bars].ljust(4, "·") + f"  {'weak' if c < 10 else 'ok' if c < 15 else 'good' if c < 20 else 'excellent'}"


def compass_point(deg):
    return COMPASS[int((deg % 360) / 22.5 + 0.5) % 16]


def iso_to_dt(s):
    if not s:
        return None
    try:
        return dt.datetime.fromisoformat(str(s).replace("Z", "+00:00"))
    except ValueError:
        return None


def ist_hms(s):
    """'2026-12-02T05:23:41Z' -> '10:53:41' (IST), or '--'"""
    d = iso_to_dt(s)
    return d.astimezone(IST).strftime("%H:%M:%S") if d else "--"


def norm_id(v):
    """'0x400' / '400' / '0400' -> '400' (upper-case hex, no leading zeros)"""
    try:
        return format(int(str(v), 16), "X")
    except ValueError:
        return str(v).upper()


def can_key(v):
    """v6: CAN ID -> table key. 's400' = 11-bit 0x400, 'x18FEF100' = 29-bit 0x18FEF100.
    The firmware prints 11-bit IDs with 3 hex digits and 29-bit IDs with 8, so the length tells which."""
    h = str(v).strip()
    if h.lower().startswith("0x"):
        h = h[2:]
    n = int(h, 16)
    return f"x{n:08X}" if (len(h) > 3 or n > 0x7FF) else f"s{n:03X}"


def can_label(k):
    """v6: 's400' -> '0x400',  'x18FEF100' -> '0x18FEF100'"""
    return "0x" + k[1:]


def can_sort(k):
    """v6: 11-bit IDs first, then 29-bit, each by number"""
    return (k[0] == "x", int(k[1:], 16))


def can_arrived_text(f):
    """Arrival time of one CAN frame WITHOUT needing GNSS:
    GNSS UTC (shown in IST) when the board had a fix, otherwise the board clock ts_ms."""
    utc = f.get("utc")
    if utc:
        return ist_hms(utc)
    ts = f.get("ts_ms")
    return f"t={ts / 1000:.3f} s" if isinstance(ts, (int, float)) else "--"


def gnss_line_to_json(d):
    """Builds the same JSON the firmware sends, from a GNSS console line (used before JSON lines exist)."""
    fix = d.get("fix") == "1"
    utc = None
    try:
        ds, ts = d["date"], d["time"]
        utc = dt.datetime(2000 + int(ds[4:6]), int(ds[2:4]), int(ds[0:2]),
                          int(ts[0:2]), int(ts[2:4]), int(ts[4:6]), tzinfo=dt.timezone.utc)
    except (KeyError, ValueError, IndexError):
        pass
    return {
        "dev": "board-console",
        "poll": int(num(d.get("poll")) or 0),
        "fix": 1 if fix else 0,
        "lat": num(d.get("lat")) if fix else None,
        "lon": num(d.get("lon")) if fix else None,
        "alt_m": num(d.get("alt")) if fix else None,
        "speed_kmh": num(d.get("kmh")) if fix else None,
        "course_deg": num(d.get("crs")) if fix else None,
        "utc": utc.strftime("%Y-%m-%dT%H:%M:%SZ") if utc else None,
        "ist": utc.astimezone(IST).isoformat() if utc else None,
        "hdop": num(d.get("hdop")),
        "last_update": utc.strftime("%Y-%m-%dT%H:%M:%SZ") if (utc and fix) else None,
    }


# ---- IMU parsing (flexible key names, see the header)
def imu_key(k):
    k = re.sub(r"[^a-z]", "", k.lower())
    for ax in "xyz":
        if k in (f"a{ax}", f"acc{ax}", f"accel{ax}", f"acceleration{ax}", f"accelerometer{ax}",
                 f"{ax}acc", f"{ax}accel", f"xl{ax}", f"lin{ax}"):
            return "a" + ax
        if k in (f"g{ax}", f"gyr{ax}", f"gyro{ax}", f"gyroscope{ax}", f"{ax}gyro", f"w{ax}",
                 f"rate{ax}", f"omega{ax}", f"ar{ax}"):
            return "g" + ax
    if k in ("t", "ts", "tsms", "tms", "timems", "time", "tick", "ms"):
        return "t"
    if k in ("temp", "temperature", "tc", "tempc"):
        return "temp"
    return None


TRIPLE = {"a": "a", "acc": "a", "accel": "a", "acceleration": "a", "accelerometer": "a", "xl": "a",
          "g": "g", "gyr": "g", "gyro": "g", "gyroscope": "g", "w": "g", "rate": "g", "omega": "g"}
IMU_RE = re.compile(r"([A-Za-z_]+)\s*[=:]\s*(-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?"
                    r"(?:\s*,\s*-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?){0,2})")


def parse_imu_text(text):
    """'t=1 ax=0.01 ay=.. az=.. gx=.. gy=.. gz=..' (or acc=x,y,z gyro=x,y,z) -> raw dict, or None"""
    out = {}
    for key, val in IMU_RE.findall(text):
        parts = [p.strip() for p in val.split(",")]
        if len(parts) == 3:
            pre = TRIPLE.get(re.sub(r"[^a-z]", "", key.lower()))
            if pre:
                for ax, p in zip("xyz", parts):
                    out[pre + ax] = float(p)
            continue
        k = imu_key(key)
        if k:
            out[k] = float(parts[0])
    return out if any(k in out for k in ("ax", "ay", "az", "gx", "gy", "gz")) else None


def imu_from_obj(obj, prefix=""):
    """IMU JSON (flat, nested {"acc":{"x":..}} or lists [x,y,z]) -> raw dict"""
    out = {}
    if not isinstance(obj, dict):
        return out
    for k, v in obj.items():
        name = prefix + str(k)
        if isinstance(v, dict):
            out.update(imu_from_obj(v, name))
        elif isinstance(v, (list, tuple)) and len(v) == 3 and all(isinstance(x, (int, float)) for x in v):
            pre = TRIPLE.get(re.sub(r"[^a-z]", "", name.lower()))
            if pre:
                for ax, x in zip("xyz", v):
                    out[pre + ax] = float(x)
        elif isinstance(v, (int, float)) and not isinstance(v, bool):
            key = imu_key(name)
            if key:
                out[key] = float(v)
    return out


# ------------------------------------------------------------------ data sources
class SerialReader(threading.Thread):
    def __init__(self, port, baud, q):
        super().__init__(daemon=True)
        self.port, self.baud, self.q = port, baud, q
        self.stop_flag = threading.Event()

    def run(self):
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.5)
        except Exception as e:  # noqa: BLE001
            self.q.put(("board_err", f"Cannot open {self.port}: {e}"))
            return
        self.q.put(("board_info", f"Opened {self.port} @ {self.baud}"))
        buf = b""
        while not self.stop_flag.is_set():
            try:
                chunk = ser.read(512)
            except Exception as e:  # noqa: BLE001
                self.q.put(("board_err", f"Serial error: {e}"))
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self.q.put(("board_line", raw.decode("ascii", "replace").strip("\r")))
            if len(buf) > 4096:          # garbage without line ends: drop it, keep reading
                buf = b""
        ser.close()
        self.q.put(("board_info", "Serial closed"))

    def stop(self):
        self.stop_flag.set()


class CloudWatcher:
    """MQTT subscriber on the 'cloud' side (GNSS + CAN + IMU topics). Works with paho-mqtt 1.x and 2.x."""

    def __init__(self, host, port, topics, q):
        # dict.fromkeys = remove duplicates (GNSS, CAN and IMU may all use the SAME topic)
        self.host, self.port, self.topics, self.q = host, port, list(dict.fromkeys(t for t in topics if t)), q
        cid = f"dashboard-{random.randint(1000, 9999)}"
        try:
            self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=cid)
        except AttributeError:
            self.client = mqtt.Client(client_id=cid)
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.on_message = self._on_message

    def start(self):
        try:
            self.client.connect_async(self.host, self.port, keepalive=30)
            self.client.loop_start()
            self.q.put(("cloud_info", f"Connecting to {self.host}:{self.port} ..."))
        except Exception as e:  # noqa: BLE001
            self.q.put(("cloud_err", f"Cannot connect: {e}"))

    def stop(self):
        try:
            self.client.disconnect()
            self.client.loop_stop()
        except Exception:  # noqa: BLE001
            pass

    def publish_test(self):
        now = dt.datetime.now(dt.timezone.utc)
        msg = {"dev": "dashboard-test", "poll": -1, "fix": 0, "utc": now.strftime("%Y-%m-%dT%H:%M:%SZ")}
        self.client.publish(self.topics[0], json.dumps(msg, separators=(",", ":")), qos=1)

    def _on_connect(self, client, userdata, flags, rc, *args):
        code = getattr(rc, "value", rc)
        if code == 0:
            for t in self.topics:
                client.subscribe(t, qos=1)
            self.q.put(("cloud_up", "Connected, subscribed to " + ", ".join(self.topics)))
        else:
            self.q.put(("cloud_err", f"Broker refused connection (code {rc})"))

    def _on_disconnect(self, client, userdata, *args):
        self.q.put(("cloud_down", "Disconnected from broker"))

    def _on_message(self, client, userdata, msg):
        self.q.put(("cloud_msg", (msg.topic, msg.payload.decode("utf-8", "replace"))))


class DemoBoard(threading.Thread):
    """Fake board console + cloud for GNSS / NET / MQTT / CAN (1 line set per second)."""

    # v6: (id, frames per second, dlc) - a vehicle-like bus with 11-bit and 29-bit IDs
    DEMO_CAN_IDS = [("0A0", 100, 8), ("0C1", 50, 8), ("120", 50, 6), ("163", 10, 2), ("1A0", 20, 8),
                    ("244", 10, 8), ("2F0", 10, 4), ("316", 20, 8), ("329", 10, 8), ("400", 10, 8),
                    ("401", 10, 4), ("43F", 5, 8), ("545", 2, 8), ("5F0", 1, 8), ("7E8", 0.5, 8),
                    ("18FEF100", 10, 8), ("18FEEE00", 1, 8), ("0CF00400", 20, 8), ("18FF5027", 0.2, 3)]

    def __init__(self, q, topics, no_gps=False, no_can=False, no_net=False, no_imu=False, publish=None):
        super().__init__(daemon=True)
        self.q, self.tg, self.tc, self.ti = q, *topics
        # publish(topic, payload) -> True/False when connected to a REAL broker, None when not connected.
        self.publish = publish
        self.no_gps, self.no_can, self.no_net, self.no_imu = no_gps, no_can, no_net, no_imu
        self.stop_flag = threading.Event()

    def run(self):
        put = lambda line: self.q.put(("board_line", line))  # noqa: E731
        put("# DEMO: SIM7600 GNSS + MQTT + CAN/SD + IMU logger start")
        put("# SD LOG.CSV open")
        put("# SD GNSS.CSV open")
        if self._real() is None:
            self.q.put(("cloud_up", "DEMO broker connected (laptop side, fake - press Connect cloud to send for real)"))
        if self.no_net:
            put("# MQTT SIM not ready (check SIM card)")
        lat, lon, crs = 13.0243620, 77.5874404, 40.0
        poll = pub_ok = pub_err = 0
        last_fix = None
        t0 = time.time()
        rpm, temp = 1500, 40
        while not self.stop_flag.is_set():
            poll += 1
            now = dt.datetime.now(dt.timezone.utc).replace(microsecond=0)
            ms = int((time.time() - t0) * 1000)
            online = not self.no_net
            if poll == 1 or poll % 30 == 0:
                if online:
                    put(f"NET sim=READY csq={random.randint(14, 26)} reg=1 pdp=1 ip=10.45.3.{random.randint(2, 250)}")
                else:
                    put("NET sim=NOT_READY csq=99 reg=0 pdp=0")
                    put(f"MQTT state=DOWN broker=tcp://{BROKER_DEFAULT}:1883 pub_ok=0 pub_err=0 last=1 lost=0")
            fix = (poll > 4) and not self.no_gps
            gps, glo, bds = (random.randint(6, 10), random.randint(2, 5), random.randint(0, 4)) if fix else (0, 0, 0)
            kmh = max(0.0, 20 + random.uniform(-6, 6)) if fix else 0.0
            crs = (crs + random.uniform(-6, 6)) % 360
            if fix:
                step = kmh / 3600 / 111.0
                lat += step * math.cos(math.radians(crs))
                lon += step * math.sin(math.radians(crs))
                last_fix = now
            hdop = round(random.uniform(0.6, 1.6), 1) if fix else None
            gl = f"GNSS poll={poll} fix={int(fix)} mode={3 if fix else 0} sats={gps + glo + bds} gps={gps} glo={glo} bds={bds}"
            if fix:
                gl += (f" lat={lat:.7f} lon={lon:.7f} alt={920 + random.uniform(-4, 4):.1f} kn={kmh / 1.852:.2f}"
                       f" kmh={kmh:.2f} crs={crs:.2f} date={now:%d%m%y} time={now:%H%M%S}"
                       f" pdop={hdop + 0.4:.1f} hdop={hdop:.1f} vdop={hdop + 0.1:.1f}")
            put(gl + " good=1 cmode=15 stage=3 starts=1")

            if online and fix and poll % 5 == 0:   # GNSS publish every 5 s
                msg = {"dev": "s32k312-01", "poll": poll, "fix": 1,
                       "utc": now.strftime("%Y-%m-%dT%H:%M:%SZ"), "ist": now.astimezone(IST).isoformat(),
                       "lat": round(lat, 6), "lon": round(lon, 6), "alt_m": 920.5, "speed_kmh": round(kmh, 1),
                       "course_deg": round(crs, 2), "hdop": hdop, "upd": 0,
                       "last_update": last_fix.strftime("%Y-%m-%dT%H:%M:%SZ")}
                payload = json.dumps(msg, separators=(",", ":"))
                put("JSON " + payload)
                ok = self._send(self.tg, payload)
                pub_ok += ok
                pub_err += not ok
                put(f"PUB poll={poll} res={0 if ok else 1}")
                put(f"MQTT state=CONNECTED broker=tcp://{BROKER_DEFAULT}:1883 pub_ok={pub_ok} pub_err={pub_err}"
                    f" last={0 if ok else 1} lost=0")

            if online and not self.no_can and poll % 5 == 2:     # CAN sample every 5 s (v6: many IDs, like a vehicle)
                rpm = max(800, rpm + random.randint(-150, 150))
                temp = min(95, temp + random.choice([0, 0, 1]))
                utc_s = now.strftime("%Y-%m-%dT%H:%M:%SZ") if fix else ""
                frames = []
                for cid, hz, dlc in self.DEMO_CAN_IDS:
                    if hz < 1 and random.random() < 0.4:  # slow IDs are not in every 5 s sample
                        continue
                    if cid == "400":
                        b = [rpm >> 8, rpm & 255, temp, 0, 0, 0, 0, poll & 255]
                    else:
                        seed = int(cid, 16)
                        b = [(seed >> (i % 4 * 8)) & 255 for i in range(dlc)]
                        if random.random() < 0.3 and dlc:  # some IDs change their data now and then
                            b[-1] = random.randint(0, 255)
                    frames.append({"ts_ms": ms - random.randint(1, int(1000 / max(hz, 0.2))), "id": cid, "dlc": dlc,
                                   "cnt": max(1, int(hz * 5) + random.randint(-1, 1)),
                                   "data": " ".join(f"{x:02X}" for x in b[:dlc])})
                cmsg = {"dev": "s32k312-01", "type": "can", "poll": poll, "time_ms": ms, "utc": utc_s,
                        "ids": len(self.DEMO_CAN_IDS), "frames": frames, "n": len(frames), "more": 0}
                cpay = json.dumps(cmsg, separators=(",", ":"))
                put("CANJSON " + cpay)
                ok = self._send(self.tc, cpay)
                put(f"PUBCAN poll={poll} res={0 if ok else 1}")

            if online and not self.no_imu and poll % 2 == 0:     # IMU summary to the cloud every 2 s
                ipay = json.dumps({"dev": "s32k312-01", "poll": poll, "t": ms,
                                   "ax": round(random.uniform(-0.05, 0.05), 3), "ay": round(random.uniform(-0.05, 0.05), 3),
                                   "az": round(1 + random.uniform(-0.02, 0.02), 3), "gx": round(random.uniform(-2, 2), 2),
                                   "gy": round(random.uniform(-2, 2), 2), "gz": round(random.uniform(-2, 2), 2)},
                                  separators=(",", ":"))
                ok = self._send(self.ti, ipay)
                put(f"PUBIMU poll={poll} res={0 if ok else 1}")
            time.sleep(1.0)

    def _real(self):
        """None = no real broker connected, otherwise the publish function"""
        return self.publish

    def _send(self, topic, payload):
        """Sends one demo payload. Connected to a real broker -> published there for real
        (it comes back to this dashboard through the subscription, like it would from the board).
        Not connected -> fake loopback inside this program only. Returns True if it went out OK."""
        res = self.publish(topic, payload) if self.publish else None
        if res is not None:
            return res
        ok = random.random() > 0.05
        if ok:
            self.q.put(("cloud_msg", (topic, payload)))
        return ok

    def stop(self):
        self.stop_flag.set()


class DemoImu(threading.Thread):
    """Fake IMU console lines at 25 Hz (separate thread: IMU runs on its own, like on the board)."""

    def __init__(self, q):
        super().__init__(daemon=True)
        self.q = q
        self.stop_flag = threading.Event()

    def run(self):
        t0 = time.time()
        while not self.stop_flag.is_set():
            t = time.time() - t0
            roll, pitch = math.radians(12 * math.sin(t / 3)), math.radians(8 * math.sin(t / 5))
            bump = 0.6 if (int(t) % 15 == 7 and (t % 1) < 0.15) else 0.0     # a "pothole" every 15 s
            ax = -math.sin(pitch) + random.gauss(0, 0.01)
            ay = math.sin(roll) * math.cos(pitch) + random.gauss(0, 0.01)
            az = math.cos(roll) * math.cos(pitch) + random.gauss(0, 0.01) + bump
            gx = 12 * math.cos(t / 3) * (1 / 3) * 57.3 / 10 + random.gauss(0, 0.3)
            gy = 8 * math.cos(t / 5) * (1 / 5) * 57.3 / 10 + random.gauss(0, 0.3)
            gz = random.gauss(0, 0.3) + (40 if bump else 0)
            self.q.put(("board_line", f"IMU t={int(t * 1000)} ax={ax:.4f} ay={ay:.4f} az={az:.4f} "
                                      f"gx={gx:.2f} gy={gy:.2f} gz={gz:.2f}"))
            time.sleep(0.04)

    def stop(self):
        self.stop_flag.set()


# ------------------------------------------------------------------ widgets
class Stage(tk.Frame):
    """One pipeline light. Reports every colour change to on_change (-> Timeline)."""

    def __init__(self, parent, key, name, on_change, small=False):
        super().__init__(parent, bg=GREY, padx=8, pady=2 if small else 6)
        self.key, self.color, self.on_change = key, GREY, on_change
        self.l1 = tk.Label(self, text=name, bg=GREY, fg="white", font=(UI, 9, "bold"), anchor="w")
        self.l1.pack(fill="x")
        self.l2 = tk.Label(self, text="--", bg=GREY, fg="white", font=(UI, 8), anchor="w",
                           justify="left", wraplength=135 if small else 120)
        self.l2.pack(fill="x")

    def set(self, color, text):
        if color != self.color:
            old, self.color = self.color, color
            for w in (self, self.l1, self.l2):
                w.config(bg=color)
            self.on_change(self.key, old, color, text)
        if self.l2.cget("text") != text:
            self.l2.config(text=text)


class Card(tk.Frame):
    def __init__(self, parent, title, accent):
        super().__init__(parent, bg=CARD_BG, highlightthickness=1, highlightbackground=BORDER)
        self.head = tk.Frame(self, bg=CARD_BG)
        self.head.pack(fill="x", padx=10, pady=(8, 4))
        tk.Frame(self.head, bg=accent, width=4, height=20).pack(side="left", padx=(0, 7))
        tk.Label(self.head, text=title, font=(UI, 12, "bold"), bg=CARD_BG, fg=TEXT).pack(side="left")
        self.chip = tk.Label(self.head, text="--", font=(UI, 8, "bold"), bg=GREY, fg="white", padx=8, pady=1)
        self.chip.pack(side="right")
        self.body = tk.Frame(self, bg=CARD_BG)
        self.body.pack(fill="both", expand=True, padx=10, pady=(0, 8))

    def set_chip(self, color, text):
        self.chip.config(bg=color, text=text)


class Stat(tk.Frame):
    def __init__(self, parent, caption, big=False, width=None):
        super().__init__(parent, bg=CARD_BG)
        tk.Label(self, text=caption.upper(), font=(UI, 7, "bold"), fg=MUTED, bg=CARD_BG).pack(anchor="w")
        self.v = tk.Label(self, text="--", font=(UI, 15 if big else 11, "bold"), fg=TEXT, bg=CARD_BG,
                          anchor="w", width=width)
        self.v.pack(anchor="w")
        self.s = tk.Label(self, text="", font=(UI, 8), fg=MUTED, bg=CARD_BG, anchor="w")
        self.s.pack(anchor="w")

    def set(self, value, sub="", color=TEXT):
        if self.v.cget("text") != value or self.v.cget("fg") != color:
            self.v.config(text=value, fg=color)
        if self.s.cget("text") != sub:
            self.s.config(text=sub)


class AxisBar(tk.Frame):
    """Centre-zero bar: X / Y / Z value of accel or gyro."""

    def __init__(self, parent, axis, rng, fmt):
        super().__init__(parent, bg=CARD_BG)
        self.color, self.rng, self.fmt, self.value = AX_COL[axis], rng, fmt, None
        tk.Label(self, text=axis.upper(), width=2, font=(UI, 10, "bold"), fg=self.color, bg=CARD_BG).pack(side="left")
        self.c = tk.Canvas(self, width=120, height=16, bg="#eef1f5", highlightthickness=0)
        self.c.pack(side="left", fill="x", expand=True)
        self.val = tk.Label(self, text="--", width=10, anchor="e", font=(MONO, 10), bg=CARD_BG, fg=TEXT)
        self.val.pack(side="left")
        self.bar = self.c.create_rectangle(0, 2, 0, 14, fill=self.color, width=0)
        self.mid = self.c.create_line(0, 0, 0, 16, fill="#9aa3ad")
        self.c.bind("<Configure>", lambda e: self._draw())

    def set(self, v):
        self.value = v
        self.val.config(text="--" if v is None else self.fmt.format(v))
        self._draw()

    def _draw(self):
        w = max(int(self.c.winfo_width() or 0), 10)
        mid = w / 2
        self.c.coords(self.mid, mid, 0, mid, 16)
        if self.value is None:
            self.c.coords(self.bar, mid, 2, mid, 14)
            return
        f = max(-1.0, min(1.0, self.value / self.rng))
        x = mid + f * (mid - 2)
        self.c.coords(self.bar, min(mid, x), 2, max(mid, x), 14)
        self.c.itemconfig(self.bar, fill=self.color if abs(self.value) <= self.rng else RED)


class Sparkline(tk.Canvas):
    """Rolling chart of X/Y/Z for the last span_s seconds."""

    def __init__(self, parent, title, unit, span_s=IMU_CHART_S, height=96):
        super().__init__(parent, height=height, width=200, bg="#fbfcfd",
                         highlightthickness=1, highlightbackground=BORDER)
        self.span, self.unit = span_s, unit
        self.zero = self.create_line(0, 0, 0, 0, fill="#d0d5db", dash=(2, 2))
        self.lines = [self.create_line(0, 0, 0, 0, fill=AX_COL[a], width=1.5) for a in "xyz"]
        self.create_text(6, 4, anchor="nw", text=title, font=(UI, 8, "bold"), fill=MUTED)
        self.rng_txt = self.create_text(0, 4, anchor="ne", text="", font=(UI, 8), fill=MUTED)

    def draw(self, data, now):
        w, h = int(self.winfo_width() or 0), int(self.winfo_height() or 0)
        if w < 30 or h < 30:
            return
        pts = [(t, v) for t, v in data if now - t <= self.span]
        self.coords(self.zero, 0, h / 2, w, h / 2)
        self.coords(self.rng_txt, w - 6, 4)
        if len(pts) < 2:
            for ln in self.lines:
                self.coords(ln, 0, 0, 0, 0)
            self.itemconfig(self.rng_txt, text="no data")
            return
        step = max(1, len(pts) // w)
        pts = pts[::step]
        m = max(max(abs(c) for _, v in pts for c in v), 1e-6) * 1.15
        for i, ln in enumerate(self.lines):
            flat = []
            for t, v in pts:
                flat += [w - (now - t) / self.span * w, h / 2 - (v[i] / m) * (h / 2 - 14)]
            self.coords(ln, *flat)
        self.itemconfig(self.rng_txt, text=f"±{m:.2f} {self.unit}")


# ------------------------------------------------------------------ main window
class Dashboard(tk.Tk):
    def __init__(self, args):
        super().__init__()
        self.title("S32K312 + SIM7600G-H  |  GNSS + CAN + IMU -> SD + 4G -> MQTT pipeline dashboard")
        self.geometry("1500x980")
        self.minsize(1280, 860)
        self.configure(bg=BG)
        self.args = args
        self.q = queue.Queue()
        self.reader = self.cloud = None
        self.demos = []
        self.can_ids = [can_key(x) for x in args.can_ids.split(",") if x.strip()]   # v6: optional watch list
        self.err_t = {}                                      # section -> last time an error was logged

        # ---- board-side state (one block per component, nothing shared)
        self.t_board = None
        self.gnss, self.t_gnss = {}, None
        self.board_json, self.t_board_json = None, None
        self.net, self.t_net = {}, None
        self.mq, self.t_mq = {}, None
        self.sd = {"LOG.CSV": None, "CAN.CSV": None}        # v5: main.c v13 writes LOG.CSV + CAN.CSV
        self.pub = {s: {"last": None, "t": None, "ok": 0, "err": 0, "polls": []} for s in STREAMS}
        # ---- CAN
        self.can_sample, self.t_can_sample, self.can_src = None, None, ""
        self.can_known = {}                                 # v6: key -> {"samples", "t", "changed"} of every ID seen
        self.can_prev = {}
        self.can_last_sample_key = None
        self.can_rows, self.t_can_rows = [], None           # v5: CANROW lines of the sample being collected
        self.can_st, self.t_can_st = {}, None               # v5: last CANST line
        self.can_n = 0                                      # v5: CAN samples read from the board console
        self.t_canjson = None                               # v5.1: last CANJSON line from the board
        # ---- IMU
        self.imu, self.t_imu, self.imu_src = None, None, ""
        self.imu_acc_hist = collections.deque(maxlen=3000)  # (t, (ax, ay, az)) in g
        self.imu_gyro_hist = collections.deque(maxlen=3000)  # (t, (gx, gy, gz)) in deg/s
        self.imu_times = collections.deque(maxlen=400)       # arrival times, for the rate
        self.imu_prev_raw, self.imu_same, self.imu_zero = None, 0, 0
        self.imu_acc_unit = args.imu_acc_unit               # 'auto' until the first sample
        self.imu_unit_note = ""
        self.t_imu_console = 0.0
        # ---- cloud
        self.cloud_state = "off"
        self.cloud_t = {s: None for s in STREAMS}
        self.cloud_n = {s: 0 for s in STREAMS}
        self.received = {s: set() for s in STREAMS}
        self.cloud_json = None
        self.latency = None
        # ---- CSV
        self.csv = None                                     # (file, writer) of the one CSV log

        self._styles()
        self._build_toolbar(args)
        self._build_pipeline()
        self._build_cards()
        self._build_bottom()

        self.after(50, self._drain)
        self.after(1000, self._tick)
        self.after(100, self._tick_imu)
        if args.broker:
            self._toggle_cloud()                            # real broker first, so the demo publishes to it
        if args.demo or args.demo_no_gps or args.demo_no_can or args.demo_no_imu or args.demo_no_net:
            self.after(200, self._start_demo)
        elif args.port:
            self.port_var.set(args.port)
            self._toggle_serial()

    # ================================================================ layout
    def _styles(self):
        st = ttk.Style(self)
        try:
            st.theme_use("clam")
        except tk.TclError:
            pass
        st.configure("TFrame", background=BG)
        st.configure("Bar.TFrame", background="#ffffff")
        st.configure("Bar.TLabel", background="#ffffff", font=(UI, 9))
        st.configure("BarB.TLabel", background="#ffffff", font=(UI, 9, "bold"), foreground=TEXT)
        st.configure("TButton", font=(UI, 9), padding=(8, 3))
        st.configure("Treeview", font=(MONO, 10), rowheight=24, background=CARD_BG, fieldbackground=CARD_BG)
        st.configure("Treeview.Heading", font=(UI, 8, "bold"), foreground=MUTED)
        st.configure("TNotebook", background=BG, borderwidth=0)
        st.configure("TNotebook.Tab", font=(UI, 9), padding=(12, 4))

    def _build_toolbar(self, args):
        bar = ttk.Frame(self, style="Bar.TFrame", padding=(10, 6))
        bar.pack(fill="x")
        r1 = ttk.Frame(bar, style="Bar.TFrame")
        r1.pack(fill="x")
        ttk.Label(r1, text="BOARD", style="BarB.TLabel").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(r1, textvariable=self.port_var, width=9)
        self.port_box.pack(side="left", padx=(6, 2))
        ttk.Button(r1, text="⟳", width=3, command=self._refresh_ports).pack(side="left")
        ttk.Label(r1, text="Baud", style="Bar.TLabel").pack(side="left", padx=(8, 2))
        self.baud_var = tk.StringVar(value=str(args.baud))
        ttk.Entry(r1, textvariable=self.baud_var, width=8).pack(side="left")
        self.ser_btn = ttk.Button(r1, text="Connect board", command=self._toggle_serial)
        self.ser_btn.pack(side="left", padx=6)
        ttk.Separator(r1, orient="vertical").pack(side="left", fill="y", padx=10)
        ttk.Label(r1, text="CLOUD", style="BarB.TLabel").pack(side="left")
        self.broker_var = tk.StringVar(value=args.broker or BROKER_DEFAULT)
        ttk.Entry(r1, textvariable=self.broker_var, width=22).pack(side="left", padx=(6, 2))
        self.bport_var = tk.StringVar(value=str(args.broker_port))
        ttk.Entry(r1, textvariable=self.bport_var, width=6).pack(side="left", padx=2)
        self.cloud_btn = ttk.Button(r1, text="Connect cloud", command=self._toggle_cloud)
        self.cloud_btn.pack(side="left", padx=6)
        ttk.Separator(r1, orient="vertical").pack(side="left", fill="y", padx=10)
        ttk.Button(r1, text="Demo", command=self._start_demo).pack(side="left", padx=2)
        ttk.Button(r1, text="Test msg", command=self._send_test).pack(side="left", padx=2)
        ttk.Button(r1, text="Map", command=self._open_map).pack(side="left", padx=2)
        self.log_btn = ttk.Button(r1, text="● Start CSV log", command=self._toggle_log)
        self.log_btn.pack(side="left", padx=2)
        self.clock = ttk.Label(r1, text="", style="BarB.TLabel")
        self.clock.pack(side="right")

        r2 = ttk.Frame(bar, style="Bar.TFrame")
        r2.pack(fill="x", pady=(4, 0))
        ttk.Label(r2, text="Topics   GNSS", style="Bar.TLabel").pack(side="left")
        self.topic_var = tk.StringVar(value=args.topic)
        ttk.Entry(r2, textvariable=self.topic_var, width=26).pack(side="left", padx=(4, 10))
        ttk.Label(r2, text="CAN", style="Bar.TLabel").pack(side="left")
        self.ctopic_var = tk.StringVar(value=args.can_topic)
        ttk.Entry(r2, textvariable=self.ctopic_var, width=26).pack(side="left", padx=(4, 10))
        ttk.Label(r2, text="IMU", style="Bar.TLabel").pack(side="left")
        self.itopic_var = tk.StringVar(value=args.imu_topic)
        ttk.Entry(r2, textvariable=self.itopic_var, width=26).pack(side="left", padx=(4, 10))
        ttk.Label(r2, text="(changes apply on the next Connect cloud)", style="Bar.TLabel",
                  foreground=MUTED).pack(side="left")
        self._refresh_ports()

    def _build_pipeline(self):
        outer = tk.Frame(self, bg=BG)
        outer.pack(fill="x", padx=10, pady=(8, 0))
        tk.Label(outer, text="PIPELINE   ·   each sensor runs its own path: follow a row left to right to see where it stops",
                 font=(UI, 9, "bold"), fg=MUTED, bg=BG).pack(anchor="w")
        g = tk.Frame(outer, bg=BG)
        g.pack(fill="x", pady=(4, 0))
        self.st = {}

        def big(col, key, name):
            s = Stage(g, key, name, self._timeline_change)
            s.grid(row=0, column=col, rowspan=3, sticky="nsew", padx=1)
            self.st[key] = s

        def small(col, row, key, name):
            s = Stage(g, key, name, self._timeline_change, small=True)
            s.grid(row=row, column=col, sticky="nsew", padx=1, pady=1)
            self.st[key] = s

        def arrow(col):
            tk.Label(g, text="›", font=(UI, 16, "bold"), fg="#9aa3ad", bg=BG).grid(row=0, column=col, rowspan=3)

        big(0, "board", "Board link")
        arrow(1)
        small(2, 0, "gnss", "GNSS fix")
        small(2, 1, "can", "CAN bus")
        small(2, 2, "imu", "IMU")
        arrow(3)
        big(4, "sd", "SD card")
        arrow(5)
        big(6, "cell", "4G network")
        arrow(7)
        big(8, "mqtt", "MQTT")
        arrow(9)
        small(10, 0, "pub_gnss", "Publish GNSS")
        small(10, 1, "pub_can", "Publish CAN")
        small(10, 2, "pub_imu", "Publish IMU")
        arrow(11)
        small(12, 0, "cloud_gnss", "Cloud GNSS")
        small(12, 1, "cloud_can", "Cloud CAN")
        small(12, 2, "cloud_imu", "Cloud IMU")
        for c in (0, 2, 4, 6, 8, 10, 12):
            g.columnconfigure(c, weight=2 if c in (2, 10, 12) else 1, uniform="st" if c not in (2, 10, 12) else None)

    def _build_cards(self):
        row = tk.Frame(self, bg=BG)
        row.pack(fill="x", padx=10, pady=(10, 0))
        for i, w in enumerate((3, 3, 4)):
            row.columnconfigure(i, weight=w, uniform="cards")
        row.rowconfigure(0, weight=1)

        # ---- GNSS
        c = Card(row, "GNSS", ACCENT["gnss"])
        c.grid(row=0, column=0, sticky="nsew", padx=(0, 5))
        self.card_gnss = c
        self.g_pos = Stat(c.body, "Position", big=True)
        self.g_pos.grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 6))
        self.gs = {}
        for i, (k, t) in enumerate((("alt", "Altitude"), ("spd", "Speed"), ("crs", "Heading"), ("sats", "Satellites"),
                                    ("hdop", "HDOP / quality"), ("mode", "Fix type"), ("time", "Time (IST)"),
                                    ("last", "Last fix"))):
            s = Stat(c.body, t, width=13)
            s.grid(row=1 + i // 2, column=i % 2, sticky="w", pady=2, padx=(0, 12))
            self.gs[k] = s

        # ---- CAN (v6: one row per ID seen on the bus, added automatically, sorted by ID)
        c = Card(row, "CAN bus · all IDs", ACCENT["can"])
        c.grid(row=0, column=1, sticky="nsew", padx=5)
        self.card_can = c
        cols = ("id", "dlc", "data", "cnt", "age", "chg")
        heads = {"id": "ID", "dlc": "DLC", "data": "DATA (hex)", "cnt": "RATE", "age": "AGE", "chg": "Δ"}
        widths = {"id": 76, "dlc": 30, "data": 175, "cnt": 56, "age": 44, "chg": 20}
        ttk.Style(self).configure("CAN.Treeview", font=(MONO, 9), rowheight=20)
        tf = tk.Frame(c.body, bg=CARD_BG)
        tf.pack(fill="both", expand=True)
        self.can_tree = ttk.Treeview(tf, columns=cols, show="headings", height=9, style="CAN.Treeview")
        for k in cols:
            self.can_tree.heading(k, text=heads[k])
            self.can_tree.column(k, width=widths[k], minwidth=widths[k], stretch=(k == "data"),
                                 anchor="w" if k in ("data", "id") else "center")
        self.can_tree.tag_configure("changed", background="#fff3c4")
        self.can_tree.tag_configure("missing", foreground="#a0a8b2")
        csb = ttk.Scrollbar(tf, command=self.can_tree.yview)
        self.can_tree.config(yscrollcommand=csb.set)
        csb.pack(side="right", fill="y")
        self.can_tree.pack(side="left", fill="both", expand=True)
        for cid in self.can_ids:                            # watch list IDs are shown from the start
            self._can_row(cid)
        cf = tk.Frame(c.body, bg=CARD_BG)
        cf.pack(fill="x", pady=(6, 0))
        self.c_sample = Stat(cf, "Last sample")
        self.c_sample.pack(side="left", padx=(0, 14))
        self.c_seen = Stat(cf, "IDs seen")
        self.c_seen.pack(side="left", padx=(0, 14))
        self.c_src = Stat(cf, "Source")
        self.c_src.pack(side="left")
        tk.Label(c.body, text="RATE = frames per second of that ID  ·  AGE = frame age at the sample  ·  "
                              "Δ = data changed  ·  grey = not in the last sample",
                 font=(UI, 8), fg=MUTED, bg=CARD_BG, wraplength=420, justify="left").pack(anchor="w", pady=(4, 0))

        # ---- IMU
        c = Card(row, "IMU", ACCENT["imu"])
        c.grid(row=0, column=2, sticky="nsew", padx=(5, 0))
        self.card_imu = c
        b = c.body
        b.columnconfigure(0, weight=1)
        b.columnconfigure(1, weight=1)
        left = tk.Frame(b, bg=CARD_BG)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        right = tk.Frame(b, bg=CARD_BG)
        right.grid(row=0, column=1, sticky="nsew")
        tk.Label(left, text="ACCELERATION (g)", font=(UI, 7, "bold"), fg=MUTED, bg=CARD_BG).pack(anchor="w")
        self.acc_bars = {a: AxisBar(left, a, IMU_ACC_RANGE_G, "{:+.3f} g") for a in "xyz"}
        for w in self.acc_bars.values():
            w.pack(fill="x", pady=1)
        tk.Label(left, text="GYROSCOPE (°/s)", font=(UI, 7, "bold"), fg=MUTED, bg=CARD_BG).pack(anchor="w", pady=(8, 0))
        self.gyro_bars = {a: AxisBar(left, a, IMU_GYRO_RANGE_DPS, "{:+.1f} °/s") for a in "xyz"}
        for w in self.gyro_bars.values():
            w.pack(fill="x", pady=1)
        self.acc_chart = Sparkline(right, f"Accel, last {IMU_CHART_S} s", "g")
        self.acc_chart.pack(fill="both", expand=True, pady=(0, 4))
        self.gyro_chart = Sparkline(right, f"Gyro, last {IMU_CHART_S} s", "°/s")
        self.gyro_chart.pack(fill="both", expand=True)
        st = tk.Frame(b, bg=CARD_BG)
        st.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(8, 0))
        self.im = {}
        for k, t in (("mag", "|a| total"), ("roll", "Roll"), ("pitch", "Pitch"), ("rate", "Data rate"),
                     ("seen", "Last sample")):
            s = Stat(st, t, width=8)
            s.pack(side="left", padx=(0, 14))
            self.im[k] = s
        self.imu_note = tk.Label(b, text="roll / pitch come from gravity, so they are only true while not accelerating",
                                 font=(UI, 8), fg=MUTED, bg=CARD_BG)
        self.imu_note.grid(row=2, column=0, columnspan=2, sticky="w", pady=(4, 0))

    def _build_bottom(self):
        row = tk.Frame(self, bg=BG)
        row.pack(fill="both", expand=True, padx=10, pady=10)
        row.columnconfigure(0, weight=3, uniform="b")
        row.columnconfigure(1, weight=7, uniform="b")
        row.rowconfigure(0, weight=1)

        # ---- network + delivery
        c = Card(row, "4G · MQTT · delivery", ACCENT["net"])
        c.grid(row=0, column=0, sticky="nsew", padx=(0, 5))
        self.card_net = c
        g = tk.Frame(c.body, bg=CARD_BG)
        g.pack(fill="x")
        self.ns = {}
        for i, (k, t) in enumerate((("signal", "Signal"), ("sim", "SIM / network"), ("ip", "Mobile IP"),
                                    ("mqtt", "MQTT"), ("sd", "SD card files"), ("delay", "Delay GNSS -> cloud"))):
            s = Stat(g, t, width=16)
            s.grid(row=i // 2, column=i % 2, sticky="w", pady=2, padx=(0, 10))
            self.ns[k] = s
        tk.Label(c.body, text="PER STREAM", font=(UI, 7, "bold"), fg=MUTED, bg=CARD_BG).pack(anchor="w", pady=(8, 2))
        cols = ("s", "pub", "cloud", "deliv")
        self.del_tree = ttk.Treeview(c.body, columns=cols, show="headings", height=3)
        for k, t, w in (("s", "STREAM", 60), ("pub", "BOARD SENT ok/fail", 120), ("cloud", "CLOUD GOT", 95),
                        ("deliv", "DELIVERED", 85)):
            self.del_tree.heading(k, text=t)
            self.del_tree.column(k, width=w, minwidth=w, anchor="center")
        for s in STREAMS:
            self.del_tree.insert("", "end", iid=s, values=(s.upper(), "--", "--", "--"))
        self.del_tree.pack(fill="x")

        # ---- tabs
        nb = ttk.Notebook(row)
        nb.grid(row=0, column=1, sticky="nsew", padx=(5, 0))
        tl = ttk.Frame(nb)
        nb.add(tl, text="Timeline (what happened when)")
        cols = ("time", "part", "state", "detail")
        self.tl = ttk.Treeview(tl, columns=cols, show="headings")
        for k, t, w in (("time", "TIME (IST)", 90), ("part", "PART", 110), ("state", "CHANGE", 140),
                        ("detail", "DETAIL", 520)):
            self.tl.heading(k, text=t)
            self.tl.column(k, width=w, minwidth=60, anchor="w", stretch=(k == "detail"))
        self.tl.configure(style="TL.Treeview")
        ttk.Style(self).configure("TL.Treeview", font=(UI, 9), rowheight=22)
        for col, tag in ((GREEN, "g"), (ORANGE, "o"), (RED, "r"), (GREY, "n"), (TEXT, "i")):
            self.tl.tag_configure(tag, foreground=col)
        sb = ttk.Scrollbar(tl, command=self.tl.yview)
        self.tl.config(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.tl.pack(fill="both", expand=True)
        self.board_log = self._make_log(nb, "Board console")
        self.cloud_log = self._make_log(nb, "Cloud messages")
        self.json_view = self._make_log(nb, "Last JSON (GNSS · CAN · IMU)")
        self.last_json = {"gnss": None, "can": None, "imu": None}

    def _make_log(self, nb, title):
        frame = ttk.Frame(nb)
        txt = tk.Text(frame, height=7, font=(MONO, 9), wrap="none", bg="#fbfcfd", relief="flat")
        sb = ttk.Scrollbar(frame, command=txt.yview)
        txt.config(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        txt.pack(fill="both", expand=True)
        nb.add(frame, text=title)
        return txt

    # ================================================================ timeline
    PART_NAMES = {"board": "Board link", "gnss": "GNSS", "can": "CAN", "imu": "IMU", "sd": "SD card",
                  "cell": "4G network", "mqtt": "MQTT", "pub_gnss": "Publish GNSS", "pub_can": "Publish CAN",
                  "pub_imu": "Publish IMU", "cloud_gnss": "Cloud GNSS", "cloud_can": "Cloud CAN",
                  "cloud_imu": "Cloud IMU"}
    COLOR_WORD = {GREEN: ("OK", "g"), ORANGE: ("WARNING", "o"), RED: ("FAULT", "r"), GREY: ("idle", "n")}

    def _timeline(self, part, state, detail, tag="i"):
        try:
            self.tl.insert("", 0, values=(dt.datetime.now(IST).strftime("%H:%M:%S"), part, state, detail), tags=(tag,))
            kids = self.tl.get_children()
            if len(kids) > 600:
                for k in kids[600:]:
                    self.tl.delete(k)
        except Exception:  # noqa: BLE001
            pass

    def _timeline_change(self, key, old, new, text):
        w_old = self.COLOR_WORD.get(old, ("?", "i"))[0]
        w_new, tag = self.COLOR_WORD.get(new, ("?", "i"))
        self._timeline(self.PART_NAMES.get(key, key), f"{w_old} → {w_new}", text, tag)

    def _safe(self, section, fn, *a):
        """Runs one section on its own. An error is shown in the Timeline (max once per 10 s per section)
        and does NOT stop any other section."""
        try:
            fn(*a)
        except Exception as e:  # noqa: BLE001
            now = time.time()
            if now - self.err_t.get(section, 0) > 10:
                self.err_t[section] = now
                self._timeline("dashboard", f"error in {section}", repr(e)[:200], "r")

    # ================================================================ connections
    def _refresh_ports(self):
        if serial is None:
            self.port_box["values"] = ["pip install pyserial"]
            return
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_box["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def _stop_demo(self):
        for d in self.demos:
            d.stop()
        self.demos = []

    def _toggle_serial(self):
        self._stop_demo()
        if self.reader is not None:
            self.reader.stop()
            self.reader = None
            self.ser_btn.config(text="Connect board")
            self.t_board = None
            return
        if serial is None:
            self._log(self.board_log, "! pyserial missing: pip install pyserial")
            return
        try:
            baud = int(self.baud_var.get())
        except ValueError:
            baud = BAUD_DEFAULT
        self.reader = SerialReader(self.port_var.get().strip(), baud, self.q)
        self.reader.start()
        self.ser_btn.config(text="Disconnect board")

    def _topics(self):
        return [self.topic_var.get().strip(), self.ctopic_var.get().strip(), self.itopic_var.get().strip()]

    def _toggle_cloud(self):
        if self.cloud is not None:
            self.cloud.stop()
            self.cloud = None
            self.cloud_state = "off"
            self.cloud_btn.config(text="Connect cloud")
            return
        if mqtt is None:
            self._log(self.cloud_log, "! paho-mqtt missing: pip install paho-mqtt")
            return
        try:
            port = int(self.bport_var.get())
        except ValueError:
            port = PORT_DEFAULT
        self.cloud = CloudWatcher(self.broker_var.get().strip(), port, self._topics(), self.q)
        self.cloud_state = "connecting"
        self.cloud.start()
        self.cloud_btn.config(text="Disconnect cloud")

    def _start_demo(self):
        if self.reader is not None:
            self._toggle_serial()
        self._stop_demo()
        a = self.args
        self.demos = [DemoBoard(self.q, self._topics(), a.demo_no_gps, a.demo_no_can, a.demo_no_net, a.demo_no_imu,
                                publish=self._demo_publish)]
        if not a.demo_no_imu:
            self.demos.append(DemoImu(self.q))
        for d in self.demos:
            d.start()
        off = [n for n, f in (("GNSS", a.demo_no_gps), ("CAN", a.demo_no_can), ("IMU", a.demo_no_imu),
                              ("4G/MQTT", a.demo_no_net)) if f]
        self._timeline("dashboard", "demo started", "broken on purpose: " + (", ".join(off) if off else "nothing"))
        if self.cloud is not None and self.cloud_state == "up":
            self._timeline("dashboard", "demo -> REAL broker",
                           f"publishing to {self.broker_var.get().strip()} on " + ", ".join(dict.fromkeys(self._topics())), "g")
        else:
            self._timeline("dashboard", "demo -> fake cloud",
                           "not connected to a broker: press Connect cloud, demo data then goes out for real", "o")

    def _demo_publish(self, topic, payload):
        """Called from the demo thread. None = no real broker, else True/False = publish accepted or not."""
        c = self.cloud
        if c is None or self.cloud_state != "up" or not topic:
            return None
        try:
            info = c.client.publish(topic, payload, qos=1)
            return info.rc == 0
        except Exception:  # noqa: BLE001
            return False

    def _send_test(self):
        if self.cloud is None or self.cloud_state != "up":
            self._log(self.cloud_log, "! connect to the cloud broker first")
            return
        self.cloud.publish_test()
        self._log(self.cloud_log, "* test message sent - it should come back below within a second")

    # ================================================================ incoming
    def _drain(self):
        n = 0
        try:
            while n < 600:                                  # keep the window responsive under a flood
                kind, payload = self.q.get_nowait()
                n += 1
                self._safe(f"message '{kind}'", self._handle, kind, payload)
        except queue.Empty:
            pass
        self.after(50, self._drain)

    def _handle(self, kind, payload):
        if kind == "board_line":
            self._board_line(payload)
        elif kind in ("board_info", "board_err"):
            self._log(self.board_log, ("! " if kind == "board_err" else "* ") + payload)
            self._timeline("serial", "error" if kind == "board_err" else "info", payload,
                           "r" if kind == "board_err" else "i")
            if kind == "board_err":
                self.reader = None
                self.ser_btn.config(text="Connect board")
        elif kind == "cloud_msg":
            self._cloud_msg(*payload)
        elif kind in ("cloud_up", "cloud_down", "cloud_err", "cloud_info"):
            if kind == "cloud_up":
                self.cloud_state = "up"
            elif kind == "cloud_down" and self.cloud_state != "off":
                self.cloud_state = "connecting"
            elif kind == "cloud_err":
                self.cloud_state = "error"
            self._log(self.cloud_log, ("! " if kind == "cloud_err" else "* ") + payload)
            self._timeline("cloud broker", kind.replace("cloud_", ""), payload,
                           {"cloud_up": "g", "cloud_err": "r", "cloud_down": "o"}.get(kind, "i"))

    def _board_line(self, line):
        line = line.strip()
        if not line:
            return
        now = time.time()
        self.t_board = now
        tag, _, rest = line.partition(" ")
        tag_u = tag.rstrip(":").upper()
        if tag_u in ("IMU", "IMUJSON"):
            # IMU can come 25-100x per second: only 1 line per second goes to the console view
            if now - self.t_imu_console >= 1.0:
                self.t_imu_console = now
                self._log(self.board_log, line + "   (IMU: 1 line/s shown)")
            if tag_u == "IMU":
                raw = parse_imu_text(rest)
            else:
                raw = imu_from_obj(json.loads(rest))
                self.last_json["imu"] = rest
            if raw:
                self._imu_sample(raw, "board console")
            return
        self._log(self.board_log, line)
        if tag == "GNSS":
            self.gnss, self.t_gnss = parse_kv(rest), now
            if self.board_json is None or now - (self.t_board_json or 0) > 10:
                if self.cloud_json is None or now - (self.cloud_t["gnss"] or 0) > 10:
                    self._show_gnss(gnss_line_to_json(self.gnss), "board console")
        elif tag == "NET":
            self.net, self.t_net = parse_kv(rest), now
        elif tag == "MQTT":
            self.mq, self.t_mq = parse_kv(rest), now
        elif tag in ("PUB", "PUBCAN", "PUBIMU"):
            s = {"PUB": "gnss", "PUBCAN": "can", "PUBIMU": "imu"}[tag]
            d = parse_kv(rest)
            p = self.pub[s]
            p["last"], p["t"] = d, now
            if d.get("res") == "0":
                p["ok"] += 1
                try:
                    p["polls"] = (p["polls"] + [int(d.get("poll", "-1"))])[-200:]
                except ValueError:
                    pass
            else:
                p["err"] += 1
        elif tag == "JSON":
            self.board_json, self.t_board_json = json.loads(rest), now
            self.last_json["gnss"] = rest
            if self.cloud_json is None or now - (self.cloud_t["gnss"] or 0) > 10:
                self._show_gnss(self.board_json, "board (before sending)")
        elif tag == "CANROW":                                # v5: main.c v13 CAN frame
            if self.can_rows and now - (self.t_can_rows or now) > 2.0:
                self._can_flush()                           # CANST was lost: close the old sample
            if not self.can_rows:
                self.t_can_rows = now
            ts, cid, dlc, data = (rest.split(",", 3) + ["", "", "", ""])[:4]
            self.can_rows.append({"ts_ms": int(num(ts) or 0), "utc": "", "id": cid.strip(),
                                  "dlc": int(num(dlc) or 0), "data": data.strip()})
        elif tag == "CANST":                                 # v5: end of one 5 s CAN sample
            self.can_st, self.t_can_st = parse_kv(rest), now
            self._can_flush()
        elif tag == "CANJSON":
            self.t_canjson = now                            # v5.1: CANJSON wins over the CANROW lines
            m = json.loads(rest)
            self.last_json["can"] = rest
            if self.cloud_t["can"] is None or now - self.cloud_t["can"] > 10:
                self._show_can(m, "board (before sending)")
        elif tag == "#":
            self._timeline("board", "status", rest, "r" if ("ERROR" in rest or "fail" in rest) else "i")
            if " SD " in f" {rest} " or rest.startswith("SD"):
                for f in self.sd:
                    if f in rest:                           # v5: "reopening" / "failed" is not open
                        self.sd[f] = rest.rstrip().endswith("open") and ("not" not in rest)

    def _can_flush(self):
        """v5: CANROW lines collected since the last CANST -> one CAN sample (same shape as CANJSON)."""
        self.can_n += 1
        m = {"dev": "board-console", "poll": f"b{self.can_n}", "time_ms": None, "utc": "",
             "frames": self.can_rows}
        self.can_rows, self.t_can_rows = [], None
        if self.t_canjson is not None and time.time() - self.t_canjson < 10:
            return                                          # v5.1: same sample already shown from CANJSON
        if self.cloud_t["can"] is None or time.time() - self.cloud_t["can"] > 10:
            self._show_can(m, "board console")

    def _cloud_msg(self, topic, payload):
        short = topic.rsplit("/", 1)[-1]
        try:
            msg = json.loads(payload)
        except ValueError:
            msg = None
        if not isinstance(msg, dict):                        # not our JSON (e.g. another publisher's format)
            self._log(self.cloud_log, f"[{short}] (not GNSS/CAN/IMU JSON) {payload[:300]}")
            return
        if msg.get("dev") == "dashboard-test":
            self._log(self.cloud_log, f"[{short}] {payload}")
            self._log(self.cloud_log, "* test message came back: broker path from this laptop works")
            return
        # Decide the stream from the CONTENT first, so it works when all three streams share ONE topic.
        # Only if the content says nothing do we fall back to which topic it came on.
        gt, ct, it = self._topics()
        imu_raw = imu_from_obj(msg)
        if "frames" in msg:
            kind = "can"
        elif "fix" in msg or "lat" in msg or "lon" in msg:
            kind = "gnss"
        elif any(k in imu_raw for k in ("ax", "ay", "az", "gx", "gy", "gz")):
            kind = "imu"
        elif topic == ct and ct not in (gt, it):
            kind = "can"
        elif topic == it and it not in (gt, ct):
            kind = "imu"
        else:
            kind = "gnss"
        self._log(self.cloud_log, f"[{short}:{kind}] {payload}" if kind != "imu" or self.cloud_n["imu"] % 10 == 0
                  else None)
        self.cloud_n[kind] += 1
        self.cloud_t[kind] = time.time()
        try:
            self.received[kind].add(int(msg.get("poll")))
        except (TypeError, ValueError):
            pass
        self.last_json[kind] = payload
        if kind == "can":
            self._show_can(msg, "cloud (MQTT)")
            self._csv_can(msg)
        elif kind == "imu":
            raw = imu_from_obj(msg)
            if raw and (self.t_imu is None or time.time() - self.t_imu > 3 or self.imu_src != "board console"):
                self._imu_sample(raw, "cloud (MQTT)")    # board console is faster: prefer it when present
        else:
            self.cloud_json = msg
            utc = iso_to_dt(msg.get("utc"))
            if utc is not None and msg.get("fix") == 1:
                self.latency = (dt.datetime.now(dt.timezone.utc) - utc).total_seconds()
            self._show_gnss(msg, "cloud (MQTT)")
            self._csv_gnss(msg)

    # ---- IMU sample
    def _imu_sample(self, raw, source):
        now = time.time()
        if self.imu_acc_unit == "auto":
            a = [raw.get(k) for k in ("ax", "ay", "az")]
            if all(v is not None for v in a):
                mag = math.sqrt(sum(v * v for v in a))
                if mag > 0.05:
                    self.imu_acc_unit = "mg" if mag > 100 else "ms2" if 4 < mag < 40 else "g"
                    self.imu_unit_note = f"accel unit detected: {self.imu_acc_unit} (shown in g)"
                    self._timeline("IMU", "unit", self.imu_unit_note, "i")
        acc_k = {"g": 1.0, "mg": 0.001, "ms2": 1 / 9.80665, "auto": 1.0}[self.imu_acc_unit]
        gu = self.args.imu_gyro_unit
        if gu == "auto":                                     # v5: firmware prints mg + mdps together
            gu = "mdps" if self.imu_acc_unit == "mg" else "dps"
        gyr_k = {"dps": 1.0, "mdps": 0.001, "rads": 57.29578}[gu]
        imu = {}
        for a in "xyz":
            v = raw.get("a" + a)
            imu["a" + a] = None if v is None else v * acc_k
            v = raw.get("g" + a)
            imu["g" + a] = None if v is None else v * gyr_k
        imu["t"], imu["temp"] = raw.get("t"), raw.get("temp")
        sig = tuple(raw.get(k) for k in ("ax", "ay", "az", "gx", "gy", "gz"))
        self.imu_same = self.imu_same + 1 if sig == self.imu_prev_raw else 0
        self.imu_zero = self.imu_zero + 1 if all((v or 0) == 0 for v in sig) else 0
        self.imu_prev_raw = sig
        self.imu, self.t_imu, self.imu_src = imu, now, source
        self.imu_times.append(now)
        if None not in (imu["ax"], imu["ay"], imu["az"]):
            self.imu_acc_hist.append((now, (imu["ax"], imu["ay"], imu["az"])))
        if None not in (imu["gx"], imu["gy"], imu["gz"]):
            self.imu_gyro_hist.append((now, (imu["gx"], imu["gy"], imu["gz"])))
        self._csv_imu(imu, source)

    # ================================================================ display: cards
    def _show_gnss(self, m, source):
        fix = m.get("fix") == 1
        lat, lon = m.get("lat"), m.get("lon")
        if fix and lat is not None and lon is not None:
            self.g_pos.set(f"{abs(lat):.6f}° {'N' if lat >= 0 else 'S'}   {abs(lon):.6f}° {'E' if lon >= 0 else 'W'}",
                           f"from {source}")
        else:
            self.g_pos.set("no fix", f"from {source}", MUTED)
        alt = m.get("alt_m")
        self.gs["alt"].set(f"{alt:.1f} m" if (alt is not None and fix) else "--", "above sea level")
        spd, crs = m.get("speed_kmh"), m.get("course_deg")
        self.gs["spd"].set(f"{spd:.1f} km/h" if (fix and spd is not None) else "--")
        self.gs["crs"].set(f"{crs:.0f}° {compass_point(crs)}" if (fix and crs is not None) else "--",
                           "valid when moving")
        utc = iso_to_dt(m.get("utc"))
        if utc is not None and utc.year > 2000:
            self.gs["time"].set(utc.astimezone(IST).strftime("%H:%M:%S"), f"UTC {utc:%H:%M:%S}  {utc:%d %b}")
        else:
            self.gs["time"].set("--", "no GNSS time yet")
        lu = iso_to_dt(m.get("last_update"))
        if lu is not None and lu.year > 2000:
            age = (dt.datetime.now(dt.timezone.utc) - lu).total_seconds()
            self.gs["last"].set(lu.astimezone(IST).strftime("%H:%M:%S"), f"{fmt_age(age)} · poll {m.get('poll', '--')}")
        else:
            self.gs["last"].set("--", f"no valid fix yet · poll {m.get('poll', '--')}")

    def _can_row(self, k):
        """v6: make sure the table has a row for CAN key k, inserted at its place in ID order."""
        if self.can_tree.exists(k):
            return
        keys = sorted(list(self.can_tree.get_children()) + [k], key=can_sort)
        self.can_tree.insert("", keys.index(k), iid=k, values=(can_label(k), "", "not seen yet", "", "", ""),
                             tags=("missing",))

    def _show_can(self, m, source):
        """v6: every frame of the sample gets (or updates) its own row; IDs not in this sample go grey."""
        frames = m.get("frames") or []
        key = (m.get("poll"), m.get("time_ms"))
        new_sample = key != self.can_last_sample_key      # the same sample comes from board AND cloud
        self.can_last_sample_key = key
        now = time.time()
        self.can_sample, self.t_can_sample, self.can_src = m, now, source
        sample_ms = m.get("time_ms")
        by_id = {}
        for f in frames:
            try:
                by_id[can_key(f.get("id"))] = f
            except (TypeError, ValueError):
                pass
        for k, f in by_id.items():
            data = f.get("data", "")
            st = self.can_known.setdefault(k, {"samples": 0, "t": now, "changed": False})
            if new_sample:
                st["changed"] = k in self.can_prev and self.can_prev[k] != data
                st["samples"] += 1
                self.can_prev[k] = data
            st["t"] = now
            cnt = f.get("cnt")
            hz = cnt / CAN_PERIOD_S if isinstance(cnt, (int, float)) else None   # cnt = frames in the 5 s window
            cnt_txt = "--" if hz is None else f"{hz:.0f} Hz" if hz >= 1 else f"{hz:.1f} Hz"
            age = ""
            if sample_ms is not None and f.get("ts_ms") is not None:
                age = f"{(sample_ms - f['ts_ms']) / 1000:.1f} s"
            self._can_row(k)
            self.can_tree.item(k, values=(can_label(k), f.get("dlc", ""), data, cnt_txt, age,
                                          "●" if st["changed"] else ""),
                               tags=("changed",) if st["changed"] else ())
        for k in self.can_tree.get_children():
            if k in by_id:
                continue
            old = self.can_tree.item(k, "values")
            st = self.can_known.get(k)
            last = "--" if st is None else fmt_age(now - st["t"])
            self.can_tree.item(k, values=(old[0], old[1], old[2], "0 Hz", last, ""), tags=("missing",))
        total = sum(int(f.get("cnt") or 0) for f in frames if isinstance(f.get("cnt"), (int, float)))
        sub = f"poll {m.get('poll', '--')}"
        if total:
            sub += f" · {total} frames / 5 s"
        if m.get("more"):
            sub += f" · {m['more']} IDs did not fit"
        self.c_sample.set(f"{len(by_id)} ID{'s' if len(by_id) != 1 else ''}", sub)
        self.c_seen.set(str(len(self.can_known)),
                        f"board knows {m['ids']}" if isinstance(m.get("ids"), int) else "different IDs so far")
        self.c_src.set("cloud" if "cloud" in source else "board", source)

    def _draw_imu(self):
        now = time.time()
        imu = self.imu or {}
        for a in "xyz":
            self.acc_bars[a].set(imu.get("a" + a))
            self.gyro_bars[a].set(imu.get("g" + a))
        self.acc_chart.draw(self.imu_acc_hist, now)
        self.gyro_chart.draw(self.imu_gyro_hist, now)
        ax, ay, az = imu.get("ax"), imu.get("ay"), imu.get("az")
        if None not in (ax, ay, az):
            mag = math.sqrt(ax * ax + ay * ay + az * az)
            roll = math.degrees(math.atan2(ay, az))
            pitch = math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))
            self.im["mag"].set(f"{mag:.3f} g", "≈1.000 when still", GREEN if 0.9 < mag < 1.1 else ORANGE)
            self.im["roll"].set(f"{roll:+.1f}°", "about X")
            self.im["pitch"].set(f"{pitch:+.1f}°", "about Y")
        else:
            for k in ("mag", "roll", "pitch"):
                self.im[k].set("--")
        recent = [t for t in self.imu_times if now - t <= 2.0]
        rate = len(recent) / 2.0
        self.im["rate"].set(f"{rate:.0f} Hz" if self.t_imu else "--", self.imu_src or "no source")
        self.im["seen"].set(fmt_age(None if self.t_imu is None else now - self.t_imu),
                            f"board t={imu['t'] / 1000:.1f} s" if imu.get("t") is not None else "")

    # ================================================================ periodic updates
    def _tick_imu(self):
        self._safe("IMU card", self._draw_imu)
        self.after(100, self._tick_imu)

    def _tick(self):
        """Once per second. Each part runs on its own (see _safe)."""
        for name, fn in (("clock", self._upd_clock), ("board light", self._upd_board), ("GNSS", self._upd_gnss),
                         ("CAN", self._upd_can), ("IMU", self._upd_imu), ("SD", self._upd_sd),
                         ("4G", self._upd_cell), ("MQTT", self._upd_mqtt), ("publish", self._upd_publish),
                         ("cloud", self._upd_cloud), ("delivery", self._upd_delivery), ("JSON view", self._upd_json)):
            self._safe(name, fn)
        self.after(1000, self._tick)

    @staticmethod
    def _age(t):
        return None if t is None else time.time() - t

    def _source_on(self):
        return self.reader is not None or bool(self.demos)

    def _upd_clock(self):
        self.clock.config(text=f"{dt.datetime.now(IST):%a %d %b %Y   %H:%M:%S} IST")

    def _upd_board(self):
        a = self._age(self.t_board)
        if not self._source_on():
            self.st["board"].set(GREY, "not connected")
        elif a is None:
            self.st["board"].set(ORANGE, "port open, no data yet")
        elif a < 5:
            self.st["board"].set(GREEN, "data flowing")
        else:
            self.st["board"].set(RED, f"silent {a:.0f} s")

    def _upd_gnss(self):
        g, a = self.gnss, self._age(self.t_gnss)
        if not g:
            col, txt = GREY, "no GNSS line yet"
        elif a is not None and a > 10:
            col, txt = RED, f"no GNSS line for {a:.0f} s"
        elif g.get("fix") != "1":
            col, txt = RED, f"no fix · {g.get('sats', '0')} sats"
        else:
            sats = int(num(g.get("sats")) or 0)
            hd = num(g.get("hdop"))
            good = sats >= 6 and hd is not None and 0 < hd < 2
            col, txt = (GREEN if good else ORANGE), f"{sats} sats · HDOP {g.get('hdop', '?')}"
        self.st["gnss"].set(col, txt)
        self.card_gnss.set_chip(col, txt)
        if g:
            sats = g.get("sats", "--")
            self.gs["sats"].set(str(sats), f"gps {g.get('gps', '-')} · glo {g.get('glo', '-')} · bds {g.get('bds', '-')}")
            hd = num(g.get("hdop"))
            q = "" if not hd else "excellent" if hd < 1 else "good" if hd < 2 else "fair" if hd < 5 else "poor"
            self.gs["hdop"].set(f"{hd:.1f}" if hd else "--", q)
            mode = g.get("mode", "0")
            self.gs["mode"].set({"3": "3D", "2": "2D"}.get(mode, "none"), f"line {fmt_age(a)}")

    def _upd_can(self):
        a = self._age(self.t_can_sample)
        full = int(num(self.can_st.get("full")) or 0) if self.can_st else 0
        if self.can_sample is None:
            col, txt = GREY, "no CAN sample yet"
            if self.can_st:                                 # board is running CAN, nothing stored yet
                col, txt = ORANGE, f"rx {self.can_st.get('rx', '?')} · ids {self.can_st.get('ids', '?')}"
        elif a > 3 * CAN_PERIOD_S:
            col, txt = RED, f"no sample for {a:.0f} s"
        else:
            ids = set()
            for f in self.can_sample.get("frames") or []:
                try:
                    ids.add(can_key(f.get("id")))
                except (TypeError, ValueError):
                    pass
            miss = [i for i in self.can_ids if i not in ids]  # v6: only the optional watch list can be "missing"
            if not ids:
                col, txt = RED, "no frames in the last sample"
            elif miss:
                more = f" +{len(miss) - 3}" if len(miss) > 3 else ""
                col, txt = ORANGE, f"{len(ids)} IDs · missing {', '.join(can_label(i) for i in miss[:3])}{more}"
            else:
                col, txt = GREEN, f"{len(ids)} IDs active · {len(self.can_known)} seen"
            if full and col == GREEN:
                col, txt = ORANGE, txt + " · board ID table full"
        self.st["can"].set(col, txt)
        self.card_can.set_chip(col, txt)

    def _upd_imu(self):
        a = self._age(self.t_imu)
        if self.imu is None:
            col, txt = GREY, "no IMU data yet"
        elif a > 5:
            col, txt = RED, f"silent {a:.0f} s"
        elif self.imu_zero >= 10:
            col, txt = RED, "all values 0 (check SPI / sensor)"
        elif self.imu_same >= 50:
            col, txt = ORANGE, "values frozen (same reading)"
        elif a > 2:
            col, txt = ORANGE, f"slow: last {a:.0f} s ago"
        else:
            rate = sum(1 for t in self.imu_times if time.time() - t <= 2.0) / 2.0
            col, txt = GREEN, f"{rate:.0f} Hz · {self.imu_src.split(' ')[0]}"
        self.st["imu"].set(col, txt)
        self.card_imu.set_chip(col, txt)
        if self.imu_unit_note:
            self.imu_note.config(text=self.imu_unit_note + "   ·   roll / pitch are only true while not accelerating")

    def _upd_sd(self):
        lg, gf = self.sd["LOG.CSV"], self.sd["CAN.CSV"]
        if lg is None and gf is None:
            col, txt = GREY, "unknown (boot message not seen)"
        elif lg and gf:
            col, txt = GREEN, "LOG.CSV + CAN.CSV open"
        elif lg or gf:
            col, txt = ORANGE, ("LOG.CSV" if lg else "CAN.CSV") + " only"
        else:
            col, txt = RED, "card not ready"
        self.st["sd"].set(col, txt)
        self.ns["sd"].set("OK" if (lg and gf) else "check" if (lg or gf) else "--" if lg is None else "FAIL",
                          f"LOG {'✓' if lg else '✗' if lg is False else '?'} · CAN {'✓' if gf else '✗' if gf is False else '?'}"
                          "  (at boot)", GREEN if (lg and gf) else ORANGE if (lg or gf) else TEXT if lg is None else RED)

    def _upd_cell(self):
        n, an = self.net, self._age(self.t_net)
        sim, reg, pdp = n.get("sim"), n.get("reg"), n.get("pdp")
        c = num(n.get("csq"))
        dbm = csq_to_dbm(n.get("csq"))
        if not n:
            col, txt = GREY, "no NET line yet"
        elif sim != "READY":
            col, txt = RED, f"SIM {sim}"
        elif reg not in ("1", "5"):
            col, txt = (ORANGE if reg == "2" else RED), REG_TEXT.get(reg, "not registered")
        elif pdp != "1":
            col, txt = RED, "registered, no mobile data"
        else:
            col, txt = (GREEN if (c or 0) >= 10 else ORANGE), f"CSQ {int(c) if c is not None else '?'} · data up"
        if n and (an is None or an > 90):
            txt += " (old)"
        self.st["cell"].set(col, txt)
        self.ns["signal"].set(f"{dbm:.0f} dBm" if dbm is not None else ("none" if c == 99 else "--"),
                              (f"CSQ {n.get('csq')}  " + signal_bars(n.get("csq"))) if c is not None else "")
        self.ns["sim"].set(sim or "--", REG_TEXT.get(reg, "reg ?"))
        self.ns["ip"].set(n.get("ip", "--") if pdp == "1" else ("no data" if pdp == "0" else "--"),
                          f"NET line {fmt_age(an)}")

    def _upd_mqtt(self):
        state = self.mq.get("state")
        col = GREY if state is None else GREEN if state == "CONNECTED" else ORANGE if state in (
            "STARTED", "CONNECTING") else RED
        self.st["mqtt"].set(col, "no MQTT line yet" if state is None else state)
        broker = self.mq.get("broker", "").replace("tcp://", "")
        self.ns["mqtt"].set(state or "--", f"{broker} · lost {self.mq.get('lost', '0')}x", col if state else TEXT)

    def _upd_publish(self):
        for s in STREAMS:
            p = self.pub[s]
            last, ap = p["last"], self._age(p["t"])
            key = "pub_" + s
            if last is None:
                self.st[key].set(GREY, "not published by board yet" if s != "imu" else "not published (optional)")
            elif last.get("res") != "0":
                self.st[key].set(RED, f"failed · poll {last.get('poll')}")
            elif ap is not None and ap < 15:
                self.st[key].set(GREEN, f"poll {last.get('poll')} sent")
            else:
                self.st[key].set(ORANGE, f"last OK {fmt_age(ap)}")

    def _upd_cloud(self):
        for s in STREAMS:
            key = "cloud_" + s
            ac = self._age(self.cloud_t[s])
            p = self.pub[s]
            ap = self._age(p["t"])
            expected = (p["last"] or {}).get("res") == "0" and ap is not None and ap < 15
            if self.cloud is None and not self.demos:
                self.st[key].set(GREY, "not watching broker")
            elif self.cloud_state == "error":
                self.st[key].set(RED, "broker error")
            elif self.cloud_state in ("connecting", "off"):
                self.st[key].set(ORANGE, "connecting to broker")
            elif ac is not None and ac < 15:
                self.st[key].set(GREEN, f"arrived {fmt_age(ac)}")
            elif expected:
                self.st[key].set(RED, "board sent it, not arriving")
            elif ac is None:
                self.st[key].set(GREY, "nothing yet")
            else:
                self.st[key].set(ORANGE, f"last {fmt_age(ac)}")
        if self.latency is not None:
            self.ns["delay"].set(f"{self.latency:.1f} s", "GNSS time in JSON -> PC clock")
        else:
            self.ns["delay"].set("--", "needs a fix in the cloud JSON")

    def _upd_delivery(self):
        for s in STREAMS:
            p = self.pub[s]
            recent = p["polls"][-50:]
            if recent:
                got = sum(1 for x in recent if x in self.received[s])
                deliv = f"{100.0 * got / len(recent):.0f}% ({got}/{len(recent)})"
            else:
                deliv = "--"
            self.del_tree.item(s, values=(s.upper(), f"{p['ok']} / {p['err']}" if (p["ok"] or p["err"]) else "--",
                                          f"{self.cloud_n[s]} · {fmt_age(self._age(self.cloud_t[s]))}"
                                          if self.cloud_n[s] else "--", deliv))

    def _upd_json(self):
        txt = ""
        for s in STREAMS:
            j = self.last_json.get(s)
            if j:
                try:
                    j = json.dumps(json.loads(j), indent=2)
                except (TypeError, ValueError):
                    pass
            txt += f"===== {s.upper()} =====\n{j or '(none yet)'}\n\n"
        if self.json_view.get("1.0", "end-1c") != txt.rstrip("\n"):
            pos = self.json_view.yview()
            self.json_view.delete("1.0", "end")
            self.json_view.insert("end", txt.rstrip("\n"))
            self.json_view.yview_moveto(pos[0])

    # ================================================================ small helpers
    def _log(self, widget, line):
        if line is None:
            return
        widget.insert("end", line + "\n")
        if int(widget.index("end-1c").split(".")[0]) > 600:
            widget.delete("1.0", "150.0")
        widget.see("end")

    def _open_map(self):
        m = self.cloud_json or self.board_json or (gnss_line_to_json(self.gnss) if self.gnss else None)
        if not m or m.get("lat") is None or m.get("fix") != 1:
            self._timeline("map", "no position", "no GNSS fix yet", "o")
            return
        webbrowser.open(f"https://www.google.com/maps?q={m['lat']:.7f},{m['lon']:.7f}")

    # ---- CSV: ONE file for GNSS + CAN + IMU, saved next to this .py file
    def _toggle_log(self):
        if self.csv is not None:
            self.csv[0].close()
            self.csv = None
            self.log_btn.config(text="● Start CSV log")
            self._timeline("CSV log", "stopped", "", "n")
            return
        folder = os.path.dirname(os.path.abspath(__file__))          # same folder as gnss_viewer.py
        name = os.path.join(folder, f"pipeline_{dt.datetime.now():%Y%m%d_%H%M%S}.csv")
        f = open(name, "w", newline="")
        w = csv.DictWriter(f, fieldnames=LOG_CSV_FIELDS, extrasaction="ignore")
        w.writeheader()
        f.flush()
        self.csv = (f, w)
        self._timeline("CSV log", "started", name, "g")
        self.log_btn.config(text="■ Stop CSV log")

    def _csv_write(self, s, rows):
        if self.csv is None:
            return
        f, w = self.csv
        for r in rows:
            r["stream"] = s.upper()                           # GNSS / CAN / IMU
            w.writerow(r)
        if s != "imu" or random.random() < 0.05:            # IMU is fast: flush now and then
            f.flush()

    def _csv_gnss(self, msg):
        row = dict(msg)
        row["pc_received"] = dt.datetime.now(IST).isoformat(timespec="seconds")
        self._safe("CSV GNSS", self._csv_write, "gnss", [row])

    def _csv_can(self, msg):
        pc = dt.datetime.now(IST).isoformat(timespec="seconds")
        rows = [{"pc_received": pc, "dev": msg.get("dev"), "poll": msg.get("poll"),
                 "sample_time_ms": msg.get("time_ms"), "sample_utc": msg.get("utc"),
                 "ts_ms": f.get("ts_ms"), "utc": f.get("utc"), "id": f.get("id"),
                 "dlc": f.get("dlc"), "cnt": f.get("cnt"), "data": f.get("data")} for f in msg.get("frames") or []]
        self._safe("CSV CAN", self._csv_write, "can", rows)

    def _csv_imu(self, imu, source):
        if self.csv is None:
            return
        row = {"pc_received": dt.datetime.now(IST).isoformat(timespec="milliseconds"), "source": source,
               "t_ms": imu.get("t"), "temp": imu.get("temp"),
               "ax_g": imu.get("ax"), "ay_g": imu.get("ay"), "az_g": imu.get("az"),
               "gx_dps": imu.get("gx"), "gy_dps": imu.get("gy"), "gz_dps": imu.get("gz")}
        self._safe("CSV IMU", self._csv_write, "imu", [row])

    def destroy(self):
        self._stop_demo()
        if self.reader is not None:
            self.reader.stop()
        if self.cloud is not None:
            self.cloud.stop()
        if self.csv is not None:
            try:
                self.csv[0].close()
            except Exception:  # noqa: BLE001
                pass
        super().destroy()


def main():
    ap = argparse.ArgumentParser(description="GNSS + CAN + IMU -> SD + 4G -> MQTT pipeline dashboard")
    ap.add_argument("--port", help="board console COM port, e.g. COM17")
    ap.add_argument("--baud", type=int, default=BAUD_DEFAULT)
    ap.add_argument("--broker", help=f"MQTT broker host (e.g. {BROKER_DEFAULT}); connects at start if given")
    ap.add_argument("--broker-port", type=int, default=PORT_DEFAULT)
    ap.add_argument("--topic", default=TOPIC_GNSS_DEFAULT, help="GNSS topic")
    ap.add_argument("--can-topic", default=TOPIC_CAN_DEFAULT, help="CAN topic")
    ap.add_argument("--imu-topic", default=TOPIC_IMU_DEFAULT, help="IMU topic (optional)")
    ap.add_argument("--can-ids", default=CAN_IDS_DEFAULT,
                    help="optional watch list of CAN IDs in hex, comma separated (always shown, reported when missing). "
                         "Every other ID is shown anyway")
    ap.add_argument("--imu-acc-unit", default="auto", choices=["auto", "g", "mg", "ms2"],
                    help="unit of ax/ay/az in the IMU line (auto = guessed from the first sample)")
    ap.add_argument("--imu-gyro-unit", default="auto", choices=["auto", "dps", "mdps", "rads"],
                    help="unit of gx/gy/gz in the IMU line (auto = mdps when accel is in mg, else dps)")
    ap.add_argument("--demo", action="store_true", help="fake board + cloud data")
    ap.add_argument("--demo-no-gps", action="store_true", help="demo: GNSS never gets a fix")
    ap.add_argument("--demo-no-can", action="store_true", help="demo: no CAN data")
    ap.add_argument("--demo-no-imu", action="store_true", help="demo: no IMU data")
    ap.add_argument("--demo-no-net", action="store_true", help="demo: no SIM / network / MQTT")
    Dashboard(ap.parse_args()).mainloop()


if __name__ == "__main__":
    main()