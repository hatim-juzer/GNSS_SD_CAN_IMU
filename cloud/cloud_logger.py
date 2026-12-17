#!/usr/bin/env python3
"""
cloud_logger.py - runs on AARYAN's laptop (the "cloud").

Subscribes to the Mosquitto broker on this laptop and saves every GNSS JSON message
from the S32K312 board into a CSV file (one file per day), while printing each message.

Install once:  pip install paho-mqtt
Run:           python cloud_logger.py
               python cloud_logger.py --broker localhost --topic "iotdev/s32k312-01/gnss" --folder gnss_logs

Files:  gnss_logs/gnss_2026-12-02.csv   (opens fine in Excel)
        gnss_logs/bad_messages.log      (anything that was not valid JSON)
Stop with Ctrl+C.
"""

import argparse
import csv
import datetime as dt
import json
import os
import random
import sys

try:
    import paho.mqtt.client as mqtt
except ImportError:
    sys.exit("paho-mqtt is missing:  pip install paho-mqtt")

IST = dt.timezone(dt.timedelta(hours=5, minutes=30))
FIELDS = ["received_ist", "dev", "poll", "fix", "lat", "lon", "alt_m", "speed_kmh",
          "course_deg", "utc", "ist", "hdop", "last_update", "missing_before"]


class CsvLogger:
    def __init__(self, folder):
        self.folder = folder
        os.makedirs(folder, exist_ok=True)
        self.day = None
        self.file = None
        self.writer = None
        self.last_poll = {}          # per device, to spot lost messages
        self.pending = []            # rows not yet written (file locked)
        self.count = 0

    def _open_for_today(self):
        today = dt.datetime.now(IST).strftime("%Y-%m-%d")
        if today == self.day:
            return
        if self.file:
            self.file.close()
        path = os.path.join(self.folder, f"gnss_{today}.csv")
        new = not os.path.exists(path)
        self.file = open(path, "a", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(self.file, fieldnames=FIELDS, extrasaction="ignore")
        if new:
            self.writer.writeheader()
        self.day = today
        print(f"[logger] writing to {os.path.abspath(path)}")

    def bad(self, payload):
        with open(os.path.join(self.folder, "bad_messages.log"), "a", encoding="utf-8") as f:
            f.write(f"{dt.datetime.now(IST).isoformat(timespec='seconds')}  {payload}\n")

    def write(self, msg):
        self._open_for_today()
        row = dict(msg)
        row["received_ist"] = dt.datetime.now(IST).isoformat(timespec="seconds")
        dev = str(msg.get("dev", "?"))
        missing = 0
        try:
            poll = int(msg.get("poll"))
            prev = self.last_poll.get(dev)
            if prev is not None and poll > prev + 1:
                missing = poll - prev - 1
            if prev is None or poll > prev:
                self.last_poll[dev] = poll
        except (TypeError, ValueError):
            pass
        row["missing_before"] = missing
        self.pending.append(row)
        try:
            for r in self.pending:
                self.writer.writerow(r)
            self.file.flush()           # saved immediately, safe if the laptop shuts down
            self.pending = []
        except PermissionError:
            # Excel has the file open and locked: keep rows in memory, write them later
            print(f"[logger] CSV is locked (open in Excel?). {len(self.pending)} row(s) waiting, "
                  "close Excel or open a copy instead.")
        self.count += 1
        return missing

    def close(self):
        if self.file:
            self.file.close()


def main():
    ap = argparse.ArgumentParser(description="Save GNSS MQTT messages to CSV")
    ap.add_argument("--broker", default="localhost", help="Mosquitto host (localhost on Aaryan's laptop)")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--topic", default="iotdev/s32k312-01/gnss")
    ap.add_argument("--folder", default="gnss_logs")
    args = ap.parse_args()

    log = CsvLogger(args.folder)
    cid = f"aaryan-cloud-logger-{random.randint(1000, 9999)}"
    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=cid)
    except AttributeError:
        client = mqtt.Client(client_id=cid)

    def on_connect(c, userdata, flags, rc, *a):
        if getattr(rc, "value", rc) == 0:
            c.subscribe(args.topic, qos=1)
            print(f"[logger] connected to {args.broker}:{args.port}, listening on '{args.topic}'")
        else:
            print(f"[logger] broker refused connection: {rc}")

    def on_disconnect(c, userdata, *a):
        print("[logger] disconnected from broker, retrying ...")

    def on_message(c, userdata, m):
        text = m.payload.decode("utf-8", "replace")
        try:
            msg = json.loads(text)
            if not isinstance(msg, dict):
                raise ValueError("not a JSON object")
        except ValueError:
            log.bad(text)
            print(f"[logger] NOT JSON, saved to bad_messages.log: {text[:80]}")
            return
        missing = log.write(msg)
        if msg.get("fix") == 1:
            info = (f"lat {msg.get('lat')}  lon {msg.get('lon')}  alt {msg.get('alt_m')} m  "
                    f"{msg.get('speed_kmh')} km/h  hdop {msg.get('hdop')}  {msg.get('ist')}")
        else:
            info = f"NO FIX (last fix {msg.get('last_update')})"
        warn = f"   !! {missing} message(s) missing before this" if missing else ""
        print(f"#{log.count:<6} poll {msg.get('poll')}  {info}{warn}")

    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message
    client.reconnect_delay_set(min_delay=1, max_delay=30)

    try:
        client.connect(args.broker, args.port, keepalive=30)
    except OSError as e:
        sys.exit(f"[logger] cannot reach broker {args.broker}:{args.port} - is Mosquitto running? ({e})")
    try:
        client.loop_forever()
    except KeyboardInterrupt:
        print(f"\n[logger] stopped, {log.count} messages saved")
    finally:
        log.close()


if __name__ == "__main__":
    main()
