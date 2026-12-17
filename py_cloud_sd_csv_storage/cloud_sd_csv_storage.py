#!/usr/bin/env python3
"""
gnss_viewer.py - live viewer for the SIM7600G-H GNSS data sent by the S32K312 (main.c v5).

The board prints one line per second on LPUART3, for example:
  GNSS poll=12 fix=1 mode=3 sats=14 gps=8 glo=4 bds=2 lat=12.9715987 lon=77.5945627 alt=920.5
       kn=1.50 kmh=2.77 crs=45.30 date=011226 time=073015 pdop=1.2 hdop=0.8 vdop=0.9 good=1
       cmode=15 stage=3 starts=1
Lines starting with "# " are status messages from the firmware.

Install once:   pip install pyserial
Run:            python gnss_viewer.py            (pick the COM port in the window)
                python gnss_viewer.py --port COM7
                python gnss_viewer.py --demo     (fake data, no hardware needed)
"""

import argparse
import csv
import datetime as dt
import math
import queue
import random
import threading
import time
import tkinter as tk
import webbrowser
from tkinter import ttk, filedialog

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # the window still opens in demo mode without pyserial
    serial = None

BAUD_DEFAULT = 115200
HISTORY = 120          # points kept in the satellite graph (about 2 minutes)
STALE_AFTER_S = 5      # data older than this is shown as stale

STAGES = {
    "0": "starting",
    "1": "UART ready",
    "2": "module answered OK",
    "3": "polling GNSS",
    "4": "changing constellations",
    "9": "module not answering",
}
COMPASS = ["N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE",
           "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW"]
CSV_FIELDS = ["pc_time", "poll", "fix", "mode", "sats", "gps", "glo", "bds", "lat", "lon",
              "alt", "kn", "kmh", "crs", "date", "time", "pdop", "hdop", "vdop", "good",
              "cmode", "stage", "starts"]


# ---------------------------------------------------------------- parsing helpers
def parse_line(line):
    """'GNSS a=1 b=2' -> {'a': '1', 'b': '2'}; anything else -> None"""
    parts = line.strip().split()
    if not parts or parts[0] != "GNSS":
        return None
    data = {}
    for item in parts[1:]:
        if "=" in item:
            k, v = item.split("=", 1)
            data[k] = v
    return data


def fnum(d, key):
    try:
        return float(d[key])
    except (KeyError, ValueError):
        return None


def to_dms(value, pos, neg):
    hemi = pos if value >= 0 else neg
    v = abs(value)
    deg = int(v)
    minutes = (v - deg) * 60
    sec = (minutes - int(minutes)) * 60
    return f"{deg}° {int(minutes):02d}' {sec:05.2f}\" {hemi}"


def compass_point(deg):
    return COMPASS[int((deg % 360) / 22.5 + 0.5) % 16]


def utc_datetime(d):
    """date=ddmmyy, time=hhmmss -> aware UTC datetime or None"""
    try:
        ds, ts = d["date"], d["time"]
        return dt.datetime(2000 + int(ds[4:6]), int(ds[2:4]), int(ds[0:2]),
                           int(ts[0:2]), int(ts[2:4]), int(ts[4:6]), tzinfo=dt.timezone.utc)
    except (KeyError, ValueError, IndexError):
        return None


def constellations(cmode):
    try:
        m = int(cmode)
    except (TypeError, ValueError):
        return "unknown"
    names = ["GPS"]
    for bit, name in ((1, "GLONASS"), (2, "BeiDou"), (4, "Galileo"), (8, "QZSS")):
        if m & bit:
            names.append(name)
    return " + ".join(names)


# ---------------------------------------------------------------- data sources
class SerialReader(threading.Thread):
    def __init__(self, port, baud, out_q):
        super().__init__(daemon=True)
        self.port, self.baud, self.q = port, baud, out_q
        self.stop_flag = threading.Event()

    def run(self):
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.5)
        except Exception as e:  # noqa: BLE001
            self.q.put(("error", f"Cannot open {self.port}: {e}"))
            return
        self.q.put(("status", f"Connected to {self.port} @ {self.baud}"))
        buf = b""
        while not self.stop_flag.is_set():
            try:
                chunk = ser.read(256)
            except Exception as e:  # noqa: BLE001
                self.q.put(("error", f"Serial error: {e}"))
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self.q.put(("line", raw.decode("ascii", "replace").strip("\r")))
        ser.close()
        self.q.put(("status", "Disconnected"))

    def stop(self):
        self.stop_flag.set()


class DemoReader(threading.Thread):
    """Fake board output around Bengaluru, for testing the window without hardware."""

    def __init__(self, out_q):
        super().__init__(daemon=True)
        self.q = out_q
        self.stop_flag = threading.Event()

    def run(self):
        self.q.put(("line", "# SIM7600 GNSS logger v5 start, waiting for module OK (DEMO)"))
        lat, lon, crs, poll = 12.9715987, 77.5945627, 45.0, 0
        while not self.stop_flag.is_set():
            poll += 1
            now = dt.datetime.now(dt.timezone.utc)
            if poll < 6:
                line = f"GNSS poll={poll} fix=0 mode=0 sats=0 gps=0 glo=0 bds=0 good=0 cmode=15 stage=3 starts=1"
            else:
                gps, glo, bds = random.randint(6, 10), random.randint(2, 6), random.randint(1, 6)
                kmh = max(0.0, 25 + random.uniform(-5, 5))
                crs = (crs + random.uniform(-8, 8)) % 360
                step = kmh / 3600 / 111.0
                lat += step * math.cos(math.radians(crs))
                lon += step * math.sin(math.radians(crs))
                hdop = random.uniform(0.6, 1.8)
                line = (f"GNSS poll={poll} fix=1 mode=3 sats={gps + glo + bds} gps={gps} glo={glo} bds={bds} "
                        f"lat={lat:.7f} lon={lon:.7f} alt={920 + random.uniform(-3, 3):.1f} "
                        f"kn={kmh / 1.852:.2f} kmh={kmh:.2f} crs={crs:.2f} "
                        f"date={now:%d%m%y} time={now:%H%M%S} pdop={hdop + 0.4:.1f} hdop={hdop:.1f} "
                        f"vdop={hdop + 0.2:.1f} good={1 if hdop < 2 else 0} cmode=15 stage=3 starts=1")
            self.q.put(("line", line))
            time.sleep(1.0)

    def stop(self):
        self.stop_flag.set()


# ---------------------------------------------------------------- the window
class Tile(ttk.Frame):
    """A titled box with a big value and a small second line."""

    def __init__(self, parent, title):
        super().__init__(parent, padding=8, relief="groove", borderwidth=2)
        ttk.Label(self, text=title, style="TileTitle.TLabel").pack(anchor="w")
        self.value = ttk.Label(self, text="--", style="TileValue.TLabel")
        self.value.pack(anchor="w")
        self.sub = ttk.Label(self, text="", style="TileSub.TLabel")
        self.sub.pack(anchor="w")

    def set(self, value, sub=""):
        self.value.config(text=value)
        self.sub.config(text=sub)


class Viewer(tk.Tk):
    def __init__(self, args):
        super().__init__()
        self.title("SIM7600G-H GNSS viewer")
        self.geometry("1100x760")
        self.minsize(900, 640)
        self.q = queue.Queue()
        self.reader = None
        self.last = {}
        self.last_time = None
        self.sats_hist = []
        self.csv_file = None
        self.csv_writer = None

        style = ttk.Style(self)
        style.configure("TileTitle.TLabel", font=("Segoe UI", 10), foreground="#555")
        style.configure("TileValue.TLabel", font=("Segoe UI", 20, "bold"))
        style.configure("TileSub.TLabel", font=("Segoe UI", 10), foreground="#333")

        self._build_toolbar(args)
        self._build_status()
        self._build_tiles()
        self._build_bottom()

        self.after(100, self._poll_queue)
        self.after(1000, self._tick)
        if args.demo:
            self._start_demo()
        elif args.port:
            self.port_var.set(args.port)
            self._connect()

    # ---- layout
    def _build_toolbar(self, args):
        bar = ttk.Frame(self, padding=6)
        bar.pack(fill="x")
        ttk.Label(bar, text="Port:").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(bar, textvariable=self.port_var, width=28)
        self.port_box.pack(side="left", padx=4)
        ttk.Button(bar, text="Refresh", command=self._refresh_ports).pack(side="left")
        ttk.Label(bar, text="Baud:").pack(side="left", padx=(12, 0))
        self.baud_var = tk.StringVar(value=str(args.baud))
        ttk.Entry(bar, textvariable=self.baud_var, width=8).pack(side="left", padx=4)
        self.conn_btn = ttk.Button(bar, text="Connect", command=self._connect)
        self.conn_btn.pack(side="left", padx=4)
        ttk.Button(bar, text="Demo", command=self._start_demo).pack(side="left", padx=4)
        ttk.Separator(bar, orient="vertical").pack(side="left", fill="y", padx=8)
        ttk.Button(bar, text="Open in Google Maps", command=self._open_map).pack(side="left", padx=4)
        ttk.Button(bar, text="Copy lat,lon", command=self._copy_coords).pack(side="left", padx=4)
        self.log_btn = ttk.Button(bar, text="Start CSV log", command=self._toggle_log)
        self.log_btn.pack(side="left", padx=4)
        self.date_lbl = ttk.Label(bar, text="", font=("Segoe UI", 12, "bold"))
        self.date_lbl.pack(side="right", padx=8)
        self._refresh_ports()

    def _build_status(self):
        self.fix_banner = tk.Label(self, text="NOT CONNECTED", font=("Segoe UI", 18, "bold"),
                                   bg="#777", fg="white", pady=6)
        self.fix_banner.pack(fill="x", padx=6)

    def _build_tiles(self):
        grid = ttk.Frame(self, padding=6)
        grid.pack(fill="x")
        names = [("lat", "Latitude"), ("lon", "Longitude"), ("alt", "Altitude"), ("sats", "Satellites used"),
                 ("speed", "Speed"), ("course", "Course / heading"), ("utc", "Time (UTC)"), ("ist", "Time (IST)"),
                 ("dop", "Accuracy (DOP)"), ("cons", "Constellations"), ("fw", "Firmware"), ("age", "Last update")]
        self.tiles = {}
        for i, (key, title) in enumerate(names):
            t = Tile(grid, title)
            t.grid(row=i // 4, column=i % 4, sticky="nsew", padx=4, pady=4)
            self.tiles[key] = t
        for c in range(4):
            grid.columnconfigure(c, weight=1)

    def _build_bottom(self):
        bottom = ttk.Frame(self, padding=6)
        bottom.pack(fill="both", expand=True)
        left = ttk.LabelFrame(bottom, text="Satellites used (last 2 minutes)", padding=4)
        left.pack(side="left", fill="both", expand=True)
        self.graph = tk.Canvas(left, bg="white", height=180, highlightthickness=0)
        self.graph.pack(fill="both", expand=True)
        right = ttk.LabelFrame(bottom, text="Raw lines from the board", padding=4)
        right.pack(side="left", fill="both", expand=True, padx=(6, 0))
        self.raw = tk.Text(right, height=10, font=("Consolas", 9), wrap="none")
        self.raw.pack(fill="both", expand=True)

    # ---- connection
    def _refresh_ports(self):
        if serial is None:
            self.port_box["values"] = ["(pip install pyserial)"]
            return
        ports = [f"{p.device}" for p in serial.tools.list_ports.comports()]
        self.port_box["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def _stop_reader(self):
        if self.reader is not None:
            self.reader.stop()
            self.reader = None

    def _connect(self):
        if self.reader is not None:
            self._stop_reader()
            self.conn_btn.config(text="Connect")
            self._banner("DISCONNECTED", "#777")
            return
        if serial is None:
            self._raw("! pyserial is not installed: pip install pyserial")
            return
        port = self.port_var.get().strip()
        if not port:
            self._raw("! choose a COM port first")
            return
        try:
            baud = int(self.baud_var.get())
        except ValueError:
            baud = BAUD_DEFAULT
        self.reader = SerialReader(port, baud, self.q)
        self.reader.start()
        self.conn_btn.config(text="Disconnect")
        self._banner("WAITING FOR DATA", "#777")

    def _start_demo(self):
        self._stop_reader()
        self.reader = DemoReader(self.q)
        self.reader.start()
        self.conn_btn.config(text="Disconnect")
        self._banner("DEMO - WAITING FOR DATA", "#777")

    # ---- incoming data
    def _poll_queue(self):
        try:
            while True:
                kind, payload = self.q.get_nowait()
                if kind == "line":
                    self._handle_line(payload)
                elif kind == "error":
                    self._raw("! " + payload)
                    self._banner("SERIAL ERROR", "#b00020")
                    self.reader = None
                    self.conn_btn.config(text="Connect")
                else:
                    self._raw("* " + payload)
        except queue.Empty:
            pass
        self.after(100, self._poll_queue)

    def _handle_line(self, line):
        if not line:
            return
        self._raw(line)
        d = parse_line(line)
        if d is None:
            return
        self.last = d
        self.last_time = time.time()
        self._update_tiles(d)
        self._log_csv(d)

    def _update_tiles(self, d):
        fix = d.get("fix") == "1"
        mode = d.get("mode", "0")
        good = d.get("good") == "1"
        sats = int(fnum(d, "sats") or 0)

        # The SIM7600 often reports mode=2 even with a full 3D solution, so the fix type
        # is judged from the data itself: 4+ satellites and a VDOP value = 3D (altitude solved).
        hdop_v, vdop_v = fnum(d, "hdop"), fnum(d, "vdop")
        is_3d = mode == "3" or (sats >= 4 and vdop_v is not None and vdop_v > 0)
        good = is_3d and sats >= 6 and hdop_v is not None and 0 < hdop_v < 2.0

        if not fix:
            self._banner("NO FIX - searching for satellites", "#c62828")
        elif good:
            self._banner("3D FIX - GOOD", "#2e7d32")
        elif is_3d:
            self._banner("3D FIX - weak (few satellites or high HDOP)", "#ef6c00")
        elif sats > 0:
            self._banner("2D FIX - no altitude, keep the antenna in open sky", "#ef6c00")
        else:
            self._banner("FIX (quality unknown)", "#ef6c00")

        lat, lon = fnum(d, "lat"), fnum(d, "lon")
        if fix and lat is not None and lon is not None:
            self.tiles["lat"].set(f"{abs(lat):.7f}° {'N' if lat >= 0 else 'S'}", to_dms(lat, "N", "S"))
            self.tiles["lon"].set(f"{abs(lon):.7f}° {'E' if lon >= 0 else 'W'}", to_dms(lon, "E", "W"))
        else:
            self.tiles["lat"].set("--", "no fix")
            self.tiles["lon"].set("--", "no fix")

        alt = fnum(d, "alt")
        self.tiles["alt"].set(f"{alt:.1f} m" if (fix and alt is not None) else "--",
                              "above mean sea level" if fix else "")

        self.tiles["sats"].set(str(sats),
                               f"GPS {d.get('gps', '0')}  GLONASS {d.get('glo', '0')}  BeiDou {d.get('bds', '0')}"
                               + ("  (need 4+ for 3D)" if sats < 4 else ""))

        kmh, kn = fnum(d, "kmh"), fnum(d, "kn")
        self.tiles["speed"].set(f"{kmh:.1f} km/h" if (fix and kmh is not None) else "--",
                                f"{kn:.2f} knots" if (fix and kn is not None) else "")

        crs = fnum(d, "crs")
        if fix and crs is not None:
            self.tiles["course"].set(f"{crs:.1f}° {compass_point(crs)}",
                                     "only meaningful while moving")
        else:
            self.tiles["course"].set("--")

        utc = utc_datetime(d)
        if utc is not None:
            ist = utc + dt.timedelta(hours=5, minutes=30)
            self.tiles["utc"].set(utc.strftime("%H:%M:%S"), utc.strftime("%d %b %Y"))
            self.tiles["ist"].set(ist.strftime("%H:%M:%S"), ist.strftime("%d %b %Y") + "  (UTC+5:30)")
        else:
            self.tiles["utc"].set("--", "time comes with the first fix")
            self.tiles["ist"].set("--")

        hdop = fnum(d, "hdop")
        if hdop is not None:
            quality = "excellent" if hdop < 1 else "good" if hdop < 2 else "fair" if hdop < 5 else "poor"
            self.tiles["dop"].set(f"HDOP {hdop:.1f}", f"PDOP {d.get('pdop', '-')}  VDOP {d.get('vdop', '-')}  ({quality})")
        else:
            self.tiles["dop"].set("--")

        self.tiles["cons"].set(f"mode {d.get('cmode', '?')}", constellations(d.get("cmode")))
        self.tiles["fw"].set(f"poll {d.get('poll', '-')}",
                             f"stage {d.get('stage', '-')}: {STAGES.get(d.get('stage', ''), '?')}, "
                             f"GNSS starts {d.get('starts', '-')}")

        self.sats_hist.append(sats)
        self.sats_hist = self.sats_hist[-HISTORY:]
        self._draw_graph()

    def _draw_graph(self):
        c = self.graph
        c.delete("all")
        w, h = max(c.winfo_width(), 200), max(c.winfo_height(), 120)
        top = max(16, max(self.sats_hist or [0]) + 2)
        pad = 28

        def y(v):
            return h - pad - (v / top) * (h - 2 * pad)

        for v in range(0, top + 1, 4):
            c.create_line(pad, y(v), w - 8, y(v), fill="#eee")
            c.create_text(pad - 6, y(v), text=str(v), anchor="e", font=("Segoe UI", 8), fill="#777")
        for v, label in ((4, "3D minimum (4)"), (6, "good (6)")):
            c.create_line(pad, y(v), w - 8, y(v), fill="#ef6c00" if v == 4 else "#2e7d32", dash=(4, 3))
            c.create_text(w - 10, y(v) - 7, text=label, anchor="e", font=("Segoe UI", 8),
                          fill="#ef6c00" if v == 4 else "#2e7d32")
        if len(self.sats_hist) > 1:
            step = (w - pad - 8) / (HISTORY - 1)
            pts = []
            for i, v in enumerate(self.sats_hist):
                pts += [pad + i * step, y(v)]
            c.create_line(*pts, fill="#1565c0", width=2)

    def _update_date(self):
        """Today's date in IST: from the GNSS time when there is one, else from the PC clock."""
        utc = utc_datetime(self.last) if self.last else None
        if utc is not None:
            ist = utc + dt.timedelta(hours=5, minutes=30)
            src = "GNSS"
        else:
            ist = dt.datetime.now(dt.timezone(dt.timedelta(hours=5, minutes=30)))
            src = "PC clock"
        self.date_lbl.config(text=f"Today: {ist:%A, %d %b %Y}  ({src})")

    def _tick(self):
        self._update_date()
        if self.last_time is not None:
            age = time.time() - self.last_time
            stale = age > STALE_AFTER_S
            self.tiles["age"].set(f"{age:.0f} s ago", "STALE - check the board / cable" if stale else "live")
            if stale:
                self._banner("NO DATA FROM BOARD", "#777")
        self.after(1000, self._tick)

    # ---- small helpers
    def _banner(self, text, color):
        self.fix_banner.config(text=text, bg=color)

    def _raw(self, line):
        self.raw.insert("end", line + "\n")
        if int(self.raw.index("end-1c").split(".")[0]) > 300:
            self.raw.delete("1.0", "50.0")
        self.raw.see("end")

    def _coords(self):
        d = self.last
        if d.get("fix") != "1":
            return None
        lat, lon = fnum(d, "lat"), fnum(d, "lon")
        if lat is None or lon is None:
            return None
        return lat, lon

    def _open_map(self):
        c = self._coords()
        if c is None:
            self._raw("! no fix yet")
            return
        webbrowser.open(f"https://www.google.com/maps?q={c[0]:.7f},{c[1]:.7f}")

    def _copy_coords(self):
        c = self._coords()
        if c is None:
            self._raw("! no fix yet")
            return
        self.clipboard_clear()
        self.clipboard_append(f"{c[0]:.7f},{c[1]:.7f}")
        self._raw(f"* copied {c[0]:.7f},{c[1]:.7f}")

    def _toggle_log(self):
        if self.csv_file is not None:
            self.csv_file.close()
            self.csv_file = self.csv_writer = None
            self.log_btn.config(text="Start CSV log")
            self._raw("* CSV log stopped")
            return
        name = filedialog.asksaveasfilename(defaultextension=".csv",
                                            initialfile=f"gnss_{dt.datetime.now():%Y%m%d_%H%M%S}.csv")
        if not name:
            return
        self.csv_file = open(name, "w", newline="")
        self.csv_writer = csv.DictWriter(self.csv_file, fieldnames=CSV_FIELDS, extrasaction="ignore")
        self.csv_writer.writeheader()
        self.log_btn.config(text="Stop CSV log")
        self._raw(f"* logging to {name}")

    def _log_csv(self, d):
        if self.csv_writer is None:
            return
        row = dict(d)
        row["pc_time"] = dt.datetime.now().isoformat(timespec="seconds")
        self.csv_writer.writerow(row)
        self.csv_file.flush()

    def destroy(self):
        self._stop_reader()
        if self.csv_file is not None:
            self.csv_file.close()
        super().destroy()


def main():
    ap = argparse.ArgumentParser(description="Live viewer for SIM7600G-H GNSS data from the S32K312")
    ap.add_argument("--port", help="serial port, e.g. COM7 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=BAUD_DEFAULT)
    ap.add_argument("--demo", action="store_true", help="show fake data, no hardware needed")
    Viewer(ap.parse_args()).mainloop()


if __name__ == "__main__":
    main()