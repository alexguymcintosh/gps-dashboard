#!/usr/bin/env python3
"""
gps_dashboard.py — real-time web dashboard for the Dragonfly GPS (u-blox NEO-M9N).

Works with all three ways the GPS is reachable on this build:

  * FTDI flasher  -> GPS UART directly        -> raw UBX     @ 230400
  * Pico bridge   -> Pixhawk TELEM1 MAVLink    -> MAVLink2     @ 115200
  * Pixhawk USB   -> autopilot USB-CDC          -> MAVLink2     (USB)

Just plug one in and run.  The source is auto-detected; the same dashboard
renders regardless of protocol.  Fields a given source can't provide (e.g.
antenna / RF health is UBX-only) are shown as "N/A" with a note saying why.

    python3 gps_dashboard.py                 # auto-detect, serve on :8080
    python3 gps_dashboard.py --list          # show detected sources and exit
    python3 gps_dashboard.py --source ftdi   # force a source
    python3 gps_dashboard.py --port /dev/ttyUSB0 --protocol ubx --baud 230400
    python3 gps_dashboard.py --open          # also pop a browser

It is strictly read-only/poll-only: on the UBX path it polls (never writes
config to flash), on the MAVLink path it only listens.  Safe to run anytime.
No third-party dependencies beyond pyserial.
"""

import argparse
import glob
import json
import os
import struct
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import serial  # pyserial
except ImportError:
    sys.exit("ERROR: pyserial not installed.  pip install pyserial")


# ---------------------------------------------------------------------------
# Shared, thread-safe GPS state
# ---------------------------------------------------------------------------

GNSS_NAMES = {0: "GPS", 1: "SBAS", 2: "GAL", 3: "BDS", 4: "IMES", 5: "QZSS", 6: "GLO"}


def blank_state():
    return {
        "meta": {
            "connected": False,
            "source_label": "—",
            "protocol": "—",
            "port": "—",
            "baud": 0,
            "bytes_per_s": 0,
            "msgs_per_s": 0,
            "last_update_age": None,   # seconds since last GPS packet
            "uptime_s": 0,             # how long the dashboard has been running
        },
        "fix": {"type_raw": None, "label": "—", "quality": 0, "gnss_ok": False, "carr_soln": 0},
        "pos": {"lat": None, "lon": None, "alt_msl_m": None, "alt_ell_m": None,
                "h_acc_m": None, "v_acc_m": None, "valid": False},
        "vel": {"ground_speed_mps": None, "ground_speed_kmh": None, "heading_deg": None,
                "speed_acc_mps": None, "head_acc_deg": None},
        "time": {"utc": None, "t_acc_s": None, "valid": False},
        "dop": {"pdop": None, "hdop": None, "vdop": None, "gdop": None, "tdop": None},
        "sats": {"num_used": 0, "num_seen": 0, "list": []},
        "rf": {"available": False, "ant_status": None, "ant_power": None,
               "noise": None, "agc": None, "agc_pct": None, "jam_state": None, "jam_ind": None},
        "status": {"available": False, "ttff_s": None, "rx_uptime_s": None},
        "receiver": {"available": False, "model": None, "sw": None, "hw": None,
                     "protver": None, "gnss_supported": None},
        "interpretation": {"level": "error", "text": "Starting up…", "notes": []},
    }


class GpsState:
    def __init__(self):
        self._lock = threading.Lock()
        self._s = blank_state()

    def snapshot(self):
        with self._lock:
            return json.loads(json.dumps(self._s))

    def update(self, fn):
        with self._lock:
            fn(self._s)


# ---------------------------------------------------------------------------
# UBX parsing
# ---------------------------------------------------------------------------

UBX_SYNC = b"\xb5\x62"
FIX_UBX = {0: "No Fix", 1: "Dead Reckoning", 2: "2D Fix", 3: "3D Fix",
           4: "GNSS + DR", 5: "Time Only"}
ANT_STATUS = {0: "INIT", 1: "UNKNOWN", 2: "OK", 3: "SHORT", 4: "OPEN"}
ANT_POWER = {0: "OFF", 1: "ON", 2: "UNKNOWN"}
JAM_STATE = {0: "unknown/disabled", 1: "OK — no jamming", 2: "WARNING", 3: "CRITICAL"}


def ubx_checksum(payload):
    ck_a = ck_b = 0
    for b in payload:
        ck_a = (ck_a + b) & 0xFF
        ck_b = (ck_b + ck_a) & 0xFF
    return bytes((ck_a, ck_b))


def ubx_frame(cls, mid, payload=b""):
    body = bytes((cls, mid)) + struct.pack("<H", len(payload)) + payload
    return UBX_SYNC + body + ubx_checksum(body)


def ubx_poll(cls, mid):
    return ubx_frame(cls, mid)


class UbxParser:
    """Feed bytes, get back a list of (cls, mid, payload) for valid frames."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf += data
        out = []
        i = 0
        n = len(self.buf)
        while i < n - 7:
            if self.buf[i] != 0xB5 or self.buf[i + 1] != 0x62:
                i += 1
                continue
            cls, mid = self.buf[i + 2], self.buf[i + 3]
            ln = self.buf[i + 4] | (self.buf[i + 5] << 8)
            end = i + 6 + ln + 2
            if end > n:
                break  # incomplete; wait for more
            body = self.buf[i + 2:i + 6 + ln]
            ck = bytes(self.buf[i + 6 + ln:end])
            if ubx_checksum(body) == ck:
                out.append((cls, mid, bytes(self.buf[i + 6:i + 6 + ln])))
                i = end
            else:
                i += 1
        # keep the unconsumed tail
        self.buf = self.buf[i:]
        if len(self.buf) > 8192:           # runaway guard
            self.buf = self.buf[-4096:]
        return out


def apply_ubx(state, cls, mid, p):
    """Map a decoded UBX message into the shared state dict (already locked)."""
    if cls == 0x01 and mid == 0x07 and len(p) >= 92:        # NAV-PVT
        valid = p[11]
        fix_type = p[20]
        flags = p[21]
        num_sv = p[23]
        lon, lat, height, hmsl, h_acc, v_acc = struct.unpack_from("<iiiiII", p, 24)
        gspeed, head_mot, s_acc, head_acc = struct.unpack_from("<iiII", p, 60)
        pdop = struct.unpack_from("<H", p, 76)[0]
        year, month, day = struct.unpack_from("<HBB", p, 4)
        hour, minute, sec = p[8], p[9], p[10]
        carr = (flags >> 6) & 0x3
        state["fix"].update(type_raw=fix_type, label=FIX_UBX.get(fix_type, "?"),
                            quality=_quality_from_ubx(fix_type, carr),
                            gnss_ok=bool(flags & 1), carr_soln=carr)
        state["pos"].update(lat=lat * 1e-7, lon=lon * 1e-7, alt_msl_m=hmsl / 1000.0,
                            alt_ell_m=height / 1000.0, h_acc_m=h_acc / 1000.0,
                            v_acc_m=v_acc / 1000.0, valid=bool(flags & 1))
        spd = gspeed / 1000.0
        state["vel"].update(ground_speed_mps=spd, ground_speed_kmh=spd * 3.6,
                            heading_deg=head_mot * 1e-5, speed_acc_mps=s_acc / 1000.0,
                            head_acc_deg=head_acc * 1e-5)
        state["dop"]["pdop"] = pdop * 0.01
        state["sats"]["num_used"] = num_sv
        t_acc = struct.unpack_from("<I", p, 12)[0]
        fully = bool(valid & 0x04)
        if fully:
            state["time"].update(
                utc="%04d-%02d-%02d %02d:%02d:%02dZ" % (year, month, day, hour, minute, sec),
                t_acc_s=t_acc / 1e9, valid=True)

    elif cls == 0x01 and mid == 0x04 and len(p) >= 18:      # NAV-DOP
        g, pd, t, v, h, n, e = struct.unpack_from("<HHHHHHH", p, 4)
        state["dop"].update(gdop=g * 0.01, pdop=pd * 0.01, tdop=t * 0.01,
                            vdop=v * 0.01, hdop=h * 0.01)

    elif cls == 0x01 and mid == 0x35 and len(p) >= 8:       # NAV-SAT
        num = p[5]
        sats = []
        for k in range(num):
            off = 8 + 12 * k
            if off + 12 > len(p):
                break
            gnss, svid, cno = p[off], p[off + 1], p[off + 2]
            elev = struct.unpack_from("<b", p, off + 3)[0]
            azim = struct.unpack_from("<h", p, off + 4)[0]
            fl = struct.unpack_from("<I", p, off + 8)[0]
            used = bool(fl & 0x08)
            health = (fl >> 4) & 0x3
            sats.append({"gnss": GNSS_NAMES.get(gnss, "?"), "gnss_id": gnss,
                         "svid": svid, "cno": cno, "elev": elev, "azim": azim,
                         "used": used, "health": health})
        state["sats"]["list"] = sats
        state["sats"]["num_seen"] = len(sats)

    elif cls == 0x01 and mid == 0x03 and len(p) >= 16:      # NAV-STATUS
        ttff, msss = struct.unpack_from("<II", p, 8)
        state["status"].update(available=True, ttff_s=ttff / 1000.0,
                               rx_uptime_s=msss / 1000.0)

    elif cls == 0x0A and mid == 0x38 and len(p) >= 4:       # MON-RF
        nblk = p[1]
        if nblk >= 1 and len(p) >= 4 + 24:
            o = 4
            jam = p[o + 1] & 0x3
            ant_status = p[o + 2]
            ant_power = p[o + 3]
            noise, agc = struct.unpack_from("<HH", p, o + 12)
            jam_ind = p[o + 16]
            state["rf"].update(available=True, ant_status=ANT_STATUS.get(ant_status, "?"),
                               ant_power=ANT_POWER.get(ant_power, "?"), noise=noise,
                               agc=agc, agc_pct=round(agc / 8191 * 100),
                               jam_state=JAM_STATE.get(jam, "?"), jam_ind=jam_ind)

    elif cls == 0x0A and mid == 0x09 and len(p) >= 60:      # MON-HW (fallback)
        if not state["rf"]["available"]:
            noise, agc = struct.unpack_from("<HH", p, 16)
            ant_status, ant_power, flags = p[20], p[21], p[22]
            jam = (flags >> 2) & 0x3
            jam_ind = p[45] if len(p) > 45 else None
            state["rf"].update(available=True, ant_status=ANT_STATUS.get(ant_status, "?"),
                               ant_power=ANT_POWER.get(ant_power, "?"), noise=noise,
                               agc=agc, agc_pct=round(agc / 8191 * 100),
                               jam_state=JAM_STATE.get(jam, "?"), jam_ind=jam_ind)

    elif cls == 0x0A and mid == 0x04 and len(p) >= 40:      # MON-VER
        sw = p[0:30].split(b"\x00")[0].decode("latin-1", "replace")
        hw = p[30:40].split(b"\x00")[0].decode("latin-1", "replace")
        model = protver = None
        gnss = []
        off = 40
        while off + 30 <= len(p):
            ext = p[off:off + 30].split(b"\x00")[0].decode("latin-1", "replace")
            off += 30
            if ext.startswith("MOD="):
                model = ext[4:]
            elif ext.startswith("PROTVER="):
                protver = ext[8:]
            elif any(g in ext for g in ("GPS", "GLO", "GAL", "BDS")) and ";" in ext:
                gnss.append(ext)
        state["receiver"].update(available=True, model=model or "u-blox", sw=sw, hw=hw,
                                 protver=protver, gnss_supported="; ".join(gnss) or None)


def _quality_from_ubx(fix_type, carr):
    if fix_type in (3, 4):
        return 4 if carr == 2 else (3 if carr == 1 else 2)   # 3D / RTK
    if fix_type == 2:
        return 1                                             # 2D
    return 0                                                 # none


# ---------------------------------------------------------------------------
# MAVLink (v1 + v2) parsing — minimal, only the GPS-relevant messages
# ---------------------------------------------------------------------------

# msgid -> (name, struct_fmt, field_names, full_payload_len, crc_extra)
MAV_MSGS = {
    0:  ("HEARTBEAT", "<IBBBBB", ["custom_mode", "type", "autopilot", "base_mode",
                                  "system_status", "mavlink_version"], 9, 50),
    2:  ("SYSTEM_TIME", "<QI", ["time_unix_usec", "time_boot_ms"], 12, 137),
    24: ("GPS_RAW_INT", "<QiiiHHHHBBiIIIIH",
         ["time_usec", "lat", "lon", "alt", "eph", "epv", "vel", "cog",
          "fix_type", "satellites_visible", "alt_ellipsoid", "h_acc", "v_acc",
          "vel_acc", "hdg_acc", "yaw"], 52, 24),
    25: ("GPS_STATUS", "<B20B20B20B20B20B",
         ["satellites_visible", "prn", "used", "elev", "azim", "snr"], 101, 23),
    33: ("GLOBAL_POSITION_INT", "<IiiiihhhH",
         ["time_boot_ms", "lat", "lon", "alt", "relative_alt",
          "vx", "vy", "vz", "hdg"], 28, 104),
}

FIX_MAV = {0: "No GPS", 1: "No Fix", 2: "2D Fix", 3: "3D Fix", 4: "DGPS",
           5: "RTK Float", 6: "RTK Fixed", 7: "Static", 8: "PPP"}


def mav_crc_accumulate(data, crc=0xFFFF):
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


class MavParser:
    """Feed bytes, get back a list of (name, fields_dict) for known messages."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf += data
        out = []
        i = 0
        n = len(self.buf)
        while i < n:
            c = self.buf[i]
            if c == 0xFD:        # MAVLink v2
                if i + 12 > n:
                    break
                ln = self.buf[i + 1]
                incompat = self.buf[i + 2]
                signed = 13 if (incompat & 0x01) else 0
                total = 12 + ln + signed
                if i + total > n:
                    break
                msgid = self.buf[i + 7] | (self.buf[i + 8] << 8) | (self.buf[i + 9] << 16)
                payload = bytes(self.buf[i + 10:i + 10 + ln])
                crc = self.buf[i + 10 + ln] | (self.buf[i + 11 + ln] << 8)
                ok = self._check(self.buf[i + 1:i + 10 + ln], msgid, crc)
                if ok:
                    self._decode(msgid, payload, out)
                    i += total
                else:
                    i += 1
            elif c == 0xFE:      # MAVLink v1
                if i + 8 > n:
                    break
                ln = self.buf[i + 1]
                total = 8 + ln
                if i + total > n:
                    break
                msgid = self.buf[i + 5]
                payload = bytes(self.buf[i + 6:i + 6 + ln])
                crc = self.buf[i + 6 + ln] | (self.buf[i + 7 + ln] << 8)
                ok = self._check(self.buf[i + 1:i + 6 + ln], msgid, crc)
                if ok:
                    self._decode(msgid, payload, out)
                    i += total
                else:
                    i += 1
            else:
                i += 1
        self.buf = self.buf[i:]
        if len(self.buf) > 8192:
            self.buf = self.buf[-4096:]
        return out

    def _check(self, header_and_payload, msgid, crc):
        spec = MAV_MSGS.get(msgid)
        if not spec:
            return False
        calc = mav_crc_accumulate(header_and_payload)
        calc = mav_crc_accumulate(bytes((spec[4],)), calc)
        return calc == crc

    def _decode(self, msgid, payload, out):
        spec = MAV_MSGS.get(msgid)
        if not spec:
            return
        name, fmt, names, full_len, _ = spec
        if len(payload) < full_len:        # v2 zero-truncation -> pad back out
            payload = payload + b"\x00" * (full_len - len(payload))
        else:
            payload = payload[:full_len]
        try:
            vals = struct.unpack(fmt, payload)
        except struct.error:
            return
        if name == "GPS_STATUS":
            d = {"satellites_visible": vals[0],
                 "prn": vals[1:21], "used": vals[21:41], "elev": vals[41:61],
                 "azim": vals[61:81], "snr": vals[81:101]}
        else:
            d = dict(zip(names, vals))
        out.append((name, d))


def apply_mav(state, name, d):
    if name == "GPS_RAW_INT":
        ft = d["fix_type"]
        state["fix"].update(type_raw=ft, label=FIX_MAV.get(ft, "?"),
                            quality=_quality_from_mav(ft),
                            gnss_ok=ft >= 2, carr_soln=(2 if ft == 6 else 1 if ft == 5 else 0))
        if ft >= 2:
            state["pos"].update(lat=d["lat"] * 1e-7, lon=d["lon"] * 1e-7,
                                alt_msl_m=d["alt"] / 1000.0,
                                alt_ell_m=(d["alt_ellipsoid"] / 1000.0) if d["alt_ellipsoid"] else None,
                                h_acc_m=(d["h_acc"] / 1000.0) if d["h_acc"] else None,
                                v_acc_m=(d["v_acc"] / 1000.0) if d["v_acc"] else None,
                                valid=True)
        state["sats"]["num_used"] = d["satellites_visible"]
        if d["eph"] not in (0, 0xFFFF):
            state["dop"]["hdop"] = d["eph"] / 100.0
        if d["epv"] not in (0, 0xFFFF):
            state["dop"]["vdop"] = d["epv"] / 100.0
        if d["vel"] not in (0, 0xFFFF):
            spd = d["vel"] / 100.0
            state["vel"].update(ground_speed_mps=spd, ground_speed_kmh=spd * 3.6)
        if d["cog"] not in (0, 0xFFFF):
            state["vel"]["heading_deg"] = d["cog"] / 100.0

    elif name == "GPS_STATUS":
        sats = []
        for k in range(min(20, d["satellites_visible"] or 20)):
            prn = d["prn"][k]
            snr = d["snr"][k]
            if prn == 0 and snr == 0:
                continue
            sats.append({"gnss": "GNSS", "gnss_id": -1, "svid": prn, "cno": snr,
                         "elev": d["elev"][k], "azim": d["azim"][k] * 2,  # 0-179 -> deg
                         "used": bool(d["used"][k]), "health": 0})
        if sats:
            state["sats"]["list"] = sats
            state["sats"]["num_seen"] = len(sats)

    elif name == "GLOBAL_POSITION_INT":
        if state["pos"]["lat"] is None and d["lat"]:
            state["pos"].update(lat=d["lat"] * 1e-7, lon=d["lon"] * 1e-7,
                                alt_msl_m=d["alt"] / 1000.0)
        if d["hdg"] not in (0, 0xFFFF):
            state["vel"]["heading_deg"] = d["hdg"] / 100.0

    elif name == "SYSTEM_TIME":
        us = d["time_unix_usec"]
        if us > 0:
            t = time.gmtime(us / 1e6)
            state["time"].update(utc=time.strftime("%Y-%m-%d %H:%M:%SZ", t), valid=True)


def _quality_from_mav(ft):
    if ft >= 4:
        return 4 if ft >= 5 else 3      # DGPS/RTK
    if ft == 3:
        return 2
    if ft == 2:
        return 1
    return 0


# ---------------------------------------------------------------------------
# Source detection
# ---------------------------------------------------------------------------

class Source:
    def __init__(self, label, port, protocol, baud):
        self.label = label
        self.port = port
        self.protocol = protocol     # "ubx" | "mavlink"
        self.baud = baud

    def __repr__(self):
        return f"{self.label}  [{self.port} · {self.protocol} · {self.baud}]"


PIXHAWK_HINTS = ("ArduPilot", "PX4", "Pixhawk", "Holybro", "Hex_", "ProfiCNC",
                 "3D_Robotics", "CubePilot", "mRo", "FMU")


def detect_sources():
    """Return a prioritised list of plausible Source objects."""
    found = []
    byid = sorted(glob.glob("/dev/serial/by-id/*"))
    for link in byid:
        name = os.path.basename(link)
        try:
            real = os.path.realpath(link)
        except OSError:
            real = link
        if "FTDI" in name or "FT232" in name:
            found.append(Source("FTDI FT232R (GPS direct)", real, "ubx", 230400))
        elif "Raspberry_Pi_Pico" in name or "Pico" in name:
            found.append(Source("Pico MAVLink bridge", real, "mavlink", 115200))
        elif any(h in name for h in PIXHAWK_HINTS):
            found.append(Source("Pixhawk (USB)", real, "mavlink", 115200))
    # Fallback: bare ttyACM/ttyUSB with no by-id classification -> sniff later
    classified = {s.port for s in found}
    for dev in sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*")):
        if os.path.realpath(dev) not in classified:
            proto = "mavlink" if "ACM" in dev else "ubx"
            baud = 115200 if proto == "mavlink" else 230400
            found.append(Source(f"Unknown ({dev})", dev, proto, baud))
    # Priority: FTDI/UBX first, then Pico, then Pixhawk, then unknown
    order = {"FTDI": 0, "Pico": 1, "Pixhawk": 2}
    found.sort(key=lambda s: next((v for k, v in order.items() if k in s.label), 9))
    return found


def sniff_protocol(port, baud, seconds=2.0):
    """Return ('ubx'|'mavlink'|None, working_baud) by listening briefly."""
    # MAVLink over USB-CDC ignores baud; UBX needs the right rate, so probe a few.
    candidates = [baud, 230400, 115200, 9600, 38400, 57600]
    seen = set()
    for b in candidates:
        if b in seen:
            continue
        seen.add(b)
        try:
            s = serial.Serial(port, b, timeout=0.3)
        except Exception:
            continue
        end = time.time() + seconds / len(candidates) * 1.5
        raw = b""
        while time.time() < end:
            raw += s.read(2048)
        s.close()
        if raw.count(b"\xb5\x62") >= 2:
            return "ubx", b
        if raw.count(b"\xfd") >= 2 or raw.count(b"\xfe") >= 2:
            return "mavlink", b
    return None, baud


# ---------------------------------------------------------------------------
# Reader thread
# ---------------------------------------------------------------------------

class Reader(threading.Thread):
    def __init__(self, state, source, poll=True):
        super().__init__(daemon=True)
        self.state = state
        self.source = source
        self.poll = poll
        self._stop = threading.Event()
        self._start_t = time.time()

    def stop(self):
        self._stop.set()

    def run(self):
        while not self._stop.is_set():
            try:
                self._session()
            except Exception as e:
                self.state.update(lambda s: s["meta"].update(connected=False))
                time.sleep(1.0)

    def _session(self):
        src = self.source
        ser = serial.Serial(src.port, src.baud, timeout=0.4)
        ser.reset_input_buffer()
        parser = UbxParser() if src.protocol == "ubx" else MavParser()
        self.state.update(lambda s: s["meta"].update(
            connected=True, source_label=src.label, protocol=src.protocol.upper(),
            port=src.port, baud=src.baud))

        last_pkt = time.time()
        win_start = time.time()
        win_bytes = 0
        win_msgs = 0
        last_poll = 0.0
        last_ver_poll = 0.0

        while not self._stop.is_set():
            now = time.time()

            # --- UBX: poll the messages that don't stream by default ---
            if self.poll and src.protocol == "ubx":
                if now - last_poll > 1.0:
                    for f in (ubx_poll(0x01, 0x35),   # NAV-SAT
                              ubx_poll(0x01, 0x03),   # NAV-STATUS
                              ubx_poll(0x0A, 0x38)):  # MON-RF
                        ser.write(f)
                    last_poll = now
                if now - last_ver_poll > 20.0:
                    ser.write(ubx_poll(0x0A, 0x04))   # MON-VER
                    ser.write(ubx_poll(0x0A, 0x09))   # MON-HW (fallback)
                    last_ver_poll = now

            data = ser.read(2048)
            if data:
                win_bytes += len(data)
                msgs = parser.feed(data)
                if msgs:
                    last_pkt = now
                    win_msgs += len(msgs)
                    def apply_all(s, msgs=msgs, proto=src.protocol):
                        for m in msgs:
                            if proto == "ubx":
                                apply_ubx(s, *m)
                            else:
                                apply_mav(s, m[0], m[1])
                    self.state.update(apply_all)

            # --- rolling 1 s rate window + liveness + interpretation ---
            if now - win_start >= 1.0:
                bps = int(win_bytes / (now - win_start))
                mps = int(win_msgs / (now - win_start))
                age = now - last_pkt
                up = now - self._start_t
                def meta_update(s, bps=bps, mps=mps, age=age, up=up):
                    s["meta"].update(bytes_per_s=bps, msgs_per_s=mps,
                                     last_update_age=round(age, 1), uptime_s=round(up),
                                     connected=age < 5.0)
                    s["interpretation"] = interpret(s)
                self.state.update(meta_update)
                win_start, win_bytes, win_msgs = now, 0, 0

            if not data:
                time.sleep(0.02)


# ---------------------------------------------------------------------------
# Plain-English interpretation ("what is happening")
# ---------------------------------------------------------------------------

def interpret(s):
    meta, fix, sats, rf = s["meta"], s["fix"], s["sats"], s["rf"]
    notes = []
    is_mav = meta["protocol"].upper().startswith("MAV")
    if is_mav:
        notes.append("Antenna/RF diagnostics need a direct FTDI/UBX connection.")

    age = meta["last_update_age"]
    if not meta["connected"] or age is None or age >= 5:
        return {"level": "error",
                "text": f"⚠ Link lost — no data from {meta['port']}. "
                        f"Check the cable, power, and that nothing else owns the port.",
                "notes": notes}

    best_cno = max((x["cno"] for x in sats["list"]), default=0)
    num = sats["num_used"] or sats["num_seen"]

    # antenna faults take priority (UBX only)
    if rf["available"] and rf["ant_status"] in ("OPEN", "SHORT"):
        return {"level": "error",
                "text": f"⚠ Antenna reports {rf['ant_status']} — check the u.FL connector / "
                        f"patch antenna. The receiver can't hear satellites until this is fixed.",
                "notes": notes}
    if rf["available"] and rf["jam_state"] in ("WARNING", "CRITICAL"):
        notes.append(f"RF interference: jamming state {rf['jam_state']} (CW {rf['jam_ind']}/255).")

    q = fix["quality"]
    if q >= 2:
        kind = "RTK" if q == 4 else ("RTK-float/DGPS" if q == 3 else "3D")
        ant = " Antenna OK." if rf["available"] and rf["ant_status"] == "OK" else ""
        pdop = s["dop"]["pdop"]
        return {"level": "ok",
                "text": f"✓ Healthy {kind} fix — {num} sats"
                        + (f", pDOP {pdop:.1f}" if pdop else "") + f".{ant}",
                "notes": notes}
    if q == 1:
        return {"level": "acquiring",
                "text": f"2D fix — {num} sats. Needs more satellites for a full 3D solution.",
                "notes": notes}
    # no fix
    if num == 0:
        clean = ""
        if rf["available"]:
            clean = (" Antenna OK and RF clean" if rf["ant_status"] == "OK"
                     else f" Antenna {rf['ant_status']}")
            clean += " →" if clean else ""
        return {"level": "error" if (rf["available"] and rf["ant_status"] != "OK") else "acquiring",
                "text": f"No fix — 0 satellites.{clean} Needs open sky and cold-start time "
                        f"(give it 3+ min outdoors).",
                "notes": notes}
    return {"level": "acquiring",
            "text": f"Acquiring — {num} sat(s) visible (best C/No {best_cno} dBHz), no fix yet. "
                    f"Give it open sky and a little time.",
            "notes": notes}


# ---------------------------------------------------------------------------
# HTTP server
# ---------------------------------------------------------------------------

class Handler(BaseHTTPRequestHandler):
    state = None  # set on the class before serving

    def log_message(self, *a):
        pass  # quiet

    def do_GET(self):
        if self.path.startswith("/data"):
            body = json.dumps(self.state.snapshot()).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path in ("/", "/index.html"):
            body = PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_error(404)


PAGE = r"""<!doctype html>
<html lang="en"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>GPS Dashboard — NEO-M9N</title>
<style>
  :root{--bg:#0b1120;--card:#111a2e;--card2:#0e1626;--line:#1e2c47;--txt:#e5ecf7;
        --mut:#8aa0c2;--ok:#22c55e;--warn:#f59e0b;--err:#ef4444;--acc:#38bdf8;}
  *{box-sizing:border-box}
  body{margin:0;background:var(--bg);color:var(--txt);
       font:14px/1.45 ui-sans-serif,system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
  header{display:flex;align-items:center;gap:14px;flex-wrap:wrap;
         padding:12px 18px;background:var(--card2);border-bottom:1px solid var(--line)}
  header h1{font-size:16px;margin:0;font-weight:650;letter-spacing:.3px}
  .dot{width:10px;height:10px;border-radius:50%;display:inline-block;background:var(--err)}
  .dot.on{background:var(--ok);box-shadow:0 0 8px var(--ok)}
  .src{color:var(--mut);font-size:12.5px}
  .pill{margin-left:auto;font-size:12px;color:var(--mut);
        border:1px solid var(--line);border-radius:999px;padding:3px 10px}
  .banner{margin:14px 18px;padding:14px 18px;border-radius:12px;border:1px solid var(--line);
          display:flex;align-items:center;gap:18px;background:var(--card)}
  .banner .fix{font-size:30px;font-weight:750}
  .banner .sub{color:var(--mut)}
  .banner.ok{border-color:#176534;background:#0c2417}
  .banner.acquiring{border-color:#7c5410;background:#241a06}
  .banner.error{border-color:#7f1d1d;background:#240b0b}
  .what{margin:0 18px 14px;padding:12px 16px;border-radius:10px;background:var(--card2);
        border:1px solid var(--line)}
  .what .lead{font-weight:600}
  .what .notes{color:var(--mut);font-size:12.5px;margin-top:4px}
  .grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(290px,1fr));
        gap:14px;padding:0 18px 26px}
  .card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px 16px}
  .card h2{margin:0 0 10px;font-size:12px;text-transform:uppercase;letter-spacing:.8px;
           color:var(--acc);font-weight:650}
  .kv{display:flex;justify-content:space-between;gap:10px;padding:3px 0;border-bottom:1px dashed #16223a}
  .kv:last-child{border-bottom:0}
  .kv .k{color:var(--mut)}
  .kv .v{font-variant-numeric:tabular-nums;text-align:right}
  .na{color:#5b6e8c;font-style:italic}
  .wide{grid-column:1/-1}
  canvas{display:block;width:100%;background:var(--card2);border-radius:10px}
  .legend{display:flex;flex-wrap:wrap;gap:10px;margin-top:8px;font-size:12px;color:var(--mut)}
  .legend span{display:inline-flex;align-items:center;gap:5px}
  .sw{width:10px;height:10px;border-radius:2px;display:inline-block}
  footer{color:#52647f;font-size:11.5px;text-align:center;padding:8px 0 22px}
  .good{color:var(--ok)}.mid{color:var(--warn)}.bad{color:var(--err)}
</style></head>
<body>
<header>
  <span id="dot" class="dot"></span>
  <h1>NEO-M9N GPS Dashboard</h1>
  <span id="src" class="src">connecting…</span>
  <span id="rate" class="pill">—</span>
</header>

<div id="banner" class="banner error">
  <div><div id="fix" class="fix">—</div><div id="fixsub" class="sub">no data</div></div>
</div>

<div id="what" class="what"><div id="whatlead" class="lead">—</div>
  <div id="whatnotes" class="notes"></div></div>

<div class="grid">
  <div class="card wide">
    <h2>Satellites — sky view &amp; signal</h2>
    <div style="display:grid;grid-template-columns:240px 1fr;gap:14px;align-items:start">
      <canvas id="sky" width="240" height="240" style="max-width:240px"></canvas>
      <canvas id="bars" width="560" height="240"></canvas>
    </div>
    <div class="legend" id="legend"></div>
  </div>

  <div class="card"><h2>Position</h2>
    <div class="kv"><span class="k">Latitude</span><span class="v" id="lat">—</span></div>
    <div class="kv"><span class="k">Longitude</span><span class="v" id="lon">—</span></div>
    <div class="kv"><span class="k">Altitude (MSL)</span><span class="v" id="altmsl">—</span></div>
    <div class="kv"><span class="k">Altitude (ellip.)</span><span class="v" id="altell">—</span></div>
    <div class="kv"><span class="k">Horiz. accuracy</span><span class="v" id="hacc">—</span></div>
    <div class="kv"><span class="k">Vert. accuracy</span><span class="v" id="vacc">—</span></div>
    <div class="kv"><span class="k">Map</span><span class="v"><a id="map" href="#" target="_blank" style="color:var(--acc)">—</a></span></div>
  </div>

  <div class="card"><h2>Accuracy / DOP</h2>
    <div class="kv"><span class="k">pDOP</span><span class="v" id="pdop">—</span></div>
    <div class="kv"><span class="k">hDOP</span><span class="v" id="hdop">—</span></div>
    <div class="kv"><span class="k">vDOP</span><span class="v" id="vdop">—</span></div>
    <div class="kv"><span class="k">gDOP</span><span class="v" id="gdop">—</span></div>
    <div class="kv"><span class="k">Satellites used</span><span class="v" id="numused">—</span></div>
    <div class="kv"><span class="k">Satellites seen</span><span class="v" id="numseen">—</span></div>
  </div>

  <div class="card"><h2>Motion</h2>
    <div class="kv"><span class="k">Ground speed</span><span class="v" id="gspeed">—</span></div>
    <div class="kv"><span class="k">Speed (km/h)</span><span class="v" id="gspeedk">—</span></div>
    <div class="kv"><span class="k">Heading</span><span class="v" id="head">—</span></div>
    <div class="kv"><span class="k">Speed accuracy</span><span class="v" id="sacc">—</span></div>
    <div class="kv"><span class="k">Heading accuracy</span><span class="v" id="hdgacc">—</span></div>
  </div>

  <div class="card"><h2>Time</h2>
    <div class="kv"><span class="k">UTC</span><span class="v" id="utc">—</span></div>
    <div class="kv"><span class="k">Time accuracy</span><span class="v" id="tacc">—</span></div>
    <div class="kv"><span class="k">Time valid</span><span class="v" id="tvalid">—</span></div>
    <div class="kv"><span class="k">Time to first fix</span><span class="v" id="ttff">—</span></div>
    <div class="kv"><span class="k">Receiver uptime</span><span class="v" id="rxup">—</span></div>
  </div>

  <div class="card"><h2>Antenna &amp; RF health</h2>
    <div class="kv"><span class="k">Antenna status</span><span class="v" id="ant">—</span></div>
    <div class="kv"><span class="k">Antenna power</span><span class="v" id="antpwr">—</span></div>
    <div class="kv"><span class="k">Noise level</span><span class="v" id="noise">—</span></div>
    <div class="kv"><span class="k">AGC</span><span class="v" id="agc">—</span></div>
    <div class="kv"><span class="k">Jamming</span><span class="v" id="jam">—</span></div>
    <div class="kv"><span class="k">CW jamming ind.</span><span class="v" id="jamind">—</span></div>
  </div>

  <div class="card"><h2>Receiver</h2>
    <div class="kv"><span class="k">Model</span><span class="v" id="model">—</span></div>
    <div class="kv"><span class="k">Firmware</span><span class="v" id="sw">—</span></div>
    <div class="kv"><span class="k">Hardware</span><span class="v" id="hw">—</span></div>
    <div class="kv"><span class="k">Protocol ver.</span><span class="v" id="protver">—</span></div>
    <div class="kv"><span class="k">Link</span><span class="v" id="linkinfo">—</span></div>
  </div>
</div>
<footer>gps_dashboard.py · polling /data every second · read-only</footer>

<script>
const CONST_COLORS={GPS:"#4ade80",GLO:"#f87171",GAL:"#60a5fa",BDS:"#fbbf24",
  SBAS:"#c084fc",QZSS:"#f472b6",IMES:"#94a3b8",GNSS:"#38bdf8","?":"#94a3b8"};
const $=id=>document.getElementById(id);
function set(id,v,na="—"){const e=$(id);if(e)e.textContent=(v===null||v===undefined||v==="")?na:v;}
function fnum(v,d,u=""){return (v===null||v===undefined)?null:v.toFixed(d)+u;}

function cnoColor(c){return c>=40?"good":c>=25?"mid":"bad";}

function drawSky(sats){
  const cv=$("sky"),x=cv.getContext("2d"),W=cv.width,H=cv.height,cx=W/2,cy=H/2,R=W/2-14;
  x.clearRect(0,0,W,H);
  x.strokeStyle="#24344f";x.fillStyle="#6b80a3";x.font="10px sans-serif";
  for(let e=0;e<=90;e+=30){const r=R*(1-e/90);x.beginPath();x.arc(cx,cy,r,0,7);x.stroke();}
  x.beginPath();x.moveTo(cx,cy-R);x.lineTo(cx,cy+R);x.moveTo(cx-R,cy);x.lineTo(cx+R,cy);x.stroke();
  x.textAlign="center";x.fillText("N",cx,cy-R-3);x.fillText("S",cx,cy+R+9);
  x.fillText("E",cx+R+6,cy+3);x.fillText("W",cx-R-6,cy+3);
  for(const s of sats){
    if(s.elev===null||s.elev<0)continue;
    const r=R*(1-s.elev/90),a=(s.azim-90)*Math.PI/180;
    const px=cx+r*Math.cos(a),py=cy+r*Math.sin(a);
    x.beginPath();x.arc(px,py,s.used?5.5:4,0,7);
    x.fillStyle=CONST_COLORS[s.gnss]||"#94a3b8";x.globalAlpha=s.used?1:0.55;x.fill();
    x.globalAlpha=1;
    if(s.used){x.lineWidth=1.5;x.strokeStyle="#fff";x.stroke();}
  }
}
function drawBars(sats){
  const cv=$("bars"),x=cv.getContext("2d"),W=cv.width,H=cv.height;
  x.clearRect(0,0,W,H);
  if(!sats.length){x.fillStyle="#5b6e8c";x.font="13px sans-serif";x.textAlign="center";
    x.fillText("no satellites in view",W/2,H/2);return;}
  const ss=sats.slice().sort((a,b)=>b.cno-a.cno);
  const n=ss.length,pad=24,bw=Math.min(34,(W-pad)/n-4),gap=((W-pad)-bw*n)/(n+1);
  const maxC=50,base=H-26,top=10;
  x.strokeStyle="#243049";x.fillStyle="#5b6e8c";x.font="9px sans-serif";x.textAlign="right";
  for(let c=0;c<=50;c+=10){const y=base-(base-top)*c/maxC;x.beginPath();x.moveTo(pad,y);x.lineTo(W,y);x.stroke();x.fillText(c,pad-3,y+3);}
  ss.forEach((s,i)=>{
    const cx=pad+gap+i*(bw+gap);
    const h=Math.max(2,(base-top)*Math.min(s.cno,maxC)/maxC);
    x.fillStyle=CONST_COLORS[s.gnss]||"#94a3b8";x.globalAlpha=s.used?1:0.5;
    x.fillRect(cx,base-h,bw,h);x.globalAlpha=1;
    if(s.used){x.strokeStyle="#fff";x.lineWidth=1;x.strokeRect(cx+.5,base-h+.5,bw-1,h-1);}
    x.save();x.translate(cx+bw/2,base+3);x.fillStyle="#8aa0c2";x.font="9px sans-serif";
    x.textAlign="left";x.rotate(Math.PI/2);x.fillText((s.svid),0,3);x.restore();
    x.fillStyle="#cdd9ee";x.font="9px sans-serif";x.textAlign="center";
    if(s.cno>0)x.fillText(s.cno,cx+bw/2,base-h-3);
  });
}
function legend(sats){
  const present=[...new Set(sats.map(s=>s.gnss))];
  $("legend").innerHTML = present.length
    ? present.map(g=>`<span><i class="sw" style="background:${CONST_COLORS[g]||'#94a3b8'}"></i>${g}</span>`).join("")
      + `<span style="margin-left:6px">▣ outlined = used in fix</span>`
    : "";
}

async function tick(){
  let d; try{ d=await (await fetch("/data",{cache:"no-store"})).json(); }
  catch(e){ $("dot").className="dot"; $("src").textContent="dashboard unreachable"; return; }
  const m=d.meta;
  $("dot").className="dot"+(m.connected?" on":"");
  $("src").textContent=`${m.source_label} · ${m.protocol} · ${m.baud||"USB"}`;
  $("rate").textContent=`${m.msgs_per_s} msg/s · ${m.bytes_per_s} B/s` +
      (m.last_update_age!=null?` · ${m.last_update_age}s ago`:"");

  // banner + interpretation
  const it=d.interpretation;
  $("banner").className="banner "+(it.level||"error");
  $("fix").textContent=d.fix.label||"—";
  $("fixsub").textContent=(d.sats.num_used||0)+" sats used · "+(d.sats.num_seen||0)+" seen";
  $("whatlead").textContent=it.text||"—";
  $("whatnotes").textContent=(it.notes||[]).join("  •  ");

  // position
  const p=d.pos;
  set("lat",p.lat!=null?p.lat.toFixed(7)+"°":null);
  set("lon",p.lon!=null?p.lon.toFixed(7)+"°":null);
  set("altmsl",fnum(p.alt_msl_m,1," m"));
  set("altell",fnum(p.alt_ell_m,1," m"));
  set("hacc",fnum(p.h_acc_m,2," m"));
  set("vacc",fnum(p.v_acc_m,2," m"));
  const map=$("map");
  if(p.lat!=null&&p.lon!=null){map.textContent="open in OSM";
    map.href=`https://www.openstreetmap.org/?mlat=${p.lat}&mlon=${p.lon}#map=18/${p.lat}/${p.lon}`;}
  else{map.textContent="—";map.removeAttribute("href");}

  // dop
  set("pdop",fnum(d.dop.pdop,2));set("hdop",fnum(d.dop.hdop,2));
  set("vdop",fnum(d.dop.vdop,2));set("gdop",fnum(d.dop.gdop,2));
  set("numused",d.sats.num_used);set("numseen",d.sats.num_seen);

  // motion
  set("gspeed",fnum(d.vel.ground_speed_mps,2," m/s"));
  set("gspeedk",fnum(d.vel.ground_speed_kmh,1," km/h"));
  set("head",fnum(d.vel.heading_deg,1,"°"));
  set("sacc",fnum(d.vel.speed_acc_mps,2," m/s"));
  set("hdgacc",fnum(d.vel.head_acc_deg,1,"°"));

  // time
  set("utc",d.time.utc);
  set("tacc",d.time.t_acc_s!=null?(d.time.t_acc_s*1e9).toFixed(0)+" ns":null);
  set("tvalid",d.time.valid?"yes":"no");
  set("ttff",d.status.available?fnum(d.status.ttff_s,1," s"):null);
  set("rxup",d.status.available?fnum(d.status.rx_uptime_s,0," s"):null);

  // rf
  const rf=d.rf;
  if(rf.available){
    set("ant",rf.ant_status);set("antpwr",rf.ant_power);
    set("noise",rf.noise);set("agc",rf.agc!=null?rf.agc+" ("+rf.agc_pct+"%)":null);
    set("jam",rf.jam_state);set("jamind",rf.jam_ind!=null?rf.jam_ind+"/255":null);
  }else{["ant","antpwr","noise","agc","jam","jamind"].forEach(i=>{
    const e=$(i);e.textContent="N/A via MAVLink";e.className="v na";});}

  // receiver
  const r=d.receiver;
  set("model",r.model);set("sw",r.sw);set("hw",r.hw);set("protver",r.protver);
  set("linkinfo",`${m.port}`);

  const sats=d.sats.list||[];
  drawSky(sats);drawBars(sats);legend(sats);
}
tick();setInterval(tick,1000);
</script>
</body></html>
"""


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description="Real-time GPS dashboard (UBX + MAVLink).")
    ap.add_argument("--source", choices=["auto", "ftdi", "pico", "pixhawk"], default="auto")
    ap.add_argument("--port", help="serial device (overrides auto-detect)")
    ap.add_argument("--protocol", choices=["ubx", "mavlink"], help="force protocol")
    ap.add_argument("--baud", type=int, help="force baud rate")
    ap.add_argument("--http-port", type=int, default=8080)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--list", action="store_true", help="list detected sources and exit")
    ap.add_argument("--no-poll", action="store_true", help="UBX: do not send poll requests")
    ap.add_argument("--open", action="store_true", help="open a browser on start")
    args = ap.parse_args()

    detected = detect_sources()

    if args.list:
        if not detected:
            print("No serial sources detected.")
        for i, s in enumerate(detected):
            print(f"  [{i}] {s}")
        return

    # Resolve which source to use
    source = None
    if args.port:
        proto = args.protocol
        baud = args.baud or (115200 if proto == "mavlink" else 230400)
        if not proto:
            print(f"Sniffing protocol on {args.port} …")
            proto, baud = sniff_protocol(args.port, baud)
            if not proto:
                sys.exit(f"Could not detect a GPS/MAVLink stream on {args.port}.")
        source = Source(f"Manual ({args.port})", args.port, proto, args.baud or baud)
    elif args.source != "auto":
        key = {"ftdi": "FTDI", "pico": "Pico", "pixhawk": "Pixhawk"}[args.source]
        source = next((s for s in detected if key in s.label), None)
        if not source:
            sys.exit(f"Requested source '{args.source}' not found. Try --list.")
    else:
        if not detected:
            sys.exit("No serial sources detected. Plug in the FTDI/Pico/Pixhawk, "
                     "or pass --port. Use --list to see what's connected.")
        source = detected[0]
        # If an 'unknown' bare port won the race, sniff to confirm protocol
        if source.label.startswith("Unknown"):
            print(f"Sniffing protocol on {source.port} …")
            proto, baud = sniff_protocol(source.port, source.baud)
            if proto:
                source.protocol, source.baud = proto, baud

    if args.protocol:
        source.protocol = args.protocol
    if args.baud:
        source.baud = args.baud

    print(f"Using source: {source}")
    if len(detected) > 1:
        print("Other detected sources (use --source / --port to pick):")
        for s in detected[1:]:
            print(f"   - {s}")

    state = GpsState()
    reader = Reader(state, source, poll=not args.no_poll)
    reader.start()

    Handler.state = state
    httpd = ThreadingHTTPServer((args.host, args.http_port), Handler)
    url = f"http://{args.host}:{args.http_port}/"
    print(f"\nGPS dashboard:  {url}")
    print("Ctrl-C to stop.\n")
    if args.open:
        try:
            webbrowser.open(url)
        except Exception:
            pass
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping…")
    finally:
        reader.stop()
        httpd.server_close()


if __name__ == "__main__":
    main()
