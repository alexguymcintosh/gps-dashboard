# GPS Dashboard

A single-file, real-time web dashboard for u-blox GPS receivers (built for a
**NEO-M9N**), with zero setup beyond `pyserial`. Plug the receiver in, run one
command, open a browser.

It auto-detects how the GPS is connected and speaks the right protocol:

| Connection | Protocol | Data available |
|---|---|---|
| USB-to-UART adapter (e.g. FTDI FT232R) straight to the GPS | **UBX** | everything, including antenna / RF health |
| Through a flight controller — Pixhawk USB, or a Pico/transparent MAVLink bridge | **MAVLink 2** | fix, position, satellites, DOP, motion, time |

Panels a given source can't provide (antenna/RF status is UBX-only) are shown
as *"N/A via MAVLink"*, and the diagnostics line explains why.

## Features

- **Live fix banner** with a plain-English "what's happening" readout, e.g.
  *"✓ Healthy 3D fix — 12 sats, pDOP 1.4. Antenna OK"*,
  *"No fix — 0 sats, antenna OK → needs open sky and cold-start time"*,
  *"⚠ Antenna reports OPEN — check the u.FL connector"*, *"⚠ Link lost"*.
- **Sky plot** — polar elevation/azimuth view, north-up, coloured by
  constellation (GPS/GLONASS/Galileo/BeiDou/SBAS/QZSS), satellites used in the
  fix highlighted.
- **Per-satellite C/No signal bars.**
- **Position** (+ OpenStreetMap link), horizontal/vertical accuracy.
- **Accuracy / DOP** (pDOP, hDOP, vDOP, gDOP, tDOP).
- **Motion** — ground speed, heading, accuracies.
- **Time** — UTC, time accuracy, time-to-first-fix, receiver uptime.
- **Antenna & RF health** (UBX) — antenna status/power, noise, AGC, jamming.
- **Receiver info** — model, firmware, protocol version.

Refreshes about once per second with no page reloads. The web page is
self-contained (no internet / CDN required), so it works fully offline — handy
on a robot.

## Requirements

- Python 3.8+
- [`pyserial`](https://pypi.org/project/pyserial/)

```bash
pip install pyserial
```

The MAVLink parser is hand-rolled — **no `pymavlink` dependency.**

## Usage

```bash
python3 gps_dashboard.py                 # auto-detect source, serve on http://localhost:8080
python3 gps_dashboard.py --list          # list detected serial sources and exit
python3 gps_dashboard.py --open          # also open a browser

# Force a specific source / port / protocol:
python3 gps_dashboard.py --source ftdi
python3 gps_dashboard.py --port /dev/ttyUSB0 --protocol ubx --baud 230400
python3 gps_dashboard.py --port /dev/ttyACM0 --protocol mavlink

# Serve elsewhere:
python3 gps_dashboard.py --host 0.0.0.0 --http-port 9000
```

### Options

| Flag | Default | Description |
|---|---|---|
| `--source {auto,ftdi,pico,pixhawk}` | `auto` | pick a detected source by kind |
| `--port PORT` | auto | serial device (overrides auto-detect) |
| `--protocol {ubx,mavlink}` | auto | force the protocol |
| `--baud N` | 230400 (UBX) / 115200 (MAVLink) | force baud rate |
| `--host HOST` | `127.0.0.1` | bind address for the web server |
| `--http-port N` | `8080` | web server port |
| `--list` | — | print detected sources and exit |
| `--no-poll` | — | UBX: don't send poll requests (passive listen only) |
| `--open` | — | open a browser on startup |

## Safety / non-destructive

The tool is read-only. On the UBX path it only *polls* messages
(`NAV-SAT`, `NAV-STATUS`, `MON-RF`, `MON-VER`) — it never writes configuration
to the receiver's flash. On the MAVLink path it only listens. Running it will
not disturb a flight controller's settings.

> Note: the MAVLink per-satellite sky/signal view depends on the flight
> controller streaming `GPS_STATUS`. If you see a satellite *count* but no
> individual bars over a MAVLink link, that message isn't being streamed —
> fix/position/DOP are unaffected.

## How it works

```
GPS ──UBX/MAVLink──> serial port
                         │
              ┌──────────▼───────────┐
              │   gps_dashboard.py    │
              │  • serial reader thr. │  parses UBX or MAVLink2
              │  • UBX poller         │  polls NAV-SAT/STATUS/MON-RF/VER
              │  • http.server        │  serves page + /data JSON
              └──────────┬───────────┘
                         │  fetch('/data') every 1s
              ┌──────────▼───────────┐
              │   browser dashboard   │  http://localhost:8080
              └───────────────────────┘
```

Standard library only (plus `pyserial`): `http.server` serves the embedded HTML
page and a `/data` JSON endpoint that the page polls once a second.

## License

MIT — see [LICENSE](LICENSE).
