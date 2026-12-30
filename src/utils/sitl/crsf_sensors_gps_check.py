#!/usr/bin/env python3
"""End-to-end check of the CRSF sensors GPS path on the SITL.

    python3 src/utils/sitl/crsf_sensors_gps_check.py obj/main/rotorflight_SITL.elf [--provider NAME]

Configures a CRSF_SENSORS port on UART3 (TCP 5763) and `gps_provider` over the CLI,
feeds CRSF GPS frames (0x02) into that port at 10 Hz, then over MSP

  1. checks the CRSF sensors driver decoded them (MSP2_GET_CRSF_SENSORS_STATUS)
  2. checks they reached the GPS (MSP_RAW_GPS): with 3 satellites a position but no
     fix, with 9 satellites a fix, and the position, altitude, speed and course
  3. stops the feed and checks the fix is dropped after crsf_sensors_timeout_ms, then
     resumes it and checks the fix comes back
  4. sends `gpspassthrough` on the CLI: with no GPS UART it must print an error, and the
     CLI must still answer afterwards

With `--provider` other than CRSF, step 2 expects the GPS to stay empty instead.
Exit status 0 when every step passes.
"""

import argparse
import importlib.util
import os
import re
import struct
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("smoke", os.path.join(HERE, "..", "sitl-smoke-test.py"))
smoke = importlib.util.module_from_spec(spec)
spec.loader.exec_module(smoke)

MSP_STATUS = 101
MSP_RAW_GPS = 106
MSP2_GET_CRSF_SENSORS_STATUS = 0x5F0B
FUNCTION_CRSF_SENSORS = 1 << 22
CRSF_FRAMETYPE_GPS = 0x02
SENSOR_TIMEOUT_MS = 500

# What the feed sends, in the CRSF GPS frame's units
LAT, LON = 473977418, 85455939          # degrees * 1e7
SPEED_KMH10 = 360                       # 36.0 km/h = 1000 cm/s
COURSE_CDEG = 9000                      # 90.00 degrees
ALT_M = 500                             # metres, sent with a +1000 offset
SATS = 9
SATS_NO_FIX = 3                         # below the 4 a 3D position needs


def gps_frame(lat, sats):
    payload = struct.pack(">iiHHHB", lat, LON, SPEED_KMH10, COURSE_CDEG, ALT_M + 1000, sats)
    body = bytes([CRSF_FRAMETYPE_GPS]) + payload
    return bytes([0xC8, len(body) + 1]) + body + bytes([smoke.crc8_dvb_s2(body)])


class GpsFeed(threading.Thread):
    """CRSF GPS frames at 10 Hz; the latitude moves by one step per frame."""

    def __init__(self, sock):
        super().__init__(daemon=True)
        self.sock = sock
        self.running = True
        self.frames = 0
        self.sats = SATS_NO_FIX

    def run(self):
        while self.running:
            try:
                self.sock.sendall(gps_frame(LAT + self.frames, self.sats))
            except OSError:
                return
            self.frames += 1
            time.sleep(0.1)


def msp2_request(sock, cmd, payload=b""):
    body = struct.pack("<BHH", 0, cmd, len(payload)) + payload
    sock.sendall(b"$X<" + body + bytes([smoke.crc8_dvb_s2(body)]))
    buf = b""
    deadline = time.time() + 3
    while time.time() < deadline:
        try:
            chunk = sock.recv(512)
        except OSError:
            continue
        if not chunk:
            raise smoke.Failure("MSP connection closed")
        buf += chunk
        i = buf.find(b"$X")
        if i >= 0 and len(buf) >= i + 8:
            size = struct.unpack_from("<H", buf, i + 6)[0]
            if len(buf) >= i + 9 + size:
                if buf[i + 2:i + 3] == b"!":
                    raise smoke.Failure("MSP2 command 0x%04X rejected" % cmd)
                return buf[i + 8:i + 8 + size]
    raise smoke.Failure("no MSP2 reply to command 0x%04X within 3 s" % cmd)


def crsf_status_gps(sock):
    """(has_gps, lat, lon, satellites) from the CRSF sensors diagnostics."""
    st = msp2_request(sock, MSP2_GET_CRSF_SENSORS_STATUS)
    has, lat, lon = struct.unpack_from("<Bii", st, 20)
    sats = st[20 + 1 + 4 + 4 + 2 + 2 + 4]
    return bool(has), lat, lon, sats


def raw_gps(msp):
    fix, sats, lat, lon, alt_m, speed, course = struct.unpack_from("<BBiiHHH", msp.request(MSP_RAW_GPS))
    sensor = bool(struct.unpack_from("<H", msp.request(MSP_STATUS), 4)[0] & (1 << 3))   # the GPS sensor bit
    return {"fix": fix, "sats": sats, "lat": lat, "lon": lon, "alt_m": alt_m, "speed": speed,
            "course": course, "sensor": sensor}


def wait_for(what, probe, ok, timeout):
    deadline = time.time() + timeout
    last = None
    while time.time() < deadline:
        last = probe()
        if ok(last):
            return last
        time.sleep(0.2)
    raise smoke.Failure("%s not seen within %.0f s (last: %s)" % (what, timeout, last))


def check_passthrough_refused(sitl, sock, provider):
    """No GPS UART is configured: `gpspassthrough` must refuse, not crash or hang."""
    try:
        out = smoke.cli(sock, ["gpspassthrough", "get gps_provider"])
    except OSError as e:
        out = "CLI connection failed: %s" % e
    if sitl.wait(1) is not None:
        raise smoke.Failure("SITL exited (%s) on gpspassthrough\n%s" % (sitl.proc.returncode, out))
    if "###ERROR IN gpspassthrough: GPS passthrough needs a GPS UART###" not in out:
        raise smoke.Failure("no gpspassthrough error line\n%s" % out)
    if not re.search(r"(?<!set )gps_provider = %s" % provider, out):
        raise smoke.Failure("CLI did not answer after gpspassthrough\n%s" % out)
    smoke.log("gpspassthrough refused without a GPS UART, CLI still answers")


def check(elf, provider):
    rundir = tempfile.mkdtemp(prefix="sitl-crsf-gps-")
    s = sock = feed_sock = feed = None
    try:
        s = smoke.Sitl(elf, rundir, "1-first"); s.wait(30); s.stop()
        s = smoke.Sitl(elf, rundir, "2-config")
        sock = smoke.connect_uart1(s)
        out = smoke.cli(sock, ["feature GPS",
                               "serial 2 %d 115200 57600 0 115200" % FUNCTION_CRSF_SENSORS,
                               "set crsf_sensors_timeout_ms = %d" % SENSOR_TIMEOUT_MS,
                               "set gps_provider = %s" % provider,
                               "get gps_provider",
                               "save"])
        # the value `get` reports, not the echo of the `set` command
        values = re.findall(r"(?<!set )gps_provider = (\w+)", out)
        if not values or values[-1] != provider:
            raise smoke.Failure("gps_provider = %s not accepted by the CLI\n%s" % (provider, out))
        sock.close(); sock = None
        s.wait(15); s.stop()

        s = smoke.Sitl(elf, rundir, "3-run")
        sock = smoke.connect_uart1(s)
        sock.settimeout(0.5)
        msp = smoke.Msp(sock)
        feed_sock = smoke.socket.create_connection(("127.0.0.1", smoke.uart_port(3)), timeout=15)
        feed = GpsFeed(feed_sock); feed.start()

        has, lat, lon, sats = wait_for("decoded CRSF GPS frame", lambda: crsf_status_gps(sock),
                                       lambda g: g[0] and g[3] == SATS_NO_FIX, 10)
        smoke.log("decoded by the CRSF sensors driver: lat %d lon %d sats %d" % (lat, lon, sats))

        if provider == "CRSF":
            gps = wait_for("position without a fix at %d satellites" % SATS_NO_FIX, lambda: raw_gps(msp),
                           lambda g: g["sats"] == SATS_NO_FIX and g["lat"], 5)
            smoke.log("MSP_RAW_GPS: %s" % gps)
            if gps["fix"]:
                raise smoke.Failure("fix reported with %d satellites" % SATS_NO_FIX)
            feed.sats = SATS
            gps = wait_for("GPS fix from the CRSF frame", lambda: raw_gps(msp),
                           lambda g: g["fix"] and g["sats"] == SATS, 5)
            smoke.log("MSP_RAW_GPS: %s" % gps)
            expected = {"sensor": True, "sats": SATS, "lon": LON, "alt_m": ALT_M, "speed": 1000, "course": 900}
            wrong = {k: (gps[k], v) for k, v in expected.items() if gps[k] != v}
            if wrong:
                raise smoke.Failure("MSP_RAW_GPS fields (got, expected): %s" % wrong)
            if not LAT <= gps["lat"] < LAT + feed.frames + 1:
                raise smoke.Failure("MSP_RAW_GPS latitude %d is not a fed one" % gps["lat"])
            first = gps["lat"]
            wait_for("a newer frame in MSP_RAW_GPS", lambda: raw_gps(msp), lambda g: g["lat"] > first, 3)
            feed.running = False; feed.join()
            gps = wait_for("fix dropped after the feed stopped", lambda: raw_gps(msp),
                           lambda g: not g["fix"] and g["sats"] == 0 and not g["sensor"],
                           SENSOR_TIMEOUT_MS / 1000 + 3)
            smoke.log("feed stopped: MSP_RAW_GPS %s" % gps)
            feed = GpsFeed(feed_sock); feed.sats = SATS; feed.start()
            gps = wait_for("fix back after the feed resumed", lambda: raw_gps(msp),
                           lambda g: g["fix"] and g["sats"] == SATS and g["sensor"], 5)
            smoke.log("feed resumed: MSP_RAW_GPS %s" % gps)
        else:
            time.sleep(2)
            gps = raw_gps(msp)
            smoke.log("MSP_RAW_GPS with gps_provider = %s: %s" % (provider, gps))
            if gps["fix"] or gps["sats"] or gps["lat"] or gps["lon"] or gps["sensor"]:
                raise smoke.Failure("the GPS took the CRSF frames with gps_provider = %s" % provider)
        check_passthrough_refused(s, sock, provider)
        smoke.log("PASS crsf sensors gps (gps_provider = %s)" % provider)
        return True
    except smoke.Failure as e:
        smoke.log("FAIL crsf sensors gps (gps_provider = %s): %s" % (provider, e))
        return False
    finally:
        if feed:
            feed.running = False
        for c in (feed_sock, sock):
            if c:
                c.close()
        if s:
            s.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("elf")
    parser.add_argument("--provider", default="CRSF")
    args = parser.parse_args()
    sys.exit(0 if check(os.path.abspath(args.elf), args.provider) else 1)


if __name__ == "__main__":
    main()
