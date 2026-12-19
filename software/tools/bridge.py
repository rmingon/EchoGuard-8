#!/usr/bin/env python3
"""Bridge between the board and the web interface (../../web).

Decodes the telemetry frames of RTT up-channel 1 (see include/telemetry.h), keeps the table of
satellites seen by each module and pushes one JSON snapshot per second to the browser over
Server-Sent Events. Python standard library only.

Usage:  python3 tools/bridge.py                    live board through J-Link
        python3 tools/bridge.py --sim              simulated sky and jammer, no board needed
        python3 tools/bridge.py --replay s.jsonl   replay a session saved with --record
Then open http://127.0.0.1:8008
"""

import argparse
import collections
import functools
import http.server
import json
import math
import os
import queue
import random
import struct
import sys
import threading
import time

import rtt_read

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.normpath(os.path.join(TOOLS_DIR, "..", ".."))
WEB_DIR = os.path.join(REPO_DIR, "web")
DOME_STL = os.path.join(REPO_DIR, "hardware", "mechanical", "antenna_dome.stl")

MODULES = 8
SYNC = 0xEC
TYPE_GSV, TYPE_MODULE, TYPE_FUSION = 1, 2, 3
GSV_HEAD = struct.Struct("<BBB")
GSV_SAT = struct.Struct("<BBHB")
MODULE = struct.Struct("<BBBBHHiiiII")
FUSION = struct.Struct("<IBBBBiiiHHIB")
CONSTELLATIONS = "GCRX"  # GPS, BeiDou, GLONASS, other
FUSION_STATUS = ["NO_FIX", "OK", "DEGRADED", "INTERFERENCE"]
SAT_STALE_S = 3.0
HISTORY = 600


def frame(kind, payload):
    body = bytes([kind, len(payload)]) + payload
    return bytes([SYNC]) + body + bytes([functools.reduce(lambda a, b: a ^ b, body)])


class Decoder:
    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        """Yield (type, payload) for each valid frame; resynchronises on the sync byte."""
        self.buf += data
        while True:
            start = self.buf.find(SYNC)
            if start < 0:
                self.buf.clear()
                return
            del self.buf[:start]
            if len(self.buf) < 3 or len(self.buf) < self.buf[2] + 4:
                return
            end = self.buf[2] + 3
            if functools.reduce(lambda a, b: a ^ b, self.buf[1:end]) != self.buf[end]:
                del self.buf[:1]
                continue
            yield self.buf[1], bytes(self.buf[3:end])
            del self.buf[:end + 1]


class State:
    """Turns frames into snapshots: one per FUSION frame."""

    def __init__(self, source):
        self.source = source
        self.sats = {}
        self.modules = [None] * MODULES

    def feed(self, kind, payload):
        if kind == TYPE_GSV and len(payload) >= GSV_HEAD.size:
            module, constellation, count = GSV_HEAD.unpack_from(payload)
            if not 1 <= module <= MODULES or len(payload) < GSV_HEAD.size + count * GSV_SAT.size:
                return None
            now = time.monotonic()
            for i in range(count):
                prn, el, az, cn0 = GSV_SAT.unpack_from(payload, GSV_HEAD.size + i * GSV_SAT.size)
                key = (CONSTELLATIONS[min(constellation, 3)], prn)
                sat = self.sats.setdefault(key, {"cn0": [0] * MODULES, "seen": [-1e9] * MODULES})
                sat["el"], sat["az"] = el, az
                sat["cn0"][module - 1] = cn0
                sat["seen"][module - 1] = now
        elif kind == TYPE_MODULE and len(payload) == MODULE.size:
            (module, flags, quality, sats, hdop, fault, lat, lon, alt, sentences,
             errors) = MODULE.unpack(payload)
            if 1 <= module <= MODULES:
                self.modules[module - 1] = {
                    "alive": bool(flags & 1), "fix": bool(flags & 2), "quality": quality,
                    "sats": sats, "hdop": hdop / 100, "fault": fault, "lat": lat / 1e7,
                    "lon": lon / 1e7, "alt": alt / 100, "sentences": sentences, "errors": errors,
                }
        elif kind == TYPE_FUSION and len(payload) == FUSION.size:
            (tick, status, fix, used, rejected, lat, lon, alt, hdop, residual, utc_ms,
             hse) = FUSION.unpack(payload)
            return self.snapshot({
                "status": FUSION_STATUS[status] if status < len(FUSION_STATUS) else "?",
                "fix": bool(fix), "used": used, "rejected": rejected, "lat": lat / 1e7,
                "lon": lon / 1e7, "alt": alt / 100, "hdop": hdop / 100, "residual": residual / 100,
                "utc_ms": utc_ms, "tick": tick, "hse": bool(hse),
            })
        return None

    def snapshot(self, fusion):
        now = time.monotonic()
        sats = []
        for key in sorted(self.sats):
            sat = self.sats[key]
            cn0 = [c if now - seen <= SAT_STALE_S else None for c, seen in zip(sat["cn0"], sat["seen"])]
            if all(c is None for c in cn0):
                del self.sats[key]
                continue
            sats.append({"c": key[0], "prn": key[1], "el": sat["el"], "az": sat["az"], "cn0": cn0})
        return {"t": time.time(), "source": self.source, "fusion": fusion,
                "modules": list(self.modules), "sats": sats}


class Hub:
    def __init__(self):
        self.lock = threading.Lock()
        self.clients = []
        self.history = collections.deque(maxlen=HISTORY)
        self.run = int(time.time() * 1000)
        self.seq = 0

    def publish(self, snapshot):
        """run and seq let the page skip what it already has and start over after a restart."""
        self.seq += 1
        snapshot["run"], snapshot["seq"] = self.run, self.seq
        line = json.dumps(snapshot, separators=(",", ":"))
        with self.lock:
            self.history.append(line)
            for q in self.clients:
                q.put(line)
        return line

    def subscribe(self):
        q = queue.Queue()
        with self.lock:
            for line in self.history:
                q.put(line)
            self.clients.append(q)
        return q

    def unsubscribe(self, q):
        with self.lock:
            self.clients.remove(q)


class Handler(http.server.SimpleHTTPRequestHandler):
    hub = None

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=WEB_DIR, **kwargs)

    def log_message(self, *args):
        pass

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def do_GET(self):
        if self.path == "/events":
            self.events()
        elif self.path == "/dome.stl":
            with open(DOME_STL, "rb") as f:
                data = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "model/stl")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        else:
            super().do_GET()

    def events(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.end_headers()
        q = self.hub.subscribe()
        try:
            while True:
                try:
                    self.wfile.write(b"data: " + q.get(timeout=15).encode() + b"\n\n")
                except queue.Empty:
                    self.wfile.write(b": keepalive\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            self.hub.unsubscribe(q)


def rtt_source(args):
    cb = rtt_read.find_control_block(args.elf)
    jl = rtt_read.JLink(args.device)
    try:
        channels = None
        while channels is None:
            try:
                if rtt_read.read_up(jl, cb, 0) is not None:
                    channels = rtt_read.u32(jl.read_mem(cb + 16, 4), 0)
                    continue
            except IOError:
                pass
            time.sleep(0.2)
        if channels < 2:
            sys.exit("this firmware has no telemetry channel: build and flash the current one")
        while True:
            data = rtt_read.read_up(jl, cb, 1)
            console = rtt_read.read_up(jl, cb, 0)
            if console and args.console:
                sys.stdout.write(console.decode("ascii", "replace"))
                sys.stdout.flush()
            if data:
                yield data
            else:
                time.sleep(0.2 if data is None else 0.02)
    finally:
        jl.close()


def direction(az_deg, el_deg):
    az, el = math.radians(az_deg), math.radians(el_deg)
    return (math.cos(el) * math.sin(az), math.cos(el) * math.cos(az), math.sin(el))


def sim_source(args):
    """Frames of a made-up sky: 8 antennas tilted 20 degrees, a jammer on the horizon that
    switches on for 25 s every 70 s. Module n sits in pocket n-1 and pocket 0 points to
    --sim-heading, so the interface shows the right bearing with its default wiring."""
    rng = random.Random(8)
    sats = [(c, prn, rng.uniform(0, 360), rng.uniform(8, 85), rng.uniform(-0.02, 0.02))
            for c, prns in ((0, range(2, 32, 3)), (1, range(6, 40, 4))) for prn in prns]
    boresight = [direction(args.sim_heading - 45 * i, 70) for i in range(MODULES)]

    def gain(module, az, el):
        d = direction(az, el)
        off_axis = math.degrees(math.acos(max(-1, min(1, sum(a * b for a, b in zip(boresight[module], d))))))
        return 3 - 4 * (off_axis / 90) ** 2

    tick = 0
    while True:
        tick += 1
        phase = tick % 70
        jnr = min(1, (phase - 45) / 5) * args.sim_jam_db if phase >= 45 else None
        out = bytearray()
        tracked = [0] * MODULES
        for m in range(MODULES):
            noise = 0 if jnr is None else 10 * math.log10(1 + 10 ** ((jnr + gain(m, args.sim_jam_az, 0)) / 10))
            for c in (0, 1):
                page = []
                for (sc, prn, az0, el, rate) in sats:
                    if sc != c:
                        continue
                    az = (az0 + rate * tick) % 360
                    cn0 = round(36 + 4 * math.sin(math.radians(el)) + gain(m, az, el) - noise + rng.gauss(0, 0.7))
                    cn0 = cn0 if cn0 >= 18 else 0
                    tracked[m] += cn0 > 0
                    page.append(GSV_SAT.pack(prn, round(el), round(az) % 360, cn0))
                for i in range(0, len(page), 4):
                    chunk = page[i:i + 4]
                    out += frame(TYPE_GSV, GSV_HEAD.pack(m + 1, c, len(chunk)) + b"".join(chunk))
        fixes = 0
        for m in range(MODULES):
            fix = tracked[m] >= 4
            fixes += fix
            spread = 1.5e-5 if jnr is None else 2e-4
            out += frame(TYPE_MODULE, MODULE.pack(
                m + 1, 1 | (2 if fix else 0), 1 if fix else 0, tracked[m],
                round(100 * (0.8 + 8 / max(tracked[m], 1))), 0,
                round((48.8583 + rng.gauss(0, spread)) * 1e7), round((2.2945 + rng.gauss(0, spread)) * 1e7),
                6240, tick * 12, 0))
        status = 1 if fixes >= 4 and jnr is None else 3 if jnr is not None and fixes < 7 else 2
        if fixes == 0:
            status = 0
        out += frame(TYPE_FUSION, FUSION.pack(
            tick * 1000, status, fixes > 0, fixes, 0, 488583000, 22945000, 6240,
            95 if jnr is None else 240, 140 if jnr is None else 2100,
            (int(time.time()) % 86400) * 1000, 1))
        yield bytes(out)
        time.sleep(1)


def replay(path, hub, speed):
    previous = None
    with open(path) as f:
        for line in f:
            snapshot = json.loads(line)
            if previous is not None:
                time.sleep(max(0, min(5, snapshot["t"] - previous)) / speed)
            previous = snapshot["t"]
            snapshot["source"] = "replay"
            hub.publish(snapshot)
    print("replay finished")
    while True:
        time.sleep(1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--elf", default=os.path.join(TOOLS_DIR, "..", rtt_read.DEFAULT_ELF))
    ap.add_argument("--device", default="STM32F103C8")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8008)
    ap.add_argument("--console", action="store_true", help="also print the RTT debug console")
    ap.add_argument("--record", help="append every snapshot to this JSON-lines file")
    ap.add_argument("--replay", help="replay a file saved with --record instead of reading the board")
    ap.add_argument("--speed", type=float, default=1, help="replay speed factor")
    ap.add_argument("--sim", action="store_true", help="simulated sky and jammer instead of the board")
    ap.add_argument("--sim-heading", type=float, default=0, help="azimuth of dome pocket 0")
    ap.add_argument("--sim-jam-az", type=float, default=135, help="azimuth of the simulated jammer")
    ap.add_argument("--sim-jam-db", type=float, default=14, help="jammer to noise ratio at its peak")
    args = ap.parse_args()

    hub = Hub()
    Handler.hub = hub
    server = http.server.ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"http://{args.host}:{args.port}")

    try:
        if args.replay:
            replay(args.replay, hub, args.speed)
        decoder = Decoder()
        state = State("sim" if args.sim else "rtt")
        record = open(args.record, "a") if args.record else None
        for chunk in sim_source(args) if args.sim else rtt_source(args):
            for kind, payload in decoder.feed(chunk):
                snapshot = state.feed(kind, payload)
                if snapshot:
                    line = hub.publish(snapshot)
                    if record:
                        record.write(line + "\n")
                        record.flush()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
