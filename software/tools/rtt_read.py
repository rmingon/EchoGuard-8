#!/usr/bin/env python3
"""Minimal RTT terminal for J-Link probes whose RTT tools refuse to work (e.g. J-Link OB clones).

Drives a single JLinkExe session, polls the firmware's RTT up-buffer 0 over SWD (without
halting the CPU) and prints it to stdout.

Usage:  python3 tools/rtt_read.py [--seconds N] [--elf path/to/firmware.elf]

tools/bridge.py reuses JLink and read_up() to read the telemetry channel.
"""

import argparse
import os
import queue
import re
import shutil
import subprocess
import sys
import threading
import time

DEFAULT_ELF = ".pio/build/stm32f103c8_freertos/firmware.elf"
NM = os.path.expanduser("~/.platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-nm")
SENTINEL_ADDR = 0x08000000  # start of flash: always readable, never inside RTT RAM
REPLY_TIMEOUT_S = 2.0
SWD_SPEED_KHZ = "1000"  # 4000 gave read errors every minute or so on long wires
MEM_LINE = re.compile(r"^([0-9A-F]{8}) = ((?:[0-9A-F]{2} ?)+)")


def find_control_block(elf):
    out = subprocess.run([NM, elf], capture_output=True, text=True, check=True).stdout
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] == "_SEGGER_RTT":
            return int(parts[0], 16)
    sys.exit(f"_SEGGER_RTT not found in {elf}")


class JLink:
    """One JLinkExe session, restarted when it stops answering (cable knocked, board reset)."""

    def __init__(self, device):
        self.exe = shutil.which("JLinkExe")
        if self.exe is None:
            sys.exit("JLinkExe not found in PATH")
        self.device = device
        self.down = False
        self.start()

    def start(self):
        self.proc = subprocess.Popen(
            [self.exe, "-device", self.device, "-if", "SWD", "-speed", SWD_SPEED_KHZ, "-autoconnect", "1", "-NoGui", "1"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        self.lines = queue.Queue()
        threading.Thread(target=self.pump, args=(self.proc, self.lines), daemon=True).start()

    @staticmethod
    def pump(proc, lines):
        for line in proc.stdout:
            lines.put(line.strip())
        lines.put(None)

    def lost(self, reason):
        if not self.down:
            print(f"link lost ({reason}), retrying", file=sys.stderr)
        self.down = True
        self.proc.kill()
        self.proc.wait()
        time.sleep(0.3)
        self.start()
        raise IOError(reason)

    def send(self, cmd):
        self.proc.stdin.write(cmd + "\n")
        self.proc.stdin.flush()

    def command(self, cmd):
        """Run a command and return its output lines.

        JLinkExe gives no end-of-output marker (and mem8 may print more bytes than asked), so
        a sentinel read of a fixed flash word is sent after it to know where the output ends.
        """
        try:
            self.send(cmd)
            self.send(f"mem32 0x{SENTINEL_ADDR:08X} 1")
        except OSError as error:
            self.lost(error)
        lines = []
        while True:
            try:
                line = self.lines.get(timeout=REPLY_TIMEOUT_S)
            except queue.Empty:
                self.lost(f"no reply to '{cmd}', last output: {lines[-3:]}")
            if line is None:
                self.lost("JLinkExe exited")
            if line.startswith(f"{SENTINEL_ADDR:08X} = "):
                if self.down:
                    print("link back", file=sys.stderr)
                self.down = False
                return lines
            if "Could not read memory" in line:
                self.lost("memory read failed")
            if "Cannot connect to J-Link" in line:
                self.lost("J-Link probe not found")
            if "Could not connect to the target device" in line:
                self.lost("no answer from the MCU: check the board supply and the SWD cable")
            lines.append(line)

    def read_mem(self, addr, length):
        data = bytearray(length)
        got = 0
        for line in self.command(f"mem8 0x{addr:08X} {length}"):
            m = MEM_LINE.match(line)
            if not m:
                continue
            line_addr = int(m.group(1), 16)
            chunk = bytes.fromhex(m.group(2).replace(" ", ""))
            for i, b in enumerate(chunk):
                off = line_addr - addr + i
                if 0 <= off < length:
                    data[off] = b
                    got += 1
        if got < length:
            raise IOError(f"short read at 0x{addr:08X}: {got}/{length}")
        return bytes(data)

    def write_u32(self, addr, value):
        self.command(f"w4 0x{addr:08X} 0x{value:08X}")

    def close(self):
        try:
            self.send("q")
            self.proc.wait(timeout=2)
        except Exception:
            self.proc.kill()


def u32(buf, off):
    return int.from_bytes(buf[off:off + 4], "little")


def read_up(jl, cb, channel):
    """Drain one RTT up-buffer. Returns b"" when it is empty, None when the target is not ready."""
    desc_addr = cb + 24 + 24 * channel  # id[16] + max_up + max_down, then 24 bytes per buffer
    try:
        desc = jl.read_mem(desc_addr, 24)
        buf, size, wr, rd = u32(desc, 4), u32(desc, 8), u32(desc, 12), u32(desc, 16)
        if size == 0 or wr >= size or rd >= size:
            return None  # firmware not initialised yet
        if wr == rd:
            return b""
        if wr > rd:
            data = jl.read_mem(buf + rd, wr - rd)
        else:
            data = jl.read_mem(buf + rd, size - rd) + (jl.read_mem(buf, wr) if wr else b"")
        jl.write_u32(desc_addr + 16, wr)
        return data
    except IOError:
        return None  # target busy, resetting, or link lost


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--elf", default=DEFAULT_ELF)
    ap.add_argument("--device", default="STM32F103C8")
    ap.add_argument("--seconds", type=float, default=0, help="stop after N seconds (0 = forever)")
    args = ap.parse_args()

    cb = find_control_block(args.elf)
    jl = JLink(args.device)
    deadline = time.monotonic() + args.seconds if args.seconds > 0 else None
    try:
        while deadline is None or time.monotonic() < deadline:
            data = read_up(jl, cb, 0)
            if data is None:
                time.sleep(0.2)
                continue
            if data:
                sys.stdout.write(data.decode("ascii", "replace"))
                sys.stdout.flush()
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        jl.close()


if __name__ == "__main__":
    main()
