#!/usr/bin/env python3
"""Host side of the `usb_loopback` example (c0de:cafe): loopback integrity, LPC546xx erratum USB.15, throughput.

Needs pyusb and udev access to c0de:cafe (`/etc/udev/rules.d/71-embassy-testusb.rules`). Run with any Python that has
pyusb, e.g. the wscanfd repo's `.venv/bin/python scripts/usb_loopback.py [tests...]`; tests: info, echo, usb15,
prearmed, speed (default: all), stream (on request).

- echo: OUT transfers of 1..1100 bytes (multiples of 512 left out: no ZLP from libusb), each read back and compared.
- usb15: OUT of n bytes with first byte 0xA5 on 0x01, then the echo on 0x81: the IN is armed after the OUT (the
  driver's `Hold` case). Counts zeroed first bytes by n mod 16.
- prearmed: OUT of n bytes on 0x01, read 0x82 (armed with 0xA5, 1, 2, ... before the OUT: `HoldAndSkip`'s case),
  then the echo on 0x81. Counts zeroed first bytes on 0x82 by n mod 16.
- speed: 511-byte ping-pong (latency-bound) and 4095-byte transfers each way via the echo.
- stream: throughput with 64 KB transfers: the 0x83 source, the 0x02 sink, both at once; then the echo with a
  writer and a reader thread (transfers queued ahead, checked).
"""
import collections
import os
import sys
import threading
import time

import usb.core
import usb.util

OUT, ECHO, FIXED, SINK, SOURCE = 0x01, 0x81, 0x82, 0x02, 0x83
PATTERN = bytes([0xA5] + list(range(1, 64)))


def find():
    d = usb.core.find(idVendor=0xC0DE, idProduct=0xCAFE)
    assert d is not None, "c0de:cafe not found"
    return d


def info(d):
    speeds = {1: "low", 2: "full", 3: "high", 4: "super"}
    print("device: %s / %s, serial %s, speed %s" % (
        usb.util.get_string(d, d.iManufacturer), usb.util.get_string(d, d.iProduct),
        usb.util.get_string(d, d.iSerialNumber), speeds.get(d.speed, d.speed)))
    for ep in d.get_active_configuration()[(0, 0)]:
        print("  endpoint 0x%02x, max packet %d" % (ep.bEndpointAddress, ep.wMaxPacketSize))


def lengths(reps, top):
    return [n for _ in range(reps) for n in range(1, top + 1) if n % 512]


def echo(d):
    bad = 0
    ns = lengths(1, 1100)
    for n in ns:
        data = os.urandom(n)
        d.write(OUT, data, timeout=1000)
        got = bytes(d.read(ECHO, 4096, timeout=1000))
        if got != data:
            bad += 1
            if bad <= 5:
                i = next((i for i in range(min(len(got), n)) if got[i] != data[i]), min(len(got), n))
                print("  n=%d: got %d bytes, first difference at %d" % (n, len(got), i))
    print("echo: %d / %d transfers wrong" % (bad, len(ns)))
    return bad == 0


def table(name, res):
    print(name)
    for k in sorted(res):
        print("  OUT len %% 16 == %2d: %3d / %3d first bytes zeroed" % (k, *res[k]))
    return sum(r[0] for r in res.values())


def usb15(d):
    res = collections.defaultdict(lambda: [0, 0])
    for n in lengths(3, 200):
        data = b"\xA5" + os.urandom(n - 1)
        d.write(OUT, data, timeout=1000)
        got = bytes(d.read(ECHO, 4096, timeout=1000))
        r = res[n % 16]
        r[0] += got[0] != 0xA5
        r[1] += 1
        assert got[1:] == data[1:], "echo body wrong at n=%d" % n
    return table("usb15 (IN armed after the OUT):", res) == 0


def prearmed(d):
    res = collections.defaultdict(lambda: [0, 0])
    echo_bad = 0
    for n in lengths(3, 200):
        data = b"\xA5" + os.urandom(n - 1)
        d.write(OUT, data, timeout=1000)
        fixed = bytes(d.read(FIXED, 512, timeout=1000))
        got = bytes(d.read(ECHO, 4096, timeout=1000))
        r = res[n % 16]
        r[0] += fixed[0] != 0xA5
        r[1] += 1
        assert fixed[1:] == PATTERN[1:], "0x82 body wrong at n=%d" % n
        echo_bad += got != data
    zeroed = table("prearmed (0x82 armed before the OUT):", res)
    print("  echoes wrong: %d" % echo_bad)
    return zeroed == 0 and echo_bad == 0


def speed(d):
    data = os.urandom(511)
    k = 2000
    t = time.perf_counter()
    for _ in range(k):
        d.write(OUT, data, timeout=1000)
        d.read(ECHO, 4096, timeout=1000)
    dt = time.perf_counter() - t
    print("speed: 511-byte ping-pong: %.0f round trips/s, %.1f us each" % (k / dt, dt / k * 1e6))
    big = os.urandom(4095)  # the device echoes transfers of up to 4096 bytes
    k = 500
    t = time.perf_counter()
    for _ in range(k):
        d.write(OUT, big, timeout=2000)
        got = d.read(ECHO, 4096, timeout=2000)
        assert bytes(got) == big
    dt = time.perf_counter() - t
    print("speed: 4095-byte echoes: %.2f MB/s each way" % (k * len(big) / dt / 1e6))
    return True


def timed(secs, f):
    """Calls f() (which returns a byte count) until secs have passed; returns MB/s."""
    n = 0
    t = time.perf_counter()
    while time.perf_counter() - t < secs:
        n += f()
    return n / (time.perf_counter() - t) / 1e6


def stream(d, secs=3.0):
    chunk = 64 * 1024
    out_data = os.urandom(chunk)
    source = bytes(i & 0xFF for i in range(512))

    def rd():
        got = d.read(SOURCE, chunk, timeout=2000)
        assert len(got) == chunk and bytes(got[:512]) == source, "source data wrong"
        return len(got)

    def wr():
        return d.write(SINK, out_data, timeout=2000)

    results = {}
    results["IN (0x83 source)"] = timed(secs, rd)
    results["OUT (0x02 sink)"] = timed(secs, wr)
    both = {}
    th = [threading.Thread(target=lambda k=k, f=f: both.__setitem__(k, timed(secs, f)))
          for k, f in (("in", rd), ("out", wr))]
    for t in th:
        t.start()
    for t in th:
        t.join()
    results["both at once: IN"] = both["in"]
    results["both at once: OUT"] = both["out"]

    # Echo with transfers queued ahead: a writer thread and a reader, 4095-byte transfers, checked.
    k = 2000
    data = [os.urandom(4095) for _ in range(8)]
    bad = []

    def echo_writer():
        for i in range(k):
            d.write(OUT, data[i % 8], timeout=2000)

    def echo_reader():
        for i in range(k):
            if bytes(d.read(ECHO, 4096, timeout=2000)) != data[i % 8]:
                bad.append(i)

    t = time.perf_counter()
    th = [threading.Thread(target=echo_writer), threading.Thread(target=echo_reader)]
    for x in th:
        x.start()
    for x in th:
        x.join()
    results["echo, writer and reader threads"] = k * 4095 / (time.perf_counter() - t) / 1e6
    for name, v in results.items():
        print("stream: %-32s %6.2f MB/s" % (name, v))
    print("stream: echo transfers wrong: %d / %d" % (len(bad), k))
    return not bad


def main():
    tests = sys.argv[1:] or ["info", "echo", "usb15", "prearmed", "speed"]
    d = find()
    funcs = {"info": lambda d: info(d) or True, "echo": echo, "usb15": usb15, "prearmed": prearmed, "speed": speed,
             "stream": stream}
    ok = all([funcs[t](d) for t in tests])
    print("all passed" if ok else "FAILED")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
