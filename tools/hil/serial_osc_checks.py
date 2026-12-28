"""Checks of OSC over USB serial (SLIP frames, src/serialOsc.h): USB and network, no AD2.

    .venv/bin/python serial_osc_checks.py [--config bench.step400.toml] [--motor] [--only S1,S5]
    .venv/bin/python serial_osc_checks.py --only M1     # unplug the USB cable when asked

Needs the HIL_PROBE build (preflight). Writes nothing to the SD card. S1-S8 move no motor.
With --motor also S9-S13: motors 1 and 2 turn slowly (200 steps/s), without a load. An axis
without a motor will do, the speed is read from the driver. The brake must be disabled.

M1 (manual): the time from unplugging the USB cable to the stop. The board needs its own
power supply, and the network stays connected.
"""
from __future__ import annotations

import argparse
import json
import statistics
import sys
import threading
import time
from pathlib import Path

import serial
from pythonosc.osc_message import OscMessage
from pythonosc.osc_message_builder import OscMessageBuilder

HIL = Path(__file__).resolve().parent
sys.path.insert(0, str(HIL))
from hil import config  # noqa: E402
from hil.commands import open_link, connect_board, preflight, firmware_version  # noqa: E402
from hil.diag import find_port, parse_perf  # noqa: E402
from v230_checks import git_sha  # noqa: E402

END, ESC = 0xC0, 0xDB
MAX_FRAME = 512  # OSC_RX_BUFFER_SIZE
SPEED = 200.0


def osc(address: str, *args) -> bytes:
    b = OscMessageBuilder(address=address)
    for a in args:
        b.add_arg(a)
    return b.build().dgram


def slip(data: bytes) -> bytes:
    body = data.replace(b"\xdb", b"\xdb\xdd").replace(b"\xc0", b"\xdb\xdc")
    return b"\xc0" + body + b"\xc0"


class SerialHost:
    """The port with a reader thread that separates frames from text."""

    def __init__(self, port: str):
        self.port = port or find_port()
        self.messages: list[tuple[float, str, tuple]] = []
        self.text = ""
        self.malformed = 0
        self.lock = threading.Lock()
        self.reading = threading.Event()
        self.reading.set()
        self.beat = threading.Event()  # set: /getVersion every 250 ms, as the config tool
        self.running = True
        self.ser = serial.Serial(self.port, 115200, timeout=0.02, write_timeout=2)
        self.threads = [threading.Thread(target=f, daemon=True) for f in (self._read, self._heartbeat)]
        for t in self.threads:
            t.start()

    def close(self):
        self.running = False
        for t in self.threads:
            t.join(1.0)
        self.ser.close()

    def _heartbeat(self):
        while self.running:
            if self.beat.is_set():
                try:
                    self.send("/getVersion")
                except (serial.SerialException, OSError):
                    pass  # the port is gone (M1)
            time.sleep(0.25)

    def _read(self):
        frame, after_end = None, False
        while self.running:
            if not self.reading.is_set():
                time.sleep(0.01)
                continue
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except (serial.SerialException, OSError, TypeError):
                time.sleep(0.05)
                continue
            now = time.monotonic()
            for c in data:
                if frame is not None:
                    if c == END:
                        self._message(bytes(frame), now)
                        frame, after_end = None, True
                    else:
                        frame.append(c)
                elif c == END:
                    after_end = True
                elif after_end and c == 0x2F:
                    frame, after_end = bytearray([c]), False
                else:
                    after_end = False
                    with self.lock:
                        self.text += chr(c)

    def _message(self, body: bytes, now: float):
        try:
            m = OscMessage(body.replace(b"\xdb\xdc", b"\xc0").replace(b"\xdb\xdd", b"\xdb"))
            with self.lock:
                self.messages.append((now, m.address, tuple(m.params)))
        except Exception:
            self.malformed += 1

    def raw(self, data: bytes):
        self.ser.write(data)

    def send(self, address: str, *args):
        self.raw(slip(osc(address, *args)))

    def since(self, t: float, address: str | None = None) -> list[tuple]:
        with self.lock:
            return [m for m in self.messages if m[0] >= t and address in (None, m[1])]

    def wait(self, t: float, address: str, count: int = 1, timeout: float = 1.0) -> list[tuple]:
        end = time.monotonic() + timeout
        while True:
            found = self.since(t, address)
            if len(found) >= count or time.monotonic() > end:
                return found
            time.sleep(0.001)

    def ask(self, address: str, *args, reply: str, timeout: float = 1.0) -> tuple:
        t = time.monotonic()
        self.send(address, *args)
        found = self.wait(t, reply, timeout=timeout)
        if not found:
            raise TimeoutError(f"no {reply} to {address}")
        return found[0][2]

    def command(self, ch: str, until: str, timeout: float = 5.0) -> str:
        with self.lock:
            self.text = ""
        self.raw(ch.encode())
        return self.text_until(until, timeout)

    def text_until(self, until: str, timeout: float = 5.0) -> str:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                if until in self.text:
                    return self.text
            time.sleep(0.005)
        raise TimeoutError(f"no {until!r} in {self.text[-200:]!r}")

    def json(self, ch: str) -> dict:
        text = self.command(ch, "}\r\n")
        return json.loads(text[text.index("{"):text.rindex("}") + 1])

    def perf(self) -> dict:
        """'p': the statistics since the last call, which it resets. The time 'p' took to
        print is in "loop" of the next call."""
        return parse_perf(self.command("p", "serialDropped") + self.text_until("wdtGapMax"))


class Bench:
    def __init__(self, cfg, link, host):
        self.cfg, self.link, self.host = cfg, link, host
        self.results: list[dict] = []

    def case(self, name: str, ok: bool, detail=None):
        self.results.append({"name": name, "ok": bool(ok), "detail": detail})
        print(f"{'PASS' if ok else 'FAIL'} {name}   {detail if detail is not None else ''}")

    def udp(self, address, *args):
        self.link.send(address, *args)

    def speed(self, motor: int) -> float:
        return self.link.request("/getSpeed", motor, reply="/speed", timeout=0.3,
                                 predicate=lambda a: a[0] == motor).args[1]

    def time_to_stop(self, motor: int, t0: float, timeout: float = 4.0) -> float | None:
        """Seconds from t0 until the motor has slowed below half of its speed."""
        while time.monotonic() < t0 + timeout:
            if abs(self.speed(motor)) < SPEED / 2:
                return round(time.monotonic() - t0, 3)
            time.sleep(0.005)
        return None

    def spin(self, motor: int, via_serial: bool):
        (self.host.send if via_serial else self.udp)("/run", motor, SPEED)
        end = time.monotonic() + 2
        while time.monotonic() < end:
            if abs(self.speed(motor)) > SPEED * 0.9:
                time.sleep(0.1)  # the rest of the acceleration
                return
            time.sleep(0.02)
        raise RuntimeError(f"motor {motor} does not run (brake enabled, HOME switch, power?)")


def s1(b):
    for ch in "GT":
        v = b.host.json(ch)["board"].get("oscSerial")
        b.case(f"S1 {ch}: board.oscSerial is 1", v == 1, v)


def s2(b):
    t_ns = time.monotonic_ns()
    b.host.perf()
    rtt = []
    for _ in range(200):
        t = time.monotonic()
        b.host.ask("/getVersion", reply="/version")
        rtt.append((time.monotonic() - t) * 1000)
    p = b.host.perf()
    b.case("S2 200 round trips of /getVersion", True, {
        "ms median": round(statistics.median(rtt), 2), "ms max": round(max(rtt), 2),
        "serialReceive": p["serialReceive"], "serialSend": p["serialSend"], "slotLate": p["slotLate"]})
    udp = [e for e in b.link.entries("rx", t_ns) if e.address == "/version"]
    b.case("S2 no reply went to UDP", not udp, len(udp))


def s3(b):
    h = b.host
    with h.lock:
        h.text = ""
    t = time.monotonic()
    f = slip(osc("/getVersion"))
    h.raw(b"G" + f + b"T" + f + f + b"G" + f)
    n = len(h.wait(t, "/version", 4, timeout=3))
    time.sleep(0.3)
    lines = [json.loads(x) for x in h.text.splitlines() if x.startswith("{")]
    b.case("S3 G and T mixed with frames: 4 replies, 3 intact JSON lines",
           n == 4 and ["motors" in x for x in lines] == [False, True, False], (n, len(lines)))


def s4(b):
    # Extra arguments are ignored: a string fills the message up.
    base = len(osc("/getVersion", ""))
    longest = osc("/getVersion", "x" * (MAX_FRAME - base + 3))
    b.case("S4 the test message has 512 bytes", len(longest) == MAX_FRAME, len(longest))
    b.host.perf()
    t = time.monotonic()
    for _ in range(20):
        b.host.raw(slip(longest))
    n = len(b.host.wait(t, "/version", 20, timeout=3))
    p = b.host.perf()
    b.case("S4 20 frames of 512 bytes in a row", n == 20,
           {"replies": n, "loop": p["loop"], "servoInterval": p["servoInterval"], "slotLate": p["slotLate"]})
    t = time.monotonic()
    b.host.raw(slip(osc("/getVersion", "x" * (MAX_FRAME - base + 4))) + slip(osc("/getVersion")))
    ok = len(b.host.wait(t, "/version")) == 1
    errors = b.host.since(t, "/error/osc")
    b.case("S4 a longer frame: OscSyntaxError, the next frame is answered",
           ok and [e[2] for e in errors] == [("OscSyntaxError",)], errors)


def s5(b):
    good = slip(osc("/getVersion"))
    t = time.monotonic()
    b.host.raw(b"\xc0/getVersion\xdbGTT\xc0" + good)
    b.host.wait(t, "/version")
    got = [m[1:] for m in b.host.since(t)]
    b.case("S5 a wrong escape: OscSyntaxError, then recovery",
           got[:1] == [("/error/osc", ("OscSyntaxError",))] and "/version" in [g[0] for g in got], got)
    b.host.raw(b"\xc0/getVers")
    time.sleep(1.2)
    b.case("S5 G works 1.2 s after a frame that was cut off", "board" in b.host.json("G"))
    t = time.monotonic()
    b.host.send("/noSuchCommand")
    b.case("S5 MessageNotMatch", [m[2] for m in b.host.wait(t, "/error/osc")] == [("MessageNotMatch",)])


def s6(b):
    t, t_ns = time.monotonic(), time.monotonic_ns()
    b.host.send("/setDestIp")
    got = b.host.wait(t, "/error/command")
    b.case("S6 /setDestIp from serial is refused", [m[2] for m in got] == [("CommandIgnored", 255)], got)
    b.udp("/getVersion")
    b.case("S6 UDP replies still arrive", b.link.wait_for("/version", 1.0, t_ns) is not None)


def s7(b):
    """Replies apart, reports on both."""
    h = b.host
    time.sleep(3.2)  # no link
    t = time.monotonic()
    b.udp("/setPositionListReportInterval", 50)
    time.sleep(0.5)
    b.case("S7 no reports on serial without frames", not h.since(t), h.since(t)[:3])
    h.beat.set()
    time.sleep(0.4)
    t, t_ns = time.monotonic(), time.monotonic_ns()
    for _ in range(20):
        b.udp("/getStatusList")
        time.sleep(0.05)
    n_udp = len([e for e in b.link.entries("rx", t_ns) if e.address == "/positionList"])
    n_serial = len(h.since(t, "/positionList"))
    b.case("S7 UDP replies do not show up on serial", not h.since(t, "/statusList"))
    b.case("S7 reports on UDP and serial", n_udp >= 15 and abs(n_udp - n_serial) <= 2, (n_udp, n_serial))
    h.beat.clear()
    time.sleep(3.6)
    t = time.monotonic()
    time.sleep(0.4)
    b.case("S7 no reports on serial 3.6 s after the last frame", not h.since(t), h.since(t)[:3])
    b.udp("/setPositionListReportInterval", 0)


def load(h, f: bytes, count: int):
    for _ in range(count // 4):
        h.raw(f * 4)
        time.sleep(0.004)


def s8(b):
    """The host does not read: how long the board waits."""
    h = b.host
    f = slip(osc("/getPosition", 255))

    h.perf()
    load(h, f, 1200)
    time.sleep(0.3)
    reading = h.perf()
    h.reading.clear()
    # macOS takes about 1.06 MB before it stops reading the port (measured): 5100 requests
    # of 8 replies of 26 bytes.
    n = 8000
    load(h, f, n)
    h.reading.set()
    size = -1
    while size != len(h.messages):  # until the backlog is read
        size = len(h.messages)
        time.sleep(0.5)
    p = h.perf()
    keep = ("loop", "servoInterval", "serialReceive", "serialSend", "slotLate", "serialDropped")
    b.case("S8 host reads: nothing dropped", reading["serialDropped"] == 0, {k: reading[k] for k in keep})
    b.case("S8 host does not read: frames dropped, at most 6 ms per frame",
           p["serialDropped"] > 0 and p["serialSend"]["max_us"] < 6000, {"sent": n, **{k: p[k] for k in keep}})
    b.case("S8 the link recovers", bool(h.ask("/getVersion", reply="/version")), {"malformed": h.malformed})


def s9(b):
    b.host.beat.set()
    b.spin(1, via_serial=True)
    v = b.host.ask("/getSpeed", 1, reply="/speed")
    b.host.send("/softStop", 1)
    dt = b.time_to_stop(1, time.monotonic())
    b.case("S9 /run, /getSpeed, /softStop from serial", abs(v[1] - SPEED) < 5 and dt is not None, (v, dt))
    b.spin(1, via_serial=True)
    time.sleep(2.5)
    v = b.speed(1)
    b.case("S9 heartbeats of 250 ms keep the motor running", abs(v) > SPEED * 0.9, v)
    b.host.beat.clear()


def s10(b):
    """No frames: motor 1 (serial) stops after 1 s, motor 2 (UDP) does not."""
    b.spin(2, via_serial=False)
    b.host.beat.clear()
    time.sleep(0.3)
    with b.host.lock:
        b.host.text = ""
    b.spin(1, via_serial=True)
    b.host.send("/getVersion")
    dt = b.time_to_stop(1, time.monotonic())
    b.case("S10 timeout: the motor stops 1.0-1.3 s after the last frame", dt is not None and 0.95 <= dt <= 1.3, dt)
    v = b.speed(2)
    b.case("S10 the motor moved by UDP goes on", abs(v) > SPEED * 0.9, v)
    b.case("S10 message on serial", "timed out, motors stopped: 0x01" in b.host.text, b.host.text.strip())
    b.spin(1, via_serial=True)
    b.udp("/run", 1, SPEED)
    time.sleep(1.5)
    v = b.speed(1)
    b.case("S10 a motor taken over by UDP goes on", abs(v) > SPEED * 0.9, v)
    b.udp("/softStop", 255)
    time.sleep(0.5)


def s11(b):
    """A motor made HiZ is not energized by the timeout."""
    b.spin(1, via_serial=True)
    b.host.send("/hardHiZ", 1)
    time.sleep(1.5)
    v = b.link.request("/getHiZ", 1, reply="/HiZ", predicate=lambda a: a[0] == 1).args[1]
    b.case("S11 HiZ stays after the timeout", v == 1, v)


def s12(b):
    b.host.beat.set()
    b.spin(1, via_serial=True)
    t = time.monotonic()
    b.host.ser.dtr = False
    dt = b.time_to_stop(1, t)
    b.host.ser.dtr = True
    b.host.beat.clear()
    b.case("S12 DTR low (frames go on): the motor stops at once", dt is not None and dt < 0.3, dt)


def s13(b):
    b.host.beat.set()
    b.spin(1, via_serial=True)
    b.host.beat.clear()
    b.host.send("/getVersion")
    t = time.monotonic()
    b.host.close()
    dt = b.time_to_stop(1, t)
    b.host = SerialHost(b.cfg.serial_port)
    b.case("S13 the port is closed: the motor stops", dt is not None and dt < 1.3, dt)


def m1(b):
    b.host.beat.set()
    b.spin(1, via_serial=True)
    b.spin(2, via_serial=False)
    print(">>> Motor 1 runs. Unplug the USB cable now (within 5 min).", flush=True)
    port, t0 = Path(b.host.port), None
    end = time.monotonic() + 300
    while time.monotonic() < end and t0 is None:
        if not port.exists():
            t0 = time.monotonic()
        time.sleep(0.005)
    if t0 is None:
        b.case("M1 cable unplugged", False, "the port did not go away")
        return
    dt = b.time_to_stop(1, t0)
    # The port disappears some time after the cable; the last reply was before that.
    last = b.host.since(0)[-1][0]
    b.case("M1 from the last reply on serial to the stop [s]", dt is not None, dt and round(t0 + dt - last, 3))
    b.case("M1 USB unplugged: the motor stops within 1.3 s", dt is not None and dt <= 1.3, dt)
    b.case("M1 the motor moved by UDP goes on", abs(b.speed(2)) > SPEED * 0.9)


NO_MOTOR = {"S1": s1, "S2": s2, "S3": s3, "S4": s4, "S5": s5, "S6": s6, "S7": s7, "S8": s8}
MOTOR = {"S9": s9, "S10": s10, "S11": s11, "S12": s12, "S13": s13, "M1": m1}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--only", default="")
    ap.add_argument("--motor", action="store_true", help="also S9-S13: motors 1 and 2 turn")
    ap.add_argument("--label", default="")
    a = ap.parse_args()
    checks = {**NO_MOTOR, **MOTOR}
    names = [s.strip() for s in a.only.split(",") if s.strip()]
    if not names:
        names = list(NO_MOTOR) + ([n for n in MOTOR if n != "M1"] if a.motor else [])
    cfg = config.load(a.config)
    pre = preflight(cfg)
    with open_link(cfg) as link:
        connect_board(link)
        version = firmware_version(link)
        print("board", cfg.board.name, "firmware", version)
        b = Bench(cfg, link, SerialHost(cfg.serial_port))
        try:
            for name in names:
                try:
                    checks[name](b)
                except Exception as e:  # a check that cannot run is a failure, the rest go on
                    b.case(f"{name} could not run", False, repr(e))
                    b.host.reading.set()
        finally:
            b.host.beat.clear()
            if any(n in MOTOR for n in names):
                b.udp("/softStop", 255)
                time.sleep(1.0)
                b.udp("/softHiZ", 255)
            b.host.close()
        out = HIL / "results" / f"{time.strftime('%Y%m%d-%H%M%S')}_{git_sha()}_serial_osc{('_' + a.label) if a.label else ''}"
        out.mkdir(parents=True, exist_ok=True)
        (out / "summary.json").write_text(json.dumps({"board": cfg.board.name, "firmware": version,
                                                      "preflight": pre, "results": b.results}, indent=1, default=str))
        link.save_log(out / "osc_log.jsonl")
    fails = [r for r in b.results if not r["ok"]]
    print(f"\n{len(b.results) - len(fails)}/{len(b.results)} passed; results in {out}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
