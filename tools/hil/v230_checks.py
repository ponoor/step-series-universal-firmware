"""Checks of the v2.3.0 fixes (R1-R13): network and USB serial only, no AD2.

    .venv/bin/python v230_checks.py [--config bench.step400.toml] [--only R1,R7] [--label before]

Every check states the behaviour of 2.3.0, so it FAILS on 2.2.0 (that is the reproduction)
and passes with the fix.

Uses a microSD card that may be overwritten: the checks save the configuration. The
configuration read at the start is written back at the end. No motor is needed; with motors
connected, motor 1 moves (R7, R13).

Manual checks, not run unless named with --only:
  R6   the card has the file written by --write-r6 as /config.txt (KVAL_RUN 300)
  R10  boot without a card (or with an invalid file), then insert nothing else
  R12  provoke an overcurrent or stall; only prints what 'T' says
  R13  (STEP400) a LIMIT switch on motor 1, closed by hand when asked
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

import serial

HIL = Path(__file__).resolve().parent
sys.path.insert(0, str(HIL))
from hil import config  # noqa: E402
from hil.commands import open_link, connect_board, preflight, firmware_version  # noqa: E402
from hil.diag import find_port  # noqa: E402

SETTLE = 0.2
SECTIONS_OF_CONFIG = ("information", "network", "alarmAndReport", "driverSettings",
                      "speedProfile", "voltageMode", "currentMode", "servoMode")
R6_CONFIG = {"information": {"configName": "r6", "configVersion": [1, 2]},
             "voltageMode": {"KVAL_RUN": [300] * 8}}


class Usb:
    def __init__(self, port: str):
        self.port = port
        self.ser = None
        self.open()

    def open(self, timeout: float = 15.0):
        end = time.monotonic() + timeout
        while True:
            try:
                self.ser = serial.Serial(self.port or find_port(), 115200, timeout=0.5)
                return
            except Exception:
                if time.monotonic() >= end:
                    raise
                time.sleep(0.5)

    def command(self, data: str, timeout: float = 12.0) -> dict:
        """Sends a command and returns the first JSON object line of the reply."""
        self.ser.reset_input_buffer()
        payload = data.encode()
        for i in range(0, len(payload), 64):
            self.ser.write(payload[i:i + 64])
            time.sleep(0.005)
        end = time.monotonic() + timeout
        buf = b""
        while time.monotonic() < end:
            buf += self.ser.readline()
            if buf.endswith(b"\n"):
                line, buf = buf.decode(errors="replace").strip(), b""
                if line.startswith("{"):
                    return json.loads(line)
        raise TimeoutError(f"no reply to {data[:20]!r}")

    def reboot(self):
        self.command("R")
        self.ser.close()
        time.sleep(3.0)
        self.open()


class Bench:
    def __init__(self, cfg, link, usb):
        self.cfg, self.link, self.usb = cfg, link, usb
        self.is400 = cfg.board.name == "step400"
        self.results: list[dict] = []

    def case(self, name: str, ok: bool, detail=None):
        self.results.append({"name": name, "ok": bool(ok), "detail": detail})
        print(("PASS " if ok else "FAIL ") + name + ("" if ok else f"   {detail}"))

    def send(self, addr, *args, wait=SETTLE):
        t = time.monotonic_ns()
        self.link.send(addr, *args)
        time.sleep(wait)
        return t

    def errors(self, t):
        return [(e.address, [str(a) for a in e.args]) for e in self.link.entries("rx", t)
                if e.address.startswith("/error")]

    def ask(self, addr, motor, reply):
        e = self.link.request(addr, motor, reply=reply, predicate=lambda a: a[0] == motor)
        return list(e.args)[1:]

    def g(self) -> dict:
        return self.usb.command("G")

    def write_config(self, sections: dict) -> dict:
        return self.usb.command(json.dumps(sections, separators=(",", ":")))

    def reboot(self):
        self.usb.reboot()
        connect_board(self.link)


def r1(b):
    b.send("/setHomingDirection", 1, 1)
    b.send("/saveConfig", wait=1.0)
    b.reboot()
    v = b.ask("/getHomingDirection", 1, "/homingDirection")[0]
    b.case("R1 homingDirection 1 survives /saveConfig and a reboot", v == 1, v)


def r2(b):
    n = b.cfg.board.num_motors
    b.write_config({"driverSettings": {"homingDirection": [0] * n}})
    r = b.write_config({"driverSettings": {"homingDirection": [1] * n}})
    b.reboot()
    v = b.g()["driverSettings"]["homingDirection"][0]
    b.case("R2 '{' accepts the integer 1 as homingDirection", v in (1, True), (r, v))


def r3(b):
    b.write_config({"network": {"canSendMsgBeforeDestIp": False}})
    b.reboot()
    b.send("/saveConfig", wait=1.0)
    v = b.g()["network"]["canSendMsgBeforeDestIp"]
    b.case("R3 canSendMsgBeforeDestIp stays false after /setDestIp and /saveConfig", v is False, v)


def r4(b):
    other = [10, 0, 0, 250]
    b.write_config({"network": {"destIp": other}})
    b.reboot()  # connect_board() sends /setDestIp: the running destIp is this computer's
    b.send("/saveConfig", wait=1.0)
    v = b.g()["network"]["destIp"]
    b.case("R4 /saveConfig keeps the destIp of the configuration", v == other, v)


def r5(b):
    if not b.is400:
        return
    n = b.cfg.board.num_motors
    # Voltage mode: TVAL is not written to the driver (no large current on a motor).
    b.write_config({"driverSettings": {"isCurrentMode": [False] * n}})
    b.reboot()
    before = b.ask("/getTval", 1, "/tval")
    b.send("/hardHiZ", 1, wait=1.0)
    r = b.write_config({"currentMode": {"TVAL_RUN": [127] * n}})
    b.send("/resetMotorDriver", 1, wait=0.5)
    now = b.ask("/getTval", 1, "/tval")
    saved = b.g()["currentMode"]["TVAL_RUN"][0]
    b.case("R5 '{' TVAL_RUN 127: the running value is unchanged, 64 is saved",
           now == before and saved == 64, (r, before, now, saved))


def r6(b):
    v = b.ask("/getKval", 1, "/kval")[1]
    b.case("R6 KVAL_RUN 300 in the file is clamped to 255", v == 255, v)


def r7(b):
    b.send("/hardHiZ", 1, wait=1.0)
    b.send("/setHomingSpeed", 1, 20.0)
    b.send("/setGoUntilTimeout", 1, 3000)
    b.send("/resetPos", 1)
    t = b.send("/homing", 1, wait=0.5)
    b.send("/goToDir", 1, 1, 100000, wait=0.3)
    status = b.ask("/getHomingStatus", 1, "/homingStatus")[0]
    time.sleep(3.5)
    errors = b.errors(t)
    b.case("R7 /goToDir during /homing clears the homing (status 0, no GoUntilTimeout)",
           status == 0 and ("/error/command", ["GoUntilTimeout", "1"]) not in errors, (status, errors))
    b.send("/hardHiZ", 1, wait=1.0)


def r8(b):
    b.send("/hardHiZ", 1, wait=1.0)
    b.send("/setMinSpeed", 1, 0.0)
    t = b.send("/setMinSpeed", 1, -1.0)
    v = b.ask("/getMinSpeed", 1, "/minSpeed")[0]
    b.case("R8 /setMinSpeed -1 is rejected with ArgumentOutOfRange",
           v == 0 and b.errors(t) == [("/error/command", ["ArgumentOutOfRange", "1"])], (v, b.errors(t)))


def r9(b):
    b.send("/hardHiZ", 1, wait=1.0)
    oc0 = b.ask("/getOverCurrentThreshold", 1, "/overCurrentThreshold")
    t = b.send("/setOverCurrentThreshold", 1, -1)
    oc1 = b.ask("/getOverCurrentThreshold", 1, "/overCurrentThreshold")
    b.case("R9 /setOverCurrentThreshold -1 is rejected", oc1 == oc0 and bool(b.errors(t)), (oc0, oc1, b.errors(t)))
    ms0 = b.ask("/getMicrostepMode", 1, "/microstepMode")
    t = b.send("/setMicrostepMode", 1, 256)
    ms1 = b.ask("/getMicrostepMode", 1, "/microstepMode")
    b.case("R9 /setMicrostepMode 256 is rejected", ms1 == ms0 and bool(b.errors(t)), (ms0, ms1, b.errors(t)))


def r10(b):
    r = b.usb.command("F/r10.json\n")
    info = b.g()["information"]
    b.case("R10 saved without a configuration: configVersion and targetProduct of the firmware",
           info["configVersion"][0] >= 0 and info["targetProduct"] != "---", (r, info))


def r11(b):
    r = b.write_config({"information": {"configName": "a}b"}})
    name = b.g()["information"]["configName"]
    b.case("R11 '{' with a brace in a string is read to the end", r.get("result") == "ok" and name == "a}b", (r, name))


def r12(b):
    print("R12 (manual) motors in 'T':", [{k: m.get(k) for k in ("ocd", "stall")} for m in b.usb.command("T")["motors"]])


def r13(b):
    if not b.is400:
        return
    b.send("/hardHiZ", 1, wait=1.0)
    b.send("/setLimitSwMode", 1, 1)  # user
    b.send("/setProhibitMotionOnLimitSw", 1, 1)
    direction = b.ask("/getHomingDirection", 1, "/homingDirection")[0]
    for d, stops in ((0 if direction else 1, True), (1 if direction else 0, False)):
        input(f"R13 open the LIMIT switch of motor 1, then Enter (run direction {d}) ")
        b.send("/run", 1, 100.0 if d else -100.0, wait=0.5)
        input("R13 close the switch and keep it closed, then Enter ")
        time.sleep(0.3)
        status = b.ask("/getMotorStatus", 1, "/motorStatus")[0]
        b.case(f"R13 running in direction {d}: " + ("stopped by LIMIT" if stops else "not stopped"),
               (status == 0) == stops, status)
        b.send("/hardHiZ", 1, wait=1.0)


CHECKS = {f"R{i}": fn for i, fn in enumerate((r1, r2, r3, r4, r5, r6, r7, r8, r9, r10, r11, r12, r13), 1)}
AUTOMATIC = ("R1", "R2", "R3", "R4", "R5", "R7", "R8", "R9", "R11")


def git_sha() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=HIL, text=True).strip()
    except Exception:
        return "unknown"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--only", default="")
    ap.add_argument("--label", default="")
    ap.add_argument("--write-r6", metavar="PATH", help="write the config file of R6 and exit")
    a = ap.parse_args()
    if a.write_r6:
        Path(a.write_r6).write_text(json.dumps(R6_CONFIG))
        return 0
    names = [s.strip() for s in a.only.split(",") if s.strip()] or list(AUTOMATIC)
    cfg = config.load(a.config)
    pre = preflight(cfg)
    with open_link(cfg) as link:
        connect_board(link)
        usb = Usb(cfg.serial_port)
        b = Bench(cfg, link, usb)
        version = firmware_version(link)
        print("board", cfg.board.name, "firmware", version)
        original = {k: v for k, v in b.g().items() if k in SECTIONS_OF_CONFIG}
        try:
            for name in names:
                try:
                    CHECKS[name](b)
                except Exception as e:  # a check that cannot run is a failure, the rest go on
                    b.case(f"{name} could not run", False, repr(e))
        finally:
            if names not in (["R6"], ["R10"], ["R12"]):
                print("restoring the configuration:", b.write_config(original).get("result"))
                b.reboot()
        out = HIL / "results" / f"{time.strftime('%Y%m%d-%H%M%S')}_{git_sha()}_v230{('_' + a.label) if a.label else ''}"
        out.mkdir(parents=True, exist_ok=True)
        (out / "summary.json").write_text(json.dumps({"board": cfg.board.name, "firmware": version,
                                                      "preflight": pre, "results": b.results}, indent=1, default=str))
        link.save_log(out / "osc_log.jsonl")
    fails = [r for r in b.results if not r["ok"]]
    print(f"\n{len(b.results) - len(fails)}/{len(b.results)} passed; results in {out}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
