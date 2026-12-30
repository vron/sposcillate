#!/usr/bin/env python3
"""Runs the finished firmware in an emulated STM32F072 with a simulated card around it.

    ./run.py               all scenarios
    ./run.py oscillate     only this one

Needs Renode (https://renode.io) as `renode`, or its path in $RENODE.
Nothing is loaded into a real card.
"""

import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
SOFTWARE = HERE.parent
RENODE = os.environ.get("RENODE", "renode")
KNOB = 0x4000_0424
STEPS = 8000  # per mm
# Counts down for about half a second and jumps to the program in the flash.
LOADER = [0x2000_4000, 0x1FFF_C809, 0x3801_4802, 0x4902_D1FD, 0x4708_6809, 20_000_000, 0x0800_0004]


def build(*options):
    subprocess.run(["cargo", "build", "--release", "--quiet", *options], cwd=SOFTWARE, check=True)
    built = Path(tempfile.mkdtemp()) / "sposcillate.elf"
    shutil.copy(SOFTWARE / "target/thumbv6m-none-eabi/release/sposcillate", built)
    return built


class Card:
    """Collects what happens, runs it, and checks the reports."""

    def __init__(self, firmware=None, volts=48.0, before=()):
        self.count = 0
        self.expected = []
        self.commands = [
            "logLevel 3",
            f"include @{HERE}/ClockTimer.cs",
            f"include @{HERE}/Card.cs",
            f"include @{HERE}/Converter.cs",
            'mach create "sposcillate"',
            f"machine LoadPlatformDescription @{HERE}/board.repl",
            f"sysbus LoadELF @{firmware or DEFAULT}",
            # Otherwise the emulator sometimes wakes the processor one step too late.
            'emulation SetGlobalQuantum "0.00001"',
            # Address 0 is not a copy of the flash here, so tell the processor where to start again.
            # The pins forget their levels as well.
            'macro reset "sysbus.cpu VectorTableOffset 0x08000000; sysbus.card Prepare"',
            "sysbus.card Prepare",
            *(f"sysbus WriteDoubleWord {0x1FFF_C800 + 4 * i:#x} {word:#x}" for i, word in enumerate(LOADER)),
            *before,
        ]
        self.supply(volts)
        self.wait(0.6)

    def do(self, command):
        self.commands.append(command)

    def wait(self, seconds):
        self.do(f'emulation RunFor "00:{int(seconds // 60):02}:{seconds % 60:09.6f}"')

    def supply(self, volts):
        self.do(f"sysbus.converter Supply {volts}")

    def pin(self, name, level):
        self.do(f"sysbus.card {name} Set {str(level).lower()}")

    def press(self, seconds=0.1):
        self.pin("Button", False)
        self.wait(seconds)
        self.pin("Button", True)
        self.wait(0.1)

    def turn(self, clicks, gap=0.1):
        for _ in range(abs(clicks)):
            self.count += 4 if clicks > 0 else -4
            self.do(f"sysbus WriteWord {KNOB:#x} {self.count & 0xFFFF:#x}")
            self.wait(gap)

    def expect(self, display, position=None, highest=None, lowest=None, on=None, fastest=None):
        """What must be true now. Positions in steps, the last two since the last report."""
        self.wait(0.1)  # the display is sent in between
        self.do(f'sysbus.card Report "{len(self.expected)}"')
        if display:
            display = display.replace("O", "0").replace("S", "5").replace("I", "1")  # they look the same
        self.expected.append((display, position, highest, lowest, on, fastest))

    def old_driver_is_off(self, wanted):
        self.do("sysbus.card OldDriver")
        self.expected.append(("old driver off", wanted))

    def setting(self, address, value):
        self.do(f"sysbus.card Setting {address:#x}")
        self.expected.append((address, value))

    def run(self):
        with tempfile.TemporaryDirectory() as folder:
            script = Path(folder) / "script.resc"
            script.write_text("\n".join([*self.commands, "quit", ""]))
            output = subprocess.run(
                [RENODE, "--disable-xwt", "--console", "--plain", "-e", f"include @{script}"],
                stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=1200,
            ).stdout
        reports = re.findall(r"^## (.*)$", output, re.MULTILINE)
        assert len(reports) == len(self.expected), output
        for report, wanted in zip(reports, self.expected):
            print("   ", report)
            if wanted[0] == "old driver off":
                assert report == f"old driver off {wanted[1]}", wanted
                continue
            if len(wanted) == 2:
                assert report == "setting %02X|%08X" % wanted, wanted
                continue
            _, shown, position, highest, lowest, fastest, on, problems = report.split("|")
            assert problems == "", problems
            assert wanted[0] is None or re.fullmatch(wanted[0], shown), f"shows [{shown}], not [{wanted[0]}]"
            for name, value, want in zip(("position", "highest", "lowest"), (position, highest, lowest), wanted[1:4]):
                if want is not None:
                    low, high = want if isinstance(want, tuple) else (want, want)
                    assert low <= int(value) <= high, f"{name} {value}, not {want}"
            assert wanted[4] is None or on == str(wanted[4]), "the motor driver is " + ("on" if on == "True" else "off")
            assert wanted[5] is None or wanted[5][0] <= float(fastest) <= wanted[5][1], f"{fastest} us per step"


SCENARIOS = []


def scenario(f):
    SCENARIOS.append(f)
    return f


@scenario
def power():
    """USB alone, then 48 V, then too much."""
    c = Card(volts=5)
    c.expect("LO U  ", 0, on=False)
    c.supply(48)
    c.wait(0.6)
    c.expect("   0.00", 0, on=True)
    c.setting(0x00, 0x2C)  # quiet mode allowed, step filter, error pin
    c.setting(0x09, 0x0001_0C08)  # short detection
    c.setting(0x6C, 0x1501_00C5)  # 8 microsteps, smoothed
    c.supply(55)
    c.wait(0.3)
    c.expect("HI U  ", 0, on=False)
    c.supply(48)
    c.wait(0.6)
    c.expect("   0.00", 0, on=True)
    c.run()


@scenario
def turn_the_knob():
    c = Card()
    c.turn(5)
    c.wait(1)
    c.expect("   0.50", STEPS // 2, highest=STEPS // 2, lowest=0, on=True)
    c.turn(-10)
    c.wait(1)
    c.expect("  -0.50", -STEPS // 2, on=True)
    c.press(1.2)
    c.expect("   0.00", -STEPS // 2)
    c.turn(5, gap=0.02)  # fast: the first click counts 0.1 mm, the others 1 mm
    c.wait(3)
    c.expect("   4.10", int(3.6 * STEPS), fastest=(41, 43))  # 3 mm/s
    c.run()


@scenario
def height_switches():
    c = Card()
    c.turn(5, gap=0.02)
    c.pin("SwitchHigh", True)
    c.wait(0.5)
    c.expect(None, (1, 5000))
    c.turn(3)
    c.wait(0.5)
    c.expect(None, (1, 5000))  # not further up
    c.turn(-20)
    c.pin("SwitchHigh", False)
    c.wait(1)
    c.expect(None, (-16000, 0), on=True)  # but back
    c.run()


@scenario
def height_switch_while_turning():
    """The hand goes on turning. The spindle may go 0.25 mm further, not more."""
    c = Card()
    c.turn(12, gap=0.02)
    c.pin("SwitchHigh", True)
    c.turn(20, gap=0.02)
    c.wait(3)
    c.expect(None, (1, STEPS), on=True)
    c.turn(20, gap=0.02)
    c.wait(3)
    c.expect(None, (1, STEPS))
    c.turn(-20, gap=0.02)
    c.pin("SwitchHigh", False)
    c.pin("SwitchLow", True)
    c.turn(-20, gap=0.02)
    c.wait(3)
    c.expect(None, (-STEPS, STEPS))
    c.run()


@scenario
def broken_wires():
    """Both height switches seem pressed during the oscillation."""
    c = Card()
    c.press()
    c.press(1.2)
    c.wait(2)
    c.expect("o .*", (3 * STEPS, 5 * STEPS))
    c.pin("SwitchLow", True)
    c.pin("SwitchHigh", True)
    c.wait(3)
    c.expect(" .*", (3 * STEPS, 6 * STEPS), on=True)
    c.run()


@scenario
def supply_dip():
    """The height stays known as long as the processor runs."""
    c = Card()
    c.turn(5)
    c.wait(1)
    c.supply(20)
    c.wait(0.3)
    c.expect("LO U  ", STEPS // 2, on=False)
    c.supply(48)
    c.wait(0.8)
    c.expect("   0.50", STEPS // 2, on=True)
    c.turn(1)
    c.wait(0.5)
    c.expect("   0.60", STEPS * 6 // 10)
    c.run()


@scenario
def oscillate():
    c = Card()
    c.press()
    c.expect("L  0.00", 0)
    c.press()
    c.expect("U 25.00", 0)
    c.turn(-22, gap=0.02)  # 0.1 and 21 mm down
    c.expect("U  3.90", 0)
    c.press()
    c.expect("S  2.00", 0)
    c.turn(8)
    c.expect("S  4.00", 0)
    c.press(1.2)
    c.wait(6)
    top = int(3.9 * STEPS)
    c.expect("o .*", highest=(top - 1, top + 1), lowest=0, on=True, fastest=(30.5, 32))  # 4 mm/s
    c.wait(4)
    c.expect("o .*", highest=(top - 1, top + 1), lowest=(-1, 1))
    c.press()
    c.wait(0.5)
    c.expect(" .*", (0, top), on=True)
    c.expect(" .*", highest=(0, top))
    c.run()


@scenario
def emergency():
    c = Card()
    c.turn(5, gap=0.02)
    c.pin("EmergencyHigh", True)
    c.wait(0.1)
    c.expect("LOC  H", (1, 8000), on=False)
    c.pin("EmergencyHigh", False)
    c.turn(-5)
    c.expect("LOC  H", on=False)  # until the power has been off
    c.expect("LOC  H", on=False)
    c.run()


@scenario
def driver_errors():
    c = Card(before=["sysbus.card DriverIsSilent true"])
    c.expect("Err  1", 0, on=False)
    c.run()
    c = Card()
    c.expect("   0.00", on=True)
    c.do("sysbus.card DriverStatus 0x02000000")  # ot, too hot
    c.wait(0.3)
    c.expect("Err  3", on=False)
    c.run()
    c = Card()
    c.do("sysbus.card DriverErrors 4")  # uv_cp, its gate supply failed
    c.wait(0.3)
    c.expect("Err  5", on=False)
    c.run()
    c = Card()
    c.do("sysbus.card DriverStatus 0x08000000")  # s2ga, a short circuit
    c.pin("DriverErrorLow", False)  # tells at once
    c.wait(0.02)
    c.expect("Err  2", on=False)
    c.run()


@scenario
def switch_test():
    """The knob is held in while the power comes on."""
    c = Card(volts=5, before=["sysbus.card Button Set false"])
    c.expect("t ----", 0, on=False)
    c.pin("SwitchHigh", True)
    c.pin("EmergencyLow", True)
    c.expect("t -23-", 0, on=False)
    c.run()


@scenario
def load():
    """The computer asks to load new firmware while the motor runs."""
    c = Card()
    c.turn(5, gap=0.02)
    c.do('sysbus WriteByte `sysbus GetSymbolAddress "LOAD_WISH"` 1')
    c.expect("LOAd  ", (1, 8000), on=False)
    c.wait(0.4)
    # In the loader. The emulator doesn't know the pull-up that keeps the motor off here.
    c.expect("LOAd  ", highest=(1, 8000))
    c.wait(1.5)
    c.expect("   0.00", (1, 8000), on=True)  # started again
    c.run()


@scenario
def old_driver():
    c = Card(build("--features", "old-driver"), before=["sysbus.card HasOldDriver true"])
    c.expect("   0.00", 0, on=False)
    c.turn(5)
    c.wait(1)
    c.expect("   0.50", STEPS // 2, on=False)
    c.pin("EmergencyLow", True)
    c.wait(0.1)
    c.expect("LOC  L", STEPS // 2, on=False)
    c.old_driver_is_off(True)
    c.run()


if __name__ == "__main__":
    DEFAULT = build()
    for f in SCENARIOS:
        if sys.argv[1:] and f.__name__ not in sys.argv[1:]:
            continue
        print(f.__name__)
        f()
    print("All as they should be.")
