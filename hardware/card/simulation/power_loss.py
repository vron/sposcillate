#!/usr/bin/env python3
"""How long the processor keeps running when the 48 V goes, with unfavourable values.

The firmware must notice it, switch the motor off and save the height before the capacitors C1 and C2 are
empty. What the supply's own capacitors add is left out.
"""

CAPACITORS = 2 * 470e-6 * 0.8  # F, at the low end of their tolerance
NOTICED_BELOW = 40.0 * 0.98  # V, SUPPLY_MIN_MV with 1 % resistors
# s: two measurements a millisecond apart, up to a millisecond before the first, the filter R1, R2, C3, and a late start
NOTICE = 1e-3 + 1e-3 + 0.45e-3 + 0.55e-3
SAVE = 1.5e-3  # s, 12 writes of at most 0.07 ms each, and the arithmetic
FIRST = 7.0  # V, U3 stops below 6 V
CARD = 1.5  # W from the capacitors with the motor off: display, lamps, processor, driver chip

for name, motor in (("Oscillating, 46 W", 46.0), ("The hardest use, 2.8 A at 48 V", 134.0)):
    energy = CAPACITORS / 2 * NOTICED_BELOW**2 - motor * NOTICE
    volts = (2 * energy / CAPACITORS) ** 0.5
    left = (energy - CAPACITORS / 2 * FIRST**2) / CARD
    print(f"{name}: {volts:.0f} V left when the motor is off, then {left * 1e3:.0f} ms. Saving takes {SAVE * 1e3} ms.")
    assert left > 20 * SAVE
