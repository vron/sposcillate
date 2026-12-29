# The card

One circuit card runs the whole lift: it takes 48 V, drives the motor, reads the height switches and carries the
display and the knob. It hangs on the inside of the box's lid.

**Status: a layout draft. There is no schematic and no routed board yet, so the card can't be ordered from these files.**
See [what is missing](#before-it-can-be-ordered).

![Layout of the back and the front](layout-draft/layout.png)

[layout-draft/draft.py](layout-draft/draft.py) places every part at its true size, checks that nothing collides, and
estimates heat and cost. It needs Python with matplotlib: `python3 draft.py`.

## Main choices

- **100 × 94 mm.** The factory solders everything on the back. The owner solders the display and the knob on the front.
- **No 230 V on the card.** The existing 48 V supply feeds it. The mains switch sits in the side of the box.
- **The stepper driver is on the card**, to save cables. If it fails, the old driver box can take over through its own plug.
- **At most 22 mm high on the back**, because the supply sits behind it. The tallest part is 17 mm.

## Position of the parts that meet the box

In mm from the card's lower left corner, seen from the front.

| What | Where |
|---|---|
| Middle of the display | x 50, y 79 |
| Knob shaft | x 50, y 24 |
| M3 screws | (4, 4) and (96, 4), and through the display's own holes at x 8 and 92, y 69 and 89 |
| Motor plug, lower edge | x 8 to 30.5 |
| 48 V plug, lower edge | x 33 to 45 |
| Height switch plug, lower edge | x 61.5 to 91 |
| Plug for the old driver, left edge | y 30 to 52.5 |
| USB-C, right edge | y 36 to 46 |

## Plugs

Green screw terminals where the whole block with its wires pulls off, so the lid comes off by pulling three plugs. Each has
its own number of poles, so none fits in another's place.

**Switch off and unplug the mains before pulling a plug.** Pulling the motor plug with the power on can destroy the driver.

| Plug | Poles | Spacing | On the card (JLCPCB) | Loose plug (JLCPCB) | Planned wires |
|---|---|---|---|---|---|
| 48 V | 2 | 5.08 mm | KF2EDGR-5.08-2P, C441204 | KF2EDGK-5.08-2P, C440880 | +48 V, 0 V |
| Motor | 4 | 5.08 mm | KF2EDGR-5.08-4P, C441206 | KF2EDGK-5.08-4P, C440882 | A+, A−, B+, B− |
| Height switches | 8 | 3.5 mm | KF2EDGR-3.5-8P, C441177 | KF2EDGK-3.5-8P, C440853 | Low, high, emergency low and emergency high, each with its own 0 V |
| Old driver | 6 | 3.5 mm | KF2EDGR-3.5-6P, C441175 | KF2EDGK-3.5-6P, C440851 | PUL+, PUL−, DIR+, DIR−, ENA+, ENA− |

The order of the wires is fixed when the schematic is drawn. USB-C is only for loading new firmware.

## If the driver on the card fails

1. Unplug the mains.
2. Move the motor's wires from the card to the old driver, a JMC 2DM542-06.
3. Give the old driver 48 V from the supply's second pair of terminals.
4. Connect the old driver's signals to the card's 6-pole plug.
5. Load firmware with the card's own driver switched off.

## Chosen parts

| Job | Part | JLCPCB |
|---|---|---|
| Processor | STM32F072CBT6 | C81720 |
| Stepper driver | TMC5160A-TA-T, with 8 separate transistors | C516354 |
| Capacitors for the motor current, 2 pieces | Lelon VZH471M1JTR-1616, 470 µF 63 V | C249935 |
| 48 V to 5 V converter | LM5164 | Not chosen yet |
| Knob, soldered by the owner | Bourns PEC11H-4120F-S0020 | Not needed |
| Display, soldered by the owner | AZDelivery TM1637, 6 digits | Not needed |

The transistors, the overvoltage guard, the fuse and the small parts are chosen together with the schematic.

## Heat and cost, estimated

- The card gives off about 7 W, and everything in the box about 46 W while oscillating (4 Nm, 1 turn per second). At 6 Nm and
  2 turns per second it is about 77 W. The gearbox's 75 % efficiency is assumed.
- The supply may give full load up to 50 °C, falling to half load at 70 °C. Oscillating is within that. The hardest case is
  only for short times, since the box has no fan.
- About 2,550 kr (2,250 to 3,150) including VAT for five cards, two of them with parts. Display, knob, plugs' loose halves, box and mains
  switch are not included. Part prices were read at JLCPCB on 2026-12-29; the bare card and the freight are guesses.

## Before it can be ordered

- Draw the schematic and choose the remaining parts.
- Lay out the board, run the electrical and design rule checks, and make the order files.
- Measure the display with a caliper: the outline of its board, and where its pins sit relative to the holes. The draft uses a photo, ±0.5 mm.
- Check the plugs' height and depth against the maker's drawings. The draft uses similar parts.
- Check how the height switches are wired: the number of wires, and open or closed when not pressed.
- Write the firmware. The code in this repository is for the old electronics with an Arduino Nano.
