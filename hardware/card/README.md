# The card

One circuit card runs the whole lift. It takes 48 V, drives the motor, reads the height switches and carries the display and
the knob. It hangs on the inside of the box's lid.

**Status: designed and checked on a computer, ready to order, never built.** KiCad's electrical and design rule checks find no
errors. Expect to find something on a first card, so follow the [first power-up](#first-power-up) before the motor is connected.

| Back, soldered by the factory | Front, soldered by you |
|---|---|
| ![Back of the card](back.png) | ![Front of the card](front.png) |

| File | What it is |
|---|---|
| [schematic.pdf](schematic.pdf) | The schematic, to read |
| `sposcillate-card.kicad_pro` | The project. Open it with [KiCad](https://www.kicad.org) 9 or later |
| [export.py](export.py) | Runs KiCad's checks and makes everything in `jlcpcb/`, the pdf and the pictures again. Run it after a change |
| [jlcpcb/](jlcpcb) | The files to upload, see below |
| `lib/` | Footprints that KiCad doesn't have |

## Order it from JLCPCB

You need no KiCad for this. The part numbers were in stock on 2026-12-29.

1. On [jlcpcb.com](https://jlcpcb.com), press *Order now* and upload [gerbers.zip](jlcpcb/gerbers.zip). It should say 100 × 94 mm.
2. Choose this, and leave the rest as it is:

   | Option | Choice |
   |---|---|
   | Layers | 4 |
   | PCB quantity | 5 |
   | Thickness | 1.6 mm |
   | Colour | Green |
   | Surface finish | Lead-free HASL, or ENIG |
   | Outer and inner copper | 1 oz and 0.5 oz |
   | Via covering | Tented |

3. Turn on **PCB Assembly**: *Economic*, assembly side **Bottom**, quantity 2. If a part is marked "Standard only", choose *Standard* instead.
   Turn on **Confirm parts placement**.
4. Upload [bom.csv](jlcpcb/bom.csv) and [placement.csv](jlcpcb/placement.csv). All 52 lines should be found. The list has only what the factory
   solders; the display and the knob are missing on purpose. If a part has run out, pick one with the same value, size and at
   least the same voltage. Ask or redraw for U3, U5, U7 and Q2 to Q9.
5. **Check the placement picture against the picture of the back above**, since JLCPCB turns some parts differently than KiCad does. The file
   allows for that, but nobody has seen the result on their page yet. **The plus on C1 and C2 matters most: turned around, they burst.** Look at
   the dot or bevel at pin 1 of U1 to U7 and Q2 to Q9, the stripe on D1, D3, D4 and D6, the plus on C1 and C2, the green dot of D2 and D5, that the
   USB socket J5 faces the edge, and that the openings of the green plugs J1 to J4 point out over the edge. Turn what is wrong, there on the page.
6. Order the loose halves of the plugs too: they are in the [parts list](../bom.csv).

**Cost, estimated 2026-12-29:** parts about USD 25 per card, and assembly fees about USD 115 per order
([price list](https://jlcpcb.com/help/article/pcb-assembly-price)). With bare cards, freight and VAT, about USD 240 to 300 for five cards of which two have parts.

## Solder the display and the knob

Both sit on the **front**, the side without parts, and are soldered on the back.

1. **Measure the display first:** its holes should be 84 × 20 mm apart, and the row of pins level with the two holes on that side. This was read from a photo, so
   the holes for the pins are slots with 0.5 mm to spare each way.
2. The display's four pins go to the **left**, seen from the front. From the top: **VCC, GND, DIO, CLK. Compare with the text on the
   display.** If the order is another, don't solder it.
3. Put a 3 mm spacer between the display and the card at each of the four holes and hold it all together with M3 screws, so that it sits straight. Then solder the pins.
   The spacers stay when the card goes into the lid.
4. Push the knob flat against the card and solder it. Keep it short, at most 3 seconds per pin.
5. Clean off the flux. If the box can get sawdust in it, spray the back with **conformal coating** after the first start has worked. Cover the
   plugs, the USB socket and the buttons with tape. The maker of the driver chip advises it above 30 V, since dirt between the pins can destroy it.

## First power-up

Before the card meets the motor. You need a multimeter, and preferably an adjustable supply with a current limit. The test points are along the upper edge of the back.

1. Nothing connected. Measure resistance from GND to 48V, 5V and 3V3: none may be near zero.
2. Connect only USB to a computer. 3V3 should read 3.3 V. [Load the firmware](../../software/README.md#load-it), the first time with the BOOT and RESET buttons. One green lamp starts to blink. The
   display stays dark, since it gets its power from the 48 V.
3. Take USB out. Connect 48 V to the 48 V plug, with plus on **+48V**. Use 0.2 A as the current limit if you have one. The two green lamps light, one steady and one blinking. 5V reads
   5.0 V and 3V3 reads 3.3 V.
4. The display shows `0.00`: the motor driver has answered. `Err  1` means that it hasn't, and `LOC` that the emergency switches aren't connected
   yet. For this test, put a short wire from each switch input to the 0 V next to it.
5. Turn the knob: the number changes. Nothing may get hot.
6. Switch off, and wait until the lamps are out before you connect anything.

## Plugs

Green screw terminals where the whole block with its wires pulls off, so the lid comes off by pulling three plugs. Each has
its own number of poles, so none fits in another's place. The names are printed on the card.

**Switch off and unplug the mains before pulling a plug.** Pulling the motor plug with the power on can destroy the driver.

| Plug | On the card | Loose half | Wires, from the left seen from the back |
|---|---|---|---|
| J1, 48 V | KF2EDGR-5.08-2P | KF2EDGK-5.08-2P, C440880 | +48 V, 0 V |
| J2, motor | KF2EDGR-5.08-4P | KF2EDGK-5.08-4P, C440882 | A−, A+, B−, B+ |
| J3, height switches | KF2EDGR-3.5-8P | KF2EDGK-3.5-8P, C440853 | Low, 0 V, high, 0 V, emergency low, 0 V, emergency high, 0 V |
| J4, old driver | KF2EDGR-3.5-6P | KF2EDGK-3.5-6P, C440851 | From above: PUL+, PUL−, DIR+, DIR−, ENA+, ENA− |

- Each height switch goes between its own wire and the 0 V next to it. It doesn't matter which way.
- **Extra contacts that stop the lift**, such as the 70 °C thermal switch in the box or a spare contact on the machine's red emergency stop: normally closed, in series
  with the wire of an emergency switch (E.LOW or E.HIGH). The motor goes off when one opens, and stays off until the power has been off and all are closed again. This needs
  emergency switches that are closed until pressed. It works through the firmware, so it is a help and not a safety stop.
- A and B are the motor's two windings. If the motor turns the wrong way, swap A− and A+, or change a setting in the firmware.
- USB-C (J5) loads firmware and carries messages, through an opening in the box's left side. It may be connected while the 48 V is on: D3 and D4
  keep USB's 5 V and the card's own apart. See [the firmware](../../software/README.md#see-what-it-does).
- J7 is for a debug probe and J8 has four unused pins. Both are empty holes; nothing needs them.

## If the driver on the card fails

A JMC 2DM542-06 can run the motor instead.

1. Unplug the mains.
2. Move the motor's wires from J2 to the old driver.
3. Give the old driver 48 V from the supply's second pair of terminals.
4. Connect the old driver's six signals to J4, name to name.
5. Set its switches to 1,600 steps per turn and at most 3 A rms (4.2 A peak).
6. [Load the firmware for the old driver](../../software/README.md#with-the-old-driver). It leaves the card's own driver off.

## Where things sit

In mm from the card's lower left corner, seen from the front. The box is drawn after these.

| What | Where |
|---|---|
| Middle of the display | x 50, y 79 |
| The display's pins | x 7.6, y 75.2 to 82.8 |
| Knob shaft | x 50, y 24 |
| M3 screws | (4, 4) and (96, 4), and through the display's own holes at x 8 and 92, y 69 and 89 |
| J1, J2 and J3, lower edge | x 39, 19.3 and 76.3 in the middle |
| J4, right edge | y 42.2 in the middle |
| USB-C, left edge | y 40 in the middle, its face level with the edge |
| Height on the back | 17 at most (C1, C2). At most 22 is allowed, because the supply sits behind it |

## How it works

| Part of the schematic | What it does |
|---|---|
| Input: F1, D1, C1, C2 | 3 A fast fuse in a holder (spare: Littelfuse 0451003.MRL). D1 lets nothing through if 48 V is connected backwards. C1 and C2 carry the motor's current pulses |
| Overvoltage guard: U1, U2, Q1, R9, R10 | If a braking motor raises the voltage above about 54.7 V, the guard loads the supply with R9 and R10 until it is back at about 52.6 V. They take 1.8 W each and can stay on. The motor has only about 0.4 J to give back, estimated, which the capacitors can hold. **Set the 48 V supply to 48 V, never above 50 V**; the driver chip's limit is 60 V |
| 5 V and 3.3 V: U3, U4 | From the 48 V. 5 V for the display and the old driver's inputs, 3.3 V for the processor. USB feeds only the 3.3 V, through D4, so the display is dark without 48 V |
| Processor: U5 | STM32F072, with its own USB loader. PA9, PA10 and PA15 are left free, since that loader also listens there and a pin held at 0 V could keep it from USB. Its pins are listed at the top of [main.rs](../../software/src/main.rs) and in the schematic |
| Motor driver: U7, Q2 to Q9, R56, R57 | TMC5160A with eight separate transistors. R56 and R57 limit the current to 3.06 A rms. The enable pin has a pull-up, so the motor is off while the processor starts |
| Height switches, knob | Filters against noise and static on the long wires |
| Old driver: Q10 to Q12 | Pull PUL−, DIR− and ENA− to 0 V |

**Heat, estimated:** the card gives off about 7 W, and everything in the box about 46 W while oscillating (4 Nm, 1 turn per second). At 6 Nm and
2 turns per second it is about 77 W; use that only for short times, since the box has no fan. The gearbox's 75 % efficiency is assumed.

**Remaining remarks from KiCad's design rule check** are warnings about the printed text and one thin sliver of ground copper. They do no harm.
