# The card

One circuit card runs the whole lift. It takes 48 V, drives the motor, reads the height switches and carries
the knob. The display beside it hangs on four wires. It hangs on the inside of the box's lid.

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

You need no KiCad for this. The part numbers were in stock on 2026-12-30. U3 is the scarcest, so look at it first: LM5164DDAT (C2071198) and LM5164DDAR (C477928) are
the same chip in the same package, on a small and a large reel ([TI](https://www.ti.com/product/LM5164)). Take the one that can be ordered.

1. On [jlcpcb.com](https://jlcpcb.com), press *Order now* and upload [gerbers.zip](jlcpcb/gerbers.zip). It should say 100 × 94 mm.
2. Choose this, and leave the rest as it is:

   | Option | Choice |
   |---|---|
   | Layers | 4 |
   | PCB quantity | 5 |
   | Thickness | 1.6 mm |
   | Colour | Green |
   | Surface finish | ENIG: flatter, which helps the parts with a metal pad underneath |
   | Outer and inner copper | 1 oz and 0.5 oz |
   | Via covering | Tented |

3. Turn on **PCB Assembly**: *Economic*, assembly side **Bottom**, quantity 2. If a part is marked "Standard only", choose *Standard* instead.
   Turn on **Confirm parts placement**.
4. Upload [bom.csv](jlcpcb/bom.csv) and [placement.csv](jlcpcb/placement.csv). All 54 lines should be found. The list has only what the factory
   solders; the knob is missing on purpose. If a part has run out, pick one with the same value, size and at
   least the same voltage. That is not enough for
   U3, U5, U7, Q2 to Q9, D1, D6, D7 to D14, L1, F1, R9, R10, R48 to R61, C1, C2, C43, C45, C47, C49 and J1 to J5: ask someone who knows the design. Above all, don't change Q2 to Q9
   for something similar, see [the simulation](#simulated-before-building).
   If JLCPCB asks about the oval holes for the knob, answer "make as drawn".
5. **Check the placement picture against the picture of the back above**, since JLCPCB turns some parts differently than KiCad does. The file
   allows for that, but nobody has seen the result on their page yet. **The plus on C1 and C2 matters most: turned around, they burst.** Look at
   the dot or bevel at pin 1 of U1 to U7 and Q2 to Q9, the stripe on D1, D3, D4 and D6 to D14, the plus on C1 and C2, the green dot of D2 and D5, that the
   USB socket J5 faces the edge, and that the openings of the green plugs J1 to J4 point out over the edge. Turn what is wrong, there on the page.
   In the picture of the bare board's layers, `In1` must be layer 2 and `In2` layer 3: layer 3 is almost only ground. Look there for the oval opening, the two holes for the cable tie and the four screw holes too. All must be there.
6. Order the loose halves of the plugs too: they are in the [parts list](../bom.csv).

**Cost, estimated 2026-12-30:** parts about USD 30 per card, and assembly fees about USD 115 per order
([price list](https://jlcpcb.com/help/article/pcb-assembly-price)). With bare cards, freight and VAT, about USD 240 to 300 for five cards of which two have parts. [What each part costs and why](assembly-cost.md).

## When it arrives

- Look into the wall of the oval opening. The copper inside the card, some of it 48 V, ends 0.5 mm from it, and from the screw holes. If you see copper in any of them, cover it with varnish or tape.
- Look at C1 and C2: the cans must be flat on top. A bulging one was overheated when it was soldered, so don't switch on.

## Solder the knob, and wires to the display

The knob sits on the **front**, the side without parts. The display sits on the lid and never touches the card: four wires go from it through the
card and are soldered on the back. So its size and the place of its pins don't matter to the card, and the card can be ordered before the display is measured.

1. Push the knob flat against the front of the card and solder it on the back. Keep it short, at most 3 seconds per pin.
2. Solder four thin stranded wires, 0.14 to 0.25 mm² and about 12 cm long, to the display. **Go by the names printed on the display**, VCC, GND, DIO and CLK, not by the
   order of the pins, and use four colours. VCC and GND swapped destroys the display.
3. Do steps 1 to 3 of the [first power-up](#first-power-up) now. The rest needs the display, so do it when the wires are soldered.
4. Screw the display to the lid, put a sleeve around the four wires where they pass the card, thread them through the large oval opening from the front, and screw the card to the lid with its own four screws. The
   [assembly](../../mechanical/assembly.md) shows this.
5. On the back, tie the wires down with a cable tie through the two holes above the opening, at most 2.5 mm wide, so that a pull on them doesn't reach the solder.
6. Put each wire in the hole with its name and solder it from the back. **The names run VCC, GND, DIO, CLK from the edge inwards.** The wire may stick out at most 2 mm on the front, where the
   display's board is 5 mm away.
7. Clean off the flux. If the box can get sawdust in it, spray the back with **conformal coating** after the first start has worked. Cover the
   plugs, the USB socket and the buttons with tape. The maker of the driver chip advises it above 30 V, since dirt between the pins can destroy it.

To take the card out again, loosen its four screws and cut the cable tie. The wires are long enough to lift it without unsoldering them.

## First power-up

Before the card meets the motor. The first three steps need no display. You need a multimeter, and preferably an adjustable supply with a current limit. The test points are along the upper edge of the back.

1. Nothing connected. Measure resistance from GND to 48V, 5V and 3V3: none may be near zero. Measure the same way from each of the four pins of the motor plug J2 to GND and to 48V. This finds a short under Q2 to Q9.
2. Connect only USB to a computer. 3V3 should read 3.3 V. [Load the firmware](../../software/README.md#load-it), the first time with the BOOT and RESET buttons. One green lamp starts to blink. The
   display stays dark, since it gets its power from the 48 V.
3. Take USB out. With the supply **off**, connect 48 V to the 48 V plug, with plus on **+48V**. Then switch the supply on. Plugging in a live supply sparks and may blow F1. Use 0.2 A as the current limit if you have one. The two green lamps light, one steady and one blinking. 5V reads
   5.0 V and 3V3 reads 3.3 V.
4. The display shows `?  0.00`: the motor driver has answered. `Err  1` means that it hasn't, and `LOC` that the emergency switches aren't connected
   yet. For this test, put a short wire from each switch input to the 0 V next to it.
5. Turn the knob: the number changes. Nothing may get hot. **R9 and R10 must be cold after a minute.** If they are warm, switch off at once: the supply is set too high or the overvoltage guard is faulty.
6. Set a height other than zero, wait two seconds and switch off. **When you switch on again, the same height must show.** Then do it once more, but switch off while the number is changing: now a `?` shows before the height, and the height must be close to
   the last one you saw, not the one it started from.
7. Switch off, and wait until the lamps are out before you connect anything.
8. Before you plug in J3, measure the loose plug's wires against 0 V and against each other: no voltage. A voltage there would destroy the processor.

Later, when the motor has run for a few minutes, compare Q2 to Q9: none may be much hotter than the others. Pairs of them conduct together for an instant when they switch, which costs about 1 W
in all, and up to 6 W with the worst parts. Don't touch them with the power on; switch off first, or use an infrared thermometer.

If the knob buzzes while the spindle runs, its heavy cap is swinging. Use a lighter cap, or fasten the knob to the lid with its own nut, if the lid's hole is made to fit its thread.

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

- Each height switch goes between its own wire and the 0 V next to it. It doesn't matter which way. Keep these wires away from 48 V, which would destroy the processor.
- **Extra contacts that stop the lift**, such as the 70 °C thermal switch in the box: normally closed, in series
  with the wire of an emergency switch (E.LOW or E.HIGH). The motor goes off when one opens, and stays off until the power has been off and all are closed again. This works
  because the machine's switches conduct until they are pressed. It works through the firmware, so it is a help and not a safety stop.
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
| Opening for the display's wires | 5 wide and 11 high, middle at x 7.9, y 78.2 |
| Holes for the cable tie | (4.4, 86.4) and (11.4, 86.4), 2.6 across |
| Solder holes VCC, GND, DIO, CLK | x 2.8, 6.6, 10.4 and 14.2, y 90 |
| Knob shaft | x 50, y 24 |
| M3 screws | (4, 4), (96, 4), (4, 60) and (96, 60) |
| J1, J2 and J3, lower edge | x 39, 19.3 and 76.3 in the middle |
| J4, right edge | y 42.2 in the middle |
| USB-C, left edge | y 40 in the middle, its face level with the edge |
| Height on the back | 17 at most (C1, C2). At most 22 is allowed, because the supply sits behind it |

## How it works

| Part of the schematic | What it does |
|---|---|
| Input: F1, D1, C1, C2 | 3 A slow fuse in a holder (spare: Littelfuse 0452003.MRL). The hardest use takes an estimated 2.8 A. D1 lets nothing through if 48 V is connected backwards. C1 and C2 carry the motor's current pulses |
| Overvoltage guard: U1, U2, Q1, R9, R10 | If a braking motor raises the voltage above about 54.7 V, the guard loads the supply with R9 and R10 until it is back at about 52.6 V. They take up to 2 W each, which is harmless during a stop, a fraction of a second. **They must not stay on:** their solder would reach 175 °C or more, and nothing on the card reports it. The motor has only about 0.4 J to give back, estimated, which the capacitors can hold. **Set the 48 V supply to 48.0 V, never above 50 V**; the driver chip's limit is 60 V |
| 5 V and 3.3 V: U3, U4 | From the 48 V. 5 V for the display and the old driver's inputs, 3.3 V for the processor. USB feeds only the 3.3 V, through D4, so the display is dark without 48 V |
| Processor: U5 | STM32F072, with its own USB loader. PA9, PA10 and PA15 are left free, since that loader also listens there and a pin held at 0 V could keep it from USB. Its pins are listed at the top of [main.rs](../../software/src/main.rs) and in the schematic |
| Motor driver: U7, Q2 to Q9, R56, R57 | TMC5160A with eight separate transistors. R48 to R55 make them switch on gently, and D7 to D14 let them switch off fast. R58 to R61 with C44, C46, C48 and C50 damp the ringing. R56 and R57 limit the current to 3.06 A rms. The enable pin has a pull-up, so the motor is off while the processor starts |
| Height switches, knob | Filters against noise and static on the long wires |
| Old driver: Q10 to Q12 | Pull PUL−, DIR− and ENA− to 0 V |

**Heat, estimated:** the card gives off about 7.5 W, and everything in the box about 46 W while oscillating (4 Nm, 1 turn per second). At 6 Nm and
2 turns per second it is about 77 W; use that only for short times, since the box has no fan. The gearbox's 75 % efficiency is assumed.

## Simulated before building

The card has never been built, but this much was calculated, with unfavourable values:

| What | Result | Limit |
|---|---|---|
| Voltage spikes at the driver's motor pins, typical | 2.1 V below 0 V, 1.8 V above the supply | 5 V below, 6 V above |
| The same with 57 V, a slower diode, a 50 % stronger gate drive and nearly twice the wiring inductance of the board | 2.6 V below, 2.4 V above | the same |
| The same with everything against us: also twice the normal gate drive, transistors fast in every way and diodes that stop abruptly | 2.7 V below, 2.4 V above | the same |
| 120 random cards with a wide spread | None outside, at most 3.0 V below and 2.6 V above | the same |
| From the driver's signal until a transistor is on | 0.21 µs, slowest case 0.32 µs | About 0.75 µs, then the driver takes it for a short circuit |
| Current from the driver's 12 V regulator | 15 mA | 20 mA |
| Time for the processor to save the height after the 48 V has gone, at the hardest use and with C1 and C2 20 % small | 105 ms | 1.5 ms is needed |
| Supply voltage in a stop from top speed, if the motor lost nothing as heat and C1 and C2 were 20 % small | 58 V | 60 V |

The first five come from [motor_stage.py](simulation/motor_stage.py), run with ngspice. The inductance of the current's way through transistors,
sense resistor and ceramic capacitor is taken from the copper of this board by [current_loop.py](simulation/current_loop.py): 4.2 to 4.6 nH, and
up to 5.5 nH if the current runs unusually high up in the parts. The table uses 4.4 and 8 nH. The transistor models are fitted to the data sheets' gate charge and diode recovery.
How abruptly the diodes stop, and how much the driver's strength varies, is not in the data sheets, so those values are guesses on the bad side.
The time to save the height comes from [power_loss.py](simulation/power_loss.py).
An independent reviewer's own model, with even harsher values, gives at most 4.5 V below and 4.0 V above.

**Why 82 Ω with a diode at each gate (R48 to R55, D7 to D14).** Revision 1 had 10 Ω and no diode. In the same worst case it gave 23 to 27 V above the supply, and 8 of the 120 random cards broke the limit.
With 82 Ω the transistors switch on more slowly, for an estimated 0.3 to 0.5 W more heat on the whole card. The diode lets them switch off as fast as before. **Never fit 82 Ω without the diodes:** both transistors of a pair would
then conduct at once and burn.

The firmware runs in an [emulated processor](../../software/README.md) with a simulated card around it. KiCad compares the board with the schematic.

**Only a real card can show** whether JLCPCB soldered every part the right way, how warm it gets in the closed box, whether USB stays connected while the motor runs, and how
strong the motor is. If you have an oscilloscope, measure the spikes before the motor works for real: between 0 V and the motor side (MOT_…) of C37 to C40, close to the driver chip, first with the motor powered and standing still, then moving.

**Remaining remarks from KiCad's design rule check** are warnings about the printed text and a few thin slivers of ground copper. They do no harm.
