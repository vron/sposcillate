# Hardware

The components of the original machine, read from their labels on 2026-12-29, and what happens to them in the redesign.
Order data is in [bom.csv](bom.csv). Manuals and drawings are linked in [docs/references](../docs/references/README.md).

| Part | Exact model | In the redesign |
|---|---|---|
| 48 V supply | Mean Well LRS-150F-48 | Reused |
| Stepper driver | Just Motion Control (JMC) 2DM542-06 | Replaced by a driver on the new card. Kept as a backup: the card gets a connector for it |
| 9 V supply | SL Power GB20S09K01 | Removed; the new card makes its own low voltage from 48 V |
| Motor | 57HS76-3004A08-A20-02 | Reused |
| Angle gearbox, 10:1 | StepperOnline RYG23-G10-D8 | New; check the label when it arrives |
| Knob with push button | Bourns PEC11H-4120F-S0020 | Same as on the planer; in stock. The owner solders it on the card |
| Display | AZDelivery TM1637, 6 digits, 0.56 inch, blue | Same as on the planer; two in stock, one used and one spare. The owner solders it on the card |

## Dimensions for the box

All in mm, from the makers' drawings. Nothing here has been checked with a caliper yet, except where it says so.
Leave extra room for cables and for screwdriver access at the terminals.

### Mean Well LRS-150F-48

- Drawing: exact series, case 241A, tolerance ±1.
- Case 159 × 97 × 30. The screw terminals are on a short side (97).
- Bottom: two M3 threads, 78 apart along the length, 24 from the terminal end and 32 from the long side with the voltage screw. Screws may go in at most 3.
- Side: three M3 threads (depth at most 5). One is 22 from the terminal end and 15 up; two are 139 from the terminal end, 6 and 24 up.
- Terminals in order: L, N, earth, −V, −V, +V, +V.
- 48 V, 3.3 A. Output adjustable from 43.2 to 52.8 V.
- Open mesh case, so it must be kept away from sawdust and still get air. The earth terminal must be connected.

### JMC 2DM542-06

- **The drawing is for the 2DM542, not the -06.** That manual says 24–48 V and up to 4.2 A peak; the label on ours says 24–60 V and up to 5.6 A peak. Measure the case before relying on these numbers. For electrical limits, follow the label.
- Case 118 × 75.5 × 34. The plugged-in green terminals stick out further; not in the drawing.
- Flat mounting: four Ø3.5 holes, 112 apart along the length, 25.3 and 47.8 from the long side opposite the terminals.
- Edge mounting: two 4.5 wide slots, 112 apart.

### SL Power GB20S09K01

- Drawing: exact series and "K" version.
- Board 82 × 40; 20.5 above the board and at most 2.5 below it. The maker gives 86 × 41 × 25 overall.
- Four Ø3.2 holes, 75 × 33 apart, 3.5 from the edges.
- 9 V, 2.0 A.

### Motor 57HS76-3004A08-A20-02

- **The shop's drawing is for a similar motor, 57HS76-3004B08-A2323, which has a shaft at both ends.** Same frame, body length code, current and shaft diameter.
- Body 57 × 57, at most 76 long. Four mounting holes 47.14 apart. Centring ring Ø38.1, 1.6 high.
- Shaft Ø8. It sticks out 18.5 from the raised centring ring, so about 20 from the mounting face with the drawing's 1.6 high ring. Both measured by the owner; the 20 is calculated.

### StepperOnline RYG23-G10-D8

- Drawing: exact model.
- Flange 60 × 60 with four Ø5.5 holes on a Ø70 circle. Centring ring Ø50, 2.5 high.
- Body 99.5 long behind the flange, 97 from the top to the motor face.
- Output shaft Ø14, 35 long, with a 5 wide key, 25 long, starting 3 from the shaft end. M4 thread, 12 deep, in the shaft end.
- Motor side: Ø8 bore, 31 deep; four M4 threads, 47.14 apart; recess Ø38.06, 5 deep.
- 10 Nm continuous, 20 Nm peak.
- The drawing asks for a motor shaft of 30 ±0.5, while the shop page accepts 12 to 31. Ours is about 20. Scaled from the drawing, the clamp screw sits about 10 from the motor face, so the shaft reaches about 10 past it. That should grip; try it by hand before running.

### Knob Bourns PEC11H-4120F-S0020

- Drawing: exact series. 4 = pins to the rear, 1 = 20 clicks per turn, 20 = 20 long shaft, F = flat on the shaft, S = push button, 0020 = 20 pulses per turn.
- Holes in the card, measured from the shaft centre: A, common and B 7.5 below, at −2.5, 0 and +2.5; the two button pins 7.0 above, at −2.5 and +2.5. All Ø1.0. Two slots 1.4 × 2.2 for the metal lugs, 12.8 apart, level with the shaft.
- Body 11.8 × 12, 6.5 high above the card. Thread M7 × 0.75, 7 long. Shaft Ø6 with the flat at 4.5, ending 26.5 above the card.
- The datasheet does not recommend hand soldering (it specifies 260 °C for 3 s). The planer's knob was soldered by hand and works; keep it short.

### Display AZDelivery TM1637, 6 digits

- **No maker's drawing found.** Check with a caliper before the card is drawn for real.
- Four holes 84 × 20 apart, and digits 76 × 19 standing 8 above the module's board: from the CAD model of the planer's lid, which this display is mounted in.
- Board about 90 × 26, and four pins 2.54 apart, centred on one short side, about 0.6 outside the line between the holes: scaled from a photo, ±0.5.
- Pins from the photo: CLK, DIO, GND, VCC. Runs on 5 V.

### Lift shaft on the machine

Measured by the owner with a caliper on 2026-12-29, unless marked otherwise.

- Diameter 18. One turn moves the spindle 2.
- It comes through a Ø48 round hole in the white front plate, which is 3 thick. The shaft's end is 1 behind the plate's front face.
- A pin through the shaft acts as the key. It is Ø5, and its near edge is 17.5 from the shaft end. It sticks out about 5, estimated by eye because a caliper doesn't reach. Make the coupling's slot at least 6 deep; deeper does no harm as long as the wall outside it stays thick enough. Whether it sticks out on one side or both is not known, so plan for a slot on both sides.
- From the outer white plate to the inner white plate is 30.5. The inner plate has two screws whose heads stick out towards the front. They stay, so the coupling must clear them.
- The planer has the same shaft. Its printed gear, which fits, has an 18.4 hole and one slot 5.0 wide and 5.9 deep ([planer drawings](https://github.com/vron/planify), private repository).

## Photos

Taken on 2026-12-29, before the rebuild. Cropped to the machine and its parts; grey areas are blanked on purpose.

| Photo | Shows |
|---|---|
| [front-with-cover](photos/front-with-cover.jpg) | Front with the white cover on. The lift shaft is in the round hole left of the stop button |
| [front-without-cover](photos/front-without-cover.jpg) | Front with the cover off |
| [lift-shaft-front](photos/lift-shaft-front.jpg) | Lift shaft from the front, with the end of the pin at its lower left |
| [lift-shaft-side](photos/lift-shaft-side.jpg) | Lift shaft at an angle, with the cross hole |
| [height-stops](photos/height-stops.jpg) | Oak block with the adjustable rods that press the top and bottom switches |
| [supply-48v](photos/supply-48v.jpg) | 48 V supply and its label |
| [stepper-driver](photos/stepper-driver.jpg) | Stepper driver and its switch tables |
| [supply-9v](photos/supply-9v.jpg) | 9 V supply and its label |
| [motor](photos/motor.jpg) | Motor label |
