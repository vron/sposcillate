# Assembly

The parts and screws are listed in [bom.csv](../hardware/bom.csv). To see where something goes, build the viewer with
`model/build` and open `model/out/viewer.html`; every screw has its name there.

**These steps are planned from the model, not tried.** The card must be made, soldered and [tested](../hardware/card/README.md#first-power-up) first.

**Unplug the machine before you start, and keep it unplugged until step 8.** The box holds 230 V. If you are not
used to mains wiring, or local rules ask for it, let an electrician do step 6.

Almost everything is put together on the bench: box, supply, gearbox and motor on the plywood. That unit then goes onto the
machine from the front with six screws. Nothing has to be reached from inside the machine except the cables.

![The box without its lid](pictures/open.png)

## 1. Prepare the machine

1. Take off the white cover, the old control box with its buttons, and the old drive on the lift shaft. The box covers their place.
2. Four bolts with nuts stick out of the white plate below the lift shaft. They held the old drive. Take them out. If one has to
   stay, mill room for it in the plywood.
3. Look at the bare plate. The six screw holes need steel behind them, and there may be a cut-out behind the old control box. If a
   hole lands in the air, move it in `PLATE_SCREWS` in `model/parts.py` and build again.
4. Find out if the machine has a clamp that locks the spindle's height. If it has, it must always be open when the motor runs.
5. Turn the lift shaft by hand with the drive off, let go, and see if the spindle stays. The gearbox can be turned backwards, so
   the machine's own lift screw has to hold the spindle.
6. Leave the two screws in the inner plate as they are.

## 2. Holes in the white plate

1. Mill the [plywood](README.md#plywood) and make the [gearbox plate](README.md#gearbox-plate).
2. Put the printed centring ring in the plywood's 48 mm hole, from the front, and slide the plywood onto the lift shaft. The ring centres it. Level it and clamp it.
3. Mark the six 6 mm holes, the two cable holes and the earth hole on the plate, and take the plywood off.
4. Drill the six and the earth hole 4.2 mm and cut M5 threads. Drill the two cable holes 12 mm, remove the burrs, and put a rubber grommet in each.
5. Scrape the paint off around the earth hole, 15 mm wide, down to bare steel.

The plate is 3 mm thick, which gives three to four turns of thread. If a thread strips, use an M5 rivet nut and countersink the plywood for its rim.

## 3. Supply, set on the bench

1. Connect only a mains lead to L, N and earth on the supply, with nothing else. Keep your hands off it while it is plugged in.
2. Measure between −V and +V and turn the screw beside +V, with an insulated screwdriver, until it reads 48.0 V. **Never above 50 V.**
3. Unplug, wait until its lamp is out, and take the lead off. The screw is not touched again.

## 4. Gearbox, motor and box on the plywood

1. The motor's shaft is completely round, so the sleeve has to be glued on:
   - File a flat about 0.5 mm deep along the last 18 mm of the shaft. The glue fills it and locks the sleeve against turning. Keep filings out of the motor.
   - Roughen the rest of that stretch and the inside of the sleeve with sandpaper, and degrease both.
   - Glue with two-component epoxy. Slide the sleeve on, its key in line with the gearbox's key slot, wipe off what comes out, and let it harden fully.
2. Push the motor into the gearbox and fasten it with four M4 × 16. Put a ring lug with a yellow/green wire, 30 cm long, under one of them, with a toothed washer.
3. Screw the supply to the box from behind with two M3 × 5 countersunk screws, terminals down. L is then to the left.
   The heads lie flush in the box's back. **Longer screws can touch live parts.**
4. Push the mains switch into the hole in the right side, from outside, until it clicks.
5. Put the two M16 cable glands in the box's back, dome inside the box and nut behind it.
6. Lay the gearbox plate in the round pocket in the plywood's back, and the box in the pocket in the front.
7. Fasten the gearbox from the back, through the plate, with four M6 × 20 countersunk screws, motor pointing down. They go 10 mm into 11 mm deep
   threads. If one bottoms out before it is tight, shorten it 1 mm. The heads must not stick out of the wood.
8. Put the M5 × 70 screw through the shaft adapter from the wide end. Push the thin end into the gearbox's 14 mm hole from the back, key in slot, and
   tighten it with the M5 washer and nut from the front. This presses the printed layers together.

## 5. Onto the machine

1. Turn the lift shaft so that its pin meets the slot in the adapter.
2. Pull the mains cable and the height switch cable through their grommets, the plywood and the glands. Leave the glands loose.
3. Lift the unit, about 5 kg, onto the shaft. Put in six M5 × 16 with washers from inside the box, but don't tighten them.
4. Turn the shaft a little by hand if you can, so that the unit finds its centre. The holes have half a millimetre of play. Then tighten the screws crosswise.
5. Fasten the plywood itself to the machine too, right of the box, where the plate has steel. The six screws only hold its left part.

To take out the supply later, the whole unit has to come off: loosen the six screws, the glands and the cables.

## 6. Mains

The mains must come from a point in the machine that has a fuse of at most 10 A and an earth, and that is dead when the machine is unplugged. The point
that feeds today's lift supply is the natural choice; check that it is so.

**Take it after the red stop button.** The button cuts the mains coming into the machine, so it then stops the lift too. Before you connect the box, press the button and check with a
multimeter that both L and N are dead at that point.

| From | To | Colour | End |
|---|---|---|---|
| Mains cable, L | Switch, input 1 | Brown | 6.3 mm push-on, insulated |
| Mains cable, N | Switch, input 2 | Blue | 6.3 mm push-on, insulated |
| Switch, output 1 | Supply, L | Brown | 6.3 mm push-on; fork lug at the supply |
| Switch, output 2 | Supply, N | Blue | 6.3 mm push-on; fork lug at the supply |
| Mains cable, earth | Earth screw in the white plate | Yellow/green | Ring lug, M5 |
| Earth screw | Supply, earth | Yellow/green | Ring lug, M5; fork lug at the supply |
| Earth screw | The motor's lug | Yellow/green | Ring lug, M5 |

- The earth screw is the M5 × 10 in the 20 mm hole low in the box. Order from the plate: toothed washer, the three lugs, toothed washer, screw. Tighten it hard. Leave the earth wires a little longer than the others.
- The wires go along the box's floor and up into the supply's terminals from below. Pull on each one afterwards.
- Follow the marks on the switch for inputs and outputs. The model only guesses where the tabs are.
- Tighten both glands. A hard pull on the mains cable must not move it.
- Put the supply's plastic cover back over its terminals.
- Keep the mains wires and the thin wires apart: mains along the floor, the rest above.

## 7. Cables to the lid, and the lid

Three cables end in green plugs: 48 V, motor and height switches. The wires in each are listed in [card](../hardware/card/README.md#plugs).

- Make them about 15 cm longer than needed, so that the lid can be turned over beside the box. Put ferrules on stranded wires.
- Use red and black for 48 V, never the mains colours.
- The names of the wires are printed on the card, by each plug.
- The motor's wire colours are on its label or data sheet. Two wires with about 1 ohm between them belong to the same winding: one winding is A, the other B.
- Each height switch has two wires: one to its own terminal, one to the 0 V beside it. Low and high are the ordinary switches, E.LOW and E.HIGH the emergency ones.
- **Heat guard:** put the 70 °C thermal switch in series with the wire to E.HIGH, and fasten it high up on the box's back wall, left of the gearbox. If the box gets too hot, the motor stops as for an emergency switch.
- This works because the machine's switches conduct until they are pressed.

Then the lid:

1. The knob is soldered on the front of the card, and [four thin wires](../hardware/card/README.md#solder-the-knob-and-wires-to-the-display), about 12 cm long, on the display.
2. Screw the display to its four posts in the lid with M3 × 6. The digits come up level with the lid's outside.
3. Thread the four wires through the oval opening in the card, and screw the card to its own four posts with M3 × 6. Display and card must not touch, and no wire may be pinched.
4. Tie the wires to the card with a cable tie through the two holes above the opening. Solder each in the hole with its name, on the back: VCC, GND, DIO and CLK. **VCC and GND swapped destroys the display.**
   Keep the wires long, folded behind the card, so that the card can be lifted out later without unsoldering.
5. Don't connect the plugs yet.

![The inside of the lid](pictures/lid-inside.png)

## 8. First start

**Lock the spindle's main motor off first**, at the machine's main switch or by its plug, and keep it off through all of this. The lift can start by itself if something is wrong. Do it with
the lid beside the box and nobody touching the inside. If the machine has a clamp for the height, release it.

1. With the mains unplugged, check with a multimeter: earth to the supply's case and the white plate below 1 ohm, no connection between L or N and earth.
2. Turn the lift shaft by hand if you can. Nothing should scrape.
3. Plug in and switch on. Measure the loose 48 V plug: plus on the wire marked plus, 48.0 V. The voltage was set on the bench, in step 3; if it is wrong, switch off, unplug and take the
   supply out to set it. Never turn its screw inside the box, beside the 230 V terminals. Then press the machine's red stop button: the supply must lose its power and its lamp go out. If it
   doesn't, the mains is taken before the button: unplug and move it.
4. Switch off, unplug, and wait until the supply's lamp is out. If it isn't done, [load the firmware](../software/README.md#load-it). Connect the 48 V plug and the
   height switch plug. Hold the knob in while you switch on: this starts the [test of the height switches](../software/README.md#test-of-the-height-switches). Press each switch by
   hand, and change the settings if it says so.
5. Switch off, unplug, wait for the lamps, and connect the motor plug. Switch on. Make sure that the spindle is well away from both ends. Turn the knob **ten clicks** slowly clockwise: the spindle should go up 1 mm. If it goes down, swap A− and A+
   with the mains off. **Don't go further before this is right**, because the height switches only stop the motor in the direction they belong to.
6. Go slowly towards the upper switch, press it on the way with a wooden stick, not your hand, and see that the motor stops and can go back. Do the same with the lower one, and with each emergency switch. After an
   emergency switch, the power has to be off for a moment.
7. Drive the spindle a few centimetres up with the knob, note the height, switch off and wait an hour. It stays up by itself on this machine without the
   motor, and should do so with it too.
8. Try the oscillation with a small stroke and low speed, for ten minutes. Switch off, unplug, and feel how warm the motor, the card and the gearbox are. [How to use it](../software/README.md#using-it).
9. Switch off, unplug, close the lid with seven M3 × 8 countersunk screws from the sides and the bottom, and push the knob cap on.

**To open it later:** unplug the mains and the USB cable before pulling a plug. Pulling the motor plug with the power on can destroy the driver.
