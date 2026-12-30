# Assembly

The parts and screws are listed in [bom.csv](../hardware/bom.csv). To see where something goes, build the viewer with
`model/build` and open `model/out/viewer.html`; every screw has its name there.

**These steps are planned from the model, not tried.** The card must be made, soldered and [tested](../hardware/card/README.md#first-power-up) first.

**Unplug the machine before you start, and keep it unplugged until step 8.** The box holds 230 V. If you are not
used to mains wiring, or local rules ask for it, let an electrician do step 5.

![The inside of the lid](pictures/lid-inside.png)

## 1. Prepare the machine

1. Mill and drill the [plywood](README.md#plywood).
2. Hold it against the white plate with the 48 mm hole centred on the lift shaft. Drill the small holes through the plate.
3. Leave the two screws in the inner plate as they are.

## 2. Gearbox and motor

1. The motor's shaft is completely round, so the sleeve has to be glued on:
   - File a flat about 0.5 mm deep along the last 18 mm of the shaft. The glue fills it and locks the sleeve against turning. Keep filings out of the motor.
   - Roughen the rest of that stretch and the inside of the sleeve with sandpaper, and degrease both.
   - Glue with two-component epoxy. Slide the sleeve on, its key in line with the gearbox's key slot, wipe off what comes out, and let it harden fully.
2. Put the M5 × 70 screw through the shaft adapter from the wide end. Push the thin end into the gearbox's 14 mm hole, key in slot.
3. Tighten it with the M5 washer and nut from the other side. This presses the printed layers together.
4. Push the motor into the gearbox and fasten it with four M4 × 16.

## 3. Box

1. Screw the supply to the box from behind with two M3 × 5 countersunk screws, terminals down. L is then to the left.
   The heads lie flush in the box's back, and the plywood has a small pocket behind each. **Longer screws can touch live parts.**
2. Push the mains switch into the hole in the right side, from outside, until it clicks.
3. Put the box in the plywood's pocket. Fasten it with six M5 × 20 from inside, nuts behind the white plate.

## 4. Drive onto the lift shaft

1. Turn the adapter so that its slot meets the pin in the lift shaft. Slide the gearbox in, with the motor pointing down.
2. Fasten it from inside the machine with four M6 × 25 and washers. The threads are only 11 mm deep: if a screw bottoms out before it
   is tight, use a thicker washer.

## 5. Mains

| From | To | Colour |
|---|---|---|
| Mains cable, L | Switch, input 1 | Brown |
| Mains cable, N | Switch, input 2 | Blue |
| Switch, output 1 | Supply, L | Brown |
| Switch, output 2 | Supply, N | Blue |
| Mains cable, earth | Supply, earth | Yellow/green |

- Follow the marks on the switch for inputs and outputs. The model only guesses where the tabs are.
- Connect the white plate and the motor's body to earth too.
- Fasten the mains cable so that a pull on it can't reach the terminals.

## 6. Cables to the lid

Three cables end in green plugs: 48 V, motor and height switches. The wires in each are listed in [card](../hardware/card/README.md#plugs).

- Make them about 15 cm longer than needed, so that the lid can be turned over beside the box.
- Use red and black for 48 V, never the mains colours.
- The names of the wires are printed on the card, by each plug.
- The motor's wire colours are on its label or data sheet. Two wires with about 1 ohm between them belong to the same winding: one winding is A, the other B.
- Each height switch has two wires: one to its own terminal, one to the 0 V beside it. Low and high are the ordinary switches, E.LOW and E.HIGH the emergency ones.

## 7. Lid

1. Check that the [display and the knob](../hardware/card/README.md#solder-the-display-and-the-knob) are soldered on the front of the card, with 3 mm spacers under the display.
2. Fasten the card inside the lid: four M3 × 12 through the spacers and the display's holes, two M3 × 6 in the lower corners.
3. Don't connect the plugs yet.

## 8. First start

**Lock the spindle's main motor off first**, at the machine's main switch or by its plug, and keep it off through all of this. The lift can start by itself if something is wrong. Do it with
the lid beside the box and nobody touching the inside. If the machine has a clamp for the height, release it.

1. With the mains unplugged, check with a multimeter: earth to the supply's case and the white plate below 1 ohm, no connection between L or N and earth.
2. Turn the lift shaft by hand if you can. Nothing should scrape.
3. Plug in and switch on. Measure the loose 48 V plug: plus on the wire marked plus, 48.0 V. The voltage was set on the bench, in step 3; if it is wrong, switch off, unplug and take the
   supply out to set it. Never turn its screw inside the box, beside the 230 V terminals.
4. Switch off, unplug, and wait until the supply's lamp is out. If it isn't done, [load the firmware](../software/README.md#load-it). Connect the 48 V plug and the
   height switch plug. Hold the knob in while you switch on: this starts the [test of the height switches](../software/README.md#test-of-the-height-switches). Press each switch by
   hand, and change the settings if it says so.
5. Switch off, unplug, wait for the lamps, and connect the motor plug. Switch on. Make sure that the spindle is well away from both ends. Turn the knob **ten clicks** slowly clockwise: the spindle should go up 1 mm. If it goes down, swap A− and A+
   with the mains off. **Don't go further before this is right**, because the height switches only stop the motor in the direction they belong to.
6. Go slowly towards the upper switch, press it on the way with a wooden stick, not your hand, and see that the motor stops and can go back. Do the same with the lower one, and with each emergency switch. After an
   emergency switch, the power has to be off for a moment.
7. Drive the spindle a few centimetres up with the knob, note the height, switch off and wait an hour. If it has sunk, the lift doesn't hold by itself without power:
   the worm gear alone can't be trusted to. Then always lower the spindle before you switch off.
8. Try the oscillation with a small stroke and low speed, for ten minutes. Switch off, unplug, and feel how warm the motor, the card and the gearbox are. [How to use it](../software/README.md#using-it).
9. Switch off, unplug, close the lid with seven M3 × 8 countersunk screws from the sides and the bottom, and push the knob cap on.

**To open it later:** unplug the mains and the USB cable before pulling a plug. Pulling the motor plug with the power on can destroy the driver.
