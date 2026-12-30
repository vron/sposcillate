"""The whole model: every part with its name, group, colour and how far it can be trusted."""
from dataclasses import dataclass

import card
import dimensions as d
import parts as p
import wires as w

MEASURED, DRAWING, ESTIMATE, DRAFT, PLACEHOLDER = "measured", "maker's drawing", "estimate", "draft", "placeholder"


@dataclass
class Item:
    group: str
    name: str
    shape: object
    colour: str
    source: str
    note: str = ""
    stl: str | None = None                  # file name for printed parts
    bed: tuple[float, float, float] | None = None   # rotation that lays it on the print bed


def items() -> list[Item]:
    metal, frame, alu, steel = "#b9bdc2", "#2b2d30", "#c9cdd2", "#8d939b"
    m_metal, m_stack, m_shaft = p.motor()
    psu, psu_block, psu_screws = p.supply()
    sw, sw_rocker, sw_tabs = p.mains_switch()
    stop, stop_button = p.emergency_stop()
    r = [
        Item("Machine", "White front plate", p.front_plate(), "#e9e8e2", ESTIMATE,
             "Thickness and round hole are measured. The outline and the large opening are read from a photo."),
        Item("Machine", "Inner plate", p.inner_plate(), "#cfcdc4", ESTIMATE, "Only its distance, 30.5 mm, is measured."),
        Item("Machine", "Inner plate screws", p.inner_screws(), steel, ESTIMATE, "They stay. Position read from a photo."),
        Item("Machine", "Lift shaft", p.lift_shaft(), "#a7adb5", MEASURED, "One turn moves the spindle 2 mm."),
        Item("Machine", "Lift shaft pin", p.lift_pin(), "#5a5f66", MEASURED,
             "Diameter and place are measured. That it sticks out 5 mm on one side is by eye."),
        Item("Machine", "Emergency stop base", stop, "#e9c21d", ESTIMATE, "Read from a photo."),
        Item("Machine", "Emergency stop button", stop_button, "#c8372d", ESTIMATE, "Read from a photo."),
        Item("Drive", "Gearbox NMRV030", p.gearbox(), "#2f62b5", DRAWING, "Worm gear, 10:1. Ribs and slots are left out. Depth is from another maker."),
        Item("Drive", "Gearbox hollow shaft", p.gearbox_hollow_shaft(), metal, DRAWING, "14 mm hole with a key slot, right through."),
        Item("Drive", "Motor ends", m_metal, metal, DRAWING, "57HS76-3004A08-A20-02. The drawing is of a similar motor."),
        Item("Drive", "Motor body", m_stack, frame, DRAWING, "57HS76-3004A08-A20-02. The drawing is of a similar motor."),
        Item("Drive", "Motor shaft", m_shaft, metal, MEASURED),
        Item("Wood", "Plywood front, 18 mm", p.plywood(), "#d9b98a", ESTIMATE,
             "18 mm, milled down to 5 mm behind the box and 10 mm under the gearbox. Its outline is not decided."),
        Item("Drive", "Gearbox plate", p.gearbox_plate(), alu, DRAFT, "Aluminium, 5 mm, let into the back of the plywood. Carries the gearbox's screws."),
        Item("Printed parts", "Box", p.box_body(), "#e08a3c", DRAFT, "Eighth rough version. Open behind the gearbox.", "box", (-90, 0, 0)),
        Item("Printed parts", "Front panel", p.front_panel(), "#f0b070", DRAFT, "Eighth rough version. Carries the card. Ribs on the inside.",
             "front-panel", (90, 0, 0)),
        Item("Printed parts", "Shaft adapter", p.adapter(), "#e25fa8", DRAFT,
             "First version, for carbon fibre nylon. From the lift shaft and its pin to the gearbox's 14 mm hole.", "shaft-adapter", (-90, 0, 0)),
        Item("Printed parts", "Knob, 80 mm", card.knob(), "#3a3d42", DRAFT, "First version. Pushes on the encoder's shaft.", "knob", (90, 0, 0)),
        Item("Printed parts", "Motor shaft sleeve", p.motor_sleeve(), "#c9a94e", DRAFT,
             "First version, 8 to 11 mm. The motor's shaft is round, so it is glued on over a filed flat. Measure the gearbox's hole and key slot first.", "motor-sleeve", (0, 0, 0)),
        Item("Mains", "Mains switch", sw, frame, DRAWING, "Marquardt 1935.3112, two-pole. Cuts both mains wires."),
        Item("Mains", "Mains switch rocker", sw_rocker, "#c8372d", ESTIMATE),
        Item("Mains", "Mains switch tabs", sw_tabs, "#c9a94e", ESTIMATE, "6.3 mm tabs. Their places are a guess."),
        Item("Supply", "Supply LRS-150F-48", psu, "#aeb4ba", DRAWING),
        Item("Supply", "Supply terminals", psu_block, frame, ESTIMATE, "The order of the terminals is from the drawing."),
        Item("Supply", "Supply terminal screws", psu_screws, "#c9a94e", ESTIMATE),
        Item("Supply", "Fork lugs", p.lugs(), "#c8372d", ESTIMATE, "The wires come in from below."),
    ]
    r += [Item("Card", n, s, c, DRAWING, "Place and size from the KiCad board. A plain block, its height from the data sheet or the package.")
          for n, s, c in card.components()]
    r += [Item("Display and knob", n, s, c, ESTIMATE if n.startswith(("Di", "Li")) else DRAWING)
          for n, s, c in card.front_parts()]
    r += [Item(g, n, s, c, DRAFT, "Route is a suggestion.") for g, n, s, c in w.wires()]
    r += [Item("Mains", n, s, "#55595f", ESTIMATE, "Holds the cable. Plastic, for cables of about 5 to 10 mm.") for n, s in p.glands()]
    r += [Item("Screws", n, s, "#7f868e", DRAFT, "Drawn without thread.") for n, s in p.screws()]
    return r
