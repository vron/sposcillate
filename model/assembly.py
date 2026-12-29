"""The whole model: every part with its name, group, colour and how far it can be trusted."""
from dataclasses import dataclass
from pathlib import Path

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


def items(out: Path) -> list[Item]:
    metal, frame, alu, steel = "#b9bdc2", "#2b2d30", "#c9cdd2", "#8d939b"
    m_metal, m_stack, m_shaft = p.motor()
    psu, psu_block, psu_screws = p.supply()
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
        Item("Drive", "Motor shaft sleeve, 8 to 11 mm", p.motor_sleeve(), "#c9a94e", PLACEHOLDER,
             "The gearbox drawing says 11 mm and the motor shaft is 8 mm. Not known if one is included."),
        Item("Drive", "Motor ends", m_metal, metal, DRAWING, "57HS76-3004A08-A20-02. The drawing is of a similar motor."),
        Item("Drive", "Motor body", m_stack, frame, DRAWING, "57HS76-3004A08-A20-02. The drawing is of a similar motor."),
        Item("Drive", "Motor shaft", m_shaft, metal, MEASURED),
        Item("Drive", "Shaft adapter (placeholder)", p.adapter_placeholder(), "#e25fa8", PLACEHOLDER,
             "Not designed. Metal, from the 18 mm lift shaft to the gearbox's 14 mm hole."),
        Item("Wood", "Plywood front, 18 mm", p.plywood(), "#d9b98a", ESTIMATE,
             "18 mm, milled down to 5 mm behind the box and the drive. Its outline is not decided."),
        Item("Printed parts", "Electronics box", p.box_body(), "#e08a3c", DRAFT, "Third rough version.", "electronics-box", (-90, 0, 0)),
        Item("Printed parts", "Front panel", p.front_panel(), "#f0b070", DRAFT, "Third rough version. Carries the card. Ribs on the inside.",
             "front-panel", (-90, 0, 0)),
        Item("Printed parts", "Drive hood", p.hood(), "#c9742c", DRAFT, "Third rough version. Covers motor and gearbox.", "drive-hood", (-90, 0, 0)),
        Item("Supply", "Supply LRS-150F-48", psu, "#aeb4ba", DRAWING),
        Item("Supply", "Supply terminals", psu_block, frame, ESTIMATE, "The order of the terminals is from the drawing."),
        Item("Supply", "Supply terminal screws", psu_screws, "#c9a94e", ESTIMATE),
    ]
    source = DRAWING if card.KICAD_PCB else DRAFT
    note = "From KiCad." if card.KICAD_PCB else "Placement draft 3. Not a routed board yet."
    r += [Item("Card", n, s, c, source, note) for n, s, c in card.components(out)]
    r += [Item("Display and knob", n, s, c, ESTIMATE if n.startswith(("Di", "Li")) or n == "Knob cap" else DRAWING)
          for n, s, c in card.front_parts()]
    r += [Item(g, n, s, c, DRAFT, "Route is a suggestion.") for g, n, s, c in w.wires()]
    r += [Item("Screws", n, s, "#7f868e", DRAFT, "Drawn without thread.") for n, s in p.screws()]
    return r
