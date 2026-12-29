"""Every size the model is built from, in mm, with where it comes from.

measured   by the owner on the machine or the part
drawing    the maker's drawing (collected in hardware/README.md)
estimate   read from a photo, or assumed; check before relying on it
draft      our own design; change it freely

Axes, seen from the front of the machine: x to the right, y into the machine, z up.
Origin: the lift shaft's axis, at the front face of the white plate.
"""

# --- the machine -----------------------------------------------------------------------------
PLATE_T = 3.0            # measured: white front plate
PLATE_HOLE_D = 48.0      # measured: round hole the lift shaft comes through
PLATE_LOBE_X = 28.0      # estimate: the hole's two side lobes, centre from the shaft
PLATE_LOBE_R = 11.0      # estimate
INNER_PLATE_Y = 30.5     # measured from the outer plate; assumed from its front face
INNER_SCREW_X = 28.0     # estimate: the two screws in the inner plate that must stay
SHAFT_D = 18.0           # measured: lift shaft
SHAFT_END_Y = 1.0        # measured: its end is this far behind the plate's front face
PIN_D = 5.0              # measured: cross pin that acts as the key
PIN_FROM_END = 17.5      # measured: shaft end to the near edge of the pin
PIN_OUT = 5.0            # estimate by eye, sticking out of one side (the other side is unknown)
PIN_ANGLE = 215.0        # estimate from the photo, degrees from x towards z
MM_PER_TURN = 2.0        # confirmed: spindle travel per shaft turn

# --- gearbox NMRV030, 10:1, ordered 2026-12-26 (the shop's drawing, sent by the owner) --------------
# A worm gear with a hole through it instead of a shaft. The worm, and so the motor, sits beside the output axis.
GB_W, GB_FEET_D = 80.0, 56.0             # across the body; front to back over the feet
GB_FAR, GB_NEAR = 40.0, 57.0             # output axis to the two ends; the motor is on the long side
GB_FACE_D = 63.0                         # front to back over the round faces, from another maker's NMRV030 (RS 216-6474)
GB_FACE_RING_D = 55.0                    # scaled from the drawing
GB_WORM_OFFSET = 30.0                    # output axis to motor axis; scaled, and what the size 030 stands for
GB_AXIS_TO_MOTOR = 55.0                  # output axis to the motor's mounting face
GB_FLANGE_SQ, GB_FLANGE_T = 60.0, 6.5    # thickness scaled
GB_BOLT_CIRCLE, GB_BOLT_D, GB_BOLT_DEEP = 65.0, 6.0, 11.0     # M6 threads in the round face
GB_OUT_D, GB_KEY_W, GB_KEY_TOP = 14.0, 5.0, 9.3               # through hole with a key slot; the slot is standard size
GB_IN_D = 11.0                           # NOT 8: the 8 mm motor shaft needs a sleeve
GB_RECESS_D = 38.2

# --- motor 57HS76-3004A08-A20-02 (drawing of a similar motor; the shaft is measured) --------------
M_SQ, M_LEN = 57.0, 76.0
M_HOLES = 47.14
M_RING_D, M_RING_H = 38.1, 1.6
M_SHAFT_D, M_SHAFT_L = 8.0, 20.1    # 18.5 from the ring, measured

# --- supply Mean Well LRS-150F-48 (drawing) -----------------------------------------------------
PSU_L, PSU_W, PSU_H = 159.0, 97.0, 30.0
PSU_HOLE_FROM_END, PSU_HOLE_PITCH, PSU_HOLE_FROM_SIDE = 24.0, 78.0, 32.0

# --- the plywood on the machine's front ----------------------------------------------------------
WOOD_T = 18.0            # the owner's plywood
WOOD_POCKET_T = 5.0      # left where it is milled down behind the electronics box, as the owner suggested
WOOD_FRONT_Y = -WOOD_T

# --- the drive's place (draft) -------------------------------------------------------------------
GB_BACK_Y = -WOOD_POCKET_T               # the gearbox's round face lies on the milled wood
GB_MID_Y = GB_BACK_Y - GB_FACE_D / 2     # the motor's axis
GB_FRONT_Y = GB_BACK_Y - GB_FACE_D
ADAPTER_D = 34.0         # PLACEHOLDER: metal piece from the 18 mm lift shaft to the gearbox's 14 mm hole; not designed

# --- printed parts (draft) -------------------------------------------------------------------------
PRINTER = 250.0          # the owner's printer: 250 x 250 on the bed
RIB_W, RIB_H = 2.4, 5.0  # stiffening ribs on the large sides
M3_PRINT_D = 2.6         # the owner's baseline for M3 straight into the print, no inserts
M3_CLEAR_D, M5_CLEAR_D = 3.4, 5.5

HOOD_WALL = 3.0          # hood over motor and gearbox, open towards the plywood
HOOD_X, HOOD_Z = (-149.0, 43.0), (-61.5, 41.0)      # inside
HOOD_IN_Y = GB_FRONT_Y - 1.5                         # no ribs over the gearbox, they would cost depth

WALL = 3.0               # electronics box, below the drive
BOX_X, BOX_Z = (-193.0, 42.0), (-253.0, -68.5)      # inside
BOX_BACK_Y = -WOOD_POCKET_T                         # the box's back, on the milled wood
BOX_IN_Y = BOX_BACK_Y - WALL                        # what is screwed to its back wall starts here
POST = 9.0
PSU_X, PSU_Z = -183.0, -251.0       # the supply's lower left corner; it stands with the terminals up

# --- the card (draft 3 of 2026-12-29) ------------------------------------------------------------------
CARD_W, CARD_H, CARD_T = 100.0, 85.0, 1.6
CARD_X, CARD_Z = -62.0, -226.0      # lower left corner seen from the front
DISPLAY_FACE = 3.0 + 1.6 + 8.0      # card front to the digits' face
CARD_BACK_DEPTH = 27.0              # its tallest parts, the capacitors
PANEL_OUT_Y = BOX_IN_Y - 1.4 - CARD_BACK_DEPTH - CARD_T - DISPLAY_FACE     # the card decides the box's depth
PANEL_IN_Y = PANEL_OUT_Y + WALL
CARD_FRONT_Y = PANEL_OUT_Y + DISPLAY_FACE
KNOB = (50.0, 24.0)                 # on the card, from its lower left corner seen from the front
DISPLAY_Y = 70.0
CARD_HOLES = [(4.0, 4.0), (96.0, 4.0)]
DISPLAY_HOLES = [(x, DISPLAY_Y + d) for x in (8.0, 92.0) for d in (-10.0, 10.0)]
