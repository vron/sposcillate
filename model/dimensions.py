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

# --- gearbox StepperOnline RYG23-G10-D8 (drawing) ----------------------------------------------
GB_SQ = 60.0             # flange and body
GB_FLANGE_T = 8.4        # scaled from the drawing
GB_LEN = 99.5            # behind the flange face
GB_AXIS_TO_MOTOR = 67.0  # 97 from the top, which is 30 above the axis
GB_MOTOR_AXIS = 69.5     # flange face to the motor's axis; 99.5 - 30, half the body
GB_ROUND_D = 58.0
GB_RING_D, GB_RING_H = 50.0, 2.5
GB_BOLT_CIRCLE, GB_BOLT_D = 70.0, 5.5
GB_SHAFT_D, GB_SHAFT_L = 14.0, 35.0
GB_KEY_W, GB_KEY_L, GB_KEY_TOP = 5.0, 25.0, 9.0   # the key's top 16 from the shaft's far side
GB_BORE_D, GB_BORE_L = 8.0, 31.0
GB_RECESS_D, GB_RECESS_L = 38.06, 5.0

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
SHAFT_GAP = 2.0          # between the gearbox shaft and the lift shaft
GB_SHAFT_CUT = 0.0       # how much is sawn off the gearbox shaft; every mm brings the drive 1 mm closer
FLANGE_Y = SHAFT_END_Y - SHAFT_GAP - (GB_SHAFT_L - GB_SHAFT_CUT)     # -36 with the whole shaft
SPACER_T = WOOD_FRONT_Y - FLANGE_Y                                   # printed ring between plywood and flange
COUPLING_D = 46.0        # PLACEHOLDER: the largest that passes the 48 hole; the coupling is not designed

# --- printed parts (draft) -------------------------------------------------------------------------
PRINTER = 250.0          # the owner's printer: 250 x 250 on the bed
RIB_W, RIB_H = 2.4, 5.0  # stiffening ribs on the large sides
M3_PRINT_D = 2.6         # the owner's baseline for M3 straight into the print, no inserts
M3_CLEAR_D, M5_CLEAR_D = 3.4, 5.5

HOOD_WALL = 3.0          # hood over motor and gearbox, open towards the plywood
HOOD_X, HOOD_Z = (-149.0, 36.0), (-35.0, 36.0)      # inside
HOOD_IN_Y = FLANGE_Y - GB_LEN - 1.5                 # no ribs over the gearbox, they would cost depth

WALL = 3.0               # electronics box, below the drive
BOX_X, BOX_Z = (-193.0, 42.0), (-232.0, -41.0)      # inside
BOX_BACK_Y = -WOOD_POCKET_T                         # the box's back, on the milled wood
BOX_IN_Y = BOX_BACK_Y - WALL                        # what is screwed to its back wall starts here
POST = 9.0
PSU_X, PSU_Z = -190.0, -222.5       # the supply's lower left corner; it stands with the terminals up

# --- the card (draft 3 of 2026-12-29) ------------------------------------------------------------------
CARD_W, CARD_H, CARD_T = 100.0, 85.0, 1.6
CARD_X, CARD_Z = -62.0, -205.0      # lower left corner seen from the front; low, so the hood hides the display less
DISPLAY_FACE = 3.0 + 1.6 + 8.0      # card front to the digits' face
CARD_BACK_DEPTH = 27.0              # its tallest parts, the capacitors
PANEL_OUT_Y = BOX_IN_Y - 1.4 - CARD_BACK_DEPTH - CARD_T - DISPLAY_FACE     # the card decides the box's depth
PANEL_IN_Y = PANEL_OUT_Y + WALL
CARD_FRONT_Y = PANEL_OUT_Y + DISPLAY_FACE
KNOB = (50.0, 24.0)                 # on the card, from its lower left corner seen from the front
DISPLAY_Y = 70.0
CARD_HOLES = [(4.0, 4.0), (96.0, 4.0)]
DISPLAY_HOLES = [(x, DISPLAY_Y + d) for x in (8.0, 92.0) for d in (-10.0, 10.0)]
