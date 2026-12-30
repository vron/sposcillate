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
GB_IN_KEY_W = 4.0                        # standard for 11 mm; not on the drawing
GB_RECESS_D = 38.2

# --- motor 57HS76-3004A08-A20-02 (drawing of a similar motor; the shaft is measured) --------------
M_SQ, M_LEN = 57.0, 76.0
M_HOLES = 47.14
M_RING_D, M_RING_H = 38.1, 1.6
M_SHAFT_D, M_SHAFT_L = 8.0, 20.1    # 18.5 from the ring, measured

# --- supply Mean Well LRS-150F-48 (drawing) -----------------------------------------------------
PSU_L, PSU_W, PSU_H = 159.0, 97.0, 30.0
PSU_HOLE_FROM_END, PSU_HOLE_PITCH, PSU_HOLE_FROM_SIDE = 24.0, 78.0, 32.0

PSU_TERMINAL_IN = 7.0     # the terminal screws, from the supply's end; the wires come in from that end
PSU_RECESS_D, PSU_RECESS_DEEP = 10.0, 2.0     # draft: in the wood behind each of its two screws, so a head may stick out a little

# --- the plywood on the machine's front ----------------------------------------------------------
WOOD_T = 18.0            # the owner's plywood
WOOD_POCKET_T = 5.0      # left where it is milled down behind the electronics box, as the owner suggested
WOOD_FRONT_Y = -WOOD_T

# --- the drive's place (draft) -------------------------------------------------------------------
GB_PAD_T = 10.0                          # wood left under the gearbox; 5 more than elsewhere, for the adapter's transition
GB_PAD_D, GB_PAD_TOP = 91.0, 40.2        # it is round, cut off at the top where the box's wall is
GB_PLATE_D, GB_PLATE_T = 80.0, 5.0       # aluminium disc let into the wood's back, carries the gearbox's countersunk screws
GB_BACK_Y = -GB_PAD_T                    # the gearbox's round face lies on it
GB_MID_Y = GB_BACK_Y - GB_FACE_D / 2     # the motor's axis
GB_FRONT_Y = GB_BACK_Y - GB_FACE_D

# --- printed adapter, lift shaft to gearbox, and motor sleeve (draft) --------------------------------
ADAPTER_D = 37.0         # leaves 3.2 outside the pin's slot
ADAPTER_NECK_D = 20.0    # the transition widens from here
ADAPTER_END_Y = 26.0     # the inner plate is at 30.5
ADAPTER_GAP = 1.0        # from the lift shaft's end to the adapter's floor: wood and gearbox may be that much off
ADAPTER_BORE, ADAPTER_SLOT_W, ADAPTER_SLOT_R = 18.3, 5.4, 15.3     # slot on both sides, the pin may stick out of both
STUB_D, STUB_KEY_W, STUB_KEY_TOP = 13.8, 4.8, 9.0
STUB_END_Y = GB_FRONT_Y + 9.0            # room in the gearbox's hole for the nut
STUB_BOLT_D = 5.5                        # an M5 bolt squeezes the layers together
SLEEVE_L = 18.0

# --- printed parts (draft) -------------------------------------------------------------------------
PRINTER = 250.0          # the owner's printer: 250 x 250 on the bed
RIB_W, RIB_H = 2.4, 5.0  # stiffening ribs on the large sides
RIB_HIGH, RIB_LOW = 8.0, 3.0     # on the lid: where nothing is behind it, and in front of the motor
M3_PRINT_D = 2.6         # the owner's baseline for M3 straight into the print, no inserts
M3_CLEAR_D, M5_CLEAR_D = 3.4, 6.0     # M5 is wide, so that the shaft can centre the whole front before the screws are tightened
M5_TAP_D = 4.2           # threads cut in the white plate, so that nobody has to reach behind it

WALL = 3.0               # one box for drive, supply and card
BOX_X, BOX_Z = (-143.0, 62.0), (-201.2, 40.6)       # inside; the height is close to what the printer takes
BOX_BACK_Y = -WOOD_POCKET_T                         # the box's back, on the milled wood
BOX_IN_Y = BOX_BACK_Y - WALL                        # what is screwed to its back wall starts here
BACK_OPENING_D = 92.0                               # the gearbox lies on the wood through this round hole
PANEL_IN_Y = GB_FRONT_Y - 1.5                       # the gearbox decides the box's depth
PANEL_OUT_Y = PANEL_IN_Y - WALL
LID_SCREWS = [("left", 35.5, 9.0), ("left", -80.0, 9.0), ("left", -188.0, 9.0), ("right", 8.0, 7.0), ("right", -44.3, 7.0),
              ("right", -190.0, 9.0), ("bottom", -28.0, 9.0)]     # wall, x or z along it, size of the block in the lid
LID_SCREW_Y = PANEL_IN_Y + 5.0      # the frame's screws go in from the sides, none is seen from the front
LID_GAP = 0.3                       # between the lid's frame and the box's walls
PSU_X, PSU_Z = -140.0, -176.0       # the supply's lower left corner; terminals down, with 25 below them for lugs and wires

# --- the card (checked against the KiCad board) ------------------------------------------------------------------
CARD_W, CARD_H, CARD_T = 100.0, 94.0, 1.6
CARD_X, CARD_Z = -140.5, -136.5      # lower left corner seen from the front
CARD_BEHIND = 14.6                  # the card's front, from the lid's outside. It leaves 5 mm behind the display
CARD_FRONT_Y = PANEL_OUT_Y + CARD_BEHIND
KNOB = (50.0, 24.0)                 # on the card, from its lower left corner seen from the front
KNOB_D, KNOB_H = 80.0, 17.0         # the diameter is the owner's wish
KNOB_RIM_GAP = 1.2                  # the button travels up to 0.8 (Bourns); a knock on the rim then lands on the lid
CARD_HOLES = [(4.0, 4.0), (96.0, 4.0), (4.0, 60.0), (96.0, 60.0)]      # the upper two are just below the display
USB_W, USB_H = 14.0, 8.0            # opening in the box's left side: a plug's housing is at most 12.4 x 6.5 (USB standard)
USB_RELIEF = 1.5                    # the wall is this much thinner around it, for thick plugs and a dust plug's rim
CAPACITOR_H = 16.5                  # the supply is right behind: nothing on the back may be higher than 22

# --- the display, screwed to the lid by itself; four wires go through the card ----------------------------------------
# Measure the real one with a caliper, correct this block and build again. Only the lid changes, never the card.
DISPLAY_ON_CARD = 79.0              # the digits' middle, from the card's lower edge: 5 mm between the knob and the window
DISPLAY_X, DISPLAY_Z = CARD_X + KNOB[0], CARD_Z + DISPLAY_ON_CARD      # straight above the knob
DISPLAY_PITCH = 84.0, 20.0          # CAD model of the planer's lid: between the screw holes
DISPLAY_SHIFT = 0.0, 0.0            # the screw holes' middle, right of and above the digits' middle
DISPLAY_BOARD = 90.0, 26.0, 1.6     # estimate from a photo: width, height, thickness
DIGITS = 76.0, 19.0, 8.0            # CAD model: width, height, how far they stand out from the board
DIGITS_PLAY = 0.4                   # around them in the lid's window
WIRE_OPENING = (7.9, 78.2), (5.0, 11.0)      # in the card, middle and size: right behind the display's pins
DISPLAY_GAP_MIN = 4.5               # at least this much between the display's board and the card
DISPLAY_HOLES = [(DISPLAY_X + DISPLAY_SHIFT[0] + sx * DISPLAY_PITCH[0] / 2, DISPLAY_Z + DISPLAY_SHIFT[1] + sz * DISPLAY_PITCH[1] / 2)
                 for sx in (-1, 1) for sz in (-1, 1)]
DISPLAY_BOARD_Y = PANEL_OUT_Y + DIGITS[2]      # its front; the digits end level with the lid's outside

# --- mains switch Marquardt 1935.3112, two-pole (maker's drawing; the tabs' places are estimates) ----------
SW_Y, SW_Z = -47.0, -165.0          # in the box's right side, below the motor
SW_CUT_W, SW_CUT_H = 22.1, 30.5     # for a 3 mm panel
SW_BEZEL_W, SW_BEZEL_H = 27.6, 36.4
SW_DEPTH, SW_TAB = 26.65, 8.64
SW_TAB_Y, SW_TAB_Z = 5.0, 7.0

# --- air by convection, no fan: in through the bottom, out through the sides (draft) --------------------
SLOT_W, SLOT_PITCH = 4.0, 7.0
SLOT_Y = (-66.0, -19.0)             # what the plywood leaves free
SLOT_BOTTOM_X = (-129.0, 48.0)
SLOT_LEFT_Z = (-34.0, 29.0)         # high up; all side slots slope down and outwards, so that dust doesn't fall in
SLOT_RIGHT_Z = (-116.0, -60.0)      # beside the motor, up to the gearbox flange, which stops the air

# --- cables from the machine --------------------------------------------------------------------------------
GLAND_D, GLAND_HEX, GLAND_IN = 16.2, 22.0, 22.0      # M16 cable gland: hole in the box, across the flats, how far it sticks into the box
GLAND_WOOD_D = 30.0                 # hole in the wood for its nut
CABLE_STEEL_D = 12.0                # hole in the white plate, for a rubber grommet
EARTH_HOLE_D = 20.0                 # through box and wood, so that the earth screw sits on the white plate itself

# --- stiffening ribs on the inside of the box's walls (draft) -----------------------------------------------------
# wall, middle of each rib along it, how far they stand out. They run from the back wall towards the lid, and where there
# are air slots they stand between two of them. Low where the supply, the gearbox or the motor is close.
SIDE_RIB_END_Y = -65.0
SIDE_RIBS = [
    ("left", [32.5, 18.5, 4.5, -9.5], 8.0),
    ("left", [-23.5, -37.5, -50.0, -60.0, -70.0, -80.0, -108.0, -118.0, -128.0, -138.0, -152.0, -166.0], 2.0),
    ("left", [-181.5], 8.0),
    ("right", [30.0, 18.0, -3.0, -20.0, -35.0], 3.4),
    ("right", [-56.5, -63.5, -70.5, -77.5, -84.5, -91.5, -98.5, -105.5, -112.5, -119.5], 2.0),
    ("right", [-140.0], 8.0),
    ("top", [-125.0, -106.0, -87.0, -68.0, -50.0], 8.0),
    ("bottom", [44.5 - 21.0 * i for i in range(9)], 5.0),
]
