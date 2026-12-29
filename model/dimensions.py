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

# --- the plywood on the machine's front ----------------------------------------------------------
WOOD_T = 18.0            # the owner's plywood
WOOD_POCKET_T = 5.0      # left where it is milled down behind the electronics box, as the owner suggested
WOOD_FRONT_Y = -WOOD_T

# --- the drive's place (draft) -------------------------------------------------------------------
GB_PAD_T = 10.0                          # wood left under the gearbox; 5 more than elsewhere, for the adapter's transition
GB_BACK_Y = -GB_PAD_T                    # the gearbox's round face lies on it
GB_MID_Y = GB_BACK_Y - GB_FACE_D / 2     # the motor's axis
GB_FRONT_Y = GB_BACK_Y - GB_FACE_D

# --- printed adapter, lift shaft to gearbox, and motor sleeve (draft) --------------------------------
ADAPTER_D = 37.0         # leaves 3.2 outside the pin's slot
ADAPTER_NECK_D = 20.0    # the transition widens from here
ADAPTER_END_Y = 26.0     # the inner plate is at 30.5
ADAPTER_BORE, ADAPTER_SLOT_W, ADAPTER_SLOT_R = 18.3, 5.4, 15.3     # slot on both sides, the pin may stick out of both
STUB_D, STUB_KEY_W, STUB_KEY_TOP = 13.8, 4.8, 9.0
STUB_END_Y = GB_FRONT_Y + 9.0            # room in the gearbox's hole for the nut
STUB_BOLT_D = 5.5                        # an M5 bolt squeezes the layers together
SLEEVE_L = 18.0

# --- printed parts (draft) -------------------------------------------------------------------------
PRINTER = 250.0          # the owner's printer: 250 x 250 on the bed
RIB_W, RIB_H = 2.4, 5.0  # stiffening ribs on the large sides
M3_PRINT_D = 2.6         # the owner's baseline for M3 straight into the print, no inserts
M3_CLEAR_D, M5_CLEAR_D = 3.4, 5.5

WALL = 3.0               # one box for drive, supply and card
BOX_X, BOX_Z = (-173.0, 62.0), (-166.0, 41.5)       # inside
BOX_BACK_Y = -WOOD_POCKET_T                         # the box's back, on the milled wood
BOX_IN_Y = BOX_BACK_Y - WALL                        # what is screwed to its back wall starts here
BACK_OPENING = ((-135.0, 44.0), (-61.0, 41.5))      # no back wall behind motor and gearbox, it would cost 3 mm of depth
PANEL_IN_Y = GB_FRONT_Y - 1.5                       # the gearbox decides the box's depth
PANEL_OUT_Y = PANEL_IN_Y - WALL
POST = 9.0
PSU_X, PSU_Z = -108.0, -161.0       # the supply's lower left corner; it lies with the terminals to the right

# --- the card (draft 4 of 2026-12-29) ------------------------------------------------------------------
CARD_W, CARD_H, CARD_T = 100.0, 85.0, 1.6
CARD_X, CARD_Z = -158.0, -146.0      # lower left corner seen from the front
DISPLAY_FACE = 3.0 + 1.6 + 8.0      # the display's face, from the plane of the card's front
CARD_FRONT_Y = PANEL_OUT_Y + DISPLAY_FACE
KNOB = (50.0, 24.0)                 # on the card, from its lower left corner seen from the front
KNOB_D, KNOB_H = 50.0, 17.0
CARD_HOLES = [(x, y) for x in (4.0, 96.0) for y in (4.0, 81.0)]
DISPLAY_PLUG = (62.0, 74.0)         # on the card's front, for the display's four wires (draft)

# --- the display, screwed to the front panel above the motor ---------------------------------------------
DISPLAY_X, DISPLAY_Z = CARD_X + KNOB[0], 20.0      # its middle, straight above the knob
DISPLAY_HOLES = [(DISPLAY_X + x, DISPLAY_Z + z) for x in (-42.0, 42.0) for z in (-10.0, 10.0)]

# --- mains switch Marquardt 1935.3112, two-pole (maker's drawing; the tabs' places are estimates) ----------
SW_X, SW_Z = 50.0, -138.0           # in front of the supply's terminals, the only place that is deep enough
SW_CUT_W, SW_CUT_H = 22.1, 30.5     # for a 3 mm panel
SW_BEZEL_W, SW_BEZEL_H = 27.6, 36.4
SW_DEPTH, SW_TAB = 26.65, 8.64
SW_TAB_X, SW_TAB_Z = 5.0, 7.0

# --- fan Noctua NF-A6x15 5V PWM (maker's data) in the box's left side, blowing in over the motor ----------
FAN_SQ, FAN_T, FAN_HOLES, FAN_OPEN_D = 60.0, 15.0, 50.0, 57.0     # the opening is an estimate
FAN_Y, FAN_Z = (BOX_IN_Y + PANEL_IN_Y) / 2, -16.0
FILTER_SQ, FILTER_T = 65.0, 10.0    # estimate: snap-on foam filter for 60 mm fans, on the outside
FAN_PLUG = (22.0, 74.0)             # on the card's front (draft)
SLOT_W, SLOT_PITCH = 3.0, 7.0       # air out through the bottom, where dust can't fall in
SLOT_X, SLOT_Y = (-100.0, 18.0), (-66.0, -14.0)
