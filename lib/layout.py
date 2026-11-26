"""Cell layout shared by the world generator, the PLC and all three robot controllers (world frame, metres, z up).

Plan view (x to the right, y up):

  [Feeder] == primary 3-lane vision belt (CONV1) ==> [DELTA_PICK]
                                                          |
                                            Clavel Delta 3-RRR in portal (DELTA_BASE)
                                                          |
                                                          v
                                            [DELTA_DROP] == transfer belt (CONV2) ==> [SCARA_PICK]
                                                                                           |
                                                             Epson SCARA T6 (SCARA_BASE)   |   magazine (MAG)
                                                                        \\                  v       |
                                                                         +--> station (STATION) <--+-- UR5e (UR_BASE)
                                                                                                           |
                                                                                             outfeed pallet cart (CART, 2x2x2)
                                                                                                           v  scanner gate
"""
import math

# ------------------------------------------------------------------ work table and robots
TABLE_X0, TABLE_X1, TABLE_Y0, TABLE_Y1, TABLE_Z = -0.15, 1.12, -0.30, 0.72, 0.75

# Robot 1: overhead 3-RRR Clavel Delta in an 80x80 extruded-aluminium portal frame
DELTA_BASE = (-1.06, 0.09, 1.96, 0.0)     # x, y, z (motor-axis plane, 1.20 m above belt top), yaw
DELTA_R = 0.200                           # base motor-axis circle radius
DELTA_EE_R = 0.060                        # effector cross-shaft circle radius
DELTA_L1 = 0.380                          # upper arm length (motor axis -> elbow cross-shaft)
DELTA_L2 = 0.900                          # parallelogram carbon forearm length (ball-to-ball)
DELTA_ROD_HALF_SPAN = 0.030               # half-spacing between the two rods of each forearm pair
DELTA_TOOL = 0.100                        # effector plate centre -> suction cup lip (TCP)
DELTA_CLEAR_Z = 0.96                      # transfer clearance height of the Delta TCP
DELTA_HOME_TCP = (-1.06, 0.09, 1.02, 0.0)
PORTAL_HX, PORTAL_HY, PORTAL_TOP_Z = 0.46, 0.48, 2.14

# Robot 2: Epson SCARA T6-602S on the work table
SCARA_RISER = 0.05
SCARA_BASE = (0.0, 0.32, TABLE_Z + SCARA_RISER, -math.pi / 2)   # arm points to -y at q = 0
SCARA_TOOL = 0.06                         # hand slot -> suction cup lip
SCARA_CLEAR_Z = 0.855                     # transfer height of the SCARA TCP

# Robot 3: Universal Robots UR5e cobot on the work table
UR_BASE = (0.85, -0.05, TABLE_Z, math.pi)
UR_TOOL = 0.165                           # tool slot -> finger tip centre (TCP)
UR_CLEAR_Z = 1.02
UR_Q_HOME = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]   # seed only; actual home is UR_HOME_TCP
UR_HOME_TCP = (0.55, 0.15, 1.15, 0.0)

# ------------------------------------------------------------------ parts and trays
PART_R, PART_H = 0.024, 0.036
TRAY_L, TRAY_W, TRAY_H, TRAY_FLOOR = 0.24, 0.16, 0.05, 0.006
POCKETS = [(-0.060, -0.040), (0.060, -0.040), (-0.060, 0.040), (0.060, 0.040)]
PARTS_PER_TRAY = len(POCKETS)

# ------------------------------------------------------------------ primary 3-lane vision belt (CONV1 -> Delta)
CONV1_Y = 0.34
CONV1_X0, CONV1_X1 = -2.45, -0.95
CONV1_Z = 0.76
CONV1_W = 0.26
CONV1_LANES = (-0.065, 0.0, 0.065)        # lateral offsets scanned under the vision arch
BELT1_SPEED = 0.34                        # m/s
PART_GAP = 0.060                          # minimum centre-to-centre pitch in accumulation
DELTA_PICK_X = CONV1_X1 - 0.065           # part waiting at the CONV1 end stop
VISION_X = -1.88                          # overhead smart-camera bridge on CONV1
SPAWN_X = CONV1_X0 + 0.09
ACCU1_X = DELTA_PICK_X - 5 * PART_GAP     # B5: CONV1 accumulation-full photo-eye
FEED_PERIOD = 1.05                        # s between parts released by the upstream feeder

# ------------------------------------------------------------------ singulated transfer belt (Delta -> CONV2 -> SCARA)
CONV2_Y = -0.16
CONV2_X0, CONV2_X1 = -1.22, -0.20
CONV2_Z = 0.76
CONV2_W = 0.12
BELT2_SPEED = 0.34                        # m/s
DELTA_DROP = (-1.08, CONV2_Y, CONV2_Z + PART_H)      # Delta TCP when placing on CONV2
PICK = (CONV2_X1 - 0.045, CONV2_Y, CONV2_Z + PART_H) # SCARA TCP on top of the part at CONV2 stop
ACCU2_X = PICK[0] - 5 * PART_GAP          # B6: CONV2 accumulation-full photo-eye


def delta_pick_tcp(lane_idx):
    """World TCP target on top of a part in lane `lane_idx` (0, 1, 2) at the CONV1 stop."""
    dy = CONV1_LANES[lane_idx % len(CONV1_LANES)]
    return (DELTA_PICK_X, CONV1_Y + dy, CONV1_Z + PART_H)


# ------------------------------------------------------------------ stations, magazine, outfeed pallet cart
STATION = (0.32, -0.10)                   # tray centre at the SCARA kitting station (long side along x)
MAG = (0.55, 0.50)                        # magazine of empty trays (stacked)
MAG_COUNT = 8
CART = (0.85, -0.60)                      # pallet cart centre when docked
CART_TOP = 0.45
CART_COLS = [(-0.14, 0.105), (0.14, 0.105), (-0.14, -0.105), (0.14, -0.105)]
CART_LAYERS = 2
CART_SLOTS = len(CART_COLS) * CART_LAYERS
CART_OUT = (0.85, -2.60)                  # cart position when outside the cell


def pocket_positions():
    """World TCP targets to place a part in each pocket of the tray at STATION."""
    z = TABLE_Z + TRAY_FLOOR + PART_H + 0.002
    return [(STATION[0] + dx, STATION[1] + dy, z) for dx, dy in POCKETS]


# UR5e grips the tray on its two short walls, closing along x; TCP is GRIP_H above the tray bottom
GRIP_H = TRAY_H * 0.6


def station_grip():
    return (STATION[0], STATION[1], TABLE_Z + GRIP_H, 0.0)


def magazine_grip(k):
    """k-th tray from the top (k = 0 is the top tray of a full magazine)."""
    level = MAG_COUNT - 1 - k
    return (MAG[0], MAG[1], TABLE_Z + level * TRAY_H + GRIP_H, 0.0)


def cart_grip(k):
    col = CART_COLS[k % len(CART_COLS)]
    layer = k // len(CART_COLS)
    return (CART[0] + col[0], CART[1] + col[1], CART_TOP + layer * TRAY_H + GRIP_H, 0.0)


# ------------------------------------------------------------------ safety
FENCE = (-1.68, 1.45, -0.55, 1.10)        # x0, x1, y0, y1 around the Delta, SCARA and table
DOOR = (-0.25, 1.10, 0.75)                # interlocked maintenance door in the north fence: x, y, width
SCANNER = (1.30, -0.55)                   # area laser scanner at the south cart opening
WARN_R, STOP_R = 1.6, 0.9                 # speed-and-separation zones (radius from SCANNER)
UR_SLOW, FAST_SLOW = 0.25, 0.50           # overrides in warning zone (UR5e, Delta/SCARA)
GATE = (0.30, 1.30)                       # x-range of the scanner-guarded south cart opening
OPERATOR_HOME = (2.30, 0.20)              # beside the HMI console, facing the cell
OPERATOR_PATH = [(2.30, 0.20), (2.00, -1.20), (1.15, -0.95), (2.00, -1.20), (2.30, 0.20)]
