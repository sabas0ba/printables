"""Ports of CoreS3, PwrCAN and Base DIN with the space that plugs, cables and fingers need.

Frame of the stack, seen from the screen, upright (camera below the screen):
x from the left edge to the right (0..54), depth from the screen to the back
(0..44.7: CoreS3 0..15.5, PwrCAN ..28.7, Base DIN ..44.7), up from the lower edge (0..54).

Sources
  A  CoreS3 model size drawing, SHA-256 a87ec163...
  B  CoreS3.stl in m5stack/M5_Hardware (check_reference.py measures the openings again)
  C  photos of the four sides in the CoreS3 datasheet, scaled to 54 mm
  D  PwrCAN datasheet: dimension drawing and side photos
  E  photos of the supplied cables and plugs, scaled to the 10 cm cable and the 3.96 mm pitch
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Port:
    name: str
    side: str                    # left, right, bottom, top
    along: float                 # x for bottom and top, up for left and right
    depth: float
    opening: tuple[float, float]  # along, depth
    plug: tuple[float, float]    # envelope of the plug or fingertip: along, depth
    straight: float              # length of the plug outside the case
    bend: float                  # further room for the bend of the cable
    use: str                     # power, data, motor, control, spare
    source: str


PORTS = (
    Port("USB-C", "left", 27.0, 8.1, (9.2, 3.2), (12.4, 7.0), 30.0, 20.0, "power", "B; plug: largest overmold of the USB Type-C specification"),
    Port("power button", "left", 40.0, 8.2, (7.2, 9.7), (16.0, 12.0), 25.0, 0.0, "control", "B"),
    Port("PORT.A", "left", 13.0, 9.1, (10.6, 5.2), (11.0, 6.0), 8.0, 12.0, "data", "B, C"),
    Port("XT30 upper", "left", 36.0, 18.2, (14.0, 5.4), (15.0, 8.0), 14.0, 12.0, "motor", "D, E"),
    Port("XT30 lower", "left", 18.0, 18.2, (14.0, 5.4), (15.0, 8.0), 14.0, 12.0, "motor", "D, E"),
    Port("microSD", "bottom", 20.4, 8.0, (12.5, 2.0), (16.0, 10.0), 20.0, 0.0, "data", "B, C"),
    Port("reset button", "bottom", 42.1, 7.3, (7.7, 6.0), (15.0, 13.0), 25.0, 0.0, "control", "B, C"),
    Port("PWR485", "bottom", 20.0, 19.4, (16.0, 7.0), (17.0, 11.0), 12.0, 16.0, "motor", "D, E"),
    Port("PwrCAN DC", "bottom", 36.0, 22.1, (9.0, 10.0), (11.0, 11.0), 38.0, 15.0, "power", "D; plug 5.5/2.1 mm, straight"),
    Port("Base DIN DC", "bottom", 16.2, 32.3, (10.3, 8.0), (11.0, 11.0), 38.0, 15.0, "power", "B, C; plug 5.5/2.1 mm, straight"),
    Port("Base DIN switch", "bottom", 37.1, 31.6, (8.0, 5.0), (12.0, 8.0), 25.0, 0.0, "control", "B, C"),
    Port("PORT.B", "top", 15.8, 32.0, (9.1, 5.1), (11.0, 6.0), 8.0, 12.0, "data", "B, C"),
    Port("PORT.C", "top", 38.1, 32.0, (9.1, 5.1), (11.0, 6.0), 8.0, 12.0, "data", "B, C"),
)

# Back of Base DIN, measured in B: the groove for a 35 mm rail is 35.55 mm wide and 3.0 mm deep;
# at its lower end a lip of 2.6 mm leaves a gap of 1.0 to 1.15 mm for the rail's edge; the
# sliding clip at the upper end reaches 2.5 mm over the edge. Two M3 inserts lie on the
# horizontal centre line, 24 mm apart (A).
GROOVE_WIDTH, GROOVE_DEPTH, LIP, LIP_GAP, CLIP = 35.55, 3.0, 2.6, 1.0, 2.5
GROOVE_LOW = 9.23                # lower wall of the groove over the lower edge
INSERTS = 24.0

# Sockets of the motors, from the motor's bottom (datasheet photos, scaled to 40 mm): height of
# the plug's centre, and the plug's size across, along the motor's axis, and outward.
MOTOR_SOCKET = {"rollercan-lite": (8.9, (15.0, 8.0, 14.0)), "roller485": (7.1, (17.0, 11.0, 12.0))}
XT30_CABLE = 100.0               # over all, datasheets of RollerCAN Lite and PwrCAN


def corridor(port, length=None):
    """(x, depth, up) ranges that must stay free outside one port."""
    reach = port.straight + port.bend if length is None else length
    a, b = port.plug[0] / 2, port.plug[1] / 2
    along, depth = (port.along - a, port.along + a), (port.depth - b, port.depth + b)
    return {"left": ((-reach, 0.0), depth, along), "right": ((54.0, 54.0 + reach), depth, along),
            "bottom": (along, depth, (-reach, 0.0)), "top": (along, depth, (54.0, 54.0 + reach))}[port.side]
