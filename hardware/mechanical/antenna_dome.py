#!/usr/bin/env python3
"""EchoGuard-8 antenna dome: an upside-down bowl that carries the 8 antennas and covers the board.

The 8 antennas (6 x 20 x 6 mm) sit in pockets on a conical roof, each tilted outward by
TILT_DEG, in the same star layout as the FalconEdge bay. Tilting gives each receiver a
slightly different view of the sky: a real satellite then shows a different C/N0 on each
antenna, while a jammer or spoofer coming from one direction leaves another signature.

The board (60 x 71 mm, no parts on the bottom) is screwed from below onto 4 standoffs that
hang from the roof, component side up, so each antenna cable drops through its hole straight
to the U.FL connectors. The rim sits flat on the airframe; the board is recessed so the screw
heads stay inside. A slot in the skirt lets the J13 host cable out.

The skirt height is computed so that every component keeps its clearance under the roof.

Printing: rim down. The inside of the roof overhangs (it follows the roof slope), so use
tree supports inside, or print in resin / MJF.

Requires: pip install manifold3d numpy
Usage:    python3 antenna_dome.py [output.stl]
All dimensions are in millimetres.
"""

import math
import struct
import sys

import numpy as np
from manifold3d import Manifold

SEGMENTS = 128  # facets per full circle

# --- Antennas -------------------------------------------------------------------------------
ANTENNA_COUNT = 8
ANTENNA_WIDTH = 6.0
ANTENNA_LENGTH = 20.0
ANTENNA_HEIGHT = 6.0
POCKET_CLEARANCE = 0.3  # total, added to width and length
POCKET_DEPTH = 2.5  # measured normal to the roof; the antenna stands 3.5 mm proud
ANTENNA_START_ANGLE = 0.0  # degrees; keeps the pockets clear of the standoffs
CABLE_HOLE_DIAMETER = 4.0  # through the roof at the outer end of each pocket
TILT_DEG = 20.0  # roof slope = antenna tilt from horizontal

# --- Dome -----------------------------------------------------------------------------------
OUTER_RADIUS = 50.0  # at the rim
SKIRT_WALL = 2.5  # vertical wall thickness
ROOF_WALL = 4.0  # roof thickness, normal to the surface (POCKET_DEPTH + 1.5 mm floor)
TOP_FLAT_RADIUS = 14.0  # flat crown; the antennas start just outside it
POCKET_START_RADIUS = 15.5  # horizontal radius of the inner end of each pocket

# --- Board (from hardware.kicad_pcb, origin at the board's top-left corner) -----------------
BOARD_WIDTH = 60.0
BOARD_HEIGHT = 71.0
BOARD_THICKNESS = 1.6
BOARD_CORNER_RADIUS = 3.0
BOARD_HOLES = [(3.0, 26.0), (3.0, 47.0), (57.0, 26.0), (57.0, 47.0)]  # M3, 3.2 mm
BOARD_RECESS = 3.0  # rim to board bottom: room for the M3 screw heads
# Components: (name, x0, y0, x1, y1, clearance needed above the board top).
# Heights include about 1 mm of margin; U.FL includes the mated plug and the cable bend.
UFL_CLEARANCE = 4.5
COMPONENTS = [
    ("J2 BOOT header + jumpers", 36.23, 31.69, 42.32, 40.31, 9.5),
    ("J3 SWD header", 50.63, 30.55, 54.17, 44.25, 9.5),
    ("J13 JST SH", 0.25, 28.3, 6.55, 40.1, 4.0),
    ("SW1", 45.95, 31.1, 50.05, 40.9, 4.0),
    ("U2 MCU", 24.13, 29.97, 35.87, 41.71, 2.6),
    ("Y2", 20.68, 37.68, 26.12, 43.12, 2.0),
]
for _ref, _x, _y in [("J4", 15, 5.9), ("J6", 28, 5.9), ("J5", 41, 5.9), ("J7", 54, 5.9),
                     ("J9", 7.47, 66.29), ("J10", 20, 66.1), ("J1", 33, 66.1), ("J8", 46, 66.1)]:
    COMPONENTS.append((f"{_ref} U.FL", _x - 2.5, _y - 2.5, _x + 2.5, _y + 2.5, UFL_CLEARANCE))
for _ref, _x, _y in [("U4", 11, 16.81), ("U8", 24, 16.81), ("U6", 37, 16.81), ("U10", 50, 16.81),
                     ("U14", 11, 55), ("U16", 24, 55), ("U1", 37, 55), ("U12", 50, 55)]:
    COMPONENTS.append((f"{_ref} ATGM336H", _x - 5.0, _y - 5.2, _x + 5.0, _y + 5.2, 3.6))
for _ref, _x0, _y0, _x1, _y1 in [("U3", 36.3, 61.3, 41.8, 68.7), ("U5", 6.2, 3.3, 11.7, 10.7),
                                ("U7", 32.2, 3.3, 37.7, 10.7), ("U9", 19.2, 3.3, 24.7, 10.7),
                                ("U11", 45.2, 3.3, 50.7, 10.7), ("U13", 49.3, 61.3, 54.79, 68.7),
                                ("U15", 10.3, 61.49, 15.8, 68.89), ("U17", 23.3, 61.3, 28.8, 68.7)]:
    COMPONENTS.append((f"{_ref} EEPROM", _x0, _y0, _x1, _y1, 2.8))
J13_SLOT_MARGIN = 2.0  # around the connector, for the plug and cable

# --- Standoffs ------------------------------------------------------------------------------
STANDOFF_DIAMETER = 6.5
STANDOFF_PILOT_DIAMETER = 2.6  # M3 self-tapping screw from below
PILOT_TOP_SKIN = 1.5  # plastic left between the pilot hole and the roof surface

# --- Derived --------------------------------------------------------------------------------
TAN = math.tan(math.radians(TILT_DEG))
COS = math.cos(math.radians(TILT_DEG))
INNER_RADIUS = OUTER_RADIUS - SKIRT_WALL
BOARD_TOP = BOARD_RECESS + BOARD_THICKNESS


def to_centre(x, y):
    """Board coordinates (KiCad, y down) to dome coordinates (centred, y up)."""
    return x - BOARD_WIDTH / 2.0, BOARD_HEIGHT / 2.0 - y


def outer_z(r, skirt):
    r = min(max(r, TOP_FLAT_RADIUS), OUTER_RADIUS)
    return skirt + (OUTER_RADIUS - r) * TAN


def roof_height(skirt):
    return outer_z(TOP_FLAT_RADIUS, skirt)


def ceiling_z(r, skirt):
    """Height of the inside of the roof at horizontal radius r."""
    crown = roof_height(skirt) - ROOF_WALL
    cone = skirt + (OUTER_RADIUS - r) * TAN - ROOF_WALL / COS
    return min(crown, cone)


def required_skirt():
    """Smallest skirt height that keeps every component's clearance under the roof."""
    need = 0.0
    worst = None
    for name, x0, y0, x1, y1, h in COMPONENTS:
        for x, y in [(x0, y0), (x0, y1), (x1, y0), (x1, y1)]:
            cx, cy = to_centre(x, y)
            r = math.hypot(cx, cy)
            # ceiling_z grows 1:1 with the skirt, so solve for it directly.
            s = BOARD_TOP + h - ceiling_z(r, 0.0)
            if s > need:
                need, worst = s, name
    return math.ceil(need * 2.0) / 2.0, worst


def antenna_angles():
    step = 360.0 / ANTENNA_COUNT
    return [ANTENNA_START_ANGLE + i * step for i in range(ANTENNA_COUNT)]


def board_holes():
    return [to_centre(x, y) for x, y in BOARD_HOLES]


def check_layout():
    corner = math.hypot(BOARD_WIDTH / 2 - BOARD_CORNER_RADIUS, BOARD_HEIGHT / 2 - BOARD_CORNER_RADIUS)
    if corner + BOARD_CORNER_RADIUS > INNER_RADIUS - 1.0:
        sys.exit("the board does not fit inside the skirt")
    pocket_end = POCKET_START_RADIUS + (ANTENNA_LENGTH + POCKET_CLEARANCE) * COS
    if pocket_end + 2.0 > OUTER_RADIUS:
        sys.exit("the pockets run off the roof")
    half_w = (ANTENNA_WIDTH + POCKET_CLEARANCE) / 2.0
    for hx, hy in board_holes():
        for deg in antenna_angles():
            a = math.radians(deg)
            along = hx * math.cos(a) + hy * math.sin(a)
            across = abs(-hx * math.sin(a) + hy * math.cos(a))
            if POCKET_START_RADIUS - STANDOFF_DIAMETER <= along <= pocket_end + STANDOFF_DIAMETER:
                if across < half_w + STANDOFF_DIAMETER / 2.0 + 0.8:
                    sys.exit(f"a standoff collides with the pocket at {deg:.0f} deg")


def build():
    check_layout()
    skirt, worst = required_skirt()
    top = roof_height(skirt)

    outer = Manifold.cylinder(skirt, OUTER_RADIUS, quality=SEGMENTS) + Manifold.cylinder(
        top - skirt, OUTER_RADIUS, TOP_FLAT_RADIUS, quality=SEGMENTS
    ).translate([0.0, 0.0, skirt])

    # Inner cavity: parallel to the roof, vertical inside the skirt, open at the rim.
    z_skirt_top = ceiling_z(INNER_RADIUS, skirt)
    crown_inside = top - ROOF_WALL
    crown_radius = OUTER_RADIUS - (crown_inside - skirt + ROOF_WALL / COS) / TAN
    cavity = Manifold.cylinder(z_skirt_top + 1.0, INNER_RADIUS, quality=SEGMENTS).translate([0.0, 0.0, -1.0])
    cavity = cavity + Manifold.cylinder(
        crown_inside - z_skirt_top, INNER_RADIUS, crown_radius, quality=SEGMENTS
    ).translate([0.0, 0.0, z_skirt_top])

    body = outer - cavity

    # Standoffs hang from the roof down to the board top; clipped to the outer shape.
    for hx, hy in board_holes():
        post = Manifold.cylinder(top - BOARD_TOP, STANDOFF_DIAMETER / 2.0, quality=48).translate([hx, hy, BOARD_TOP])
        body = body + (post ^ outer)
        r = math.hypot(hx, hy)
        pilot_top = outer_z(r, skirt) - PILOT_TOP_SKIN
        body = body - Manifold.cylinder(pilot_top - BOARD_TOP + 1.0, STANDOFF_PILOT_DIAMETER / 2.0, quality=32).translate(
            [hx, hy, BOARD_TOP - 1.0]
        )

    # Antenna pockets and cable holes, built in the roof's local frame then placed.
    pocket_w = ANTENNA_WIDTH + POCKET_CLEARANCE
    pocket_l = ANTENNA_LENGTH + POCKET_CLEARANCE
    for deg in antenna_angles():
        pocket = Manifold.cube([pocket_l, pocket_w, POCKET_DEPTH + 10.0]).translate([0.0, -pocket_w / 2.0, -POCKET_DEPTH])
        hole = Manifold.cylinder(30.0, CABLE_HOLE_DIAMETER / 2.0, quality=32).translate(
            [pocket_l - CABLE_HOLE_DIAMETER / 2.0, 0.0, -15.0]
        )
        place = lambda m: (
            m.rotate([0.0, TILT_DEG, 0.0])
            .translate([POCKET_START_RADIUS, 0.0, outer_z(POCKET_START_RADIUS, skirt)])
            .rotate([0.0, 0.0, deg])
        )
        body = body - place(pocket) - place(hole)

    # Slot in the skirt for the J13 host cable (board's left edge).
    x0, y0, x1, y1 = 0.25, 28.3, 6.55, 40.1
    _, ya = to_centre(x0, y0)
    _, yb = to_centre(x1, y1)
    lo_y, hi_y = min(ya, yb) - J13_SLOT_MARGIN, max(ya, yb) + J13_SLOT_MARGIN
    slot_top = BOARD_TOP + 4.0
    body = body - Manifold.cube([OUTER_RADIUS, hi_y - lo_y, slot_top + 1.0]).translate(
        [-OUTER_RADIUS - 5.0, lo_y, -1.0]
    )

    return body, skirt, top, worst


def write_stl(manifold, path):
    mesh = manifold.to_mesh()
    verts = np.asarray(mesh.vert_properties)[:, :3]
    tris = np.asarray(mesh.tri_verts)
    with open(path, "wb") as f:
        f.write(b"EchoGuard-8 antenna dome".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for t in tris:
            p0, p1, p2 = verts[t[0]], verts[t[1]], verts[t[2]]
            n = np.cross(p1 - p0, p2 - p0)
            norm = np.linalg.norm(n)
            n = n / norm if norm > 0 else n
            f.write(struct.pack("<12fH", *n, *p0, *p1, *p2, 0))


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "antenna_dome.stl"
    part, skirt, top, worst = build()
    write_stl(part, out)
    bb = part.bounding_box()
    print(f"{out}: {part.num_tri()} triangles, volume {part.volume() / 1000.0:.1f} cm3, "
          f"size {bb[3] - bb[0]:.1f} x {bb[4] - bb[1]:.1f} x {bb[5] - bb[2]:.1f} mm, genus {part.genus()}")
    print(f"skirt {skirt:.1f} mm (set by {worst}), roof top {top:.1f} mm, tilt {TILT_DEG:.0f} deg")
