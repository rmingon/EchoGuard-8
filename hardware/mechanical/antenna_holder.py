#!/usr/bin/env python3
"""EchoGuard-8 antenna holder: one printed part that carries the 8 GNSS antennas and the board.

Top: a disc with 8 radial pockets for 6 x 20 x 6 mm antennas (same star layout as the
FalconEdge antenna bay), each with a cable hole at its outer end.
Bottom: 4 standoffs that take the EchoGuard-8 board (60 x 71 mm, 4 x M3 holes), component
side up, so the antenna cables drop through the holes straight to the U.FL connectors.

Requires: pip install manifold3d numpy
Usage:    python3 antenna_holder.py [output.stl]
All dimensions are in millimetres; tweak the parameters below and run again.
"""

import math
import struct
import sys

import numpy as np
from manifold3d import Manifold

SEGMENTS = 96  # facets per full circle

# --- Antennas -------------------------------------------------------------------------------
ANTENNA_COUNT = 8
ANTENNA_WIDTH = 6.0
ANTENNA_LENGTH = 20.0
ANTENNA_HEIGHT = 6.0
POCKET_CLEARANCE = 0.3  # total, added to width and length (snug fit for FDM; glue if loose)
POCKET_DEPTH = 3.0  # the antenna stands ANTENNA_HEIGHT - POCKET_DEPTH above the plate
ANTENNA_INNER_RADIUS = 16.0  # centre of the disc to the inner end of each antenna
ANTENNA_START_ANGLE = 0.0  # degrees; keeps the pockets clear of the board standoffs
CABLE_HOLE_DIAMETER = 4.0  # through hole at the outer end of each pocket (U.FL plug passes)

# --- Plate ----------------------------------------------------------------------------------
PLATE_DIAMETER = 100.0
PLATE_THICKNESS = 4.0

# --- Board (from hardware.kicad_pcb, origin at the board's top-left corner) -----------------
BOARD_WIDTH = 60.0
BOARD_HEIGHT = 71.0
BOARD_HOLES = [(3.0, 26.0), (3.0, 47.0), (57.0, 26.0), (57.0, 47.0)]  # M3, 3.2 mm

# --- Standoffs ------------------------------------------------------------------------------
# Tall enough to clear the vertical pin headers J2/J3 (~8.5 mm) and mated U.FL cables.
STANDOFF_HEIGHT = 12.0
STANDOFF_DIAMETER = 6.5
STANDOFF_PILOT_DIAMETER = 2.6  # M3 self-tapping screw from the board side
PILOT_TOP_SKIN = 1.0  # plastic left above the pilot hole, so the top face stays closed


def board_hole_positions():
    """Board holes relative to the disc centre (board centred under the disc)."""
    cx, cy = BOARD_WIDTH / 2.0, BOARD_HEIGHT / 2.0
    return [(x - cx, cy - y) for x, y in BOARD_HOLES]


def antenna_angles():
    step = 360.0 / ANTENNA_COUNT
    return [math.radians(ANTENNA_START_ANGLE + i * step) for i in range(ANTENNA_COUNT)]


def check_layout():
    """Fail early if a pocket would cut into a standoff or run off the plate."""
    pocket_half_width = (ANTENNA_WIDTH + POCKET_CLEARANCE) / 2.0
    outer = ANTENNA_INNER_RADIUS + ANTENNA_LENGTH + POCKET_CLEARANCE / 2.0
    if outer + CABLE_HOLE_DIAMETER / 2.0 > PLATE_DIAMETER / 2.0 - 2.0:
        sys.exit("antennas and cable holes run too close to the plate edge")
    for hx, hy in board_hole_positions():
        r = math.hypot(hx, hy)
        for a in antenna_angles():
            along = hx * math.cos(a) + hy * math.sin(a)
            across = abs(-hx * math.sin(a) + hy * math.cos(a))
            in_span = ANTENNA_INNER_RADIUS - STANDOFF_DIAMETER / 2 <= along <= outer + STANDOFF_DIAMETER / 2
            if in_span and across < pocket_half_width + STANDOFF_DIAMETER / 2.0 + 0.8:
                sys.exit(f"standoff at r={r:.1f} mm collides with the pocket at {math.degrees(a):.0f} deg")
    corner = math.hypot(BOARD_WIDTH / 2.0, BOARD_HEIGHT / 2.0)
    if corner > PLATE_DIAMETER / 2.0:
        print(f"note: board corners ({corner:.1f} mm) stick out past the plate radius")


def build():
    check_layout()

    plate = Manifold.cylinder(PLATE_THICKNESS, PLATE_DIAMETER / 2.0, quality=2 * SEGMENTS)

    pocket_w = ANTENNA_WIDTH + POCKET_CLEARANCE
    pocket_l = ANTENNA_LENGTH + POCKET_CLEARANCE
    cuts = []
    for a in antenna_angles():
        deg = math.degrees(a)
        pocket = (
            Manifold.cube([pocket_l, pocket_w, POCKET_DEPTH + 1.0])
            .translate([ANTENNA_INNER_RADIUS - POCKET_CLEARANCE / 2.0, -pocket_w / 2.0, PLATE_THICKNESS - POCKET_DEPTH])
            .rotate([0.0, 0.0, deg])
        )
        hole_r = ANTENNA_INNER_RADIUS + ANTENNA_LENGTH - CABLE_HOLE_DIAMETER / 2.0
        hole = (
            Manifold.cylinder(PLATE_THICKNESS + 2.0, CABLE_HOLE_DIAMETER / 2.0, quality=SEGMENTS)
            .translate([hole_r * math.cos(a), hole_r * math.sin(a), -1.0])
        )
        cuts += [pocket, hole]

    standoffs = []
    pilots = []
    for hx, hy in board_hole_positions():
        standoffs.append(
            Manifold.cylinder(STANDOFF_HEIGHT + 0.01, STANDOFF_DIAMETER / 2.0, quality=SEGMENTS).translate([hx, hy, -STANDOFF_HEIGHT])
        )
        pilot_len = STANDOFF_HEIGHT + PLATE_THICKNESS - PILOT_TOP_SKIN
        pilots.append(
            Manifold.cylinder(pilot_len + 1.0, STANDOFF_PILOT_DIAMETER / 2.0, quality=SEGMENTS).translate([hx, hy, -STANDOFF_HEIGHT - 1.0])
        )

    body = plate
    for s in standoffs:
        body = body + s
    for c in cuts + pilots:
        body = body - c
    return body


def write_stl(manifold, path):
    mesh = manifold.to_mesh()
    verts = np.asarray(mesh.vert_properties)[:, :3]
    tris = np.asarray(mesh.tri_verts)
    with open(path, "wb") as f:
        f.write(b"EchoGuard-8 antenna holder".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for t in tris:
            p0, p1, p2 = verts[t[0]], verts[t[1]], verts[t[2]]
            n = np.cross(p1 - p0, p2 - p0)
            norm = np.linalg.norm(n)
            n = n / norm if norm > 0 else n
            f.write(struct.pack("<12fH", *n, *p0, *p1, *p2, 0))


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "antenna_holder.stl"
    part = build()
    write_stl(part, out)
    lo, hi = part.bounding_box()[:3], part.bounding_box()[3:]
    print(f"{out}: {part.num_tri()} triangles, volume {part.volume() / 1000.0:.1f} cm3, "
          f"size {hi[0] - lo[0]:.1f} x {hi[1] - lo[1]:.1f} x {hi[2] - lo[2]:.1f} mm, genus {part.genus()}")
