"""Byte to Bite field geometry, measured from the official CAD (GAMCAD001, Aug 23 2026).

Coordinate frame (matches the fiducial map on page 7 of the Field Drawings):
  - Units are inches. Origin is the center of the field, on the floor.
  - +x points right (toward the Red/Green side), +y points up the map (toward Blue/Red), +z is up.
  - Headings are degrees counter-clockwise from +x. A robot facing +y has heading 90.
"""
import json
import os

# The detector locks onto the 4.25" light square inside the black ring (5 of the tag's 9 modules).
TAG_QUAD_SIZE = 4.25
TAG_MODULE = TAG_QUAD_SIZE / 5      # 0.85"
TAG_FULL_SIZE = TAG_MODULE * 9      # 7.65" including the outer data bumps

TABLE_TOP_Z = 3.625
TABLE_SIZE = 12.0
WALL_HEIGHT = 18.0
ROOM_HALF = 66.0                    # inside faces of the Dining Room walls

# Tag id -> (center, outward normal, "up" direction of the printed ID number)
TAGS = {}
for i, (tx, ty) in enumerate([(-36, 36), (0, 36), (36, 36),
                               (-36, 0), (0, 0), (36, 0),
                               (-36, -36), (0, -36), (36, -36)]):
    # Table tags lie flat; their top edge faces the red-blue side (+y).
    TAGS[i] = ((tx, ty, TABLE_TOP_Z), (0, 0, 1), (0, 1, 0))
for tag_id, (x, y, n) in {
    9: (-18, 66, (0, -1, 0)), 10: (18, 66, (0, -1, 0)),       # top short wall
    11: (66, 54, (-1, 0, 0)), 12: (66, 18, (-1, 0, 0)),       # right long wall
    13: (66, -18, (-1, 0, 0)), 14: (66, -54, (-1, 0, 0)),
    15: (18, -66, (0, 1, 0)), 16: (-18, -66, (0, 1, 0)),      # bottom short wall
    17: (-66, -54, (1, 0, 0)), 18: (-66, -18, (1, 0, 0)),     # left long wall
    19: (-66, 18, (1, 0, 0)), 20: (-66, 54, (1, 0, 0)),
}.items():
    TAGS[tag_id] = ((x, y, 9.0), n, (0, 0, 1))                # wall tags are upright, centered 9" up

TABLES = {i: (TAGS[i][0][0], TAGS[i][0][1]) for i in range(9)}

# Fields that weren't built to the map (python3 -m sim.run ... --field shop). Each maps a spot
# (the id the official map puts there) to the id of the tag that's really stuck there.
LAYOUTS = {
    "official": {},
    # Our shop practice field, read off the camera recordings (Nov 12). Every wall tag is one
    # spot round from where it belongs: 10 is where 11 should be ... 19 where 20 should be, and
    # 20 where 9 should be. Table tag 7 is on the top-right corner table and 6 on the top-left.
    # (Where tags 0 and 2 went is a guess: the recordings don't show those tables up close.)
    "shop": dict([(spot, spot - 1) for spot in range(10, 21)] + [(9, 20), (2, 7), (0, 6), (7, 2), (6, 0)]),
}
stuck_on = LAYOUTS["official"]  # the layout in use

def _boxes():
    """Static obstacles as axis-aligned boxes: (xmin, ymin, zmin, xmax, ymax, zmax, name)."""
    b = []
    # Dining Room walls (panel inside face at 66, framing out to 69.63).
    b.append((-42, 66, 0, 42, 69.63, WALL_HEIGHT, "short wall top"))
    b.append((-42, -69.63, 0, 42, -66, WALL_HEIGHT, "short wall bottom"))
    b.append((66, -69.63, 0, 70.38, 69.63, WALL_HEIGHT, "long wall right"))
    b.append((-70.38, -69.63, 0, -66, 69.63, WALL_HEIGHT, "long wall left"))
    # Gardens bolted to the outside of the long walls.
    b.append((70.38, -69.13, 0, 84, 69.13, 13.0, "garden right"))
    b.append((-84, -69.13, 0, -70.38, 69.13, 13.0, "garden left"))
    # Balance buffets (attached to the short walls) and warming shelves.
    b.append((-11, 69.63, 0, 11, 110.43, 8.0, "balance buffet top"))
    b.append((-11, -110.43, 0, 11, -69.63, 8.0, "balance buffet bottom"))
    b.append((-58.25, 109.75, 0, 58.25, 141, 5.0, "warming shelf top"))
    b.append((-58.25, -141, 0, 58.25, -109.75, 5.0, "warming shelf bottom"))
    # Field border (inside edge at +/-141).
    b.append((-142.5, 141, 0, 142.5, 142.5, 3.5, "border"))
    b.append((-142.5, -142.5, 0, 142.5, -141, 3.5, "border"))
    b.append((141, -142.5, 0, 142.5, 142.5, 3.5, "border"))
    b.append((-142.5, -142.5, 0, -141, 142.5, 3.5, "border"))
    # Tables: a thin top plus four 3.5" x 1.5" legs (the space under the top is open).
    h = TABLE_SIZE / 2
    for i, (tx, ty) in TABLES.items():
        b.append((tx - h, ty - h, 3.5, tx + h, ty + h, TABLE_TOP_Z, f"table {i}"))
        for lx, ly in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            cx, cy = tx + lx * (h - 1.75), ty + ly * (h - 1.75)
            b.append((cx - 1.75, cy - 1.75, 0, cx + 1.75, cy + 1.75, 3.5, f"table {i} leg"))
    return b


BOXES = _boxes()


# 9x9 module patterns (1 = black, row 0 = top), read from "Byte to Bite Fiducials.pdf".
with open(os.path.join(os.path.dirname(__file__), "tag_patterns.json")) as f:
    TAG_PATTERNS = {int(k): v for k, v in json.load(f).items()}


def tag_corners(tag_id, size=TAG_QUAD_SIZE):
    """Corners of a tag square in world coords: top-left, top-right, bottom-right, bottom-left
    (as seen from the front, so clockwise in the camera image)."""
    c, n, up = TAGS[tag_id]
    right = cross(up, n)
    s = size / 2
    return [add(c, add(scale(right, sx * s), scale(up, sy * s)))
            for sx, sy in ((-1, 1), (1, 1), (1, -1), (-1, -1))]


def in_room(x, y):
    return abs(x) < ROOM_HALF and abs(y) < ROOM_HALF


# Tiny vector helpers (no numpy on this machine, and none needed).
def add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def scale(a, k): return (a[0] * k, a[1] * k, a[2] * k)
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def norm(a): return dot(a, a) ** 0.5
