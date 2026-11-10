# Autonomous plate delivery for the Dining Room (BEST 2026 Byte to Bite).
# Runs unchanged on the V5 brain (VEXcode Python) and in the simulator:
#   python3 -m sim.run examples/deliver_plate.py --occupied 0,4
#
# Park just outside a doorway, facing in, holding the plate above table height. Press A and
# put the controller down. Press B at any time to stop it.
#
# Every driving decision comes from the AI Vision camera. Each frame, the AprilTags in view
# (wall tags and table tags, at known spots) tell the robot where it is and which way it faces.
# The robot then:
#   1. Rolls in through whichever doorway the driver lined it up at.
#   2. Plans the cheapest route along the aisles to a table that isn't known to be taken.
#      A table with a meal on it hides its tag, so "tag visible" means "table is open".
#      Tables it passes whose tags should be in view but aren't get marked taken.
#      It plans again at every aisle crossing, using whatever it has seen so far.
#   3. At the aisle crossing diagonal to the table, it looks at the table's tag: to check the
#      table is still open, and to see exactly where it is. Then it points at the table's
#      center, creeps in until the camera says the plate covers the tag, and only then sets
#      the plate down. (If it can't get there it keeps the plate and tries another table.)
#
# Where the robot is comes from the tags' positions in the image: wall tags' distances from
# how tall they look (so a slightly wrong camera height or tilt doesn't matter much), table
# tags' from how far down the image they are. When no tag is in view it creeps or turns a
# short, timed distance and then turns toward where the map says tags should be visible.
#
# Why diagonal: the 18" round base sits 5.25" up, so it can hang over a 3.6" table top, but the
# wheels can't: they are 11.6" apart on the inside and a table is 12" wide. Head-on, the wheels
# hit the table edge before the plate (9.5" ahead of the axle) gets near the center. Coming in
# at a table's corner, the wheels pass beside it and the plate reaches the center easily.
from vex import *
import math

brain = Brain()
controller = Controller()
left_drive = Motor55(Ports.PORT1)
right_drive = Motor55(Ports.PORT2, True)
lift = Motor55(Ports.PORT3)
claw = Servo(brain.three_wire_port.b)
vision = AiVision(Ports.PORT5, AiVision.ALL_TAGS)

# ---- Robot measurements. Keep these matched to the real robot (and sim/robot_config.py). ----
# FOCAL_PX matters most: if the plate keeps landing short of the tag's center, raise it by
# 1.7% (3.6) per inch short; if it lands past the center, lower it.
CAM_FORWARD = 0.0                 # camera lens, inches in front of the turning center (wheel axle)
CAM_LEFT = -2.3125                # inches left of center (negative: it's 2 5/16" right of center)
CAM_HEIGHT = 15.5                 # lens height above the floor
CAM_PITCH = math.radians(20.0)    # tilted down
FOCAL_PX = 212.3                  # 160 / tan(37 deg), for the 320x240 image
LENS_K1 = 0.0                     # lens distortion (distortion_k1 in sim/robot_config.py)
CLAW_REACH = 9.5                  # turning center -> center of the held plate
BASE_RADIUS = 9.0                 # 18" round base, 5.25" up (clears table tops, not walls)
WHEEL_FRONT = 4.75                # wheels stick out this far ahead of / behind the axle
WHEEL_SIDE = 6.6                  # outer face of each wheel, from the center line

# ---- Field map (inches, origin at the field center, heading 0 = +x, counter-clockwise). ----
TABLES = [(-36, 36), (0, 36), (36, 36), (-36, 0), (0, 0), (36, 0), (-36, -36), (0, -36), (36, -36)]
TABLE_TAG_Z = 3.625
WALL_TAG_Z = 9.0
WALL_TAGS = {  # id: (x, y, which way the tag faces)
    9: (-18, 66, 0, -1), 10: (18, 66, 0, -1),
    11: (66, 54, -1, 0), 12: (66, 18, -1, 0), 13: (66, -18, -1, 0), 14: (66, -54, -1, 0),
    15: (18, -66, 0, 1), 16: (-18, -66, 0, 1),
    17: (-66, -54, 1, 0), 18: (-66, -18, 1, 0), 19: (-66, 18, 1, 0), 20: (-66, 54, 1, 0),
}
TAG_HALF = 2.125  # the sensor reports corners of the 4.25" light square
# The robot drives on aisle lines between the tables, and 13" in from the walls: there the
# wheels have 4.4" to spare from the tables and the base 4" from the wall.
EDGE = 53
AISLES = (-EDGE, -18, 18, EDGE)

UNKNOWN, OPEN, TAKEN = 0, 1, 2
UNKNOWN_COST = 60  # planning penalty for a table we haven't seen yet (it may be taken)

# ---- How the drive answers to volts. Measure these three on the real robot (README). ----
# Everything below asks for speeds (in/s, deg/s) and these turn them into volts, so a faster,
# slower or stickier robot only needs these changed.
DEADBAND = 0.8      # volts where the wheels just start to move. If unsure, guess low: the
                    # robot adds to it by itself when the camera shows it isn't moving.
DRIVE_GAIN = 3.3    # in/s driving straight, per volt above DEADBAND
TURN_GAIN = 26.0    # deg/s turning in place, per volt above DEADBAND
MAX_VOLTS = 8.0
# While the camera sees no tags, the robot can only go by the clock, so it goes slowly.
CREEP = 5.5         # in/s
SPIN = 26.0         # deg/s
# Delivering diagonally, the plate stops this far short of the table center. The plate covers
# the tag while it is within 2.2" of the center; the wheels stay clear of the table corner
# until the plate is 2" past the center.
PLATE_SHORT = 0.5


def tag_corners(tag_id):
    """World (x, y, z) of a tag's corners in the sensor's order: top-left, top-right,
    bottom-right, bottom-left of the printed tag."""
    s = TAG_HALF
    if tag_id < 9:
        x, y = TABLES[tag_id]
        z = TABLE_TAG_Z
        return [(x - s, y + s, z), (x + s, y + s, z), (x + s, y - s, z), (x - s, y - s, z)]
    x, y, nx, ny = WALL_TAGS[tag_id]
    rx, ry = -ny, nx  # the tag's "right" as seen from the front
    top, bottom = WALL_TAG_Z + s, WALL_TAG_Z - s
    return [(x - s * rx, y - s * ry, top), (x + s * rx, y + s * ry, top),
            (x + s * rx, y + s * ry, bottom), (x - s * rx, y - s * ry, bottom)]


CORNERS = [tag_corners(i) for i in range(21)]


# ---------------------------------------------------------------- small helpers
def angle_to(x, y, gx, gy):
    return math.degrees(math.atan2(gy - y, gx - x))


def wrap(deg):
    """Angle in -180..180."""
    return (deg + 180) % 360 - 180


def dist(x, y, gx, gy):
    return math.sqrt((gx - x) ** 2 + (gy - y) ** 2)


def clamp(v, limit):
    return max(-limit, min(limit, v))


# ---------------------------------------------------------------- seeing
def ray(u, v):
    """The camera ray through pixel (u, v): (direction in radians, left positive; how many
    inches it drops per inch it travels sideways across the floor)."""
    xn = (u - 160) / FOCAL_PX
    yn = (v - 120) / FOCAL_PX
    if LENS_K1:  # undo the lens squeezing (or stretching) the picture toward its edges
        k = 1.0
        for _ in range(3):
            k = 1 / (1 + LENS_K1 * (xn * xn + yn * yn) * k * k)
        xn, yn = xn * k, yn * k
    c, s = math.cos(CAM_PITCH), math.sin(CAM_PITCH)
    ahead = c - yn * s
    return math.atan2(-xn, ahead), (s + yn * c) / math.sqrt(ahead * ahead + xn * xn)


def cam_spot(x, y, h):
    """Where the camera is on the field when the robot is at (x, y) facing h radians."""
    c, s = math.cos(h), math.sin(h)
    return x + CAM_FORWARD * c - CAM_LEFT * s, y + CAM_FORWARD * s + CAM_LEFT * c


PIXEL_ANGLE = 0.005   # radians; how far off one corner's measured direction can be
last_cmd = (0.0, 0.0)  # (in/s forward, deg/s counter-clockwise) asked of the drive


def predict(dt):
    """Between camera frames, move the pose estimate the way the motor commands should have
    moved the robot, and trust it less by how much that could be off. (These speeds are
    rough; every frame with a tag corrects them.)"""
    global pose, cov
    step, rot = last_cmd[0] * dt, last_cmd[1] * dt  # inches, degrees
    h = math.radians(pose[2] + rot / 2)
    c, s = math.cos(h), math.sin(h)
    pose = (pose[0] + step * c, pose[1] + step * s, (pose[2] + rot) % 360)
    along, side, deg = 0.1 + 0.3 * abs(step), 0.1 + 0.1 * abs(step), 0.3 + 0.3 * abs(rot)
    a2, s2 = along * along, side * side
    q = [[a2 * c * c + s2 * s * s, (a2 - s2) * c * s, 0.0],
         [(a2 - s2) * c * s, a2 * s * s + s2 * c * c, 0.0],
         [0.0, 0.0, math.radians(deg) ** 2]]
    cov = [[cov[i][j] + q[i][j] for j in range(3)] for i in range(3)]


def corner_points(objs, heading):
    """Measurements from the tags in view: (direction from camera, distance from camera,
    how much to trust that distance, field x, field y). Directions come from left/right
    positions in the image and stay precise far away; distances don't.
      Wall tags: each side edge's distance comes from how tall it looks (it's 4.25"). That
      doesn't depend on exactly how high the camera is.
      Table tags lie flat: each corner's distance comes from how far down the image it is,
      which does depend on the camera's height and tilt, so it's trusted less.
    VEX doesn't say what order the sensor lists a tag's 4 corners in, so this works it out
    from where the corners are. That also means a tag stuck on turned the wrong way is fine.
    `heading` is roughly which way we face, in degrees."""
    pts = []
    for o in objs:
        seen = [ray(o.tag.x[k], o.tag.y[k]) for k in range(4)]
        if o.id < 9:
            # Flat on a table: put each corner on the table top, then tell the corners apart
            # by which side of the tag's middle they're on. A square looks the same every
            # quarter turn, so this needs our heading to within about 30 degrees.
            face = math.radians(heading)
            if min(drop for b, drop in seen) < 0.02:
                continue
            far = [(CAM_HEIGHT - TABLE_TAG_Z) / drop for b, drop in seen]
            px = [far[k] * math.cos(seen[k][0] + face) for k in range(4)]
            py = [far[k] * math.sin(seen[k][0] + face) for k in range(4)]
            which = [(1, 0, 3, 2)[int(math.degrees(math.atan2(py[k] - sum(py) / 4, px[k] - sum(px) / 4)) % 360 // 90)]
                     for k in range(4)]
            if sorted(which) != [0, 1, 2, 3]:
                continue
            for k in range(4):
                wx, wy, wz = CORNERS[o.id][which[k]]
                d = far[k]
                pts.append((seen[k][0], d, 0.3 + 0.06 * d + PIXEL_ANGLE * d * d / (CAM_HEIGHT - wz), wx, wy))
        else:
            # Upright on a wall: the two corners higher in the image are the top edge, and
            # of each pair the one further left in the image is the tag's left.
            order = sorted(range(4), key=lambda k: o.tag.y[k])
            tops = sorted(order[:2], key=lambda k: o.tag.x[k])
            bottoms = sorted(order[2:], key=lambda k: o.tag.x[k])
            for side in (0, 1):
                wx, wy, wz = CORNERS[o.id][side]
                b1, drop1 = seen[tops[side]]
                b2, drop2 = seen[bottoms[side]]
                if drop2 - drop1 > 0.005:
                    d = 2 * TAG_HALF / (drop2 - drop1)
                    pts.append(((b1 + b2) / 2, d, 0.3 + 0.001 * d * d, wx, wy))
    return pts


def facing_guess(objs):
    """Before the first fix: roughly which way we face, in degrees. The driver points us
    into the room from just outside a doorway, so the tags in view say which end we're at:
    from the top doorways (facing 270) only these tags can show, from the bottom the rest."""
    for o in objs:
        if o.id in (0, 1, 2, 11, 12, 15, 16, 19, 20):
            return 270 + turned
        if o.id in (6, 7, 8, 9, 10, 13, 14, 17, 18):
            return 90 + turned
    return None


def first_guess(pts, face):
    """With no pose yet: where the robot must be to see these corners in these directions
    at these distances, if it faces `face` radians."""
    n = len(pts)
    cx, cy = cam_spot(0, 0, face)
    return (sum(wx - d * math.cos(face + b) for b, d, sp, wx, wy in pts) / n - cx,
            sum(wy - d * math.sin(face + b) for b, d, sp, wx, wy in pts) / n - cy, face)


def locate(objs, prior, cov):
    """Best pose estimate after one camera snapshot: ((x, y, heading degrees), covariance),
    or None if no tags are in view.

    Finds the pose where the map's tag corners would show up closest to where the camera
    actually saw them (a few rounds of least squares), with each measurement weighted by
    how precise it is. The previous pose counts too, weighted by how sure we were of it (cov),
    which matters when the view alone can't pin something down (one far tag straight ahead
    can't show small side-to-side shifts). This is a Kalman filter update."""
    face = prior[2] if prior else facing_guess(objs)
    pts = corner_points(objs, face) if face is not None else []
    if len(pts) < 2:
        return None
    if prior:
        hint = (prior[0], prior[1], math.radians(prior[2]))
        info = inverse3(cov)
    else:
        hint = first_guess(pts, math.radians(face))
        info = [[0.01, 0, 0], [0, 0.01, 0], [0, 0, 15.0]]  # roughly within 10" and 15 degrees
    x, y, h = hint
    for _ in range(4):
        d = (hint[0] - x, hint[1] - y, wrap(math.degrees(hint[2] - h)) * math.pi / 180)
        A = [row[:] for row in info]
        g = [sum(info[i][j] * d[j] for j in range(3)) for i in range(3)]
        cx, cy = cam_spot(x, y, h)
        # how far the camera moves sideways when the robot turns (it isn't on the turning center)
        mx, my = cy - y, -(cx - x)
        for b, dist_seen, spread, wx, wy in pts:
            dx, dy = wx - cx, wy - cy
            r2 = dx * dx + dy * dy
            r = math.sqrt(r2)
            # how the direction and distance to this corner change with x, y, heading,
            # how far off they are from what the camera saw, and how precise they are
            rows = [((dy / r2, -dx / r2, (dx * my - dy * mx) / r2 - 1),
                     wrap(math.degrees(b - math.atan2(dy, dx) + h)) * math.pi / 180, PIXEL_ANGLE),
                    ((-dx / r, -dy / r, (dx * mx + dy * my) / r), dist_seen - r, spread)]
            for J, e, sigma in rows:
                w = 1 / (sigma * sigma)
                for i in range(3):
                    g[i] += w * J[i] * e
                    for j in range(3):
                        A[i][j] += w * J[i] * J[j]
        step = solve3(A, g)
        if step is None:
            return None
        x, y, h = x + step[0], y + step[1], h + step[2]
    return (x, y, math.degrees(h) % 360), inverse3(A)


def inverse3(M):
    cols = [solve3(M, [1.0 if i == k else 0.0 for i in range(3)]) for k in range(3)]
    return [[cols[j][i] for j in range(3)] for i in range(3)]


def solve3(A, g):
    """Solve the 3x3 system A * v = g (Cramer's rule)."""
    def det(m):
        return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    D = det(A)
    if abs(D) < 1e-12:
        return None
    out = []
    for k in range(3):
        m = [row[:] for row in A]
        for i in range(3):
            m[i][k] = g[i]
        out.append(det(m) / D)
    return out


pose = None                 # latest (x, y, heading) from the camera
blind_frames = 0            # camera frames in a row without a position
cov = None                  # how unsure we are of that pose (3x3 covariance)
tables = [UNKNOWN] * 9
hidden = [0] * 9            # frames each table's tag should have shown but didn't
turned = 0.0                # before the first fix: degrees turned since the driver let go
seen_at = {}                # table: where the latest frame shows its tag's center (field x, y)
last_view = None            # what the camera reported last frame
last_time = 0               # when that was (brain clock, ms)


class Abort(Exception):
    """The driver pressed B to take over."""


def next_frame():
    """Wait for the camera's next frame. Updates pose and table status.
    Returns True if this frame gave us a position.

    The sensor doesn't say when a frame is new (its timestamp isn't documented), so: it's
    new when a tag's corners have moved by even a pixel. If nothing changes, carry on
    anyway after 0.1 s with no tags in view, or 0.2 s with the very same view."""
    global pose, last_view, last_time, blind_frames, cov
    while True:
        wait(10, MSEC)
        if controller.buttonB.pressing():
            raise Abort()
        # (no tags may come back as None; ids above 20 aren't on this field)
        objs = [o for o in vision.take_snapshot(AiVision.ALL_TAGS) or ()
                if o.id <= 20 and max(o.tag.x) - min(o.tag.x) > 2]
        view = [(o.id, tuple(o.tag.x), tuple(o.tag.y)) for o in objs]
        now = brain.timer.time(MSEC)
        if view != last_view or now - last_time >= (200 if view else 100):
            break
    if pose:
        predict((now - last_time) / 1000.0)
    last_view, last_time = view, now
    for i in [o.id for o in objs]:
        if i < 9 and tables[i] != OPEN:
            tables[i] = OPEN
            view_cache.clear()
            print("table %d is open (saw its tag)" % i)
    fix = locate(objs, pose, cov)
    seen_at.clear()
    if fix:
        pose, cov = fix
        blind_frames = 0
        note_hidden_tables([o.id for o in objs])
        a = math.radians(pose[2])
        cx, cy = cam_spot(pose[0], pose[1], a)
        for o in objs:
            if o.id < 9:
                ahead, left = tag_center(o, a)
                seen_at[o.id] = (cx + ahead * math.cos(a) - left * math.sin(a),
                                 cy + ahead * math.sin(a) + left * math.cos(a))
    else:
        blind_frames += 1
    return fix is not None


def tag_center(o, heading):
    """Where a table's tag is from the camera, going only by this one tag: (inches ahead,
    inches left). Its direction comes from where it is in the image, its distance from how
    wide it looks. (How far down the image it is also gives a distance, but that one is thrown
    off by a camera tilt that's measured a couple of degrees wrong; width isn't.)"""
    spots = []
    for k in range(4):
        b, drop = ray(o.tag.x[k], o.tag.y[k])
        d = (CAM_HEIGHT - TABLE_TAG_Z) / max(drop, 0.02)
        spots.append((d * math.cos(b), d * math.sin(b)))
    ahead, left = sum(p[0] for p in spots) / 4, sum(p[1] for p in spots) / 4
    far = math.sqrt(ahead * ahead + left * left)
    # how wide the corners look, across our line of sight, against how wide a 4.25" square
    # lying square to the field really is from this side
    across = [(p[1] * ahead - p[0] * left) / far for p in spots]
    sight = heading + math.atan2(left, ahead)
    k = 2 * TAG_HALF * (abs(math.cos(sight)) + abs(math.sin(sight))) / (max(across) - min(across))
    return ahead * k, left * k


def note_hidden_tables(seen):
    """A table whose tag should be clearly in view, but doesn't show for a few frames, has a
    meal covering it."""
    cx, cy = cam_spot(pose[0], pose[1], math.radians(pose[2]))
    for i in range(9):
        if tables[i] != UNKNOWN or i in seen:
            continue
        d = dist(cx, cy, *TABLES[i])
        side = wrap(angle_to(cx, cy, *TABLES[i]) - pose[2])
        if 20 < d < 32 and -28 < side < -10:
            hidden[i] += 1
            if hidden[i] >= 4:
                tables[i] = TAKEN
                print("table %d is taken (its tag is covered)" % i)


# ---------------------------------------------------------------- moving
boost = 0.0           # volts added to DEADBAND, learned when the robot won't budge (see stuck)
proven = 99.0         # the gentlest push (volts past the deadband) we've seen move the robot
pushes = 0            # times in a row we've pushed harder without it moving
asked = 0.0           # inches we've asked the drive for in total
trail = []            # (time, x, y, heading, direction, push, asked) at each fix since we set off


def drive(speed, spin):
    """speed: in/s forward. spin: deg/s counter-clockwise."""
    global last_cmd
    f, t = speed / DRIVE_GAIN, spin / TURN_GAIN  # volts past the deadband
    most = MAX_VOLTS - DEADBAND - boost
    if abs(f) + abs(t) > most:  # more than the motors have: slow down, keep the steering
        k = most / (abs(f) + abs(t))
        f, t, speed, spin = f * k, t * k, speed * k, spin * k
    last_cmd = (speed, spin)
    left_drive.spin(FORWARD, motor_volts(f - t), VOLT)
    right_drive.spin(FORWARD, motor_volts(f + t), VOLT)


def motor_volts(v):
    """The volts to send a wheel so it runs like `v` volts past its deadband."""
    return math.copysign(DEADBAND + boost + abs(v), v) if abs(v) > 0.02 else 0.0


def stop():
    global last_cmd
    last_cmd = (0.0, 0.0)
    del trail[:]
    left_drive.stop(BRAKE)
    right_drive.stop(BRAKE)


def turn_rate(err, moving=False):
    """Spin (deg/s) to fix a heading error in degrees: never so slow the motors stall.
    Steers twice as hard while driving along, so one wheel running faster than the other
    can't pull us off the line."""
    if abs(err) < 1.5:
        return 0.0
    return math.copysign(max(10.0, min(60.0, 1.5 * abs(err))), err) * (2 if moving else 1)


def stuck():
    """Call after each fix while driving. True if the camera says that over the last second
    we moved less than 40% of what we asked for: we're up against something.

    Unless it's the motors: a tired battery or thick carpet means they need more volts just
    to get going. So if we've never seen the robot move with a push this gentle, add 0.4 V
    to every command and try again (up to 4 times), and keep that once it does move. If it
    still won't move, it was an obstacle after all: take the extra volts back off."""
    global boost, proven, pushes, asked
    speed, spin = last_cmd
    now = brain.timer.time(MSEC)
    way = (sign(speed), sign(spin))
    if way == (0, 0) or (trail and trail[-1][4] != way):
        del trail[:]  # stopped or changed direction: start timing again
    if way == (0, 0):
        return False
    if trail:  # how far we've asked the drive to go (10 degrees of turning counts like 1")
        asked += (abs(speed) + abs(spin) / 10) * (now - trail[-1][0]) / 1000.0
    trail.append((now, pose[0], pose[1], pose[2], way, abs(speed) / DRIVE_GAIN + abs(spin) / TURN_GAIN, asked))
    if now - trail[0][0] < 1000:
        return False
    x0, y0, h0 = trail[0][1:4]
    push = max(t[5] for t in trail)  # the hardest we pushed in that second
    wanted = asked - trail[0][6]
    while len(trail) > 1 and now - trail[1][0] >= 1000:
        trail.pop(0)
    if dist(x0, y0, pose[0], pose[1]) + abs(wrap(pose[2] - h0)) / 10 > max(0.4, 0.4 * wanted):
        proven, pushes = min(proven, push), 0
        return False
    del trail[:]
    if push < proven - 0.1 and pushes < 4:
        pushes += 1
        boost += 0.4
        print("not moving: pushing %.1f V harder" % boost)
        return False
    boost -= 0.4 * pushes
    pushes = 0
    return True


def wait_for_fix(if_blind="stop", room=0.0, creep_after=0.0, patience=6):
    """Next camera frame that shows a tag. If none are in sight, depending on if_blind:
      "creep": keep driving straight, slowly, for about `room` inches
      "turn":  keep turning the way we're turning, for about `room` degrees, and then (if
               creep_after is set: we were turning onto a straight leg) creep that far along it
      "stop":  stop right away
    then stop, and search if tags still don't show for `patience` more frames.
    (Blind, the camera can't say how far we've gone, so these go by the clock. Turns count
    as 15% further than the clock says: stopping a turn early is the safe side.)"""
    fwd, turn = last_cmd
    start = brain.timer.time(MSEC)
    while not next_frame():
        so_far = (brain.timer.time(MSEC) - start) / 1000.0
        if if_blind == "creep" and fwd > 0 and so_far * CREEP < room:
            drive(CREEP, 0)
        elif if_blind == "turn" and turn and so_far * SPIN * 1.15 < room:
            drive(0, math.copysign(SPIN, turn))
        elif if_blind == "turn" and creep_after > 0:
            if_blind, fwd, room = "creep", CREEP, creep_after
            start = brain.timer.time(MSEC)
        else:
            stop()
            if blind_frames > patience:
                look_for_tags()  # returns once it has a fix
                return


def can_turn(by):
    """True if we can spin `by` degrees right here without hitting anything. (If the map
    says we're touching something already, our position must be a little off: go ahead.)"""
    x, y, h = pose
    return not pose_ok(x, y, h) or all(pose_ok(x, y, h + by * k / 12.0) for k in range(13))


def follow_leg(p, q, ahead=16, blind_cap=8):
    """Drive along the straight line p -> q, steering at a point `ahead` inches further down
    the line. Returns False if we can't safely turn onto it from where we are."""
    length = dist(p[0], p[1], q[0], q[1])
    ux, uy = (q[0] - p[0]) / length, (q[1] - p[1]) / length
    if_blind = "stop"
    settled = lined_up = False
    room = creep_after = 0.0
    while True:
        wait_for_fix(if_blind, room, creep_after)
        x, y, h = pose
        along = (x - p[0]) * ux + (y - p[1]) * uy
        left = length - along
        if left < 3:  # there, or close (we can turn anywhere in an aisle: inches don't matter)
            stop()
            return True
        room = min(left - 2, blind_cap)  # how far we may creep blind (blind, it drifts off line)
        err = wrap(angle_to(x, y, p[0] + (along + ahead) * ux, p[1] + (along + ahead) * uy) - h)
        if not lined_up and abs(err) > 30 and not settled:
            settle()  # about to turn in place: pin down where we are first
            settled = True
            if not can_turn(err):
                # A few inches off the crossing, the spin would clip a wall or table.
                print("too far off the crossing to turn here")
                return False
            continue
        lined_up = lined_up or abs(err) < 8  # finish big turns before driving off
        fwd = 0.0
        if lined_up and abs(err) < 25:
            fwd = min(17.0, 3 + 0.67 * left) * math.cos(math.radians(err))
        # The camera says we aren't moving (or turning): snagged on something.
        if stuck():
            back_up(2)
            lined_up = False
            continue
        drive(fwd, turn_rate(err, fwd > 0))
        # If the tags drop out: keep turning in place (a bit past the turn left to do), or keep
        # creeping (up to 2" from the end).
        if_blind = "turn" if fwd == 0 else "creep"
        creep_after = 0.0
        if fwd == 0:  # turning onto the leg: if that view is blind, carry on along it
            room, creep_after = abs(err), min(left - 2, blind_cap)


def settle(frames=3):
    """Stop and let a few camera frames average out."""
    stop()
    for _ in range(frames):
        wait_for_fix()


def back_up(inches):
    """Reverse straight back until the camera says we've moved this far (or we'd hit something)."""
    x0, y0 = pose[0], pose[1]
    for _ in range(30):
        a = math.radians(pose[2])
        if pose_ok(*pose) and not pose_ok(pose[0] - 1.5 * math.cos(a), pose[1] - 1.5 * math.sin(a), pose[2]):
            break
        drive(-3.3, 0)
        wait_for_fix()
        if dist(pose[0], pose[1], x0, y0) > inches or stuck():
            break
    stop()


def approach(tx, ty, stop_at):
    """Point at (tx, ty) and creep until the camera says we're stop_at inches from it.
    Stops early if the camera shows we've stopped moving (we're touching something)."""
    for attempt in range(4):
        if_blind, room, creep = "turn", 30, 0.0
        while True:
            wait_for_fix(if_blind, room, creep, patience=15)
            x, y, h = pose
            left = dist(x, y, tx, ty) - stop_at
            err = wrap(angle_to(x, y, tx, ty) - h)
            if abs(left) < 0.3 and abs(err) < 2:
                break
            fwd = 0.0
            # near the table the wheels only clear its corner if we come in straight
            if abs(err) < (10 if left > 6 else 4):
                fwd = clamp(math.copysign(1.3, left) + 0.83 * left, 9.0)
            if stuck():
                stop()
                print("touching the table")
                return
            drive(fwd, turn_rate(err))
            # If the tags drop out (our plate hides the table's own tag as we turn to it), finish
            # the turn and creep in to 3" short, then wait for a far tag to show.
            if fwd == 0:
                if_blind, room, creep = "turn", abs(err), max(0.0, left - 3)
            else:
                if_blind, room, creep = "creep", max(0.0, left - 3), 0.0
        # Hold still for a few frames (they average out) and check again.
        settle(5)
        left = dist(pose[0], pose[1], tx, ty) - stop_at
        if abs(left) < 0.3 and abs(wrap(angle_to(pose[0], pose[1], tx, ty) - pose[2])) < 2.5:
            return


def look_for_tags():
    """Lost: turn toward the nearest heading where the map says tags should be in view (and
    that we haven't tried yet), as long as the robot and plate won't hit anything on the way.
    If we moved blind we aren't sure exactly where we are, so the turn must be safe a bit
    before and after. If no turn is left, back up a little (the way we came is clear)."""
    print("lost sight of tags, turning to find some")
    tried = []
    while True:
        x, y, h = pose
        a = math.radians(h)
        m = math.sqrt(cov[0][0] * math.cos(a) ** 2 + cov[1][1] * math.sin(a) ** 2) + 1
        slop = math.degrees(math.sqrt(cov[2][2])) + 5
        # where we might be (a spot where we'd already be touching something can't be it)
        spots = [(x + f * m * math.cos(a), y + f * m * math.sin(a)) for f in (-1, 0, 1)]
        spots = [p for p in spots if pose_ok(p[0], p[1], h)] or [(x, y)]
        # the nearest safe turn that should show tags, or failing that the one showing the most
        turn, best = None, 0.2
        for d in [d * k for k in range(10, 190, 10) for d in (1, -1)]:
            n = tags_in_view(x, y, h + d, True)
            past = d + math.copysign(slop, d)  # we may turn this far before a tag shows
            if (n > best and all(abs(wrap(h + d - t)) > 15 for t in tried)
                    and all(pose_ok(sx, sy, h + past * f / 10) for sx, sy in spots for f in range(11))):
                turn, best = d, n
                if n >= 0.8:
                    break
        start = brain.timer.time(MSEC)
        if turn is None:
            if not all(pose_ok(sx - 5 * math.cos(a), sy - 5 * math.sin(a), h) for sx, sy in spots):
                break
            while (brain.timer.time(MSEC) - start) / 1000.0 * CREEP < 4:
                drive(-CREEP, 0)
                if next_frame():
                    stop()
                    return
            stop()
            tried = []
            continue
        tried.append(h + turn)
        while (brain.timer.time(MSEC) - start) / 1000.0 * SPIN * 1.15 < abs(turn) + 5:
            drive(0, math.copysign(SPIN, turn))
            if next_frame():
                stop()
                return
        stop()
    stop()  # nowhere safe to go: hold still until a tag shows up
    while not next_frame():
        pass


def pose_ok(x, y, h):
    """True if the robot and its plate fit here without touching anything.
    The round base (5.25" up) clears table tops but not walls or meals on tables; the wheels
    clear nothing. (The doorways are the gaps in the top and bottom walls between |x| = 42 and 66.)"""
    a = math.radians(h)
    c, s = math.cos(a), math.sin(a)
    if abs(y) > 95:
        return False  # (outside the room, stay by the doorway: the warming shelf is behind us)
    for k in range(16):
        b = k * math.pi / 8
        px, py = x + BASE_RADIUS * math.cos(b), y + BASE_RADIUS * math.sin(b)
        if abs(py) < 70 and (abs(px) > 65.5 or (abs(py) > 65.5 and abs(px) < 42.5)):
            return False  # (the walls are 4" thick: past y = 70 we're outside the room)
    for f, side in ((WHEEL_FRONT, WHEEL_SIDE), (0, WHEEL_SIDE), (-WHEEL_FRONT, WHEEL_SIDE), (-8.3, 1)):
        for side in (side, -side):
            px, py = x + f * c - side * s, y + f * s + side * c
            for tx, ty in TABLES:
                if abs(px - tx) < 6.5 and abs(py - ty) < 6.5:
                    return False
    px, py = x + CLAW_REACH * c, y + CLAW_REACH * s  # plate center; the plate is 10.4" wide
    for i in range(9):
        # a table that may have a meal on it: keep the base and plate off the meal
        if tables[i] != OPEN and (dist(x, y, *TABLES[i]) < BASE_RADIUS + 3.5
                                  or dist(px, py, *TABLES[i]) < 9):
            return False
    return abs(py) > 75 or (abs(px) < 60 and (abs(py) < 60 or 48 < abs(px)))


# ---------------------------------------------------------------- planning
view_cache = {}


def tags_in_view(x, y, h, hopeful=False):
    """Roughly how many tags the camera reads per frame from this pose (from the map): wall
    tags, plus tags of tables we've seen are open (hopeful: and half of the tables we haven't
    seen yet). Far or edge-on wall tags count partly, since the camera only catches them
    some of the time."""
    key = (round(x), round(y), round(h) % 360, hopeful)
    if key not in view_cache:
        cx, cy = cam_spot(x, y, math.radians(h))
        n = 0.0
        for i in range(9):
            # A flat table tag reads well from 18-34" away, unless our own plate and meal are
            # in the way: they cover the middle of the image and a bit left of it.
            d = dist(cx, cy, *TABLES[i])
            side = wrap(angle_to(cx, cy, *TABLES[i]) - h)
            if 18 < d < 34 and (-32 < side < -8 or 17 < side < 30):
                n += 0.9 if tables[i] == OPEN else 0.45 if hopeful and tables[i] == UNKNOWN else 0
        for tx, ty, nx, ny in WALL_TAGS.values():
            vx, vy, vz = cx - tx, cy - ty, CAM_HEIGHT - WALL_TAG_Z
            d = math.sqrt(vx * vx + vy * vy + vz * vz)
            facing = (vx * nx + vy * ny) / d          # 1 = looking straight at it
            side = wrap(angle_to(cx, cy, tx, ty) - h)  # left/right of center, degrees
            down = math.degrees(math.atan2(vz, math.sqrt(vx * vx + vy * vy)))
            # pixels per printed square: the tag's width shrinks as we see it more edge-on, its
            # height doesn't; tags toward the image edge look a bit bigger
            flat = math.sqrt(vx * vx + vy * vy)
            squares = FOCAL_PX * 0.85 / (d * math.cos(math.radians(side))) * min(1.0, (vx * nx + vy * ny) / flat + 0.25)
            if facing > 0.3 and abs(side) < 33 and -6 < down < 44:
                n += clamp(squares - 1.6, 1.0) if squares > 1.6 else 0
        view_cache[key] = n
    return view_cache[key]


def leg_cost(p, q):
    """Length of a straight leg, plus a penalty for each stretch where the camera is blind."""
    d = dist(p[0], p[1], q[0], q[1])
    h = angle_to(p[0], p[1], q[0], q[1])
    steps = int(d / 6) + 1
    blind = 0
    for k in range(steps):
        f = k / steps
        if tags_in_view(p[0] + f * (q[0] - p[0]), p[1] + f * (q[1] - p[1]), h) < 0.5:
            blind += 1
    return d + 10 * blind


def route(a, b):
    """Shortest path from crossing a to crossing b along the aisles, as a list of corner
    points (aisle crossings). Returns (points, cost). A 90 degree turn takes about as long
    as driving 30"."""
    best, best_cost = None, 1e9
    for k in AISLES:
        for path in ([a, (k, a[1]), (k, b[1]), b], [a, (a[0], k), (b[0], k), b]):
            pts = [a]
            for p in path[1:]:
                if p != pts[-1]:
                    pts.append(p)
            legs = [(q[0] - p[0], q[1] - p[1]) for p, q in zip(pts, pts[1:])]
            ok = all((p[0] == q[0] and p[0] in AISLES) or (p[1] == q[1] and p[1] in AISLES)
                     for p, q in zip(pts, pts[1:]))
            ok = ok and all(u[0] * v[0] + u[1] * v[1] >= 0 for u, v in zip(legs, legs[1:]))  # no U-turns
            # the plate sticks out ahead, so a leg can't end facing a wall it would touch
            ok = ok and all(abs(q[0] + CLAW_REACH * sign(u[0])) < 60 and abs(q[1] + CLAW_REACH * sign(u[1])) < 60
                            for q, u in zip(pts[1:], legs))
            if not ok:
                continue
            cost = sum(leg_cost(p, q) for p, q in zip(pts, pts[1:])) + 30 * (len(pts) - 2)
            if cost < best_cost:
                best, best_cost = pts, cost
    return best, best_cost


def sign(v):
    return (v > 0) - (v < 0)


def snap(v):
    return max(-EDGE, min(EDGE, v))


def plan(here):
    """Pick the cheapest way to deliver to a table that isn't known to be taken.

    The wheels can't get past a table's edge head-on (see the top of the file), so it
    delivers diagonally from one of the four aisle crossings around the table. A table we
    haven't seen yet gets checked from that crossing first (see glance).
    Returns (table, crossing, route points)."""
    best, best_cost = None, 1e9
    for i in range(9):
        if tables[i] == TAKEN:
            continue
        tx, ty = TABLES[i]
        for sx in (-1, 1):
            for sy in (-1, 1):
                c = (snap(tx + 18 * sx), snap(ty + 18 * sy))
                r, cost = route(here, c)
                if not r:
                    continue
                h = angle_to(c[0], c[1], tx, ty)
                u = math.radians(h)
                reach = CLAW_REACH + PLATE_SHORT
                # The camera must see wall tags well at the end, ideally 2+.
                seen = tags_in_view(tx - reach * math.cos(u), ty - reach * math.sin(u), h)
                cost += 25 * max(0, 2 - seen) + (400 if seen < 0.8 else 0)
                # a table we haven't seen may turn out to be taken: prefer tables we know are open
                cost += UNKNOWN_COST * (tables[i] == UNKNOWN)
                # turns are slow: count the first one (from where we face now) and the
                # last one (to face the table) too
                first = angle_to(r[0][0], r[0][1], r[1][0], r[1][1]) if len(r) > 1 else h
                last = angle_to(r[-2][0], r[-2][1], c[0], c[1]) if len(r) > 1 else pose[2]
                cost += 30 * (abs(wrap(first - pose[2])) + abs(wrap(h - last))) / 90
                if cost < best_cost:
                    best, best_cost = (i, c, r), cost
    return best


def follow(points):
    """Drive a route. Returns False if we couldn't turn onto one of its legs."""
    for k in range(len(points) - 1):
        if not follow_leg(points[k], points[k + 1]):
            return False
    stop()
    return True


def next_crossing(here):
    """The next aisle crossing straight ahead (along the aisle we're facing), or None."""
    a = math.radians(pose[2])
    dx, dy = round(math.cos(a)), round(math.sin(a))
    if dx and dy:
        return None
    k = 0 if dx else 1
    step = dx or dy
    ahead = [v for v in AISLES if (v - here[k]) * step > 0]
    if not ahead:
        return None
    v = min(ahead, key=lambda v: abs(v - here[k]))
    return (v, here[1]) if k == 0 else (here[0], v)


# ---------------------------------------------------------------- actions
def glance(i):
    """At the crossing next to table i: look at it until its tag has shown in 4 frames, and
    return where those put the table's center. A meal on the table covers the tag, so a
    tag we've never seen that stays hidden means the table is taken: this returns None.
    (Looking straight at it, our own plate and meal hide the tag, so look 20 degrees left.)

    Aiming for the center as seen from here, 25" away, rather than its spot on the map takes
    most of the sting out of a camera that's measured a bit wrong: a 5% error is 1" on this
    tag, but 4" on the wall tags across the room that the map position comes from."""
    tx, ty = TABLES[i]
    target = angle_to(pose[0], pose[1], tx, ty) + 20
    looks = frames = 0
    sights = []
    while len(sights) < 4:
        err = wrap(target - pose[2])
        drive(0, turn_rate(err))
        wait_for_fix("turn", abs(err))
        stuck()  # (so a robot that won't turn gets more volts)
        frames += 1
        if abs(wrap(target - pose[2])) < 4:
            if i in seen_at:
                sights.append(seen_at[i])
            else:
                looks += 1
        if (looks >= 6 or frames > 50) and tables[i] == OPEN:
            # We saw its tag on the way here but can't from this spot: go by the map.
            stop()
            return TABLES[i]
        if looks >= 6 or frames > 50:  # (if unsure, call it taken: a wrong delivery costs more)
            if tables[i] != TAKEN:
                print("table %d is taken (its tag is covered)" % i)
            tables[i] = TAKEN
        if tables[i] == TAKEN:
            stop()
            return None
    stop()
    return (sum(p[0] for p in sights) / 4, sum(p[1] for p in sights) / 4)


def deliver(i, tx, ty):
    """At a crossing next to table i, whose center is at (tx, ty): face it, creep in until
    the plate covers the tag, set the plate down, and back out. It only lets go once the
    camera says the plate is over the tag. Returns False, still holding the plate, if three
    tries don't get it there."""
    print("delivering to table %d" % i)
    for attempt in range(3):
        approach(tx, ty, CLAW_REACH + PLATE_SHORT)
        a = math.radians(pose[2])
        off = dist(pose[0] + CLAW_REACH * math.cos(a), pose[1] + CLAW_REACH * math.sin(a), tx, ty)
        print("plate is %.1f in from the center of table %d" % (off, i))
        if off < 1.5:  # (it covers the tag out to 2.2")
            # Lower onto the table (the table top stops it), let go. These two waits are for
            # the lift and claw to move; there's no lift sensor on this robot (a potentiometer
            # would fix that).
            lift.spin(REVERSE, 4, VOLT)
            wait(1200, MSEC)
            lift.stop(HOLD)
            claw.set_position(40, DEGREES)
            wait(400, MSEC)
            back_up(6)
            return True
        back_up(8)
    return False


def carry_on(here):
    """We're too far off this crossing to turn. Keep going straight to the next one (driving
    the aisle line puts us back on it) and plan again from there. Returns where we end up."""
    nxt = next_crossing(here)
    if nxt and dist(nxt[0], nxt[1], pose[0], pose[1]) > 6:
        follow([here, nxt])
        return nxt
    back_up(6)
    return here


def first_fix():
    """The driver lines us up facing in, just outside a doorway, where turning in place is
    safe. If no tag is in view, look left and right (30 degrees each way) until one is.
    As a last resort creep straight in the way the driver pointed us, about 30" (to the
    first aisle crossing), and look left and right again there. Still nothing: hold still.
    A tag has to stay in view for 3 frames (stopped) to count: a single glimpse of a tag
    that's side-on to us gives a poor position."""
    global turned

    def good_look():
        if not next_frame():
            return False
        stop()
        return next_frame() and next_frame()

    for creep in (0, 30):
        start = brain.timer.time(MSEC)
        while (brain.timer.time(MSEC) - start) / 1000.0 * CREEP < creep:
            drive(CREEP, 0)
            if good_look():
                return
        stop()
        for turn in (0, 30, -60, 30):
            start, was = brain.timer.time(MSEC), turned
            while True:
                swept = (brain.timer.time(MSEC) - start) / 1000.0 * SPIN
                if turn and swept * 1.15 >= abs(turn):
                    break
                turned = was + sign(turn) * swept
                if good_look():
                    return
                if turn == 0 and blind_frames >= 3:
                    break
                drive(0, sign(turn) * SPIN)
            stop()
    print("can't see any tags: waiting (press B to stop)")
    while not next_frame():
        pass


def main():
    claw.set_position(-30, DEGREES)
    while not controller.buttonA.pressing():
        wait(20, MSEC)
    print("auto start")
    first_fix()
    # Go in through whichever doorway we're at.
    here = (EDGE if pose[0] > 0 else -EDGE, EDGE if pose[1] > 0 else -EDGE)
    print("starting at (%.0f, %.0f), heading %.0f" % (pose[0], pose[1], pose[2]))
    # The driver lined us up, so roll straight in and ease onto the aisle line.
    # (The doorway is 24" wide and the base 18": stay on its center line, x = +/-54.)
    door_x = 54 if here[0] > 0 else -54
    if not follow_leg((door_x, pose[1]), (door_x, here[1]), ahead=20, blind_cap=30):
        here = carry_on(here)
    while True:
        step = plan(here)
        if step is None:
            print("no open tables left")
            return
        i, c, path = step
        print("plan: table %d from crossing (%d, %d), route %s" % (i, c[0], c[1], path))
        if len(path) == 1:  # we're at the crossing next to the table
            center = glance(i)
            if center:
                if deliver(i, center[0], center[1]):
                    print("done")
                    return
                print("couldn't get the plate onto table %d: trying another" % i)
                tables[i] = TAKEN
            continue
        # Drive to the next crossing, then plan again with whatever we've seen.
        nxt = path[1]
        axis = 0 if nxt[1] == here[1] else 1
        between = [v for v in AISLES if min(here[axis], nxt[axis]) < v < max(here[axis], nxt[axis])]
        if between:
            v = min(between, key=lambda v: abs(v - here[axis]))
            nxt = (v, here[1]) if axis == 0 else (here[0], v)
        if not follow([here, nxt]):
            here = carry_on(here)
        else:
            here = nxt


try:
    main()
except Abort:
    print("stopped: the driver pressed B")
stop()
lift.stop(HOLD)
