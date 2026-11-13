"""Emulates what the VEX AI Vision sensor reports for AprilTags.

It projects each tag's real corners into the sensor's 320x240 image (pinhole model),
then decides whether the sensor would detect it this frame and adds pixel noise.

What we output per tag matches VEX's own AiVisionObject (V5 Python SDK stub):
  id, type, originX, originY, centerX, centerY, width, height, angle, area, exists, score,
  classname, and tag.x / tag.y (the 4 corner points).
Things VEX doesn't document (corner order, angle direction) are marked UNVERIFIED below.
"""
import math

from . import field
from .field import add, sub, scale, dot, cross, norm

TAG_OBJECT = 8  # AiVision.TAG_OBJECT


def camera_pose(x, y, heading_deg, cam):
    """Camera position and its forward / right / down unit vectors in world coords."""
    h = math.radians(heading_deg)
    pos = (x + cam["forward"] * math.cos(h) - cam["left"] * math.sin(h),
           y + cam["forward"] * math.sin(h) + cam["left"] * math.cos(h),
           cam["height"])
    yaw = h + math.radians(cam["yaw_left"])
    pitch = math.radians(cam["pitch_down"])
    fwd = (math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), -math.sin(pitch))
    right = (math.sin(yaw), -math.cos(yaw), 0.0)
    down = cross(fwd, right)
    return pos, fwd, right, down


def project(p, pose, cam):
    """World point -> (u, v) pixel coords, or None if it is behind the camera (or far off to the side)."""
    pos, fwd, right, down = pose
    v = sub(p, pos)
    depth = dot(v, fwd)
    if depth < 0.5:
        return None
    xn, yn = dot(v, right) / depth, dot(v, down) / depth
    r2 = xn * xn + yn * yn
    if 1 + 3 * cam["distortion_k1"] * r2 <= 0:
        return None  # so far off to the side that this lens formula would fold it back into view
    k = 1 + cam["distortion_k1"] * r2
    f = cam["focal_px"]
    return (cam["image_width"] / 2 + f * xn * k, cam["image_height"] / 2 + f * yn * k)


def segment_hits_box(a, b, box):
    """True if the segment a->b passes through the box (touching the far end doesn't count)."""
    t0, t1 = 0.0, 1.0
    for k in range(3):
        d = b[k] - a[k]
        lo, hi = box[k], box[k + 3]
        if abs(d) < 1e-12:
            if a[k] <= lo or a[k] >= hi:
                return False
            continue
        ta, tb = (lo - a[k]) / d, (hi - a[k]) / d
        if ta > tb:
            ta, tb = tb, ta
        t0, t1 = max(t0, ta), min(t1, tb)
        if t0 >= t1:
            return False
    return t0 < 1 - 1e-6 and t1 > 1e-6


def segment_hits_cylinder(a, b, cx, cy, r, z0, z1):
    """True if segment a->b passes through an upright cylinder."""
    dz = b[2] - a[2]
    if abs(dz) < 1e-12:
        if not z0 < a[2] < z1:
            return False
        t0, t1 = 0.0, 1.0
    else:
        ta, tb = (z0 - a[2]) / dz, (z1 - a[2]) / dz
        t0, t1 = max(0.0, min(ta, tb)), min(1.0, max(ta, tb))
        if t0 >= t1:
            return False
    # Closest 2D approach to the axis within [t0, t1].
    dx, dy = b[0] - a[0], b[1] - a[1]
    ox, oy = a[0] - cx, a[1] - cy
    dd = dx * dx + dy * dy
    t = t0 if dd < 1e-12 else min(t1, max(t0, -(ox * dx + oy * dy) / dd))
    px, py = ox + dx * t, oy + dy * t
    return px * px + py * py < r * r


def blocker(a, b, cylinders):
    for box in field.BOXES:
        if segment_hits_box(a, b, box):
            return box[6]
    for cyl in cylinders:
        if segment_hits_cylinder(a, b, *cyl[:5]):
            return cyl[5]
    return None


def capture(pose_now, pose_before, cylinders, cam, rng):
    """One camera frame. Returns (detections, rejected) where rejected explains each miss.

    pose_now / pose_before: (x, y, heading) at capture and at capture - exposure (for blur).
    cylinders: movable things that can block the view, (cx, cy, r, z0, z1, name).
    """
    cp = camera_pose(*pose_now, cam)
    cp_before = camera_pose(*pose_before, cam)
    w, h, margin = cam["image_width"], cam["image_height"], cam["edge_margin_px"]
    detections, rejected = [], []

    for spot, (center, normal, _) in field.TAGS.items():
        tag_id = field.stuck_on.get(spot, spot)  # the tag at this spot (the same id, on a field built to the map)
        to_cam = sub(cp[0], center)
        dist = norm(to_cam)
        facing = dot(to_cam, normal) / dist
        if facing <= 0:
            continue  # looking at the back of the tag

        # The detector needs the whole printed pattern (9 modules) inside the image.
        outer = [project(p, cp, cam) for p in field.tag_corners(spot, field.TAG_FULL_SIZE)]
        if any(p is None for p in outer):
            continue  # behind the camera
        if any(u < margin or u > w - margin or v < margin or v > h - margin for u, v in outer):
            if any(0 <= u <= w and 0 <= v <= h for u, v in outer):
                rejected.append((tag_id, "partly out of frame"))
            continue
        us, vs = [p[0] for p in outer], [p[1] for p in outer]
        if any(min(us) < m[2] and max(us) > m[0] and min(vs) < m[3] and max(vs) > m[1]
               for m in cam.get("self_mask", ())):
            rejected.append((tag_id, "blocked by your claw arm"))
            continue
        limit = cam["max_view_angle_flat" if normal[2] > 0.9 else "max_view_angle"]
        if math.degrees(math.acos(min(1.0, facing))) > limit:
            rejected.append((tag_id, "too edge-on"))
            continue

        quad = [project(p, cp, cam) for p in field.tag_corners(spot)]
        module = min(math.dist(quad[i], quad[(i + 1) % 4]) for i in range(4)) / 5
        p_size = clamp((module - cam["min_module_px"]) / (cam["good_module_px"] - cam["min_module_px"]))
        if p_size == 0:
            rejected.append((tag_id, f"too small ({module:.1f} px squares)"))
            continue

        before = project(center, cp_before, cam)
        blur = math.dist(project(center, cp, cam), before) if before else 0.0
        p_blur = clamp((1.5 * module - blur) / module)
        if p_blur == 0:
            rejected.append((tag_id, f"motion blur ({blur:.1f} px)"))
            continue

        hit = None
        for p in field.tag_corners(spot, field.TAG_FULL_SIZE) + [center]:
            hit = blocker(cp[0], add(p, scale(normal, 0.02)), cylinders)
            if hit:
                break
        if hit:
            rejected.append((tag_id, f"blocked by {hit}"))
            continue

        if rng.random() >= p_size * p_blur * (1 - cam["dropout"]):
            rejected.append((tag_id, "missed this frame (marginal)" if p_size * p_blur < 1 else "random dropout"))
            continue

        sigma = cam["corner_noise_px"] + 0.3 * blur
        corners = [(round(u + rng.gauss(0, sigma)), round(v + rng.gauss(0, sigma))) for u, v in quad]
        detections.append(make_object(tag_id, corners, w, h, dist))

    detections.sort(key=lambda o: o["width"], reverse=True)
    return detections, rejected


def make_object(tag_id, corners, w, h, dist):
    xs = [min(w, max(0, c[0])) for c in corners]
    ys = [min(h, max(0, c[1])) for c in corners]
    ox, oy = min(xs), min(ys)
    width, height = max(1, max(xs) - ox), max(1, max(ys) - oy)
    # UNVERIFIED: angle = in-image rotation of the tag's top edge, 0 = upright, clockwise positive.
    up_x = (xs[0] + xs[1] - xs[2] - xs[3]) / 2
    up_y = (ys[0] + ys[1] - ys[2] - ys[3]) / 2
    angle = round(math.degrees(math.atan2(up_x, -up_y))) % 360
    return {
        "id": tag_id, "type": TAG_OBJECT, "exists": True,
        "originX": ox, "originY": oy, "width": width, "height": height,
        "centerX": ox + width // 2, "centerY": oy + height // 2,
        "angle": angle, "area": width * height, "score": 0, "classname": "",
        # UNVERIFIED corner order: top-left, top-right, bottom-right, bottom-left of the printed tag.
        "tag_x": tuple(xs), "tag_y": tuple(ys),
        "_true_distance": round(dist, 2),  # sim-only debug value; the real sensor has no distance
    }


def clamp(v, lo=0.0, hi=1.0):
    return max(lo, min(hi, v))
