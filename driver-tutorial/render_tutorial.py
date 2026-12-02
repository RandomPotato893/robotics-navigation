#!/usr/bin/env python3
"""
Hand-animated VEX V5 Driver Tutorial Video Generator (v2: Narrated & Jargon-Free)
Renders:
  - driver_tutorial.mp4       (1920x1080 @ 30fps, H.264 + Kokoro neural voiceover + haptic SFX)
  - controller_cheatsheet.png (1920x1080 printable pit-table quick reference)

Usage:
  python3 driver-tutorial/render_tutorial.py --preview --manifest <voice_manifest.json>
  python3 driver-tutorial/render_tutorial.py --manifest <voice_manifest.json>
"""

import argparse
import json
import math
import os
import struct
import subprocess
import sys
import wave
from concurrent.futures import ProcessPoolExecutor
import cairo

# ---------------------------------------------------------------------------
# Canvas & Defaults
# ---------------------------------------------------------------------------
W, H = 1920, 1080
FPS = 30

# Default scene timings (overridden automatically when --manifest is passed)
DEFAULT_SCENES = [
    ("intro",    8.7),
    ("drive",   16.4),
    ("claw",    21.5),
    ("pulley",  26.6),
    ("tuning",  20.0),
    ("reverse", 19.0),
    ("tank",    33.3),
    ("auto",    27.1),
    ("summary", 11.1),
]

# Global timeline state loaded before rendering
TIMELINE = []        # list of dicts: {scene, start, duration, end, beats:[...]}
TOTAL_DURATION = 0.0
TOTAL_FRAMES = 0
MANIFEST_PATH = None

# Palette
BG_DARK   = (0.051, 0.067, 0.090)   # #0D1117
CARD_BG   = (0.082, 0.106, 0.145)   # #151B25
CARD_BDR  = (0.180, 0.224, 0.294)   # #2E394B
TEXT_PRI  = (0.973, 0.980, 0.988)   # #F8FAFC
TEXT_SEC  = (0.580, 0.639, 0.722)   # #94A3B8
TEXT_MUT  = (0.350, 0.410, 0.500)

CYAN      = (0.220, 0.741, 0.973)   # #38BDF8  Drive / Modes
AMBER     = (0.961, 0.620, 0.043)   # #F59E0B  Claw Arm & Grabber
EMERALD   = (0.063, 0.725, 0.506)   # #10B981  Plate Lift & Holder
VIOLET    = (0.655, 0.545, 0.980)   # #A78BFA  Speed & Straight Driving
MAGENTA   = (0.753, 0.518, 0.988)   # #C084FC  Tank Mode
CORAL     = (0.957, 0.247, 0.369)   # #F43F5E  Auto Drive / Stop
VEX_RED   = (0.898, 0.224, 0.208)   # #E53935

FONT_DISPLAY = "Space Grotesk"
FONT_SANS    = "IBM Plex Sans"
FONT_MONO    = "IBM Plex Mono"


def init_timeline(manifest_path=None):
    global TIMELINE, TOTAL_DURATION, TOTAL_FRAMES, MANIFEST_PATH
    MANIFEST_PATH = manifest_path
    if manifest_path and os.path.exists(manifest_path):
        with open(manifest_path, "r") as f:
            data = json.load(f)
        TIMELINE = data["scenes"]
        TOTAL_DURATION = float(data["totalDuration"])
    else:
        TIMELINE = []
        cur = 0.0
        for name, dur in DEFAULT_SCENES:
            TIMELINE.append({
                "scene": name,
                "start": cur,
                "duration": dur,
                "end": cur + dur,
                "beats": [],
            })
            cur += dur
        TOTAL_DURATION = cur
    TOTAL_FRAMES = int(round(TOTAL_DURATION * FPS))


# ---------------------------------------------------------------------------
# Easing & Math Helpers
# ---------------------------------------------------------------------------
def clamp(v, lo=0.0, hi=1.0):
    return max(lo, min(hi, v))


def lerp(a, b, t):
    return a + (b - a) * t


def ease_in_out(t):
    t = clamp(t)
    return t * t * (3.0 - 2.0 * t)


def ease_out_cubic(t):
    t = clamp(t)
    return 1.0 - (1.0 - t) ** 3


def pulse(t, t0, t1, ramp=0.22):
    if t < t0 or t > t1:
        return 0.0
    a = ease_in_out((t - t0) / max(ramp, 1e-4))
    b = ease_in_out((t1 - t) / max(ramp, 1e-4))
    return min(a, b)


def seg(t, t0, t1):
    if t1 <= t0:
        return 1.0 if t >= t0 else 0.0
    return clamp((t - t0) / (t1 - t0))


def rumble_envelope(t, start, pattern):
    cur = start
    for ch in pattern:
        dur = 0.34 if ch == "-" else 0.14
        if cur <= t <= cur + dur:
            return 1.0
        cur += dur + 0.11
    return 0.0


def beat_span(scene_meta, idx, fallback):
    beats = scene_meta.get("beats", [])
    if idx < len(beats):
        return float(beats[idx]["localStart"]), float(beats[idx]["localEnd"])
    return fallback


# ---------------------------------------------------------------------------
# Cairo Drawing Primitives
# ---------------------------------------------------------------------------
def rounded_rect(ctx, x, y, w, h, r):
    r = min(r, w / 2.0, h / 2.0)
    ctx.new_sub_path()
    ctx.arc(x + w - r, y + r, r, -math.pi / 2, 0)
    ctx.arc(x + w - r, y + h - r, r, 0, math.pi / 2)
    ctx.arc(x + r, y + h - r, r, math.pi / 2, math.pi)
    ctx.arc(x + r, y + r, r, math.pi, 3 * math.pi / 2)
    ctx.close_path()


def set_font(ctx, family, size, bold=False):
    weight = cairo.FONT_WEIGHT_BOLD if bold else cairo.FONT_WEIGHT_NORMAL
    ctx.select_font_face(family, cairo.FONT_SLANT_NORMAL, weight)
    ctx.set_font_size(size)


def draw_text(ctx, text, x, y, family=FONT_SANS, size=20, bold=False,
              color=TEXT_PRI, alpha=1.0, align="left", valign="baseline"):
    set_font(ctx, family, size, bold)
    ext = ctx.text_extents(text)
    tx = x
    if align == "center":
        tx = x - (ext.width / 2.0 + ext.x_bearing)
    elif align == "right":
        tx = x - (ext.width + ext.x_bearing)
    ty = y
    if valign == "middle":
        ty = y - (ext.height / 2.0 + ext.y_bearing)
    elif valign == "top":
        ty = y - ext.y_bearing
    ctx.set_source_rgba(color[0], color[1], color[2], alpha)
    ctx.move_to(tx, ty)
    ctx.show_text(text)
    return ext.width


def draw_pill(ctx, text, x, y, bg_color, text_color=TEXT_PRI, size=16,
              bold=True, pad_x=14, pad_y=7, alpha=1.0, border=None,
              family=FONT_SANS, align="left"):
    set_font(ctx, family, size, bold)
    ext = ctx.text_extents(text)
    pw = ext.width + pad_x * 2
    ph = size + pad_y * 2
    px = x if align == "left" else (x - pw / 2.0 if align == "center" else x - pw)
    py = y - ph / 2.0
    rounded_rect(ctx, px, py, pw, ph, ph / 2.0)
    ctx.set_source_rgba(bg_color[0], bg_color[1], bg_color[2], alpha)
    ctx.fill()
    if border is not None:
        rounded_rect(ctx, px, py, pw, ph, ph / 2.0)
        ctx.set_source_rgba(border[0], border[1], border[2], alpha)
        ctx.set_line_width(1.6)
        ctx.stroke()
    draw_text(ctx, text, px + pw / 2.0, y, family=family, size=size, bold=bold,
              color=text_color, alpha=alpha, align="center", valign="middle")
    return pw, ph


def draw_keycap(ctx, label, x, y, w, h, color, active=False, alpha=1.0, font_size=16):
    rounded_rect(ctx, x, y, w, h, 9)
    if active:
        ctx.set_source_rgba(color[0], color[1], color[2], 0.28 * alpha)
    else:
        ctx.set_source_rgba(color[0], color[1], color[2], 0.14 * alpha)
    ctx.fill()
    rounded_rect(ctx, x, y, w, h, 9)
    ctx.set_source_rgba(color[0], color[1], color[2], (0.95 if active else 0.65) * alpha)
    ctx.set_line_width(2.0)
    ctx.stroke()
    draw_text(ctx, label, x + w / 2.0, y + h / 2.0, family=FONT_MONO,
              size=font_size, bold=True, color=TEXT_PRI, alpha=alpha,
              align="center", valign="middle")


def draw_background(ctx, accent=CYAN, spot_cx=590, spot_cy=600):
    ctx.set_source_rgb(*BG_DARK)
    ctx.paint()

    pat = cairo.RadialGradient(spot_cx, spot_cy, 40, spot_cx, spot_cy, 620)
    pat.add_color_stop_rgba(0, accent[0], accent[1], accent[2], 0.11)
    pat.add_color_stop_rgba(0.6, accent[0], accent[1], accent[2], 0.03)
    pat.add_color_stop_rgba(1, 0, 0, 0, 0.0)
    ctx.set_source(pat)
    ctx.paint()

    ctx.set_source_rgba(1, 1, 1, 0.035)
    for gx in range(32, W, 44):
        for gy in range(124, H - 16, 44):
            ctx.arc(gx, gy, 1.3, 0, 2 * math.pi)
            ctx.fill()


def draw_top_bar(ctx, scene_idx, chapter_tag, title, accent, mode_label, mode_color, global_t):
    seg_gap = 6
    total_w = W - 112
    x0 = 56
    for i, sc in enumerate(TIMELINE):
        dur = sc["duration"]
        sw = total_w * (dur / TOTAL_DURATION) - seg_gap
        prog = clamp((global_t - sc["start"]) / max(dur, 1e-4))
        rounded_rect(ctx, x0, 12, sw, 5, 2.5)
        ctx.set_source_rgba(1, 1, 1, 0.10)
        ctx.fill()
        if prog > 0:
            rounded_rect(ctx, x0, 12, max(5, sw * prog), 5, 2.5)
            c = accent if i == scene_idx else (0.45, 0.55, 0.68)
            ctx.set_source_rgba(c[0], c[1], c[2], 0.95 if i == scene_idx else 0.55)
            ctx.fill()
        x0 += sw + seg_gap

    pw, _ = draw_pill(ctx, chapter_tag, 56, 66,
                      (accent[0] * 0.22, accent[1] * 0.22, accent[2] * 0.28),
                      text_color=accent, size=17, bold=True, pad_x=16, pad_y=8,
                      border=accent, family=FONT_MONO)

    draw_text(ctx, title, 56 + pw + 22, 67, family=FONT_DISPLAY, size=36,
              bold=True, color=TEXT_PRI, valign="middle")

    draw_pill(ctx, mode_label, W - 56, 66,
              (mode_color[0] * 0.18, mode_color[1] * 0.18, mode_color[2] * 0.24),
              text_color=mode_color, size=17, bold=True, pad_x=18, pad_y=8,
              border=mode_color, family=FONT_MONO, align="right")

    ctx.set_source_rgba(1, 1, 1, 0.09)
    ctx.set_line_width(1.2)
    ctx.move_to(56, 108)
    ctx.line_to(W - 56, 108)
    ctx.stroke()


# ---------------------------------------------------------------------------
# VEX V5 Controller State & Renderer
# ---------------------------------------------------------------------------
class ControllerState:
    def __init__(self):
        self.lstick = (0.0, 0.0)
        self.rstick = (0.0, 0.0)
        self.highlights = {}
        self.pressed = set()
        self.hold_ring = None
        self.lcd = ["FWD Max:100%", "Trim: L 10%", "Claw:H100%"]
        self.rumble = 0.0
        self.rumble_label = ""
        self.rumble_color = CYAN


CTRL_ANCHORS = {
    "L2":     (-218, -258),
    "L1":     (-218, -206),
    "R2":     ( 218, -258),
    "R1":     ( 218, -206),
    "LSTICK": (-228,  -56),
    "RSTICK": ( 228,  -56),
    "SCREEN": (   0, -104),
    "UP":     (-144,   28),
    "DOWN":   (-144,  102),
    "LEFT":   (-181,   65),
    "RIGHT":  (-107,   65),
    "X":      ( 144,   28),
    "B":      ( 144,  102),
    "Y":      ( 107,   65),
    "A":      ( 181,   65),
}


def ctrl_to_screen(anchor_id, cx, cy, scale=1.0):
    ax, ay = CTRL_ANCHORS[anchor_id]
    return cx + ax * scale, cy + ay * scale


def draw_vex_controller(ctx, cx, cy, scale, state: ControllerState, t=0.0):
    ctx.save()

    rx, ry = 0.0, 0.0
    if state.rumble > 0.01:
        rx = math.sin(t * 95.0) * 6.5 * state.rumble
        ry = math.cos(t * 118.0) * 3.0 * state.rumble
    ctx.translate(cx + rx, cy + ry)
    ctx.scale(scale, scale)

    # Rumble waves off handles
    if state.rumble > 0.01:
        rc = state.rumble_color
        for side in (-1, 1):
            for ring in range(3):
                phase = (t * 4.5 + ring * 0.33) % 1.0
                alpha = (1.0 - phase) * 0.75 * state.rumble
                rad = 55 + phase * 65
                ctx.save()
                ctx.translate(side * 338, 90)
                ctx.set_source_rgba(rc[0], rc[1], rc[2], alpha)
                ctx.set_line_width(4.0 * (1.0 - phase * 0.5))
                if side == -1:
                    ctx.arc(0, 0, rad, math.pi * 0.68, math.pi * 1.32)
                else:
                    ctx.arc(0, 0, rad, -math.pi * 0.32, math.pi * 0.32)
                ctx.stroke()
                ctx.restore()

    # Top Shoulder Bumpers
    bumpers = [
        ("L2", -218, -258, 128, 38, "L2"),
        ("L1", -218, -206, 140, 40, "L1"),
        ("R2",  218, -258, 128, 38, "R2"),
        ("R1",  218, -206, 140, 40, "R1"),
    ]
    for bid, bx, by, bw, bh, lbl in bumpers:
        is_pressed = bid in state.pressed
        hl = state.highlights.get(bid)
        dy = 5 if is_pressed else 0
        x0, y0 = bx - bw / 2.0, by - bh / 2.0 + dy

        if hl:
            hc, hi = hl
            for g in (14, 7):
                rounded_rect(ctx, x0 - g / 2, y0 - g / 2, bw + g, bh + g, 12 + g / 2)
                ctx.set_source_rgba(hc[0], hc[1], hc[2], 0.22 * hi)
                ctx.fill()

        rounded_rect(ctx, x0, y0, bw, bh, 11)
        if hl:
            hc, hi = hl
            base = (lerp(0.28, hc[0], 0.55 * hi),
                    lerp(0.32, hc[1], 0.55 * hi),
                    lerp(0.37, hc[2], 0.55 * hi))
            ctx.set_source_rgb(*base)
        else:
            ctx.set_source_rgb(0.27, 0.30, 0.35) if bid in ("L1", "R1") else ctx.set_source_rgb(0.21, 0.24, 0.29)
        ctx.fill()

        rounded_rect(ctx, x0, y0, bw, bh, 11)
        if hl:
            hc, hi = hl
            ctx.set_source_rgba(hc[0], hc[1], hc[2], 0.95 * hi)
            ctx.set_line_width(2.8)
        else:
            ctx.set_source_rgba(0.55, 0.60, 0.68, 0.35)
            ctx.set_line_width(1.6)
        ctx.stroke()

        draw_text(ctx, lbl, bx, by + dy, family=FONT_MONO, size=18, bold=True,
                  color=TEXT_PRI if (hl or is_pressed) else (0.82, 0.86, 0.92),
                  align="center", valign="middle")

        if state.hold_ring and state.hold_ring[0] == bid:
            _, prog, rc = state.hold_ring
            rounded_rect(ctx, x0 + 6, y0 + bh - 8, (bw - 12) * prog, 5, 2.5)
            ctx.set_source_rgba(rc[0], rc[1], rc[2], 1.0)
            ctx.fill()

    draw_text(ctx, "LOWER", 0, -258, family=FONT_MONO, size=12, bold=True,
              color=TEXT_MUT, alpha=0.85, align="center", valign="middle")
    draw_text(ctx, "UPPER", 0, -206, family=FONT_MONO, size=12, bold=True,
              color=TEXT_MUT, alpha=0.85, align="center", valign="middle")
    ctx.set_source_rgba(0.45, 0.52, 0.62, 0.22)
    ctx.set_line_width(1.2)
    for yy in (-258, -206):
        ctx.move_to(-140, yy); ctx.line_to(-38, yy)
        ctx.move_to(38, yy); ctx.line_to(140, yy)
        ctx.stroke()

    # Controller Outer Silhouette
    def trace_body():
        ctx.new_path()
        ctx.move_to(0, -186)
        ctx.curve_to(140, -186, 255, -184, 316, -138)
        ctx.curve_to(368, -98, 376, 15, 368, 128)
        ctx.curve_to(362, 212, 326, 248, 276, 244)
        ctx.curve_to(224, 240, 206, 178, 156, 148)
        ctx.curve_to(108, 122, 58, 124, 0, 124)
        ctx.curve_to(-58, 124, -108, 122, -156, 148)
        ctx.curve_to(-206, 178, -224, 240, -276, 244)
        ctx.curve_to(-326, 248, -362, 212, -368, 128)
        ctx.curve_to(-376, 15, -368, -98, -316, -138)
        ctx.curve_to(-255, -184, -140, -186, 0, -186)
        ctx.close_path()

    ctx.save()
    ctx.translate(0, 18)
    trace_body()
    ctx.set_source_rgba(0, 0, 0, 0.48)
    ctx.fill()
    ctx.restore()

    trace_body()
    grad = cairo.LinearGradient(0, -190, 0, 250)
    grad.add_color_stop_rgb(0.0, 0.19, 0.22, 0.27)
    grad.add_color_stop_rgb(0.55, 0.13, 0.15, 0.19)
    grad.add_color_stop_rgb(1.0, 0.09, 0.11, 0.14)
    ctx.set_source(grad)
    ctx.fill()

    trace_body()
    ctx.set_source_rgba(0.58, 0.66, 0.78, 0.25)
    ctx.set_line_width(2.4)
    ctx.stroke()

    for side in (-1, 1):
        ctx.save()
        ctx.new_path()
        ctx.move_to(side * 334, -40)
        ctx.curve_to(side * 364, 15, side * 364, 120, side * 348, 186)
        ctx.curve_to(side * 334, 218, side * 308, 232, side * 282, 228)
        ctx.curve_to(side * 302, 182, side * 318, 92, side * 316, 10)
        ctx.close_path()
        ctx.set_source_rgba(0.06, 0.07, 0.09, 0.65)
        ctx.fill()
        ctx.restore()

    # Inner Grey Faceplate
    ctx.new_path()
    ctx.move_to(0, -172)
    ctx.curve_to(125, -172, 222, -162, 266, -124)
    ctx.curve_to(306, -90, 304, 18, 254, 84)
    ctx.curve_to(216, 126, 134, 114, 0, 114)
    ctx.curve_to(-134, 114, -216, 126, -254, 84)
    ctx.curve_to(-304, 18, -306, -90, -266, -124)
    ctx.curve_to(-222, -162, -125, -172, 0, -172)
    ctx.close_path()
    fp_grad = cairo.LinearGradient(0, -172, 0, 118)
    fp_grad.add_color_stop_rgb(0.0, 0.27, 0.31, 0.36)
    fp_grad.add_color_stop_rgb(1.0, 0.20, 0.23, 0.28)
    ctx.set_source(fp_grad)
    ctx.fill()
    ctx.set_source_rgba(1, 1, 1, 0.09)
    ctx.set_line_width(1.6)
    ctx.stroke()

    # Center Monochrome LCD Screen
    sx, sy, sw, sh = -104, -158, 208, 108
    if "SCREEN" in state.highlights:
        hc, hi = state.highlights["SCREEN"]
        rounded_rect(ctx, sx - 8, sy - 8, sw + 16, sh + 16, 14)
        ctx.set_source_rgba(hc[0], hc[1], hc[2], 0.30 * hi)
        ctx.fill()

    rounded_rect(ctx, sx - 5, sy - 5, sw + 10, sh + 10, 11)
    ctx.set_source_rgb(0.09, 0.11, 0.14)
    ctx.fill()

    rounded_rect(ctx, sx, sy, sw, sh, 7)
    lcd_grad = cairo.LinearGradient(0, sy, 0, sy + sh)
    lcd_grad.add_color_stop_rgb(0.0, 0.62, 0.73, 0.67)
    lcd_grad.add_color_stop_rgb(1.0, 0.55, 0.66, 0.60)
    ctx.set_source(lcd_grad)
    ctx.fill()

    rounded_rect(ctx, sx, sy, sw, sh, 7)
    ctx.set_source_rgba(0.08, 0.14, 0.10, 0.45)
    ctx.set_line_width(2.0)
    ctx.stroke()

    for idx, line in enumerate(state.lcd[:3]):
        ly = sy + 28 + idx * 30
        draw_text(ctx, line, sx + 10, ly, family=FONT_MONO, size=15.0, bold=True,
                  color=(0.07, 0.14, 0.10), align="left", valign="middle")

    # VEX Logo & Center Power Button
    draw_text(ctx, "VEX", 0, -16, family=FONT_DISPLAY, size=28, bold=True,
              color=VEX_RED, alpha=0.92, align="center", valign="middle")

    rounded_rect(ctx, -22, 16, 44, 34, 7)
    ctx.set_source_rgb(0.11, 0.13, 0.16)
    ctx.fill()
    rounded_rect(ctx, -22, 16, 44, 34, 7)
    ctx.set_source_rgba(1, 1, 1, 0.12)
    ctx.set_line_width(1.2)
    ctx.stroke()
    ctx.set_source_rgba(VEX_RED[0], VEX_RED[1], VEX_RED[2], 0.85)
    ctx.set_line_width(2.4)
    ctx.arc(0, 33, 8.5, -math.pi * 0.25, math.pi * 1.25)
    ctx.stroke()
    ctx.move_to(0, 23); ctx.line_to(0, 32)
    ctx.stroke()

    # Joysticks (subtle hardware arrow icons — no distracting programmer axis numbers)
    sticks = [
        ("LSTICK", -228, -56, state.lstick),
        ("RSTICK",  228, -56, state.rstick),
    ]
    for sid, jx, jy, (dx, dy) in sticks:
        hl = state.highlights.get(sid)

        if hl:
            hc, hi = hl
            for r_off, a in ((16, 0.18), (8, 0.30)):
                ctx.arc(jx, jy, 54 + r_off, 0, 2 * math.pi)
                ctx.set_source_rgba(hc[0], hc[1], hc[2], a * hi)
                ctx.fill()

        ctx.arc(jx, jy, 52, 0, 2 * math.pi)
        wgrad = cairo.RadialGradient(jx, jy, 10, jx, jy, 52)
        wgrad.add_color_stop_rgb(0, 0.05, 0.06, 0.08)
        wgrad.add_color_stop_rgb(1, 0.12, 0.14, 0.18)
        ctx.set_source(wgrad)
        ctx.fill()

        ctx.arc(jx, jy, 52, 0, 2 * math.pi)
        if hl:
            hc, hi = hl
            ctx.set_source_rgba(hc[0], hc[1], hc[2], 0.95 * hi)
            ctx.set_line_width(3.0)
        else:
            ctx.set_source_rgba(1, 1, 1, 0.15)
            ctx.set_line_width(1.6)
        ctx.stroke()

        ctx.set_source_rgba(1, 1, 1, 0.10)
        ctx.set_line_width(1.2)
        ctx.move_to(jx - 38, jy); ctx.line_to(jx + 38, jy)
        ctx.move_to(jx, jy - 38); ctx.line_to(jx, jy + 38)
        ctx.stroke()

        mag = math.hypot(dx, dy)
        if mag > 1.0:
            dx, dy = dx / mag, dy / mag
        tx = jx + dx * 26.0
        ty = jy - dy * 26.0

        if mag > 0.06:
            c = hl[0] if hl else CYAN
            ctx.set_source_rgba(c[0], c[1], c[2], 0.85)
            ctx.set_line_width(5.0)
            ctx.set_line_cap(cairo.LINE_CAP_ROUND)
            ctx.move_to(jx, jy)
            ctx.line_to(tx, ty)
            ctx.stroke()

        ctx.arc(tx, ty + 4, 33, 0, 2 * math.pi)
        ctx.set_source_rgba(0, 0, 0, 0.45)
        ctx.fill()

        ctx.arc(tx, ty, 33, 0, 2 * math.pi)
        cgrad = cairo.RadialGradient(tx - 8, ty - 10, 4, tx, ty, 34)
        if hl:
            hc, hi = hl
            cgrad.add_color_stop_rgb(0, lerp(0.32, hc[0], 0.35 * hi), lerp(0.36, hc[1], 0.35 * hi), lerp(0.42, hc[2], 0.35 * hi))
            cgrad.add_color_stop_rgb(1, 0.12, 0.14, 0.18)
        else:
            cgrad.add_color_stop_rgb(0, 0.28, 0.31, 0.36)
            cgrad.add_color_stop_rgb(1, 0.12, 0.14, 0.17)
        ctx.set_source(cgrad)
        ctx.fill()

        ctx.arc(tx, ty, 24, 0, 2 * math.pi)
        if hl:
            hc, hi = hl
            ctx.set_source_rgba(hc[0], hc[1], hc[2], 0.9 * hi)
            ctx.set_line_width(2.4)
        else:
            ctx.set_source_rgba(1, 1, 1, 0.22)
            ctx.set_line_width(1.6)
        ctx.stroke()

        if mag > 0.12:
            c = hl[0] if hl else TEXT_PRI
            ang = math.atan2(-dy, dx)
            ax = tx + math.cos(ang) * 10
            ay = ty + math.sin(ang) * 10
            ctx.set_source_rgba(c[0], c[1], c[2], 0.95)
            ctx.arc(ax, ay, 4.5, 0, 2 * math.pi)
            ctx.fill()

    # Left D-Pad & Right Face Buttons (X top, A right, B bottom, Y left)
    round_buttons = [
        ("UP",    -144,  28, "U", True),
        ("DOWN",  -144, 102, "D", True),
        ("LEFT",  -181,  65, "L", True),
        ("RIGHT", -107,  65, "R", True),
        ("X",      144,  28, "X", False),
        ("B",      144, 102, "B", False),
        ("Y",      107,  65, "Y", False),
        ("A",      181,  65, "A", False),
    ]
    for bid, bx, by, lbl, is_arrow in round_buttons:
        hl = state.highlights.get(bid)
        is_pressed = bid in state.pressed
        r = 19.5 if not is_pressed else 18.0

        if hl:
            hc, hi = hl
            for ro, a in ((13, 0.22), (6, 0.36)):
                ctx.arc(bx, by, r + ro, 0, 2 * math.pi)
                ctx.set_source_rgba(hc[0], hc[1], hc[2], a * hi)
                ctx.fill()

        if not is_pressed:
            ctx.arc(bx, by + 3, r, 0, 2 * math.pi)
            ctx.set_source_rgba(0, 0, 0, 0.45)
            ctx.fill()

        ctx.arc(bx, by, r, 0, 2 * math.pi)
        if hl:
            hc, hi = hl
            ctx.set_source_rgb(
                lerp(0.14, hc[0], 0.65 * hi),
                lerp(0.16, hc[1], 0.65 * hi),
                lerp(0.20, hc[2], 0.65 * hi),
            )
        else:
            ctx.set_source_rgb(0.12, 0.14, 0.17)
        ctx.fill()

        ctx.arc(bx, by, r, 0, 2 * math.pi)
        if hl:
            hc, hi = hl
            ctx.set_source_rgba(hc[0], hc[1], hc[2], 0.98 * hi)
            ctx.set_line_width(2.6)
        else:
            ctx.set_source_rgba(1, 1, 1, 0.20)
            ctx.set_line_width(1.5)
        ctx.stroke()

        if is_arrow:
            ctx.save()
            ctx.translate(bx, by)
            ang = {"UP": -math.pi / 2, "DOWN": math.pi / 2, "LEFT": math.pi, "RIGHT": 0}[bid]
            ctx.rotate(ang)
            ctx.move_to(7.5, 0)
            ctx.line_to(-5.5, -6.5)
            ctx.line_to(-5.5, 6.5)
            ctx.close_path()
            if hl or is_pressed:
                ctx.set_source_rgb(*TEXT_PRI)
            else:
                ctx.set_source_rgba(VEX_RED[0], VEX_RED[1], VEX_RED[2], 0.92)
            ctx.fill()
            ctx.restore()
        else:
            txt_col = TEXT_PRI if (hl or is_pressed) else VEX_RED
            draw_text(ctx, lbl, bx, by + 0.5, family=FONT_SANS, size=18, bold=True,
                      color=txt_col, align="center", valign="middle")

    ctx.restore()

    if state.rumble > 0.05 and state.rumble_label:
        rc = state.rumble_color
        by = cy + 288 * scale
        draw_pill(ctx, state.rumble_label, cx, by,
                  (rc[0] * 0.22, rc[1] * 0.22, rc[2] * 0.28),
                  text_color=TEXT_PRI, size=18.5, bold=True, pad_x=22, pad_y=10,
                  alpha=clamp(state.rumble * 1.4), border=rc,
                  family=FONT_MONO, align="center")


# ---------------------------------------------------------------------------
# Callout Leader Lines & Panel Cards
# ---------------------------------------------------------------------------
def draw_callout(ctx, ax, ay, lx, ly, title, subtitle, color, align="left", alpha=1.0):
    if alpha <= 0.01:
        return
    ctx.save()
    ctx.arc(ax, ay, 5.5, 0, 2 * math.pi)
    ctx.set_source_rgba(color[0], color[1], color[2], alpha)
    ctx.fill()

    ctx.set_source_rgba(color[0], color[1], color[2], 0.85 * alpha)
    ctx.set_line_width(2.2)

    if align == "center":
        edge_y = ly + 28 if ly < ay else ly - 26
        ctx.move_to(ax, ay)
        ctx.line_to(lx, edge_y)
        ctx.stroke()
        ctx.move_to(lx - 42, edge_y)
        ctx.line_to(lx + 42, edge_y)
        ctx.stroke()
        tx = lx
    else:
        stub = 22 if align == "left" else -22
        elbow_x = lx - stub
        ctx.move_to(ax, ay)
        ctx.line_to(elbow_x, ly)
        ctx.line_to(lx, ly)
        ctx.stroke()
        tx = lx + (10 if align == "left" else -10)

    if subtitle:
        draw_text(ctx, title, tx, ly - 10, family=FONT_SANS, size=20, bold=True,
                  color=color, alpha=alpha, align=align, valign="middle")
        draw_text(ctx, subtitle, tx, ly + 15, family=FONT_SANS, size=16.5, bold=False,
                  color=TEXT_PRI, alpha=0.92 * alpha, align=align, valign="middle")
    else:
        draw_text(ctx, title, tx, ly, family=FONT_SANS, size=20, bold=True,
                  color=color, alpha=alpha, align=align, valign="middle")
    ctx.restore()


def draw_card(ctx, x, y, w, h, title=None, badge=None, badge_color=CYAN):
    rounded_rect(ctx, x, y, w, h, 18)
    ctx.set_source_rgb(*CARD_BG)
    ctx.fill()
    rounded_rect(ctx, x, y, w, h, 18)
    ctx.set_source_rgb(*CARD_BDR)
    ctx.set_line_width(1.5)
    ctx.stroke()

    if title:
        draw_text(ctx, title, x + 24, y + 32, family=FONT_MONO, size=15, bold=True,
                  color=TEXT_SEC, valign="middle")
        if badge:
            draw_pill(ctx, badge, x + w - 22, y + 32,
                      (badge_color[0] * 0.18, badge_color[1] * 0.18, badge_color[2] * 0.22),
                      text_color=badge_color, size=14, bold=True, pad_x=12, pad_y=5,
                      border=badge_color, family=FONT_MONO, align="right")
        ctx.set_source_rgba(1, 1, 1, 0.07)
        ctx.set_line_width(1.2)
        ctx.move_to(x + 20, y + 56)
        ctx.line_to(x + w - 20, y + 56)
        ctx.stroke()


def draw_action_rows(ctx, x, y, w, h, rows, title="HOW TO USE IT"):
    draw_card(ctx, x, y, w, h, title=title)
    n = len(rows)
    avail_h = h - 74
    row_h = avail_h / max(1, n)
    for i, (k_lbl, col, head, detail, active) in enumerate(rows):
        ry = y + 68 + i * row_h + row_h / 2.0
        if active:
            rounded_rect(ctx, x + 14, ry - row_h / 2.0 + 5, w - 28, row_h - 10, 12)
            ctx.set_source_rgba(col[0], col[1], col[2], 0.10)
            ctx.fill()
            rounded_rect(ctx, x + 14, ry - row_h / 2.0 + 5, w - 28, row_h - 10, 12)
            ctx.set_source_rgba(col[0], col[1], col[2], 0.35)
            ctx.set_line_width(1.4)
            ctx.stroke()

        kw = 152
        kh = 42
        draw_keycap(ctx, k_lbl, x + 26, ry - kh / 2.0, kw, kh, col, active=active,
                    font_size=15 if len(k_lbl) > 8 else 17)

        tx = x + 26 + kw + 18
        if detail:
            draw_text(ctx, head, tx, ry - 11, family=FONT_SANS, size=21, bold=True,
                      color=TEXT_PRI if active else (0.86, 0.90, 0.95), valign="middle")
            draw_text(ctx, detail, tx, ry + 15, family=FONT_SANS, size=16.5, bold=False,
                      color=TEXT_SEC, valign="middle")
        else:
            draw_text(ctx, head, tx, ry, family=FONT_SANS, size=21, bold=True,
                      color=TEXT_PRI, valign="middle")


# ---------------------------------------------------------------------------
# Animated Robot Schematics (Jargon-Free & Physically Clear!)
# ---------------------------------------------------------------------------
def draw_drive_schematic(ctx, x, y, w, h, l_pwr, r_pwr, rx, ry, heading_rad,
                         reversed_flag=False, max_speed=100, trim_pct=-10,
                         tank_mode=False, badge_text="DRIVING", badge_color=CYAN):
    draw_card(ctx, x, y, w, h, title="ROBOT MOVEMENT (TOP VIEW)",
              badge=badge_text, badge_color=badge_color)

    ax, ay, aw, ah = x + 26, y + 72, w - 210, h - 98
    rounded_rect(ctx, ax, ay, aw, ah, 12)
    ctx.set_source_rgb(0.055, 0.075, 0.105)
    ctx.fill()
    ctx.save()
    rounded_rect(ctx, ax, ay, aw, ah, 12)
    ctx.clip()

    ctx.set_source_rgba(1, 1, 1, 0.06)
    ctx.set_line_width(1.0)
    for gx in range(int(ax) + 32, int(ax + aw), 40):
        ctx.move_to(gx, ay); ctx.line_to(gx, ay + ah)
    for gy in range(int(ay) + 32, int(ay + ah), 40):
        ctx.move_to(ax, gy); ctx.line_to(ax + aw, gy)
    ctx.stroke()

    rcx = ax + aw / 2.0 + rx
    rcy = ay + ah / 2.0 + ry

    ctx.save()
    ctx.translate(rcx, rcy)
    ctx.rotate(heading_rad)

    avg = (l_pwr + r_pwr) / 2.0
    if abs(avg) > 5:
        vlen = (avg / 100.0) * 82.0
        ctx.set_source_rgba(badge_color[0], badge_color[1], badge_color[2], 0.85)
        ctx.set_line_width(3.5)
        ctx.move_to(0, -54 if avg > 0 else 54)
        ctx.line_to(0, (-54 - vlen) if avg > 0 else (54 - vlen))
        ctx.stroke()

    rounded_rect(ctx, -46, -54, 92, 108, 14)
    ctx.set_source_rgb(0.17, 0.22, 0.29)
    ctx.fill()
    rounded_rect(ctx, -46, -54, 92, 108, 14)
    ctx.set_source_rgba(badge_color[0], badge_color[1], badge_color[2], 0.85)
    ctx.set_line_width(2.4)
    ctx.stroke()

    for wx, wp in ((-54, l_pwr), (40, r_pwr)):
        for wy in (-38, 12):
            rounded_rect(ctx, wx, wy, 14, 28, 4)
            if abs(wp) < 2:
                ctx.set_source_rgb(0.28, 0.32, 0.38)
            elif wp > 0:
                ctx.set_source_rgba(EMERALD[0], EMERALD[1], EMERALD[2], 0.4 + 0.6 * abs(wp) / 100.0)
            else:
                ctx.set_source_rgba(CORAL[0], CORAL[1], CORAL[2], 0.4 + 0.6 * abs(wp) / 100.0)
            ctx.fill()

    f_dir = 1 if reversed_flag else -1
    f_col = AMBER if reversed_flag else CYAN
    ctx.move_to(0, f_dir * 42)
    ctx.line_to(-18, f_dir * 20)
    ctx.line_to(18, f_dir * 20)
    ctx.close_path()
    ctx.set_source_rgb(*f_col)
    ctx.fill()

    lbl = "NEW FRONT" if reversed_flag else "FRONT"
    draw_text(ctx, lbl, 0, -f_dir * 6, family=FONT_MONO, size=11.5, bold=True,
              color=f_col, align="center", valign="middle")

    ctx.restore()
    ctx.restore()

    mx = ax + aw + 24
    mw = 158
    draw_text(ctx, "WHEEL POWER", mx, ay + 14, family=FONT_MONO, size=13, bold=True, color=TEXT_SEC)

    for idx, (mlbl, mpwr) in enumerate([("LEFT", l_pwr), ("RIGHT", r_pwr)]):
        by = ay + 34 + idx * 82
        draw_text(ctx, mlbl, mx, by + 12, family=FONT_MONO, size=14, bold=True, color=TEXT_PRI)
        draw_text(ctx, f"{int(round(mpwr)):+d}%", mx + mw, by + 12, family=FONT_MONO, size=15,
                  bold=True, color=EMERALD if mpwr > 1 else (CORAL if mpwr < -1 else TEXT_SEC),
                  align="right")
        rounded_rect(ctx, mx, by + 26, mw, 22, 6)
        ctx.set_source_rgb(0.05, 0.07, 0.10)
        ctx.fill()
        mid = mx + mw / 2.0
        ctx.set_source_rgba(1, 1, 1, 0.25)
        ctx.set_line_width(1.2)
        ctx.move_to(mid, by + 24); ctx.line_to(mid, by + 50)
        ctx.stroke()
        bw = (clamp(mpwr, -100, 100) / 100.0) * (mw / 2.0 - 4)
        if abs(bw) > 1:
            col = EMERALD if bw > 0 else CORAL
            bx0 = mid if bw > 0 else mid + bw
            rounded_rect(ctx, bx0, by + 30, abs(bw), 14, 4)
            ctx.set_source_rgb(*col)
            ctx.fill()

    sy = ay + 206
    rounded_rect(ctx, mx, sy, mw, 134, 12)
    ctx.set_source_rgb(0.06, 0.08, 0.11)
    ctx.fill()
    rounded_rect(ctx, mx, sy, mw, 134, 12)
    ctx.set_source_rgba(1, 1, 1, 0.09)
    ctx.set_line_width(1.2)
    ctx.stroke()

    draw_text(ctx, "TOP SPEED", mx + 12, sy + 24, family=FONT_MONO, size=12, bold=True, color=TEXT_SEC)
    draw_text(ctx, f"{max_speed}%", mx + mw - 12, sy + 24, family=FONT_MONO, size=16, bold=True,
              color=VIOLET, align="right")
    rounded_rect(ctx, mx + 12, sy + 38, mw - 24, 12, 6)
    ctx.set_source_rgba(1, 1, 1, 0.10)
    ctx.fill()
    rounded_rect(ctx, mx + 12, sy + 38, (mw - 24) * (max_speed / 100.0), 12, 6)
    ctx.set_source_rgb(*VIOLET)
    ctx.fill()

    draw_text(ctx, "STRAIGHT TRIM", mx + 12, sy + 82, family=FONT_MONO, size=12, bold=True, color=TEXT_SEC)
    if tank_mode:
        t_txt, t_col = "OFF (TANK)", MAGENTA
    elif trim_pct < 0:
        t_txt, t_col = f"LEFT {abs(trim_pct)}%", VIOLET
    elif trim_pct > 0:
        t_txt, t_col = f"RIGHT {trim_pct}%", VIOLET
    else:
        t_txt, t_col = "STRAIGHT (0%)", EMERALD
    draw_text(ctx, t_txt, mx + 12, sy + 110, family=FONT_MONO, size=15.5, bold=True, color=t_col)


def draw_claw_schematic(ctx, x, y, w, h, arm_angle_deg, claw_open_t, high_power=True):
    """
    Clearly distinct robotic grabbing claw (NOT a dinner plate!):
      - Left: Side-view arm boom with small mechanical pincer lifting a small game item
      - Right: Top-down mechanical gripper jaws with rubber pads pinching/releasing a game block
    """
    badge = "ARM: FULL SPEED" if high_power else "ARM: HALF SPEED"
    bcol = AMBER if high_power else CYAN
    draw_card(ctx, x, y, w, h, title="GRABBING CLAW ARM & JAWS", badge=badge, badge_color=bcol)

    # Left half: Side-view Robotic Arm + Small Pincer Tip
    lx, ly, lw, lh = x + 26, y + 74, 310, h - 100
    rounded_rect(ctx, lx, ly, lw, lh, 12)
    ctx.set_source_rgb(0.055, 0.075, 0.105)
    ctx.fill()

    draw_text(ctx, "CLAW ARM (RIGHT STICK ↑↓)", lx + 16, ly + 26, family=FONT_MONO, size=12.5, bold=True, color=TEXT_SEC)

    px, py = lx + 74, ly + lh - 72
    # Robot chassis base + wheel
    rounded_rect(ctx, px - 42, py, 92, 34, 8)
    ctx.set_source_rgb(0.18, 0.22, 0.28)
    ctx.fill()
    for wx in (px - 24, px + 30):
        ctx.arc(wx, py + 34, 12, 0, 2 * math.pi)
        ctx.set_source_rgb(0.30, 0.35, 0.42)
        ctx.fill()
    # Tower support
    rounded_rect(ctx, px - 9, py - 84, 18, 88, 5)
    ctx.set_source_rgb(0.24, 0.29, 0.36)
    ctx.fill()

    piv_x, piv_y = px, py - 76
    ctx.set_source_rgba(AMBER[0], AMBER[1], AMBER[2], 0.22)
    ctx.set_line_width(2.0)
    ctx.set_dash([5, 5])
    ctx.arc(piv_x, piv_y, 134, -math.radians(52), math.radians(28))
    ctx.stroke()
    ctx.set_dash([])

    rad = math.radians(-arm_angle_deg)
    tip_x = piv_x + math.cos(rad) * 134
    tip_y = piv_y + math.sin(rad) * 134

    # Arm boom
    ctx.set_source_rgb(*bcol)
    ctx.set_line_width(13)
    ctx.set_line_cap(cairo.LINE_CAP_ROUND)
    ctx.move_to(piv_x, piv_y)
    ctx.line_to(tip_x, tip_y)
    ctx.stroke()

    # Small pincer fingers at tip of arm holding a tiny cube
    ctx.save()
    ctx.translate(tip_x, tip_y)
    ctx.rotate(rad * 0.4)
    ctx.set_source_rgb(*TEXT_PRI)
    ctx.set_line_width(4.5)
    ctx.move_to(0, -4); ctx.line_to(18, -12); ctx.line_to(26, -6)
    ctx.move_to(0,  4); ctx.line_to(18,  12); ctx.line_to(26,  6)
    ctx.stroke()
    # Tiny grabbed item cube in side-view claw
    rounded_rect(ctx, 10, -7, 14, 14, 3)
    ctx.set_source_rgb(*CORAL)
    ctx.fill()
    ctx.restore()

    ctx.arc(piv_x, piv_y, 10, 0, 2 * math.pi)
    ctx.set_source_rgb(*TEXT_PRI)
    ctx.fill()

    p_txt = "FULL SPEED (100%)" if high_power else "HALF SPEED (50%)"
    draw_pill(ctx, p_txt, lx + lw / 2.0, ly + lh - 22,
              (bcol[0] * 0.2, bcol[1] * 0.2, bcol[2] * 0.25),
              text_color=bcol, size=13.5, bold=True, pad_x=14, pad_y=5,
              border=bcol, family=FONT_MONO, align="center")

    # Right half: Top-Down Mechanical Pinching Claw + Small Item Block
    rx, ry, rw, rh = x + 356, y + 74, 312, h - 100
    rounded_rect(ctx, rx, ry, rw, rh, 12)
    ctx.set_source_rgb(0.055, 0.075, 0.105)
    ctx.fill()

    draw_text(ctx, "GRABBER (RIGHT STICK ←→)", rx + 16, ry + 26, family=FONT_MONO, size=12.5, bold=True, color=TEXT_SEC)

    cx0, cy0 = rx + rw / 2.0, ry + rh - 104

    # Small square game item sitting between the claw pads
    item_sz = 46
    ix0, iy0 = cx0 - item_sz / 2.0, cy0 - 104
    rounded_rect(ctx, ix0, iy0, item_sz, item_sz, 9)
    ctx.set_source_rgb(*CORAL)
    ctx.fill()
    rounded_rect(ctx, ix0, iy0, item_sz, item_sz, 9)
    ctx.set_source_rgba(1, 1, 1, 0.35)
    ctx.set_line_width(1.8)
    ctx.stroke()
    draw_text(ctx, "ITEM", cx0, iy0 + item_sz / 2.0, family=FONT_MONO, size=12, bold=True,
              color=TEXT_PRI, align="center", valign="middle")

    # Mechanical wrist housing
    rounded_rect(ctx, cx0 - 34, cy0 - 12, 68, 38, 8)
    ctx.set_source_rgb(0.24, 0.29, 0.36)
    ctx.fill()

    # Parallel-ish / angled mechanical pincer jaws with flat grip pads
    # claw_open_t = 0 -> tight against the 46px item; 1 -> wide open
    jaw_ang = lerp(0.06, 0.62, claw_open_t)
    for side in (-1, 1):
        ctx.save()
        ctx.translate(cx0 + side * 20, cy0 - 2)
        ctx.rotate(side * jaw_ang)
        # Mechanical finger arm
        ctx.set_source_rgb(*AMBER)
        ctx.set_line_width(11)
        ctx.set_line_cap(cairo.LINE_CAP_ROUND)
        ctx.set_line_join(cairo.LINE_JOIN_MITER)
        ctx.move_to(0, 0)
        ctx.line_to(side * 24, -42)
        ctx.line_to(side * 8, -96)
        ctx.stroke()
        # Flat rubber grip pad on inner face
        ctx.set_source_rgb(*TEXT_PRI)
        ctx.set_line_width(5.5)
        ctx.move_to(side * 6, -64)
        ctx.line_to(side * 3, -96)
        ctx.stroke()
        # Pivot bolt
        ctx.arc(0, 0, 5.5, 0, 2 * math.pi)
        ctx.set_source_rgb(*TEXT_PRI)
        ctx.fill()
        ctx.restore()

    # Simple plain-English status gauge (zero angles!)
    gx, gy, gw = rx + 26, ry + rh - 44, rw - 52
    draw_text(ctx, "PINCH (←)", gx, gy - 10, family=FONT_MONO, size=12, bold=True, color=TEXT_SEC)
    draw_text(ctx, "OPEN (→)", gx + gw, gy - 10, family=FONT_MONO, size=12, bold=True, color=TEXT_SEC, align="right")
    rounded_rect(ctx, gx, gy, gw, 12, 6)
    ctx.set_source_rgba(1, 1, 1, 0.10)
    ctx.fill()
    rounded_rect(ctx, gx, gy, max(12, gw * claw_open_t), 12, 6)
    ctx.set_source_rgb(*AMBER)
    ctx.fill()
    st_lbl = "GRIPPING ITEM" if claw_open_t < 0.25 else ("WIDE OPEN" if claw_open_t > 0.75 else "MOVING")
    draw_text(ctx, st_lbl, rx + rw / 2.0, gy + 28,
              family=FONT_MONO, size=13.5, bold=True, color=TEXT_PRI, align="center")


def draw_dinner_plate_top(ctx, cx, cy, r, alpha=1.0):
    """Unmistakable top-down round white ceramic dinner plate with sculpted inner well & rim."""
    ctx.save()
    # Soft drop shadow
    ctx.arc(cx, cy + 4, r, 0, 2 * math.pi)
    ctx.set_source_rgba(0, 0, 0, 0.35 * alpha)
    ctx.fill()

    # Outer ceramic rim
    ctx.arc(cx, cy, r, 0, 2 * math.pi)
    grad = cairo.RadialGradient(cx - r * 0.28, cy - r * 0.28, r * 0.1, cx, cy, r)
    grad.add_color_stop_rgba(0.0, 0.99, 0.99, 1.00, alpha)
    grad.add_color_stop_rgba(0.75, 0.90, 0.92, 0.95, alpha)
    grad.add_color_stop_rgba(1.0, 0.76, 0.80, 0.86, alpha)
    ctx.set_source(grad)
    ctx.fill()

    # Outer edge line
    ctx.arc(cx, cy, r, 0, 2 * math.pi)
    ctx.set_source_rgba(1, 1, 1, 0.85 * alpha)
    ctx.set_line_width(2.0)
    ctx.stroke()

    # Inner recessed plate well ring
    ctx.arc(cx, cy, r * 0.66, 0, 2 * math.pi)
    ctx.set_source_rgba(0.62, 0.68, 0.76, 0.55 * alpha)
    ctx.set_line_width(2.2)
    ctx.stroke()

    # Subtle decorative accent rim ring (classic dinnerware feel)
    ctx.arc(cx, cy, r * 0.84, 0, 2 * math.pi)
    ctx.set_source_rgba(0.22, 0.58, 0.82, 0.35 * alpha)
    ctx.set_line_width(1.6)
    ctx.stroke()

    draw_text(ctx, "DINNER", cx, cy - 7, family=FONT_MONO, size=11.5, bold=True,
              color=(0.22, 0.28, 0.36), alpha=0.9 * alpha, align="center", valign="middle")
    draw_text(ctx, "PLATE", cx, cy + 8, family=FONT_MONO, size=11.5, bold=True,
              color=(0.22, 0.28, 0.36), alpha=0.9 * alpha, align="center", valign="middle")
    ctx.restore()


def draw_pulley_plate_schematic(ctx, x, y, w, h, lift_pos, at_top, plate_open_t, plate_released=False):
    """
    Unified, crystal-clear Plate Lift + Dinner Plate Holder schematic:
      - Left: Vertical lift carriage moving up/down (R1/R2) WITH the plate holder & dinner plate riding on it!
      - Right: Top-down closeup of the plate holder mounted ON that carriage opening & closing around a real round dinner plate (Tap A)!
    """
    if plate_open_t > 0.5:
        badge, bcol = "PLATE HOLDER OPEN", AMBER
    elif at_top:
        badge, bcol = "STOPPED AT TOP", EMERALD
    else:
        badge, bcol = "HOLDING PLATE", EMERALD
    draw_card(ctx, x, y, w, h, title="PLATE CARRIAGE & DINNER PLATE HOLDER",
              badge=badge, badge_color=bcol)

    # Left: Vertical Lift Mast + Moving Carriage CARRYING the Plate Holder + Dinner Plate
    lx, ly, lw, lh = x + 26, y + 74, 306, h - 100
    rounded_rect(ctx, lx, ly, lw, lh, 12)
    ctx.set_source_rgb(0.055, 0.075, 0.105)
    ctx.fill()

    draw_text(ctx, "LIFT CARRIAGE (R1 / R2)", lx + 16, ly + 26, family=FONT_MONO, size=12.5, bold=True, color=TEXT_SEC)

    tx = lx + 56
    top_y = ly + 72
    bot_y = ly + lh - 46

    # Vertical elevator mast
    rounded_rect(ctx, tx - 11, top_y, 22, bot_y - top_y + 10, 5)
    ctx.set_source_rgb(0.22, 0.26, 0.33)
    ctx.fill()

    # Top stop switch
    sw_col = EMERALD if at_top else (0.35, 0.42, 0.50)
    rounded_rect(ctx, tx - 20, top_y - 16, 40, 16, 5)
    ctx.set_source_rgb(*sw_col)
    ctx.fill()
    ctx.set_source_rgba(sw_col[0], sw_col[1], sw_col[2], 0.55)
    ctx.set_line_width(1.5)
    ctx.move_to(tx + 24, top_y - 8); ctx.line_to(tx + 82, top_y - 8)
    ctx.stroke()
    draw_text(ctx, "TOP STOP", tx + 90, top_y - 8, family=FONT_MONO, size=12.5, bold=True,
              color=EMERALD if at_top else TEXT_SEC, valign="middle")
    if at_top:
        draw_text(ctx, "AUTO-BRAKE", tx + 90, top_y + 11, family=FONT_MONO, size=12, bold=True,
                  color=EMERALD, valign="middle")

    # Moving Carriage riding up & down the mast
    cy = lerp(bot_y - 34, top_y + 22, lift_pos)
    # Carriage sleeve on mast + horizontal shelf extending right
    rounded_rect(ctx, tx - 20, cy, 40, 28, 6)
    ctx.set_source_rgb(*EMERALD)
    ctx.fill()
    rounded_rect(ctx, tx + 14, cy + 12, 134, 14, 5)
    ctx.set_source_rgb(*EMERALD)
    ctx.fill()

    # Side-view Dinner Plate sitting IN the holder on the carriage!
    plate_cx = tx + 86
    plate_cy = cy + 6
    if not (plate_released and lift_pos < 0.92):
        # Side-view curved holder arms wrapping around plate edge
        arm_spread = lerp(0.0, 22.0, plate_open_t)
        ctx.set_source_rgb(*(AMBER if plate_open_t > 0.4 else (0.85, 0.90, 0.96)))
        ctx.set_line_width(4.5)
        ctx.set_line_cap(cairo.LINE_CAP_ROUND)
        # Left & right holder clips on carriage
        ctx.move_to(plate_cx - 46 - arm_spread * 0.5, cy + 12)
        ctx.line_to(plate_cx - 50 - arm_spread, cy - 2)
        ctx.move_to(plate_cx + 46 + arm_spread * 0.5, cy + 12)
        ctx.line_to(plate_cx + 50 + arm_spread, cy - 2)
        ctx.stroke()

        # Side-view white dinner plate silhouette (slides smoothly forward/upward out of the open clips)
        slide_x = ease_in_out(clamp((plate_open_t - 0.35) / 0.65)) * 28
        p_alpha = 1.0 - ease_in_out(clamp((plate_open_t - 0.55) / 0.45)) * 0.70
        ctx.save()
        ctx.translate(plate_cx + slide_x, plate_cy)
        # Shallow ceramic dish profile
        ctx.move_to(-46, -4)
        ctx.line_to(46, -4)
        ctx.line_to(34, 6)
        ctx.line_to(-34, 6)
        ctx.close_path()
        ctx.set_source_rgba(0.95, 0.97, 0.99, p_alpha)
        ctx.fill()
        ctx.set_source_rgba(0.65, 0.72, 0.80, p_alpha)
        ctx.set_line_width(1.5)
        ctx.stroke()
        ctx.restore()

    draw_text(ctx, "CARRIAGE", tx + 84, cy + 38, family=FONT_MONO, size=11.5, bold=True,
              color=EMERALD, align="center")
    draw_text(ctx, f"HEIGHT: {int(round(lift_pos * 100))}%", lx + lw - 16, ly + lh - 20,
              family=FONT_MONO, size=13.5, bold=True, color=EMERALD, align="right")

    # Right: Top-Down View of Plate Holder ON THE CARRIAGE Opening/Closing Around Dinner Plate!
    rx, ry, rw, rh = x + 352, y + 74, 316, h - 100
    rounded_rect(ctx, rx, ry, rw, rh, 12)
    ctx.set_source_rgb(0.055, 0.075, 0.105)
    ctx.fill()

    draw_text(ctx, "HOLDER ON CARRIAGE (TAP A)", rx + 16, ry + 26, family=FONT_MONO, size=12.5, bold=True, color=TEXT_SEC)

    pcx = rx + rw / 2.0
    pcy = ry + 158
    plate_r = 56

    # Carriage mounting base at bottom of top-down view
    rounded_rect(ctx, pcx - 46, pcy + 58, 92, 26, 7)
    ctx.set_source_rgb(0.16, 0.34, 0.28)
    ctx.fill()
    rounded_rect(ctx, pcx - 46, pcy + 58, 92, 26, 7)
    ctx.set_source_rgba(EMERALD[0], EMERALD[1], EMERALD[2], 0.75)
    ctx.set_line_width(1.6)
    ctx.stroke()
    draw_text(ctx, "CARRIAGE", pcx, pcy + 71, family=FONT_MONO, size=11, bold=True,
              color=TEXT_PRI, align="center", valign="middle")

    # Dinner plate glides slightly forward out of the open holder when released
    glide = ease_in_out(clamp((plate_open_t - 0.30) / 0.70))
    draw_dinner_plate_top(ctx, pcx, pcy - glide * 26, plate_r, alpha=1.0)

    # Two curved holder arms hinged on the carriage, hugging around the round dinner plate!
    # plate_open_t = 0 -> curved snugly around radius 62; plate_open_t = 1 -> swung outward wide!
    swing_ang = lerp(0.0, 0.56, plate_open_t)
    arm_col = AMBER if plate_open_t > 0.45 else EMERALD

    for side in (-1, 1):
        hx = pcx + side * 34
        hy = pcy + 62
        ctx.save()
        ctx.translate(hx, hy)
        ctx.rotate(side * swing_ang)
        ctx.set_source_rgb(*arm_col)
        ctx.set_line_width(9.5)
        ctx.set_line_cap(cairo.LINE_CAP_ROUND)
        # Curved crescent arm hugging the plate edge from carriage hinge around to the front rim
        ctx.new_path()
        ctx.move_to(0, 0)
        ctx.curve_to(side * 34, -18, side * 38, -74, side * 12, -112)
        ctx.stroke()
        # Hinge pin
        ctx.arc(0, 0, 6.0, 0, 2 * math.pi)
        ctx.set_source_rgb(*TEXT_PRI)
        ctx.fill()
        ctx.restore()

    st_txt = "OPEN · RELEASED" if plate_open_t > 0.5 else "CLOSED · HOLDING"
    st_col = AMBER if plate_open_t > 0.5 else EMERALD
    draw_pill(ctx, st_txt, rx + rw / 2.0, ry + rh - 24,
              (st_col[0] * 0.2, st_col[1] * 0.2, st_col[2] * 0.25),
              text_color=st_col, size=14, bold=True, pad_x=16, pad_y=6,
              border=st_col, family=FONT_MONO, align="center")


def draw_auto_schematic(ctx, x, y, w, h, path_prog, stopped_early=False, finished=False, highlight_spot=False):
    """
    Top-down Autonomous Dining Room start-zone visual (no code sequence!):
      - Highlights lining up in the exact same starting spot every time
      - Shows the robot driving out along a preprogrammed path
      - Demonstrates stopping immediately anywhere along the path if tapped again
    """
    if stopped_early:
        badge, bcol = "STOPPED · YOU'RE DRIVING", CORAL
    elif finished:
        badge, bcol = "AUTO FINISHED (—)", EMERALD
    else:
        badge, bcol = "AUTO RUNNING", CORAL
    draw_card(ctx, x, y, w, h, title="AUTONOMOUS DINING ROOM · START ZONE", badge=badge, badge_color=bcol)

    ax, ay, aw, ah = x + 26, y + 74, w - 52, h - 102
    rounded_rect(ctx, ax, ay, aw, ah, 12)
    ctx.set_source_rgb(0.055, 0.075, 0.105)
    ctx.fill()

    # Subtle floor grid
    ctx.save()
    rounded_rect(ctx, ax, ay, aw, ah, 12)
    ctx.clip()
    ctx.set_source_rgba(1, 1, 1, 0.05)
    ctx.set_line_width(1.0)
    for gx in range(int(ax) + 32, int(ax + aw), 44):
        ctx.move_to(gx, ay); ctx.line_to(gx, ay + ah)
    for gy in range(int(ay) + 32, int(ay + ah), 44):
        ctx.move_to(ax, gy); ctx.line_to(ax + aw, gy)
    ctx.stroke()

    # Autonomous Dining Room Starting Box (left side)
    sx, sy, sw, sh = ax + 34, ay + 78, 176, 176
    spot_col = AMBER if highlight_spot else EMERALD
    rounded_rect(ctx, sx, sy, sw, sh, 12)
    ctx.set_source_rgba(spot_col[0], spot_col[1], spot_col[2], 0.14 if highlight_spot else 0.09)
    ctx.fill()
    rounded_rect(ctx, sx, sy, sw, sh, 12)
    ctx.set_source_rgba(spot_col[0], spot_col[1], spot_col[2], 0.90 if highlight_spot else 0.55)
    ctx.set_line_width(2.4 if highlight_spot else 1.8)
    ctx.set_dash([8, 6])
    ctx.stroke()
    ctx.set_dash([])

    # Corner alignment ticks inside start zone
    tick = 16
    ctx.set_source_rgba(spot_col[0], spot_col[1], spot_col[2], 0.95)
    ctx.set_line_width(3.0)
    for cx0, cy0, dx0, dy0 in [
        (sx + 10, sy + 10, 1, 1),
        (sx + sw - 10, sy + 10, -1, 1),
        (sx + 10, sy + sh - 10, 1, -1),
        (sx + sw - 10, sy + sh - 10, -1, -1),
    ]:
        ctx.move_to(cx0, cy0 + dy0 * tick)
        ctx.line_to(cx0, cy0)
        ctx.line_to(cx0 + dx0 * tick, cy0)
        ctx.stroke()

    draw_text(ctx, "START SPOT", sx + sw / 2.0, sy - 16, family=FONT_MONO, size=13, bold=True,
              color=spot_col, align="center", valign="middle")
    draw_text(ctx, "AUTONOMOUS DINING ROOM", sx + sw / 2.0, sy + sh + 22, family=FONT_MONO,
              size=12, bold=True, color=TEXT_SEC, align="center", valign="middle")

    # Preprogrammed path out of the dining room (smooth S-curve across arena)
    p0 = (sx + sw / 2.0, sy + sh / 2.0)
    p1 = (ax + 340, sy + sh / 2.0)
    p2 = (ax + 420, ay + 112)
    p3 = (ax + aw - 78, ay + 112)

    def sample_path(u):
        u = clamp(u)
        if u < 0.45:
            lu = ease_in_out(u / 0.45)
            return lerp(p0[0], p1[0], lu), lerp(p0[1], p1[1], lu), 0.0
        elif u < 0.72:
            lu = ease_in_out((u - 0.45) / 0.27)
            px = lerp(p1[0], p2[0], lu)
            py = lerp(p1[1], p2[1], lu)
            ang = math.atan2(p2[1] - p1[1], p2[0] - p1[0])
            return px, py, ang
        else:
            lu = ease_in_out((u - 0.72) / 0.28)
            return lerp(p2[0], p3[0], lu), lerp(p2[1], p3[1], lu), 0.0

    # Full dotted planned path
    ctx.set_source_rgba(CYAN[0], CYAN[1], CYAN[2], 0.28)
    ctx.set_line_width(4.0)
    ctx.set_dash([8, 8])
    ctx.move_to(*p0); ctx.line_to(*p1); ctx.line_to(*p2); ctx.line_to(*p3)
    ctx.stroke()
    ctx.set_dash([])

    draw_text(ctx, "PREPROGRAMMED PATH", (p2[0] + p3[0]) / 2.0 - 10, ay + 74,
              family=FONT_MONO, size=12, bold=True, color=CYAN, alpha=0.85, align="center")

    # Completed path highlight up to current robot position
    rx, ry, rang = sample_path(path_prog)
    if path_prog > 0.01:
        trail_col = CORAL if stopped_early else (EMERALD if finished else CYAN)
        ctx.set_source_rgba(trail_col[0], trail_col[1], trail_col[2], 0.85)
        ctx.set_line_width(4.5)
        ctx.move_to(*p0)
        steps_n = 28
        for k in range(1, steps_n + 1):
            ux, uy, _ = sample_path(path_prog * (k / float(steps_n)))
            ctx.line_to(ux, uy)
        ctx.stroke()

    # Robot chassis along the path
    r_col = CORAL if stopped_early else (EMERALD if finished else CYAN)
    ctx.save()
    ctx.translate(rx, ry)
    ctx.rotate(rang)

    if stopped_early:
        ctx.arc(0, 0, 56, 0, 2 * math.pi)
        ctx.set_source_rgba(CORAL[0], CORAL[1], CORAL[2], 0.16)
        ctx.fill()
        ctx.arc(0, 0, 56, 0, 2 * math.pi)
        ctx.set_source_rgba(CORAL[0], CORAL[1], CORAL[2], 0.85)
        ctx.set_line_width(2.2)
        ctx.stroke()

    rounded_rect(ctx, -38, -32, 76, 64, 11)
    ctx.set_source_rgb(0.17, 0.22, 0.29)
    ctx.fill()
    rounded_rect(ctx, -38, -32, 76, 64, 11)
    ctx.set_source_rgb(*r_col)
    ctx.set_line_width(2.4)
    ctx.stroke()
    # Wheels
    for wx in (-26, 10):
        for wy in (-38, 30):
            rounded_rect(ctx, wx, wy, 18, 9, 3)
            ctx.set_source_rgb(*r_col)
            ctx.fill()
    # Forward chevron pointing right (+x)
    ctx.move_to(26, 0); ctx.line_to(10, -12); ctx.line_to(10, 12); ctx.close_path()
    ctx.set_source_rgb(*r_col)
    ctx.fill()
    ctx.restore()

    # Bottom status banner inside arena
    if stopped_early:
        msg, mcol = "STOPPED EARLY — BACK IN YOUR CONTROL (• • •)", CORAL
    elif finished:
        msg, mcol = "SEQUENCE COMPLETE — 1 LONG BUZZ (—)", EMERALD
    elif highlight_spot:
        msg, mcol = "ALWAYS LINE UP IN THE EXACT SAME SPOT", AMBER
    else:
        msg, mcol = "RUNNING PREPROGRAMMED MOVES...", CYAN
    draw_pill(ctx, msg, ax + aw / 2.0, ay + ah - 26,
              (mcol[0] * 0.20, mcol[1] * 0.20, mcol[2] * 0.25),
              text_color=mcol, size=14, bold=True, pad_x=18, pad_y=6,
              border=mcol, family=FONT_MONO, align="center")

    ctx.restore()


# ---------------------------------------------------------------------------
# Scene Renderers (Synced Directly to Voiceover Beats!)
# ---------------------------------------------------------------------------
def render_intro(ctx, t, sc, global_t):
    dur = sc["duration"]
    draw_background(ctx, accent=CYAN, spot_cx=W / 2, spot_cy=560)

    a_title = ease_out_cubic(seg(t, 0.0, 0.8))
    dy = (1.0 - a_title) * 24
    draw_pill(ctx, "VEX V5 · ROBOT CONTROLLER GUIDE", W / 2, 74 + dy,
              (CYAN[0] * 0.16, CYAN[1] * 0.16, CYAN[2] * 0.24),
              text_color=CYAN, size=16, bold=True, pad_x=20, pad_y=7,
              alpha=a_title, border=CYAN, family=FONT_MONO, align="center")
    draw_text(ctx, "Driver Tutorial", W / 2, 146 + dy, family=FONT_DISPLAY, size=66,
              bold=True, color=TEXT_PRI, alpha=a_title, align="center", valign="middle")
    draw_text(ctx, "Every stick, button, and driving mode — explained step by step",
              W / 2, 200 + dy, family=FONT_SANS, size=23, bold=False,
              color=TEXT_SEC, alpha=a_title, align="center", valign="middle")

    st = ControllerState()
    st.lcd = ["FWD Max:100%", "Trim: L 10%", "Claw:H100%"]

    # Spread the 5 subsystem wave highlights gracefully across the intro narration
    span = max(dur - 1.5, 4.0)
    groups = [
        (0.00, 0.26, CYAN,    ["LSTICK", "L1", "L2"],         "Drive & Modes"),
        (0.18, 0.44, AMBER,   ["RSTICK", "X"],                "Claw & Grabber"),
        (0.36, 0.62, EMERALD, ["R1", "R2", "A"],              "Plate Lift & Holder"),
        (0.54, 0.80, VIOLET,  ["UP", "DOWN", "LEFT", "RIGHT"], "Speed & Trim"),
        (0.72, 1.00, CORAL,   ["B", "Y"],                     "Auto Drive"),
    ]
    for f0, f1, col, ids, _ in groups:
        g0, g1 = 0.8 + f0 * span, 0.8 + f1 * span
        p = pulse(t, g0, g1, ramp=0.30)
        if p > 0.01:
            for bid in ids:
                st.highlights[bid] = (col, p)

    if 0.8 < t < 0.8 + 0.30 * span:
        ang = (t - 0.8) * 3.8
        st.lstick = (math.cos(ang) * 0.65, math.sin(ang) * 0.65)
    if 0.8 + 0.18 * span < t < 0.8 + 0.48 * span:
        ang = (t - (0.8 + 0.18 * span)) * 3.8
        st.rstick = (math.cos(ang) * 0.65, math.sin(ang) * 0.65)

    draw_vex_controller(ctx, W / 2, 578, 1.08, st, global_t)

    lx_start = 152
    step_x = 328
    for idx, (f0, f1, col, _, label) in enumerate(groups):
        g0, g1 = 0.8 + f0 * span, 0.8 + f1 * span
        p = pulse(t, g0, g1, ramp=0.25)
        appear = ease_out_cubic(seg(t, 0.45 + idx * 0.12, 1.05 + idx * 0.12))
        px = lx_start + idx * step_x + 150
        bg = (col[0] * (0.14 + 0.18 * p), col[1] * (0.14 + 0.18 * p), col[2] * (0.18 + 0.20 * p))
        set_font(ctx, FONT_SANS, 17.5, True)
        tw = ctx.text_extents(label).width
        pw = tw + 62
        ph = 42
        x0 = px - pw / 2.0
        y0 = 962 - ph / 2.0
        rounded_rect(ctx, x0, y0, pw, ph, ph / 2.0)
        ctx.set_source_rgba(bg[0], bg[1], bg[2], appear)
        ctx.fill()
        rounded_rect(ctx, x0, y0, pw, ph, ph / 2.0)
        ctx.set_source_rgba(col[0], col[1], col[2], appear)
        ctx.set_line_width(1.6)
        ctx.stroke()
        ctx.arc(x0 + 23, 962, 5.5, 0, 2 * math.pi)
        ctx.set_source_rgba(col[0], col[1], col[2], appear)
        ctx.fill()
        draw_text(ctx, label, x0 + 39, 962, family=FONT_SANS, size=17.5, bold=True,
                  color=TEXT_PRI if p > 0.3 else col, alpha=appear, align="left", valign="middle")


def render_drive(ctx, t, sc, global_t):
    draw_background(ctx, accent=CYAN, spot_cx=585, spot_cy=600)
    draw_top_bar(ctx, 1, "01 · DRIVE", "1-Stick Driving (Default)",
                 CYAN, "1-STICK MODE", CYAN, global_t)

    b0s, b0e = beat_span(sc, 0, (0.35, 7.18))
    b1s, b1e = beat_span(sc, 1, (7.45, 15.85))
    b0m = lerp(b0s, b0e, 0.58)  # "Push up to go forward" -> "and pull down to back up"
    b1m1 = lerp(b1s, b1e, 0.38) # "Push left or right to turn"
    b1m2 = lerp(b1s, b1e, 0.72) # "or angle the stick to curve smoothly" -> "Let go, and the robot brakes"

    dx, dy = 0.0, 0.0
    phase = 0
    if t < b0m:
        dy = pulse(t, b0s + 1.4, b0m, 0.40) * 0.90
        phase = 0
    elif t < b1s:
        dy = -pulse(t, b0m, b0e + 0.1, 0.38) * 0.84
        phase = 1
    elif t < b1m1:
        # Turn left then right
        mid_t = lerp(b1s, b1m1, 0.5)
        if t < mid_t:
            dx = -pulse(t, b1s, mid_t, 0.28) * 0.85
        else:
            dx = pulse(t, mid_t, b1m1, 0.28) * 0.85
        phase = 2
    elif t < b1m2:
        p = pulse(t, b1m1, b1m2, 0.32)
        dy = p * 0.80
        dx = p * 0.55
        phase = 3
    else:
        phase = 4  # released / instant brake

    l_raw = (dy * 100) + (dx * 100)
    r_raw = (dy * 100) - (dx * 100)
    scale = 100.0 / max(100.0, abs(l_raw), abs(r_raw))
    l_pwr = l_raw * scale
    r_pwr = r_raw * scale

    rx = dx * 24 if phase == 3 else 0.0
    ry = -dy * 68
    heading = dx * 0.72 if phase == 2 else (dx * 0.42 if phase == 3 else 0.0)

    st = ControllerState()
    st.lstick = (dx, dy)
    st.highlights["LSTICK"] = (CYAN, 1.0 if phase < 4 else 0.45)
    st.lcd = ["FWD Max:100%", "Trim: L 10%", "Claw:H100%"]

    cx, cy, sc_c = 588, 618, 0.96
    draw_vex_controller(ctx, cx, cy, sc_c, st, global_t)

    ax, ay = ctrl_to_screen("LSTICK", cx, cy, sc_c)
    draw_callout(ctx, ax - 42, ay - 30, 235, 222, "LEFT STICK",
                 "↑↓ Forward & Back · ←→ Turn", CYAN, align="center")

    badge = ["FORWARD", "BACKWARD", "SPIN IN PLACE", "SMOOTH CURVE", "BRAKED"][phase]
    draw_drive_schematic(ctx, 1170, 134, 694, 444, l_pwr, r_pwr, rx, ry, heading,
                         reversed_flag=False, max_speed=100, trim_pct=-10,
                         badge_text=badge, badge_color=CYAN)

    rows = [
        ("L STICK ↑↓", CYAN,     "Forward & Backward", "Push up to go forward, down to back up", phase in (0, 1)),
        ("L STICK ←→", CYAN,     "Turn & Curve",       "Push left/right to turn, or angle to curve", phase in (2, 3)),
        ("LET GO",     EMERALD,  "Instant Brake",      "Release the stick and the robot stops", phase == 4),
    ]
    draw_action_rows(ctx, 1170, 602, 694, 396, rows, title="DRIVING CONTROLS")


def render_claw(ctx, t, sc, global_t):
    draw_background(ctx, accent=AMBER, spot_cx=585, spot_cy=600)
    draw_top_bar(ctx, 2, "02 · CLAW", "Grabbing Claw Arm & Speed Toggle",
                 AMBER, "1-STICK MODE", CYAN, global_t)

    b0s, b0e = beat_span(sc, 0, (0.35, 7.0))
    b1s, b1e = beat_span(sc, 1, (7.28, 12.68))
    b2s, b2e = beat_span(sc, 2, (12.96, 20.94))

    dx, dy = 0.0, 0.0
    arm_deg = -16.0
    claw_open_t = 0.55
    x_tap_t = b2s + 0.55
    high_power = t < (x_tap_t + 0.15)
    x_pressed = x_tap_t <= t <= (x_tap_t + 0.45)

    if t < b1s:
        phase = 0
        mid0 = lerp(b0s + 1.8, b0e, 0.52)
        if t < mid0:
            dy = pulse(t, b0s + 1.6, mid0, 0.35) * 0.90
            arm_deg = lerp(-16.0, 42.0, ease_in_out(seg(t, b0s + 1.6, mid0)))
        else:
            dy = -pulse(t, mid0, b0e, 0.35) * 0.80
            arm_deg = lerp(42.0, -8.0, ease_in_out(seg(t, mid0, b0e)))
    elif t < b2s:
        phase = 1
        arm_deg = -8.0
        mid1 = lerp(b1s, b1e, 0.52)
        if t < mid1:
            dx = -pulse(t, b1s + 0.2, mid1, 0.30) * 0.90
            claw_open_t = lerp(0.55, 0.0, ease_in_out(seg(t, b1s + 0.2, mid1)))
        else:
            dx = pulse(t, mid1, b1e, 0.30) * 0.90
            claw_open_t = lerp(0.0, 1.0, ease_in_out(seg(t, mid1, b1e)))
    else:
        phase = 2
        claw_open_t = 0.25
        # After tapping X, show arm lifting gently at half speed
        lift_s = x_tap_t + 1.1
        lift_e = b2e - 0.3
        if lift_s <= t <= lift_e:
            dy = pulse(t, lift_s, lift_e, 0.45) * 0.85
            arm_deg = lerp(-8.0, 22.0, ease_in_out(seg(t, lift_s, lift_e)))
        elif t > lift_e:
            arm_deg = 22.0
        else:
            arm_deg = -8.0

    st = ControllerState()
    st.rstick = (dx, dy)
    st.highlights["RSTICK"] = (AMBER, 1.0 if phase != 2 or abs(dy) > 0.05 else 0.45)
    st.highlights["X"] = (CYAN if not high_power else AMBER, 1.0 if phase == 2 else 0.40)
    if x_pressed:
        st.pressed.add("X")
    if phase == 2 and t >= x_tap_t:
        st.highlights["SCREEN"] = (CYAN, pulse(t, x_tap_t, x_tap_t + 2.4, 0.30))
    st.lcd = ["FWD Max:100%", "Trim: L 10%", "Claw:H100%" if high_power else "Claw:L50%"]

    cx, cy, sc_c = 588, 618, 0.96
    draw_vex_controller(ctx, cx, cy, sc_c, st, global_t)

    rx, ry = ctrl_to_screen("RSTICK", cx, cy, sc_c)
    draw_callout(ctx, rx + 42, ry - 30, 945, 222, "RIGHT STICK",
                 "↑↓ Claw Arm · ←→ Pinch & Open", AMBER, align="center")
    xx, xy = ctrl_to_screen("X", cx, cy, sc_c)
    draw_callout(ctx, xx + 10, xy + 16, 755, 920, "TAP X  (TOP BUTTON)",
                 "Switch Full Speed ↔ Half Speed", CYAN if not high_power else AMBER, align="center")

    draw_claw_schematic(ctx, 1170, 134, 694, 444, arm_deg, claw_open_t, high_power=high_power)

    rows = [
        ("R STICK ↑↓", AMBER, "Raise & Lower Claw Arm", "Push up to lift the arm, down to lower", phase == 0),
        ("R STICK ←→", AMBER, "Pinch (←) & Open (→)",   "Grab an item shut or open the jaws wide", phase == 1),
        ("TAP X",      CYAN,  "Full / Half Arm Speed",  "Switch to gentle half speed for careful grabs", phase == 2),
    ]
    draw_action_rows(ctx, 1170, 602, 694, 396, rows, title="CLAW CONTROLS")


def render_pulley(ctx, t, sc, global_t):
    draw_background(ctx, accent=EMERALD, spot_cx=585, spot_cy=600)
    draw_top_bar(ctx, 3, "03 · PLATE LIFT", "Plate Carriage & Dinner Plate Holder",
                 EMERALD, "1-STICK MODE", CYAN, global_t)

    b0s, b0e = beat_span(sc, 0, (0.35, 10.05))
    b1s, b1e = beat_span(sc, 1, (10.33, 19.26))
    b2s, b2e = beat_span(sc, 2, (19.53, 26.03))

    # Beat 0: Hold R1 -> carriage + dinner plate rides all the way to the top stop & auto-brakes!
    r1_s, r1_e = b0s + 2.2, b0e - 0.6
    r1_held = r1_s <= t <= r1_e
    lift_up_done = lerp(r1_s, r1_e, 0.72)

    # Beat 1: Tap A -> open holder around dinner plate, then tap A again to close it
    a1_t = lerp(b1s, b1e, 0.34)
    a2_t = lerp(b1s, b1e, 0.78)
    a_tap = (a1_t <= t <= a1_t + 0.45) or (a2_t <= t <= a2_t + 0.45)

    # Beat 2: Hold R2 -> bring carriage back down, then release to hold
    r2_s, r2_e = b2s + 0.4, lerp(b2s, b2e, 0.62)
    r2_held = r2_s <= t <= r2_e

    if t < lift_up_done:
        lift_pos = ease_in_out(seg(t, r1_s, lift_up_done))
    elif t < r2_s:
        lift_pos = 1.0
    else:
        lift_pos = 1.0 - ease_in_out(seg(t, r2_s, r2_e))
    at_top = lift_pos >= 0.985

    if t < a1_t:
        plate_open_t = 0.0
    elif t < a2_t:
        plate_open_t = ease_out_cubic(seg(t, a1_t, a1_t + 0.75))
    else:
        plate_open_t = 1.0 - ease_out_cubic(seg(t, a2_t, a2_t + 0.75))

    phase = 0 if t < b1s else (1 if t < b2s else 2)

    st = ControllerState()
    st.highlights["R1"] = (EMERALD, 1.0 if phase == 0 else 0.40)
    st.highlights["R2"] = (EMERALD, 1.0 if phase == 2 else 0.40)
    st.highlights["A"]  = (AMBER if plate_open_t > 0.4 else EMERALD, 1.0 if phase == 1 else 0.45)
    if r1_held: st.pressed.add("R1")
    if r2_held: st.pressed.add("R2")
    if a_tap:   st.pressed.add("A")
    st.lcd = ["FWD Max:100%", "Trim: L 10%", "Claw:H100%"]

    cx, cy, sc_c = 588, 618, 0.96
    draw_vex_controller(ctx, cx, cy, sc_c, st, global_t)

    r1x, r1y = ctrl_to_screen("R1", cx, cy, sc_c)
    r2x, r2y = ctrl_to_screen("R2", cx, cy, sc_c)
    ax, ay   = ctrl_to_screen("A", cx, cy, sc_c)
    draw_callout(ctx, r2x, r2y - 20, 815, 215, "HOLD R2 (LOWER)", "Lower plate carriage", EMERALD, align="center")
    draw_callout(ctx, r1x + 70, r1y, 922, 420, "HOLD R1 (UPPER)", "Raise carriage (stops at top)", EMERALD, align="left")
    draw_callout(ctx, ax + 12, ay + 16, 775, 920, "TAP A  (RIGHT BUTTON)", "Open / close plate holder", AMBER, align="center")

    draw_pulley_plate_schematic(ctx, 1170, 134, 694, 444, lift_pos, at_top, plate_open_t,
                                plate_released=(t > a2_t))

    rows = [
        ("HOLD R1", EMERALD, "Raise Plate Carriage", "Stops automatically when it reaches the top", phase == 0),
        ("TAP A",   AMBER,   "Open / Close Holder",  "Mounted on carriage — releases the dinner plate", phase == 1),
        ("HOLD R2", EMERALD, "Lower Plate Carriage", "Release both buttons to hold right in place", phase == 2),
    ]
    draw_action_rows(ctx, 1170, 602, 694, 396, rows, title="PLATE LIFT CONTROLS")


def render_tuning(ctx, t, sc, global_t):
    draw_background(ctx, accent=VIOLET, spot_cx=585, spot_cy=600)
    draw_top_bar(ctx, 4, "04 · TUNING", "Top Driving Speed & Straight Trim",
                 VIOLET, "1-STICK MODE", CYAN, global_t)

    b0s, b0e = beat_span(sc, 0, (0.35, 8.90))
    b1s, b1e = beat_span(sc, 1, (9.18, 19.48))
    phase = 0 if t < b1s else 1

    max_speed = 100
    trim_pct = -10
    pressed = set()

    # Step max speed down then bump back up during beat 0
    down_times = [lerp(b0s, b0e, f) for f in (0.36, 0.45, 0.54, 0.63, 0.72)]
    for idx, st_t in enumerate(down_times):
        if t >= st_t:
            max_speed = 100 - (idx + 1) * 5
        if st_t <= t <= st_t + 0.30:
            pressed.add("DOWN")
    up_t = lerp(b0s, b0e, 0.85)
    if up_t <= t <= up_t + 0.40:
        pressed.add("UP")
    if t >= up_t + 0.05:
        max_speed = 80

    # Straighten steering trim during beat 1
    right_times = [lerp(b1s, b1e, f) for f in (0.32, 0.41, 0.50, 0.59, 0.68)]
    for idx, st_t in enumerate(right_times):
        if t >= st_t:
            trim_pct = -10 + (idx + 1) * 2
        if st_t <= t <= st_t + 0.32:
            pressed.add("RIGHT")

    trim_str = f"L {abs(trim_pct)}%" if trim_pct < 0 else (f"R {trim_pct}%" if trim_pct > 0 else "0%")

    st = ControllerState()
    st.pressed = pressed
    st.highlights["UP"]    = (VIOLET, 1.0 if phase == 0 else 0.35)
    st.highlights["DOWN"]  = (VIOLET, 1.0 if phase == 0 else 0.35)
    st.highlights["LEFT"]  = (CYAN,   1.0 if phase == 1 else 0.35)
    st.highlights["RIGHT"] = (CYAN,   1.0 if phase == 1 else 0.35)
    st.highlights["SCREEN"] = (VIOLET if phase == 0 else CYAN, 0.85)
    st.lcd = [f"FWD Max:{max_speed}%", f"Trim: {trim_str}", "Claw:H100%"]

    l_pwr = max_speed * (1.0 + trim_pct / 100.0 if trim_pct < 0 else 1.0)
    r_pwr = max_speed * (1.0 - trim_pct / 100.0 if trim_pct > 0 else 1.0)
    drift_ang = (trim_pct / 10.0) * 0.22 if phase == 1 else 0.0
    bob = -35 + math.sin(t * 2.2) * 14

    cx, cy, sc_c = 588, 618, 0.96
    draw_vex_controller(ctx, cx, cy, sc_c, st, global_t)

    ux, uy = ctrl_to_screen("UP", cx, cy, sc_c)
    lx, ly = ctrl_to_screen("LEFT", cx, cy, sc_c)
    draw_callout(ctx, ux - 12, uy - 16, 255, 222, "D-PAD  ↑ / ↓",
                 "Top Speed (Faster / Slower)", VIOLET, align="center")
    draw_callout(ctx, lx - 16, ly + 12, 395, 920, "D-PAD  ← / →",
                 "Straight Driving Trim (Fix Pull)", CYAN, align="center")

    badge = f"TOP SPEED: {max_speed}%" if phase == 0 else (
        "DRIVING STRAIGHT" if trim_pct == 0 else f"FIXING PULL ({trim_str})"
    )
    draw_drive_schematic(ctx, 1170, 134, 694, 444, l_pwr, r_pwr, 0.0, bob, drift_ang,
                         reversed_flag=False, max_speed=max_speed, trim_pct=trim_pct,
                         badge_text=badge, badge_color=VIOLET if phase == 0 else CYAN)

    rows = [
        ("UP / DOWN",    VIOLET,  "Set Top Driving Speed", "Tap or hold to make driving faster or slower", phase == 0),
        ("LEFT / RIGHT", CYAN,    "Straighten Driving",    "Fix pulling left or right on straightaways", phase == 1),
        ("LCD SCREEN",   EMERALD, "Live Settings Display", "Current speed & trim always show on screen", False),
    ]
    draw_action_rows(ctx, 1170, 602, 694, 396, rows, title="SPEED & TRIM ARROWS")


def render_reverse(ctx, t, sc, global_t):
    draw_background(ctx, accent=AMBER, spot_cx=585, spot_cy=600)
    b0s, b0e = beat_span(sc, 0, (0.35, 10.0))
    b1s, b1e = beat_span(sc, 1, (10.28, 18.4))

    tap1_t = lerp(b0s, b0e, 0.42)   # "Tap L1 on the top left. You'll feel one short buzz"
    buzz1_t = lerp(b0s, b0e, 0.56)
    tap2_t = lerp(b1s, b1e, 0.78)   # "Tap L1 again to flip back"
    buzz2_t = tap2_t + 0.12

    rev_on = tap1_t <= t < tap2_t
    l1_tap = (tap1_t - 0.15 <= t <= tap1_t + 0.35) or (tap2_t - 0.10 <= t <= tap2_t + 0.35)
    rumb = max(rumble_envelope(t, buzz1_t, "."), rumble_envelope(t, buzz2_t, "."))

    draw_top_bar(ctx, 5, "05 · REVERSE", "Flip Front & Back with L1",
                 AMBER, "REVERSE ACTIVE" if rev_on else "1-STICK MODE",
                 AMBER if rev_on else CYAN, global_t)

    # During beat 1, push Left Stick forward (drives the other way!) and steer briefly
    dy, dx = 0.0, 0.0
    drive_s = b1s + 0.4
    drive_e = tap2_t - 0.5
    if drive_s <= t <= drive_e:
        dy = pulse(t, drive_s, drive_e, 0.45) * 0.88
        if t > lerp(drive_s, drive_e, 0.55):
            dx = pulse(t, lerp(drive_s, drive_e, 0.55), drive_e, 0.35) * 0.45

    thr = -dy * 100.0 if rev_on else dy * 100.0
    l_pwr = clamp(thr + dx * 60.0, -100, 100)
    r_pwr = clamp(thr - dx * 60.0, -100, 100)
    ry = -thr * 0.65
    heading = dx * 0.35

    st = ControllerState()
    st.lstick = (dx, dy)
    st.highlights["L1"] = (AMBER, 1.0)
    if dy > 0.05:
        st.highlights["LSTICK"] = (CYAN, 0.9)
    if l1_tap:
        st.pressed.add("L1")
    st.highlights["SCREEN"] = (AMBER, 0.75 if rev_on else 0.0)
    st.lcd = [f"{'REV' if rev_on else 'FWD'} Max:100%", "Trim: L 10%", "Claw:H100%"]
    st.rumble = rumb
    st.rumble_label = "RUMBLE: •  (1 SHORT BUZZ)"
    st.rumble_color = AMBER

    cx, cy, sc_c = 588, 618, 0.96
    draw_vex_controller(ctx, cx, cy, sc_c, st, global_t)

    l1x, l1y = ctrl_to_screen("L1", cx, cy, sc_c)
    draw_callout(ctx, l1x - 68, l1y, 260, 222, "TAP L1  (UPPER)",
                 "Flip front ↔ back of robot", AMBER, align="center")

    badge = "REVERSED (BACK = FRONT)" if rev_on else "NORMAL (FWD)"
    draw_drive_schematic(ctx, 1170, 134, 694, 444, l_pwr, r_pwr, 0.0, ry, heading,
                         reversed_flag=rev_on, max_speed=100, trim_pct=-10,
                         badge_text=badge, badge_color=AMBER if rev_on else CYAN)

    rows = [
        ("TAP L1",    AMBER, "Flip Front & Back",    "Back of the robot now acts as the front", t < b1s),
        ("• BUZZ",    AMBER, "One Short Buzz",       "Feel the flip without looking down", rumb > 0.05),
        ("L STICK ↑", CYAN,  "Drive The Other Way",  "Left and right turns still feel natural", t >= b1s and not l1_tap),
    ]
    draw_action_rows(ctx, 1170, 602, 694, 396, rows, title="REVERSE DRIVING")


def render_tank(ctx, t, sc, global_t):
    b0s, b0e = beat_span(sc, 0, (0.35, 9.40))
    b1s, b1e = beat_span(sc, 1, (9.68, 16.36))
    b2s, b2e = beat_span(sc, 2, (16.63, 26.51))
    b3s, b3e = beat_span(sc, 3, (26.79, 32.69))

    # Beat 0: Hold L2 for 0.5s -> triggers Tank Mode & long double buzz
    hold_s = lerp(b0s, b0e, 0.38)
    enter_t = hold_s + 1.4
    # Beat 3: Press Up + Down together -> exits Tank Mode & short double buzz
    exit_t = lerp(b3s, b3e, 0.55)

    in_tank = enter_t <= t < exit_t
    hold_prog = seg(t, hold_s, enter_t) if (hold_s <= t < enter_t + 0.1) else 0.0

    rumb_enter = rumble_envelope(t, enter_t, "--")
    rumb_exit  = rumble_envelope(t, exit_t, "..")
    rumb = max(rumb_enter, rumb_exit)

    st = ControllerState()
    st.lcd = (["TANK FWD Max:100%", "Trim: off (tank)", "Claw:H100%"]
              if in_tank else
              ["FWD Max:100%", "Trim: L 10%", "Claw:H100%"])

    l_pwr, r_pwr, heading, ry = 0.0, 0.0, 0.0, 0.0
    b2_mid = lerp(b2s, b2e, 0.55)

    if t < b1s:
        phase = 0
        st.highlights["L2"] = (MAGENTA, 1.0)
        if hold_s <= t <= enter_t + 0.2:
            st.pressed.add("L2")
        if hold_prog > 0:
            st.hold_ring = ("L2", hold_prog, MAGENTA)
        if in_tank:
            st.highlights["SCREEN"] = (MAGENTA, 0.9)
    elif t < b2s:
        phase = 1
        mid1 = lerp(b1s, b1e, 0.52)
        if t < mid1:
            ly = pulse(t, b1s + 0.3, mid1, 0.35) * 0.85
            ry_s = ly
        else:
            ly = pulse(t, mid1, b1e, 0.35) * 0.85
            ry_s = -pulse(t, mid1, b1e, 0.35) * 0.85
        st.lstick = (0.0, ly)
        st.rstick = (0.0, ry_s)
        st.highlights["LSTICK"] = (MAGENTA, 1.0)
        st.highlights["RSTICK"] = (MAGENTA, 1.0)
        l_pwr, r_pwr = ly * 100.0, ry_s * 100.0
        ry = -(ly + ry_s) * 32.0
        heading = (ly - ry_s) * 0.42
    elif t < b2_mid:
        phase = 2
        st.highlights["L1"] = (AMBER, 1.0)
        st.highlights["L2"] = (AMBER, 1.0)
        sub_m = lerp(b2s + 1.2, b2_mid, 0.5)
        if b2s + 1.2 <= t < sub_m:
            st.pressed.add("L1")
        elif sub_m <= t < b2_mid - 0.2:
            st.pressed.add("L2")
    elif t < b3s:
        phase = 3
        st.highlights["LEFT"] = (AMBER, 1.0)
        st.highlights["RIGHT"] = (AMBER, 1.0)
        sub_m = lerp(b2_mid, b2e, 0.5)
        if b2_mid + 0.2 <= t < sub_m:
            st.pressed.add("LEFT")
        elif sub_m <= t < b2e - 0.2:
            st.pressed.add("RIGHT")
    else:
        phase = 4
        st.highlights["UP"] = (CYAN, 1.0)
        st.highlights["DOWN"] = (CYAN, 1.0)
        if exit_t - 0.35 <= t <= exit_t + 0.5:
            st.pressed.add("UP")
            st.pressed.add("DOWN")

    st.rumble = rumb
    if rumb_enter > 0.05:
        st.rumble_label = "RUMBLE: — —  (LONG DOUBLE BUZZ = TANK)"
        st.rumble_color = MAGENTA
    elif rumb_exit > 0.05:
        st.rumble_label = "RUMBLE: • •  (QUICK DOUBLE BUZZ = 1-STICK)"
        st.rumble_color = CYAN

    draw_background(ctx, accent=MAGENTA if in_tank else CYAN, spot_cx=585, spot_cy=600)
    draw_top_bar(ctx, 6, "06 · TANK MODE", "2-Stick Tank Driving",
                 MAGENTA, "TANK MODE" if in_tank else "1-STICK MODE",
                 MAGENTA if in_tank else CYAN, global_t)

    cx, cy, sc_c = 588, 618, 0.96
    draw_vex_controller(ctx, cx, cy, sc_c, st, global_t)

    if phase == 0:
        p2x, p2y = ctrl_to_screen("L2", cx, cy, sc_c)
        draw_callout(ctx, p2x, p2y - 20, 380, 215, "HOLD L2  (0.5s)",
                     "Enter Tank Mode (— — buzz)", MAGENTA, align="center")
    elif phase == 1:
        lx, ly = ctrl_to_screen("LSTICK", cx, cy, sc_c)
        rx, ryy = ctrl_to_screen("RSTICK", cx, cy, sc_c)
        draw_callout(ctx, lx - 38, ly - 32, 235, 215, "LEFT STICK ↑↓", "Drives Left Wheels", MAGENTA, align="center")
        draw_callout(ctx, rx + 38, ryy - 32, 945, 215, "RIGHT STICK ↑↓", "Drives Right Wheels", MAGENTA, align="center")
    elif phase == 2:
        p1x, p1y = ctrl_to_screen("L1", cx, cy, sc_c)
        draw_callout(ctx, p1x - 66, p1y - 16, 260, 215, "L1 / L2 IN TANK",
                     "Raise / Lower claw arm", AMBER, align="center")
    elif phase == 3:
        dx, dy = ctrl_to_screen("LEFT", cx, cy, sc_c)
        draw_callout(ctx, dx - 16, dy + 12, 395, 920, "LEFT / RIGHT IN TANK",
                     "Close (←) / Open (→) claw", AMBER, align="center")
    else:
        ux, uy = ctrl_to_screen("UP", cx, cy, sc_c)
        draw_callout(ctx, ux - 14, uy - 16, 265, 215, "PRESS UP + DOWN TOGETHER",
                     "Exit Tank → 1-Stick (• • buzz)", CYAN, align="center")

    badge = ["HOLD L2 0.5s", "TANK STEERING", "L1/L2 = CLAW ARM", "←/→ = CLAW JAWS", "BACK TO 1-STICK"][phase]
    draw_drive_schematic(ctx, 1170, 134, 694, 444, l_pwr, r_pwr, 0.0, ry, heading,
                         reversed_flag=False, max_speed=100, trim_pct=0,
                         tank_mode=in_tank, badge_text=badge,
                         badge_color=MAGENTA if in_tank else CYAN)

    rows = [
        ("HOLD L2 0.5s", MAGENTA, "Enter Tank Mode",       "Long double buzz (— —) · Trim & Rev off", phase == 0),
        ("L + R STICKS", MAGENTA, "Left & Right Wheels",   "Left stick = left side · Right stick = right side", phase == 1),
        ("L1/L2 · ←/→",  AMBER,   "Claw Moves to Buttons", "L1/L2 raise/lower arm · ←/→ close/open claw", phase in (2, 3)),
        ("UP + DOWN",    CYAN,    "Back to 1-Stick Mode",  "Press Up + Down together (• • buzz)", phase == 4),
    ]
    draw_action_rows(ctx, 1170, 602, 694, 396, rows, title="TANK MODE CONTROLS")


def render_auto(ctx, t, sc, global_t):
    b0s, b0e = beat_span(sc, 0, (0.35, 16.0))
    b1s, b1e = beat_span(sc, 1, (16.3, 27.0))

    # Beat 0:
    #   0.00..0.32 -> Highlight start spot in Autonomous Dining Room
    #   0.22       -> Tap B to start preprogrammed auto sequence
    #   0.32..0.78 -> Robot drives along preprogrammed path out of dining room
    #   0.80       -> Finishes with 1 long buzz ("-")
    # Beat 1:
    #   Start again -> tap B early at 0.36 -> robot halts immediately with 3 short buzzes ("...")
    b_start1 = lerp(b0s, b0e, 0.22)
    spot_end = lerp(b0s, b0e, 0.68)
    done_t   = lerp(b0s, b0e, 0.82)

    b_start2 = b1s + 0.45
    b_cancel = lerp(b1s, b1e, 0.38)

    b_pressed = (b_start1 <= t <= b_start1 + 0.40) or (b_start2 <= t <= b_start2 + 0.40) or (b_cancel <= t <= b_cancel + 0.40)
    rumb_done = rumble_envelope(t, done_t, "-")
    rumb_stop = rumble_envelope(t, b_cancel + 0.45, "...")
    rumb = max(rumb_done, rumb_stop)

    if t < b1s:
        running = b_start1 <= t < done_t
        finished = t >= done_t
        stopped = False
        highlight_spot = (t < spot_end)
        path_prog = seg(t, b_start1 + 0.6, done_t) if t >= b_start1 + 0.6 else 0.0
    else:
        running = b_start2 <= t < b_cancel
        finished = False
        stopped = t >= b_cancel
        highlight_spot = False
        path_prog = min(0.52, seg(t, b_start2, b_cancel) * 0.52) if t >= b_start2 else 0.0

    draw_background(ctx, accent=CORAL, spot_cx=585, spot_cy=600)
    draw_top_bar(ctx, 7, "07 · AUTO DRIVE", "Auto Dining Room & Instant Stop",
                 CORAL, "AUTO RUNNING" if running else "1-STICK MODE",
                 CORAL if running else CYAN, global_t)

    st = ControllerState()
    st.highlights["B"] = (CORAL, 1.0)
    st.highlights["Y"] = (AMBER, 0.85)
    if b_pressed:
        st.pressed.add("B")

    if running:
        st.lcd = ["** AUTO 1 **", "Tap again = stop", ""]
        st.highlights["SCREEN"] = (CORAL, 0.9)
    else:
        st.lcd = ["FWD Max:100%", "Trim: L 10%", "Claw:H100%"]

    st.rumble = rumb
    if rumb_done > 0.05:
        st.rumble_label = "RUMBLE: —  (1 LONG BUZZ = FINISHED)"
        st.rumble_color = EMERALD
    elif rumb_stop > 0.05:
        st.rumble_label = "RUMBLE: • • •  (3 SHORT BUZZES = STOPPED)"
        st.rumble_color = CORAL

    cx, cy, sc_c = 588, 618, 0.96
    draw_vex_controller(ctx, cx, cy, sc_c, st, global_t)

    bx, by = ctrl_to_screen("B", cx, cy, sc_c)
    yx, yy = ctrl_to_screen("Y", cx, cy, sc_c)
    draw_callout(ctx, yx - 10, yy - 16, 555, 215, "TAP Y  (AUTO 2)",
                 "Start auto · Tap again = stop", AMBER, align="center")
    draw_callout(ctx, bx + 14, by - 10, 955, 215, "TAP B  (AUTO 1)",
                 "Start auto · Tap again = stop", CORAL, align="center")

    draw_auto_schematic(ctx, 1170, 134, 694, 444, path_prog,
                        stopped_early=stopped, finished=finished,
                        highlight_spot=highlight_spot)

    rows = [
        ("TAP B / Y", CORAL, "Start From Dining Room", "Runs the automatic sequence from the start zone", t < lerp(b0s, b0e, 0.35)),
        ("SAME SPOT", AMBER, "Line Up Every Time",     "Moves are preprogrammed — always start in the same spot", lerp(b0s, b0e, 0.35) <= t < b1s),
        ("TAP AGAIN", CORAL, "Stop Anytime",           "Press again early to stop & take over (• • • buzz)", t >= b1s),
    ]
    draw_action_rows(ctx, 1170, 602, 694, 396, rows, title="AUTO DRIVE BUTTONS")


def render_summary(ctx, t, sc, global_t, static_cheatsheet=False):
    draw_background(ctx, accent=CYAN, spot_cx=W / 2, spot_cy=485)
    a = 1.0 if static_cheatsheet else ease_out_cubic(seg(t, 0.0, 0.7))

    draw_pill(ctx, "QUICK REFERENCE · 1-STICK DEFAULT + TANK MODE", W / 2, 46,
              (CYAN[0] * 0.16, CYAN[1] * 0.16, CYAN[2] * 0.24),
              text_color=CYAN, size=15, bold=True, pad_x=18, pad_y=6,
              alpha=a, border=CYAN, family=FONT_MONO, align="center")
    draw_text(ctx, "VEX V5 Driver Cheat Sheet", W / 2, 98, family=FONT_DISPLAY,
              size=42, bold=True, color=TEXT_PRI, alpha=a, align="center", valign="middle")

    st = ControllerState()
    st.lcd = ["FWD Max:100%", "Trim: L 10%", "Claw:H100%"]
    st.highlights = {
        "LSTICK": (CYAN, 0.85),
        "L1":     (AMBER, 0.85),
        "L2":     (MAGENTA, 0.85),
        "RSTICK": (AMBER, 0.85),
        "R1":     (EMERALD, 0.85),
        "R2":     (EMERALD, 0.85),
        "UP":     (VIOLET, 0.85),
        "DOWN":   (VIOLET, 0.85),
        "LEFT":   (VIOLET, 0.85),
        "RIGHT":  (VIOLET, 0.85),
        "X":      (AMBER, 0.85),
        "A":      (EMERALD, 0.85),
        "B":      (CORAL, 0.85),
        "Y":      (CORAL, 0.85),
    }

    cx, cy, sc_c = W / 2, 472, 0.95
    draw_vex_controller(ctx, cx, cy, sc_c, st, 0.0 if static_cheatsheet else global_t)

    # Left-side callouts (100% driver-friendly plain English!)
    l2x, l2y = ctrl_to_screen("L2", cx, cy, sc_c)
    l1x, l1y = ctrl_to_screen("L1", cx, cy, sc_c)
    lsx, lsy = ctrl_to_screen("LSTICK", cx, cy, sc_c)
    ux, uy   = ctrl_to_screen("UP", cx, cy, sc_c)
    lx, ly   = ctrl_to_screen("LEFT", cx, cy, sc_c)

    draw_callout(ctx, l2x - 62, l2y, 445, 212, "HOLD L2 (0.5s)", "Switch to Tank Mode (— — buzz)", MAGENTA, align="right", alpha=a)
    draw_callout(ctx, l1x - 68, l1y, 445, 290, "TAP L1 (UPPER)", "Flip Front & Back (• buzz)", AMBER, align="right", alpha=a)
    draw_callout(ctx, lsx - 52, lsy, 445, 412, "LEFT STICK", "Drive Forward/Back + Turn", CYAN, align="right", alpha=a)
    draw_callout(ctx, ux - 18, uy - 6, 445, 535, "D-PAD  ↑ / ↓", "Top Driving Speed (Faster/Slower)", VIOLET, align="right", alpha=a)
    draw_callout(ctx, lx - 18, ly + 8, 445, 625, "D-PAD  ← / →", "Straight Driving Trim (Fix Pull)", VIOLET, align="right", alpha=a)

    # Right-side callouts
    r2x, r2y = ctrl_to_screen("R2", cx, cy, sc_c)
    r1x, r1y = ctrl_to_screen("R1", cx, cy, sc_c)
    rsx, rsy = ctrl_to_screen("RSTICK", cx, cy, sc_c)
    xx, xy   = ctrl_to_screen("X", cx, cy, sc_c)
    ax, ay   = ctrl_to_screen("A", cx, cy, sc_c)
    bx, by   = ctrl_to_screen("B", cx, cy, sc_c)

    draw_callout(ctx, r2x + 62, r2y, 1475, 212, "HOLD R2 (LOWER)", "Lower Plate Carriage", EMERALD, align="left", alpha=a)
    draw_callout(ctx, r1x + 68, r1y, 1475, 290, "HOLD R1 (UPPER)", "Raise Plate Carriage (Stops at Top)", EMERALD, align="left", alpha=a)
    draw_callout(ctx, rsx + 52, rsy, 1475, 412, "RIGHT STICK", "↑↓ Claw Arm · ←→ Pinch / Open", AMBER, align="left", alpha=a)
    draw_callout(ctx, xx + 16, xy - 6, 1475, 510, "TAP X (TOP)", "Claw Arm: Full ↔ Half Speed", AMBER, align="left", alpha=a)
    draw_callout(ctx, ax + 18, ay + 4, 1475, 592, "TAP A (RIGHT)", "Open / Close Dinner Plate Holder", EMERALD, align="left", alpha=a)
    draw_callout(ctx, bx + 14, by + 12, 1475, 675, "TAP B / Y (AUTO 1 / 2)", "Auto Dining Room · Tap Again = Stop", CORAL, align="left", alpha=a)

    # Bottom dual cards
    card_y = 782
    card_h = 250

    draw_card(ctx, 56, card_y, 940, card_h, title="TANK MODE CONTROLS (HOLD L2 FOR 0.5s · EXIT WITH UP + DOWN)",
              badge="TANK MODE", badge_color=MAGENTA)
    tank_items = [
        ("L STICK ↑↓",  MAGENTA, "Left Wheels"),
        ("R STICK ↑↓",  MAGENTA, "Right Wheels"),
        ("HOLD L1/L2",  AMBER,   "Raise / Lower Claw Arm"),
        ("HOLD ← / →",  AMBER,   "Pinch / Open Claw"),
    ]
    for i, (kl, col, desc) in enumerate(tank_items):
        col_i = i % 2
        row_i = i // 2
        ix = 82 + col_i * 455
        iy = card_y + 82 + row_i * 64
        draw_keycap(ctx, kl, ix, iy, 134, 40, col, active=True, font_size=14)
        draw_text(ctx, desc, ix + 148, iy + 20, family=FONT_SANS, size=18.5, bold=True,
                  color=TEXT_PRI, valign="middle")
    draw_text(ctx, "Stays the same in Tank: R1/R2 Plate Lift · A Plate Holder · X Claw Speed · ↑/↓ Top Speed · B/Y Auto",
              82, card_y + card_h - 24, family=FONT_SANS, size=14.5, color=TEXT_SEC, valign="middle")

    draw_card(ctx, 1024, card_y, 840, card_h, title="BUZZES YOU CAN FEEL WITHOUT LOOKING",
              badge="RUMBLE", badge_color=CYAN)
    rumbles = [
        ("•",     AMBER,   "1 Short Buzz",      "Front & back flipped (L1)"),
        ("— —",   MAGENTA, "Long Double Buzz",  "Entered Tank Mode (Hold L2)"),
        ("• •",   CYAN,    "Quick Double Buzz", "Back to 1-Stick (Up + Down)"),
        ("—",     EMERALD, "1 Long Buzz",       "Auto move finished"),
        ("• • •", CORAL,   "3 Short Buzzes",    "Auto stopped early"),
    ]
    for i, (sym, col, name, desc) in enumerate(rumbles):
        col_i = i // 3
        row_i = i % 3
        rx0 = 1048 + col_i * 412
        ry0 = card_y + 78 + row_i * 55
        draw_keycap(ctx, sym, rx0, ry0, 74, 36, col, active=True, font_size=15)
        draw_text(ctx, name, rx0 + 86, ry0 + 10, family=FONT_SANS, size=16.5, bold=True,
                  color=TEXT_PRI, valign="middle")
        draw_text(ctx, desc, rx0 + 86, ry0 + 29, family=FONT_SANS, size=14.5, bold=False,
                  color=TEXT_SEC, valign="middle")


SCENE_FUNCS = {
    "intro":   render_intro,
    "drive":   render_drive,
    "claw":    render_claw,
    "pulley":  render_pulley,
    "tuning":  render_tuning,
    "reverse": render_reverse,
    "tank":    render_tank,
    "auto":    render_auto,
    "summary": render_summary,
}


# ---------------------------------------------------------------------------
# Frame Dispatch
# ---------------------------------------------------------------------------
def get_scene_at(global_t):
    for idx, sc in enumerate(TIMELINE):
        if global_t < sc["end"] or idx == len(TIMELINE) - 1:
            return idx, sc, clamp(global_t - sc["start"], 0.0, sc["duration"])
    return 0, TIMELINE[0], 0.0


def render_frame_surface(frame_idx):
    global_t = frame_idx / float(FPS)
    idx, sc, local_t = get_scene_at(global_t)
    dur = sc["duration"]

    surf = cairo.ImageSurface(cairo.FORMAT_ARGB32, W, H)
    ctx = cairo.Context(surf)
    ctx.set_antialias(cairo.ANTIALIAS_BEST)

    SCENE_FUNCS[sc["scene"]](ctx, local_t, sc, global_t)

    fade = 0.0
    if idx > 0 and local_t < 0.24:
        fade = 1.0 - ease_in_out(local_t / 0.24)
    elif idx < len(TIMELINE) - 1 and (dur - local_t) < 0.24:
        fade = 1.0 - ease_in_out((dur - local_t) / 0.24)
    if fade > 0.005:
        ctx.set_source_rgba(BG_DARK[0], BG_DARK[1], BG_DARK[2], fade * 0.92)
        ctx.paint()

    return surf


def _worker_init(manifest_path):
    init_timeline(manifest_path)


def render_frame_bytes(frame_idx):
    surf = render_frame_surface(frame_idx)
    return bytes(surf.get_data())


# ---------------------------------------------------------------------------
# Audio Mixer: Kokoro Neural Voiceover (24 kHz) + Synced Subtle UI/Rumble SFX
# ---------------------------------------------------------------------------
def build_mixed_audio_wav(wav_path):
    sr = 24000  # Matches Kokoro-82M native 24 kHz cleanly with zero resampling artifacts
    n_samples = int(math.ceil(TOTAL_DURATION * sr))
    buf = [0.0] * n_samples

    def add_tone(t0, dur, freq, amp, attack=0.008, release=0.04, harmonics=None):
        i0 = max(0, int(t0 * sr))
        i1 = min(n_samples, int((t0 + dur) * sr))
        for i in range(i0, i1):
            lt = (i - i0) / float(sr)
            env = 1.0
            if lt < attack:
                env = lt / max(attack, 1e-5)
            elif dur - lt < release:
                env = max(0.0, (dur - lt) / max(release, 1e-5))
            val = math.sin(2 * math.pi * freq * lt)
            if harmonics:
                for mult, w_h in harmonics:
                    val += w_h * math.sin(2 * math.pi * freq * mult * lt)
            buf[i] += val * amp * env

    def add_rumble(t0, pattern):
        cur = t0
        for ch in pattern:
            d = 0.34 if ch == "-" else 0.14
            add_tone(cur, d, 88.0, 0.15, attack=0.012, release=0.025,
                     harmonics=[(2.0, 0.45), (3.0, 0.20)])
            cur += d + 0.11

    def add_click(t0, pitch=920.0):
        add_tone(t0, 0.042, pitch, 0.065, attack=0.002, release=0.032,
                 harmonics=[(1.5, 0.25)])

    # 1. Layer all voiceover clips at their exact globalStart timestamps
    voice_gain = 1.45  # Clean +3.2 dB lift so voice is warm and upfront
    for sc in TIMELINE:
        for b in sc.get("beats", []):
            clip_path = b.get("wav")
            if not clip_path or not os.path.exists(clip_path):
                continue
            raw_bytes = subprocess.check_output(
                ["ffmpeg", "-v", "error", "-i", clip_path,
                 "-f", "s16le", "-ac", "1", "-ar", str(sr), "-"],
                stderr=subprocess.DEVNULL,
            )
            samples = struct.unpack(f"<{len(raw_bytes) // 2}h", raw_bytes)
            i0 = int(round(b["globalStart"] * sr))
            for k, smp in enumerate(samples):
                idx = i0 + k
                if 0 <= idx < n_samples:
                    buf[idx] += (smp / 32768.0) * voice_gain

    # 2. Layer gentle chapter chimes, button clicks, and authentic rumble buzzes synced to beats
    chime_notes = [523.25, 587.33, 659.25, 698.46, 783.99, 659.25, 739.99, 880.0, 1046.5]
    by_name = {sc["scene"]: sc for sc in TIMELINE}

    for idx, sc in enumerate(TIMELINE):
        if idx > 0:
            f = chime_notes[idx % len(chime_notes)]
            add_tone(sc["start"] + 0.04, 0.25, f, 0.05, attack=0.01, release=0.20,
                     harmonics=[(2.0, 0.20)])

    # Claw X tap click
    sc_claw = by_name["claw"]
    b2s, _ = beat_span(sc_claw, 2, (12.96, 20.94))
    add_click(sc_claw["start"] + b2s + 0.55, 1020.0)

    # Pulley A clicks
    sc_pul = by_name["pulley"]
    b1s, b1e = beat_span(sc_pul, 1, (10.33, 19.26))
    add_click(sc_pul["start"] + lerp(b1s, b1e, 0.34), 880.0)
    add_click(sc_pul["start"] + lerp(b1s, b1e, 0.78), 740.0)

    # Tuning D-pad clicks
    sc_tun = by_name["tuning"]
    tb0s, tb0e = beat_span(sc_tun, 0, (0.35, 8.90))
    tb1s, tb1e = beat_span(sc_tun, 1, (9.18, 19.48))
    for f in (0.36, 0.45, 0.54, 0.63, 0.72):
        add_click(sc_tun["start"] + lerp(tb0s, tb0e, f), 660.0)
    add_click(sc_tun["start"] + lerp(tb0s, tb0e, 0.85), 820.0)
    for f in (0.32, 0.41, 0.50, 0.59, 0.68):
        add_click(sc_tun["start"] + lerp(tb1s, tb1e, f), 900.0)

    # Reverse L1 rumbles (".")
    sc_rev = by_name["reverse"]
    rb0s, rb0e = beat_span(sc_rev, 0, (0.35, 10.0))
    rb1s, rb1e = beat_span(sc_rev, 1, (10.28, 18.4))
    add_rumble(sc_rev["start"] + lerp(rb0s, rb0e, 0.56), ".")
    add_rumble(sc_rev["start"] + lerp(rb1s, rb1e, 0.78) + 0.12, ".")

    # Tank enter ("--") and exit ("..") rumbles
    sc_tnk = by_name["tank"]
    tk0s, tk0e = beat_span(sc_tnk, 0, (0.35, 9.40))
    tk3s, tk3e = beat_span(sc_tnk, 3, (26.79, 32.69))
    add_rumble(sc_tnk["start"] + lerp(tk0s, tk0e, 0.38) + 1.4, "--")
    add_rumble(sc_tnk["start"] + lerp(tk3s, tk3e, 0.55), "..")

    # Auto finish ("-") and cancel ("...") rumbles
    sc_aut = by_name["auto"]
    ab0s, ab0e = beat_span(sc_aut, 0, (0.35, 16.0))
    ab1s, ab1e = beat_span(sc_aut, 1, (16.3, 27.0))
    add_click(sc_aut["start"] + lerp(ab0s, ab0e, 0.22), 880.0)
    add_rumble(sc_aut["start"] + lerp(ab0s, ab0e, 0.82), "-")
    add_click(sc_aut["start"] + ab1s + 0.45, 880.0)
    add_click(sc_aut["start"] + lerp(ab1s, ab1e, 0.38), 620.0)
    add_rumble(sc_aut["start"] + lerp(ab1s, ab1e, 0.38) + 0.45, "...")

    # Soft chord on cheat sheet outro
    sc_sum = by_name["summary"]
    for freq in (523.25, 659.25, 783.99):
        add_tone(sc_sum["start"] + 0.08, 0.9, freq, 0.035, attack=0.04, release=0.75)

    # Soft-clip limiter + write 16-bit mono WAV
    raw = bytearray()
    for s in buf:
        # Smooth tanh soft limiter prevents any digital clipping
        s = math.tanh(s * 0.92) / 0.95
        val = int(max(-1.0, min(1.0, s)) * 32767)
        raw += struct.pack("<h", val)

    with wave.open(wav_path, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(sr)
        wf.writeframes(bytes(raw))


# ---------------------------------------------------------------------------
# CLI Entrypoint
# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--preview", action="store_true",
                        help="Render keyframe PNG previews for every scene")
    parser.add_argument("--manifest", default=None,
                        help="Path to voice_manifest.json from Kokoro TTS")
    parser.add_argument("--out-dir", default=os.path.dirname(os.path.abspath(__file__)))
    args = parser.parse_args()

    init_timeline(args.manifest)

    out_dir = args.out_dir
    os.makedirs(out_dir, exist_ok=True)

    # Export printable cheat sheet PNG
    cs_path = os.path.join(out_dir, "controller_cheatsheet.png")
    surf = cairo.ImageSurface(cairo.FORMAT_ARGB32, W, H)
    ctx = cairo.Context(surf)
    ctx.set_antialias(cairo.ANTIALIAS_BEST)
    render_summary(ctx, 1.0, TIMELINE[-1], 0.0, static_cheatsheet=True)
    surf.write_to_png(cs_path)
    print(f"Saved cheat sheet: {cs_path}")

    if args.preview:
        prev_dir = os.path.join(out_dir, "_previews")
        os.makedirs(prev_dir, exist_ok=True)
        for idx, sc in enumerate(TIMELINE):
            name = sc["scene"]
            dur = sc["duration"]
            # Sample key lively fractions inside each scene
            fracs = {
                "intro":   [0.35],
                "drive":   [0.25],
                "claw":    [0.48, 0.80],
                "pulley":  [0.32, 0.56],
                "tuning":  [0.35],
                "reverse": [0.55],
                "tank":    [0.19, 0.42],
                "auto":    [0.36, 0.72],
                "summary": [0.35],
            }[name]
            for s_i, fr in enumerate(fracs):
                f_idx = int((sc["start"] + dur * fr) * FPS)
                s = render_frame_surface(f_idx)
                p = os.path.join(prev_dir, f"{idx:02d}_{name}_{s_i}.png")
                s.write_to_png(p)
                print(f"Preview: {p}")
        return

    wav_path = os.path.join(out_dir, "_audio.wav")
    mp4_path = os.path.join(out_dir, "driver_tutorial.mp4")

    print(f"Mixing voiceover + SFX audio ({TOTAL_DURATION:.2f}s)...")
    build_mixed_audio_wav(wav_path)

    ffmpeg_cmd = [
        "ffmpeg", "-y",
        "-f", "rawvideo",
        "-vcodec", "rawvideo",
        "-pix_fmt", "bgra",
        "-s", f"{W}x{H}",
        "-r", str(FPS),
        "-i", "-",
        "-i", wav_path,
        "-c:v", "libx264",
        "-preset", "medium",
        "-crf", "18",
        "-pix_fmt", "yuv420p",
        "-c:a", "aac",
        "-ar", "44100",
        "-b:a", "192k",
        "-movflags", "+faststart",
        "-shortest",
        mp4_path,
    ]

    workers = max(1, min(10, (os.cpu_count() or 4) - 1))
    print(f"Rendering {TOTAL_FRAMES} frames ({TOTAL_DURATION:.1f}s @ {FPS}fps) using {workers} workers...")

    proc = subprocess.Popen(ffmpeg_cmd, stdin=subprocess.PIPE, stderr=subprocess.PIPE)
    batch_size = workers * 4
    with ProcessPoolExecutor(max_workers=workers, initializer=_worker_init, initargs=(MANIFEST_PATH,)) as ex:
        for start in range(0, TOTAL_FRAMES, batch_size):
            end = min(TOTAL_FRAMES, start + batch_size)
            frames = list(ex.map(render_frame_bytes, range(start, end)))
            for fb in frames:
                proc.stdin.write(fb)
            if start % (FPS * 20) < batch_size or end == TOTAL_FRAMES:
                pct = 100.0 * end / TOTAL_FRAMES
                print(f"  {end}/{TOTAL_FRAMES} frames ({pct:.0f}%)", flush=True)

    proc.stdin.close()
    err = proc.stderr.read().decode("utf-8", errors="replace")
    ret = proc.wait()
    if os.path.exists(wav_path):
        os.remove(wav_path)
    if ret != 0:
        print("ffmpeg failed:\n", err, file=sys.stderr)
        sys.exit(ret)

    size_mb = os.path.getsize(mp4_path) / (1024 * 1024)
    print(f"Done! Rendered {mp4_path} ({size_mb:.2f} MB)")


if __name__ == "__main__":
    main()
