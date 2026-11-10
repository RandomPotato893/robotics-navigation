"""The simulated robot, field, and clock.

Time only moves when robot code calls wait() (or makes lots of API calls), exactly like a
program on the V5 brain where nothing else happens until your loop sleeps. Each VEX Thread
runs as a real Python thread, but only one runs at a time, so runs are repeatable per seed.
"""
import math
import random
import threading
import traceback

from . import camera, field

DT = 0.005            # physics step, seconds
SAMPLE_EVERY = 0.02   # replay sample rate, seconds
CALL_COST = 20e-6     # each VEX API call "uses" this much time, so busy loops still advance
MAX_VOLTS = 8.0       # Motor55.get_max_voltage() == 8000 mV
PLATE_RADIUS = 5.22   # 10.44" plates
PLATE_THICK = 0.78
MEAL_RADIUS = 2.8     # 5" square ingredients, as a cylinder
STEM_RADIUS = 0.5     # the 1/2" PVC stem the ingredients stack on (pipe + coupler + cap)
STEM_HEIGHT = 7.0

DOORWAYS = {
    # Start just outside each Dining Room doorway, facing in.
    "top-left": (-54, 82, 270), "top-right": (54, 82, 270),
    "bottom-left": (-54, -82, 90), "bottom-right": (54, -82, 90),
}


class SimStop(Exception):
    """Raised inside robot threads to end the run."""


class Task:
    def __init__(self, world, fn, args, name):
        self.world, self.fn, self.args, self.name = world, fn, args, name
        self.wake = world.t
        self.go = threading.Event()
        self.done = self.killed = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        self.go.wait()
        self.go.clear()
        try:
            if not (self.killed or self.world.stopping):
                self.fn(*self.args)
        except SimStop:
            pass
        except BaseException:
            self.world.error = traceback.format_exc()
            self.world.stopping = True
        finally:
            self.done = True
            self.world.yielded.set()


class World:
    def __init__(self, robot_cfg, cam_cfg, start, seed=1, duration=30.0, presses=(), occupied=()):
        self.cfg, self.cam = robot_cfg, cam_cfg
        self.rng = random.Random(seed)
        self.cam_rng = random.Random(seed * 7919 + 1)
        self.seed, self.duration = seed, duration
        self.t = 0.0
        self.x, self.y, self.heading = start
        self.vl = self.vr = 0.0
        self.noise_l = self.noise_r = 0.0
        m = robot_cfg["side_mismatch"]
        self.gain_l = 1 + self.rng.uniform(-m, m)
        self.gain_r = 1 + self.rng.uniform(-m, m)
        self.battery = self.rng.uniform(*robot_cfg["battery_volts"])
        self.lift = robot_cfg["lift_start"]
        self.servo = {}                # three-wire letter -> [current deg, target deg]
        self.motor_out = {}            # smart port -> output volts (after code's reverse flag)
        self.motor_brake = {}          # smart port -> "COAST" / "BRAKE" / "HOLD"
        self.plate = "held"            # held / table N / floor
        self.plate_pos = None
        self.placed = [(field.TABLES[i][0], field.TABLES[i][1], i) for i in occupied]
        self.result = {"placed_on": None, "covers_tag": False, "points": 0}
        self.in_contact = None
        self.was_in_room = False
        # Points every ~1" around each part's outline (robot coordinates) with the heights it fills.
        self.outline = []
        for part in robot_cfg["parts"]:
            self.outline += [(a, b, part["z"][0], part["z"][1]) for a, b in outline_points(part)]
        self.body_radius = max(math.hypot(a, b) for a, b, _, _ in self.outline)

        self.presses = sorted(presses)  # (time, button, hold seconds)
        self.buttons = set()
        self.button_callbacks = {}     # (button, "pressed"/"released") -> [(fn, args)]

        self.pose_history = [(0.0, self.x, self.y, self.heading)]
        self.next_frame = cam_cfg["boot_time"]
        self.frames = []
        self.next_sample = 0.0
        self.samples, self.events, self.log, self.snapshots = [], [], [], []

        self.tasks = []
        self.current = None
        self.yielded = threading.Event()
        self.stopping = False
        self.error = None
        self.call_debt = 0.0

    # ---------- scheduler ----------
    def spawn(self, fn, args=(), name="thread"):
        task = Task(self, fn, args, name)
        self.tasks.append(task)
        return task

    def run(self, main_fn):
        self.spawn(main_fn, name="main")
        while not self.stopping:
            alive = [t for t in self.tasks if not t.done]
            if not alive:
                self.note("program ended")
                break
            task = min(alive, key=lambda t: t.wake)
            if task.wake > self.duration:
                self.advance_to(self.duration)
                break
            if task.wake > self.t + 1e-9:
                self.advance_to(task.wake)
                continue  # button callbacks may have spawned earlier tasks
            self.current = task
            self.yielded.clear()
            task.go.set()
            self.yielded.wait()
        self.stopping = True
        for task in self.tasks:
            task.go.set()
        for task in self.tasks:
            task.thread.join(timeout=1)
        self.finish()

    def sleep(self, seconds):
        """Called from robot code: pause this thread and let simulated time move."""
        task = self.current
        self.call_debt = 0.0
        task.wake = self.t + max(0.0, seconds)
        self.yielded.set()
        task.go.wait()
        task.go.clear()
        if self.stopping or task.killed:
            raise SimStop()

    def api_call(self):
        self.call_debt += CALL_COST
        if self.call_debt >= 0.001:
            self.sleep(self.call_debt)

    # ---------- physics ----------
    def advance_to(self, target):
        while self.t < target - 1e-9:
            self.step(min(DT, target - self.t))

    def step(self, dt):
        self.t += dt
        self.handle_buttons()
        self.drive(dt)
        self.move_lift(dt)
        self.move_servos(dt)
        if self.t >= self.next_frame:
            self.capture_frame()
        if self.t >= self.next_sample:
            self.record_sample()
            self.next_sample += SAMPLE_EVERY

    def side_volts(self, ports, mounted_reversed):
        if not ports:
            return 0.0, "COAST"
        volts = sum(self.motor_out.get(p, 0.0) for p in ports) / len(ports)
        brake = self.motor_brake.get(ports[0], "COAST")
        return (-volts if mounted_reversed else volts), brake

    def wheel_speed(self, v, volts, brake, gain, dt):
        c = self.cfg
        db = c["deadband_volts"]
        mag = max(0.0, abs(volts) - db) / (MAX_VOLTS - db)
        target = math.copysign(mag, volts) * c["top_speed"] * gain * min(1.0, self.battery / 12.8)
        if target == 0:
            tau = c["coast_time"] if brake == "COAST" else c["brake_time"]
        else:
            tau = c["spinup_time"]
        return v + (target - v) * (1 - math.exp(-dt / tau))

    def drive(self, dt):
        c, ports = self.cfg, self.cfg["ports"]
        lv, lb = self.side_volts(ports["left_drive"], c["left_mounted_reversed"])
        rv, rb = self.side_volts(ports["right_drive"], c["right_mounted_reversed"])
        self.vl = self.wheel_speed(self.vl, lv, lb, self.gain_l, dt)
        self.vr = self.wheel_speed(self.vr, rv, rb, self.gain_r, dt)
        # Slowly wandering speed error per side (carpet, wheel slip, motor variation).
        k = math.sqrt(2 * dt / 0.3) * c["speed_noise"]
        self.noise_l += -self.noise_l / 0.3 * dt + k * self.rng.gauss(0, 1)
        self.noise_r += -self.noise_r / 0.3 * dt + k * self.rng.gauss(0, 1)
        vl, vr = self.vl * (1 + self.noise_l), self.vr * (1 + self.noise_r)

        v = (vl + vr) / 2
        w = (vr - vl) / c["track_width"] * c["turn_efficiency"]
        h = math.radians(self.heading) + w * dt / 2
        nx, ny = self.x + v * math.cos(h) * dt, self.y + v * math.sin(h) * dt
        nh = (self.heading + math.degrees(w * dt)) % 360

        hit = self.collision(nx, ny, nh, self.lift)
        if hit:
            if hit != self.in_contact:
                self.event("collision", f"hit {hit}")
            self.in_contact = hit
            self.vl = self.vr = 0.0  # stalled against it
        else:
            self.in_contact = None
            self.x, self.y, self.heading = nx, ny, nh
            self.pose_history.append((self.t, nx, ny, nh))
            if len(self.pose_history) > 200:
                del self.pose_history[:100]
        self.track_room()

    def plate_center(self, x=None, y=None, heading=None):
        x = self.x if x is None else x
        y = self.y if y is None else y
        h = math.radians(self.heading if heading is None else heading)
        r = self.cfg["claw_reach"]
        return x + r * math.cos(h), y + r * math.sin(h)

    def collision(self, x, y, heading, lift):
        """Name of whatever the robot (or the plate it carries) would overlap at this pose."""
        c = self.cfg
        h = math.radians(heading)
        ca, sa = math.cos(h), math.sin(h)
        held = self.plate == "held"
        reach = c["claw_reach"] + PLATE_RADIUS if held else 0
        radius = max(self.body_radius, reach) + 1
        nearby = [b for b in field.BOXES
                  if b[0] - radius < x < b[3] + radius and b[1] - radius < y < b[4] + radius]
        meals = [m for m in self.cylinders() if not m[5].startswith("your")
                 and math.hypot(m[0] - x, m[1] - y) < radius + m[2]]
        if not nearby and not meals:
            return None
        points = [(x + a * ca - b * sa, y + a * sa + b * ca, z0, z1) for a, b, z0, z1 in self.outline]
        for box in nearby:
            for px, py, z0, z1 in points:
                if box[2] < z1 and box[5] > z0 and box[0] < px < box[3] and box[1] < py < box[4]:
                    return box[6]
        for mx, my, r, mz0, mz1, name in meals:
            for px, py, z0, z1 in points:
                if mz0 < z1 and mz1 > z0 and (px - mx) ** 2 + (py - my) ** 2 < r * r:
                    return name
        if held:
            px, py = self.plate_center(x, y, heading)
            top = lift + PLATE_THICK + c["meal_height"]
            for box in nearby:
                if box[5] > lift and box[2] < top and circle_hits_rect(px, py, PLATE_RADIUS, box):
                    return box[6] + " (with the plate)"
            for mx, my, r, mz0, mz1, name in meals:
                if mz1 > lift and mz0 < top and math.hypot(px - mx, py - my) < PLATE_RADIUS + r:
                    return name + " (with the plate)"
        return None

    def track_room(self):
        inside = field.in_room(self.x, self.y)
        if inside and not self.was_in_room:
            self.event("entered", "entered the Dining Room")
        if self.was_in_room and not inside:
            side = ("top" if self.y > 0 else "bottom") + ("-left" if self.x < 0 else "-right")
            self.event("exited", f"left the Dining Room through the {side} doorway")
        self.was_in_room = inside

    def move_lift(self, dt):
        c = self.cfg
        volts = self.motor_out.get(c["ports"]["lift"], 0.0)
        db = c["deadband_volts"]
        speed = math.copysign(max(0.0, abs(volts) - db) / (MAX_VOLTS - db), volts) * c["lift_speed"]
        new = min(c["lift_max"], max(c["lift_min"], self.lift + speed * dt))
        if self.plate == "held" and new < self.lift:
            px, py = self.plate_center()
            # A plate lowered onto a table stops on the table top.
            for tx, ty in field.TABLES.values():
                if self.lift >= field.TABLE_TOP_Z and circle_hits_rect(
                        px, py, PLATE_RADIUS, (tx - 6, ty - 6, 0, tx + 6, ty + 6)):
                    new = max(new, field.TABLE_TOP_Z)
            if self.collision(self.x, self.y, self.heading, new):
                new = self.lift
        self.lift = new

    def move_servos(self, dt):
        for letter, s in self.servo.items():
            step = self.cfg["servo_speed"] * dt
            s[0] += max(-step, min(step, s[1] - s[0]))
            if letter == self.cfg["ports"]["claw"] and self.plate == "held" and s[0] >= self.cfg["claw_open_deg"]:
                self.release()

    def release(self):
        px, py = self.plate_center()
        self.plate_pos = (px, py, self.lift)
        self.event("release", f"claw opened with the plate {self.lift:.1f}\" up at ({px:.1f}, {py:.1f})")
        res = self.result
        for i, (tx, ty) in field.TABLES.items():
            on_top = abs(px - tx) <= 6 and abs(py - ty) <= 6
            if on_top and self.lift >= field.TABLE_TOP_Z - 0.05:
                if any(p[2] == i for p in self.placed):
                    self.plate = "floor"
                    self.event("penalty", f"table {i} already has a meal (20 second penalty)")
                    return
                self.plate = f"table {i}"
                self.plate_pos = (px, py, field.TABLE_TOP_Z)
                self.placed.append((px, py, i))
                gap = max(math.dist((px, py), c[:2]) for c in field.tag_corners(i))
                res["placed_on"], res["covers_tag"] = i, gap <= PLATE_RADIUS
                res["points"] = 50 if res["covers_tag"] else 0
                off = math.dist((px, py), (tx, ty))
                self.event("score" if res["covers_tag"] else "no score",
                           f"plate on table {i}, {off:.1f}\" from center, "
                           + ("covers the tag square: +50" if res["covers_tag"] else "does NOT fully cover the tag square"))
                return
            if circle_hits_rect(px, py, PLATE_RADIUS, (tx - 6, ty - 6, 0, tx + 6, ty + 6)) and self.lift >= field.TABLE_TOP_Z:
                self.plate = "floor"
                self.plate_pos = (px, py, 0.0)
                self.event("no score", f"plate hung off the edge of table {i} and tipped onto the floor")
                return
        self.plate = "floor"
        self.plate_pos = (px, py, 0.0)
        self.event("no score", "plate dropped on the floor")

    # ---------- camera ----------
    def pose_at(self, t):
        for pt, x, y, h in reversed(self.pose_history):
            if pt <= t:
                return (x, y, h)
        return self.pose_history[0][1:]

    def cylinders(self):
        c = self.cfg
        cyl = []
        if self.plate == "held":
            px, py = self.plate_center()
            base = self.lift
            cyl.append((px, py, PLATE_RADIUS, base, base + PLATE_THICK, "your plate"))
            cyl.append((px, py, MEAL_RADIUS, base, base + PLATE_THICK + c["meal_height"], "your meal"))
            cyl.append((px, py, STEM_RADIUS, base, base + PLATE_THICK + STEM_HEIGHT, "your plate's stem"))
        for px, py, i in self.placed:
            z = field.TABLE_TOP_Z
            # The meal we just delivered sits where it already was under our robot: it doesn't block us.
            whose = "your delivered" if self.plate == f"table {i}" else "a"
            cyl.append((px, py, PLATE_RADIUS, z, z + PLATE_THICK, whose + " plate on a table"))
            cyl.append((px, py, MEAL_RADIUS, z, z + PLATE_THICK + c["meal_height"], whose + " meal on a table"))
            cyl.append((px, py, STEM_RADIUS, z, z + PLATE_THICK + STEM_HEIGHT, whose + " plate's stem on a table"))
        return cyl

    def capture_frame(self):
        cam = self.cam
        now = (self.x, self.y, self.heading)
        objs, rejected = camera.capture(now, self.pose_at(self.t - cam["exposure"]), self.cylinders(), cam, self.cam_rng)
        self.frames.append({"t": round(self.t, 4), "avail": round(self.t + cam["latency"], 4),
                            "objects": objs, "rejected": rejected})
        period = 1 / cam["fps"]
        self.next_frame += period * (1 + self.rng.uniform(-cam["fps_jitter"], cam["fps_jitter"]))

    def latest_frame(self):
        for f in reversed(self.frames):
            if f["avail"] <= self.t:
                return f
        return None

    # ---------- controller ----------
    def handle_buttons(self):
        for start, button, hold in self.presses:
            down = start <= self.t < start + hold
            was = button in self.buttons
            if down and not was:
                self.buttons.add(button)
                self.event("button", f"driver pressed {button}")
                self.fire(button, "pressed")
            elif was and not down and self.t >= start + hold:
                self.buttons.discard(button)
                self.fire(button, "released")

    def fire(self, button, kind):
        for fn, args in self.button_callbacks.get((button, kind), []):
            self.spawn(fn, args, name=f"{button} {kind}")

    # ---------- recording ----------
    def record_sample(self):
        claw_deg = self.servo.get(self.cfg["ports"]["claw"], [self.cfg["claw_start_deg"]])[0]
        self.samples.append([round(self.t, 3), round(self.x, 2), round(self.y, 2), round(self.heading, 1),
                             round(self.lift, 2), round(claw_deg, 1), self.plate])

    def event(self, kind, text):
        self.events.append({"t": round(self.t, 3), "type": kind, "text": text})

    def note(self, text):
        self.event("note", text)

    def print_line(self, text):
        self.log.append({"t": round(self.t, 3), "text": text})

    def finish(self):
        self.record_sample()
        if self.error:
            self.event("error", "robot code crashed")
        self.result["time"] = round(self.t, 2)
        self.result["collisions"] = sum(1 for e in self.events if e["type"] == "collision")
        self.result["error"] = self.error


def outline_points(part):
    """Points about 1" apart around a robot part's outline, in robot coordinates."""
    if part["shape"] == "circle":
        n = max(8, int(2 * math.pi * part["r"]))
        return [(part["x"] + part["r"] * math.cos(2 * math.pi * k / n),
                 part["y"] + part["r"] * math.sin(2 * math.pi * k / n)) for k in range(n)]
    hl, hw = part["length"] / 2, part["width"] / 2
    nl, nw = max(1, round(2 * hl)), max(1, round(2 * hw))
    return ([(part["x"] - hl + i * 2 * hl / nl, part["y"] + s * hw) for i in range(nl + 1) for s in (-1, 1)]
            + [(part["x"] + s * hl, part["y"] - hw + i * 2 * hw / nw) for i in range(nw + 1) for s in (-1, 1)])


def circle_hits_rect(cx, cy, r, box):
    nx = max(box[0], min(cx, box[3]))
    ny = max(box[1], min(cy, box[4]))
    return (cx - nx) ** 2 + (cy - ny) ** 2 < r * r
