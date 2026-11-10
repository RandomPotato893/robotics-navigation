"""Fake `vex` module: the subset of the VEXcode V5 Python API a BEST robot uses.

Names, arguments, and defaults follow VEX's official SDK stub (V5_1_0_1_25 vex.py), so code
that runs here should run on the brain. Devices are wired to the simulated robot using the
ports in sim/robot_config.py.
"""
import math

from . import camera

_world = None  # set by sim.run before robot code is executed


def _w():
    _world.api_call()
    return _world


# ---------------- enums and constants ----------------
class vexEnum:
    def __init__(self, value, name):
        self.value, self.name = value, name

    def __str__(self):
        return self.name

    __repr__ = __str__


def _enum(cls_name, **members):
    cls = type(cls_name, (), {})
    for name, (value, label) in members.items():
        setattr(cls, name, vexEnum(value, label))
    return cls


Ports = type("Ports", (), {f"PORT{i}": i - 1 for i in range(1, 23)})
PercentUnits = _enum("PercentUnits", PERCENT=(0, "PERCENT"))
TimeUnits = _enum("TimeUnits", SECONDS=(0, "SECONDS"), SEC=(0, "SECONDS"), MSEC=(1, "MSEC"))
VoltageUnits = _enum("VoltageUnits", VOLT=(0, "VOLT"), MV=(0, "mV"))
CurrentUnits = _enum("CurrentUnits", AMP=(0, "AMP"))
RotationUnits = _enum("RotationUnits", DEG=(0, "DEG"), REV=(1, "REV"), RAW=(99, "RAW"))
VelocityUnits = _enum("VelocityUnits", PERCENT=(0, "PCT"), RPM=(1, "RPM"), DPS=(2, "DPS"))
AnalogUnits = _enum("AnalogUnits", PCT=(0, "PCT"), EIGHTBIT=(0, "8BIT"), TENBIT=(0, "10BIT"),
                    TWELVEBIT=(0, "12BIT"), MV=(0, "MV"))
TemperatureUnits = _enum("TemperatureUnits", CELSIUS=(0, "CELSIUS"), FAHRENHEIT=(0, "FAHRENHEIT"))
DirectionType = _enum("DirectionType", FORWARD=(0, "FORWARD"), REVERSE=(1, "REVERSE"), UNDEFINED=(2, "UNDEFINED"))
TurnType = _enum("TurnType", LEFT=(0, "LEFT"), RIGHT=(1, "RIGHT"), UNDEFINED=(2, "UNDEFINED"))
BrakeType = _enum("BrakeType", COAST=(0, "COAST"), BRAKE=(1, "BRAKE"), HOLD=(2, "HOLD"))
ControllerType = _enum("ControllerType", PRIMARY=(0, "PRIMARY"), PARTNER=(1, "PARTNER"))
Color = _enum("Color", BLACK=(0, "BLACK"), WHITE=(1, "WHITE"), RED=(2, "RED"), GREEN=(3, "GREEN"),
              BLUE=(4, "BLUE"), YELLOW=(5, "YELLOW"), ORANGE=(6, "ORANGE"), PURPLE=(7, "PURPLE"))

PERCENT = PercentUnits.PERCENT
FORWARD, REVERSE = DirectionType.FORWARD, DirectionType.REVERSE
LEFT, RIGHT = TurnType.LEFT, TurnType.RIGHT
DEGREES, TURNS = RotationUnits.DEG, RotationUnits.REV
RPM, DPS = VelocityUnits.RPM, VelocityUnits.DPS
SECONDS, MSEC = TimeUnits.SECONDS, TimeUnits.MSEC
PRIMARY, PARTNER = ControllerType.PRIMARY, ControllerType.PARTNER
COAST, BRAKE, HOLD = BrakeType.COAST, BrakeType.BRAKE, BrakeType.HOLD
VOLT, MV = VoltageUnits.VOLT, VoltageUnits.MV
AIVISION_MAX_OBJECTS = 24


def _seconds(duration, units):
    return duration if units is not None and units.name == "SECONDS" else duration / 1000


def wait(duration, units=MSEC):
    _world.sleep(_seconds(duration, units))


sleep = wait


def _smart_port(port):
    if not isinstance(port, int) or not 0 <= port <= 21:
        raise ValueError(f"expected a smart port like Ports.PORT1, got {port!r}")
    return port + 1


def _three_wire(port):
    if not isinstance(port, _TriportPort):
        raise ValueError(f"expected a three-wire port like brain.three_wire_port.a, got {port!r}")
    return port.letter


def _unused(kind, port):
    _world.note(f"{kind} on port {port} isn't connected to anything in sim/robot_config.py")


# ---------------- brain ----------------
class _TriportPort:
    def __init__(self, letter):
        self.letter = letter

    def __repr__(self):
        return f"three_wire_port.{self.letter}"


class Triport:
    """Three-wire expander. Its ports are named like '10a' in sim/robot_config.py."""

    def __init__(self, port):
        prefix = "" if port is None else str(_smart_port(port))
        for letter in "abcdefgh":
            setattr(self, letter, _TriportPort(prefix + letter))


class Brain:
    class Lcd:
        def print(self, *args, sep=" ", precision=2, **kwargs):
            parts = [f"{a:.{precision}f}" if isinstance(a, float) else str(a) for a in args]
            _w().print_line("[brain screen] " + sep.join(parts))

        def set_cursor(self, row, col): _w()
        def clear_screen(self, color=None): _w()
        def clear_line(self, number=None, color=None): _w()
        def clear_row(self, number=None, color=None): _w()
        def new_line(self): _w()
        def next_row(self): _w()
        def print_at(self, *args, **kwargs): self.print(*args)

    class Battery:
        def capacity(self):
            return round(min(100, max(0, (_w().battery - 11.6) / 1.4 * 100)))

        def voltage(self, units=VoltageUnits.MV):
            v = _w().battery
            return v if units.name == "VOLT" else round(v * 1000)

        def current(self, units=CurrentUnits.AMP):
            return 1.0

    def __init__(self, *args):
        self.screen = Brain.Lcd()
        self.battery = Brain.Battery()
        self.timer = Timer()
        self.three_wire_port = Triport(None)


class Timer:
    def __init__(self):
        self._start = _world.t

    def time(self, units=MSEC):
        t = _w().t - self._start
        return t if units.name == "SECONDS" else t * 1000

    def value(self):
        return _w().t - self._start

    def clear(self):
        self._start = _w().t

    reset = clear

    def system(self):
        return int(_w().t * 1000)

    def system_high_res(self):
        return int(_w().t * 1e6)

    def event(self, callback, delay, arg=()):
        def later():
            wait(delay)
            callback(*arg)
        _world.spawn(later, name="timer event")


class Competition:
    """With no field control (BEST), VEXos runs driver control right away."""

    def __init__(self, driver, autonomous):
        _world.spawn(driver, name="driver_control")

    def is_enabled(self): return True
    def is_driver_control(self): return True
    def is_autonomous(self): return False
    def is_competition_switch(self): return False
    def is_field_control(self): return False


class Thread:
    def __init__(self, callback, arg=()):
        self._task = _world.spawn(callback, arg, name=getattr(callback, "__name__", "thread"))

    def stop(self):
        self._task.killed = True

    @staticmethod
    def sleep_for(duration, units=MSEC):
        wait(duration, units)


# ---------------- controller ----------------
class _Button:
    def __init__(self, name):
        self.name = name

    def pressing(self):
        return self.name in _w().buttons

    def pressed(self, callback, arg=()):
        _world.button_callbacks.setdefault((self.name, "pressed"), []).append((callback, arg))

    def released(self, callback, arg=()):
        _world.button_callbacks.setdefault((self.name, "released"), []).append((callback, arg))


class _Axis:
    def position(self):
        _w()
        return 0  # hands-free: the sim never moves the joysticks

    def value(self):
        _w()
        return 0

    def changed(self, callback, arg=()):
        pass


class Controller:
    class Lcd:
        def print(self, *args, **kwargs):
            _w().print_line("[controller screen] " + " ".join(str(a) for a in args))

        def set_cursor(self, row, col): _w()
        def clear_screen(self): _w()
        def clear_line(self, number=None): _w()
        def clear_row(self, number=None): _w()
        def new_line(self): _w()
        def next_row(self): _w()

    def __init__(self, *args):
        for name in ("A", "B", "X", "Y", "Up", "Down", "Left", "Right", "L1", "L2", "R1", "R2"):
            setattr(self, "button" + name, _Button(name))
        for i in range(1, 5):
            setattr(self, f"axis{i}", _Axis())
        self.screen = Controller.Lcd()

    def rumble(self, pattern):
        _w().print_line(f"[controller rumble] {pattern}")


# ---------------- motors and three-wire devices ----------------
class Motor55:
    """2-wire motor through a Motor Controller 55. No encoder, so no position or velocity."""

    def __init__(self, port, *args):
        self._port = _smart_port(port) if isinstance(port, int) else _three_wire(port)
        self._reversed = bool(args[0]) if args else False
        self._pct = 50.0
        self._brake = "COAST"
        ports = _world.cfg["ports"]
        if self._port not in ports["left_drive"] + ports["right_drive"] + [ports["lift"]]:
            _unused("Motor55", self._port)

    def _out(self, volts):
        volts = max(-8.0, min(8.0, volts))
        _w().motor_out[self._port] = -volts if self._reversed else volts
        _world.motor_brake[self._port] = self._brake

    def spin(self, direction, *args, **kwargs):
        value = args[0] if args else kwargs.get("velocity", kwargs.get("value"))
        units = args[1] if len(args) > 1 else kwargs.get("units", VOLT)
        if value is None:
            volts = 8.0 * self._pct / 100
        elif units.name in ("PERCENT", "PCT"):
            volts = 8.0 * value / 100
        elif units.name == "VOLT":
            volts = value
        elif units.name == "mV":
            volts = value / 1000
        else:
            raise ValueError("Motor55 has no encoder: use PERCENT or VOLT")
        self._out(-volts if direction.name == "REVERSE" else volts)

    def stop(self, mode=None):
        if mode is not None:
            self._brake = mode.name
        self._out(0.0)

    def set_velocity(self, value, units=PERCENT):
        _w()
        self._pct = value

    def set_reversed(self, value):
        _w()
        self._reversed = bool(value)

    def set_stopping(self, value):
        _w()
        self._brake = value.name

    def set_max_torque(self, value, units=CurrentUnits.AMP): _w()
    def current(self, *args): return abs(_w().motor_out.get(self._port, 0.0)) * 0.2
    def temperature(self, *args): return 25
    def get_motor_type(self): return 2
    def get_max_voltage(self): return 8000
    def installed(self): return True
    def timestamp(self): return int(_w().t * 1000)


class Servo:
    """Range is -50 to 50 degrees (VEX). PERCENT maps 0..100 onto that range (UNVERIFIED)."""

    def __init__(self, port):
        self._port = _three_wire(port)
        start = _world.cfg["claw_start_deg"] if self._port == _world.cfg["ports"]["claw"] else 0.0
        _world.servo[self._port] = [start, start]
        if self._port != _world.cfg["ports"]["claw"]:
            _unused("Servo", self._port)

    def set_position(self, value, units=DEGREES):
        deg = value if units.name == "DEG" else value - 50
        _w().servo[self._port][1] = max(-50.0, min(50.0, deg))

    def value(self):
        return round(127 + _w().servo[self._port][1] * 128 / 50)

    def type(self): return 0


class Limit:
    def __init__(self, port):
        self._port = _three_wire(port)
        if self._port != _world.cfg["ports"]["lift_bottom_limit"]:
            _unused("Limit switch", self._port)

    def pressing(self):
        w = _w()
        return 1 if self._port == w.cfg["ports"]["lift_bottom_limit"] and w.lift <= w.cfg["lift_min"] + 0.05 else 0

    value = pressing

    def pressed(self, callback, arg=()): _world.note("Limit.pressed callbacks aren't simulated; poll pressing()")
    def released(self, callback, arg=()): pass
    def type(self): return 0


Bumper = Limit


class Potentiometer:
    def __init__(self, port):
        self._port = _three_wire(port)
        if self._port != _world.cfg["ports"]["lift_pot"]:
            _unused("Potentiometer", self._port)

    def angle(self, units=DEGREES):
        w = _w()
        c = w.cfg
        if self._port != c["ports"]["lift_pot"]:
            return 0.0
        deg = c["pot_at_lift_min"] + (w.lift - c["lift_min"]) * c["pot_degrees_per_inch"]
        deg += w.rng.gauss(0, 0.3)
        return deg if units.name == "DEG" else deg / 250 * 100

    def value(self, units=AnalogUnits.TWELVEBIT):
        return round(self.angle() / 250 * 4095)

    def changed(self, callback, arg=()): pass
    def type(self): return 0


PotentiometerV2 = Potentiometer


class AnalogIn:
    def __init__(self, port):
        self._port = _three_wire(port)
        _unused("AnalogIn", self._port)

    def value(self, units=AnalogUnits.TWELVEBIT):
        _w()
        return 0


class DigitalIn(AnalogIn):
    pass


# ---------------- AI Vision ----------------
class Colordesc:
    def __init__(self, index, red, green, blue, hangle, hdsat):
        self.id = index


class Codedesc:
    def __init__(self, index, c1, c2, *args):
        self.id = index


class Tagdesc:
    def __init__(self, index):
        self.id = index


class AiObjdesc:
    def __init__(self, index):
        self.id = index


class AiVisionObject:
    class Tag:
        def __init__(self, x=(0, 0, 0, 0), y=(0, 0, 0, 0)):
            self.x, self.y = x, y

    def __init__(self, data=None):
        d = data or {}
        self.id = d.get("id", 0)
        self.type = d.get("type", 0)
        self.originX, self.originY = d.get("originX", 0), d.get("originY", 0)
        self.centerX, self.centerY = d.get("centerX", 0), d.get("centerY", 0)
        self.width, self.height = d.get("width", 0), d.get("height", 0)
        self.exists = data is not None
        self.angle = d.get("angle", 0)
        self.score = d.get("score", 0)
        self.area = d.get("area", 0)
        self.classname = d.get("classname", "")
        self.color = Color.RED
        self.tag = AiVisionObject.Tag(d.get("tag_x", (0, 0, 0, 0)), d.get("tag_y", (0, 0, 0, 0)))

    def __repr__(self):
        return (f"AiVisionObject(id={self.id}, centerX={self.centerX}, centerY={self.centerY}, "
                f"width={self.width}, height={self.height}, angle={self.angle})")


class AiVision:
    COLOR_OBJECT, CODE_OBJECT, AI_OBJECT, TAG_OBJECT = 1, 2, 4, camera.TAG_OBJECT
    ALL_TAGS = Tagdesc(0xFFFF)
    ALL_COLORS = Colordesc(0xFFFF, 0, 0, 0, 0, 0)
    ALL_CODES = Codedesc(0xFFFF, ALL_COLORS, ALL_COLORS)
    ALL_AIOBJS = AiObjdesc(0xFFFF)
    ALL_OBJECTS = 0xFFFF
    TAG_CIRCLE21H7, TAG_16H5, TAG_25H9, TAG_36H11 = 0, 1, 2, 3
    FLG_COLORMERGE, FLG_OVLENABLE = 0x10, 0x80

    def __init__(self, port, *args):
        self._port = _smart_port(port)
        if self._port != _world.cfg["ports"]["camera"]:
            _unused("AiVision", self._port)
        self._tags_on = True
        self._family = 0
        self._last = ()

    def take_snapshot(self, index, count=8):
        w = _w()
        frame = w.latest_frame()
        objs = ()
        wants_tags = index is AiVision.ALL_OBJECTS or isinstance(index, Tagdesc)
        if not wants_tags:
            w.note("AI Vision colors and AI objects aren't simulated; only AprilTags")
        elif frame and self._tags_on and self._family == 0 and self._port == w.cfg["ports"]["camera"]:
            match = [o for o in frame["objects"] if index is AiVision.ALL_OBJECTS
                     or index.id == 0xFFFF or o["id"] == index.id]
            objs = tuple(AiVisionObject(o) for o in match[:max(1, min(24, count))])
            for o in objs:  # (corner order is one of the sensor's undocumented behaviors)
                o.tag.x = tuple(o.tag.x[k] for k in w.cam["corner_order"])
                o.tag.y = tuple(o.tag.y[k] for k in w.cam["corner_order"])
        self._last = objs
        w.snapshots.append([round(w.t, 3), [o.id for o in objs]])
        return None if w.cam["empty_snapshot_is_none"] and not objs else objs

    def object_count(self):
        _w()
        return len(self._last)

    def largest_object(self):
        _w()
        return self._last[0] if self._last else None

    def installed(self):
        return True

    def timestamp(self):
        w = _w()
        if w.cam["timestamp"] == "status":
            return int(w.t * 100) * 10
        frame = w.latest_frame()
        return int(frame["t"] * 1000) if frame else 0

    def tag_detection(self, enable):
        _w()
        self._tags_on = bool(enable)

    def set_tag_family(self, f):
        _w()
        self._family = f
        if f != 0:
            _world.note("the field uses Circle21h7 tags; other families detect nothing")

    def color_detection(self, enable, merge=False): _w()
    def model_detection(self, enable): _w()
    def set(self, desc): _w()
    def start_awb(self): _w()
    def status_overlay(self, enable): _w()
    def usb_overlay(self, enable): _w()
    def debug_get(self, *args): _w()


class Motor:
    def __init__(self, *args, **kwargs):
        raise NotImplementedError("V5 smart motors aren't simulated; the BEST kit uses Motor55")


class Inertial:
    def __init__(self, *args, **kwargs):
        raise NotImplementedError("No inertial sensor in the simulated robot")
