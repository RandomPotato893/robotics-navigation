"""Physical description of the robot and its AI Vision sensor, used only by the simulator.

Your robot code never reads this file. It only tells the sim what is plugged in where and how
the real hardware behaves. Replace the PLACEHOLDER values with measurements from your robot.
Units: inches, seconds, degrees.
"""

ROBOT = {
    # The robot's solid parts, seen from above. Robot coordinates: x forward from the turning
    # center (the middle of the wheel axle), y to the left. "z" is the height range each part
    # fills, so the base can pass over a 3.6" table top but the wheels can't.
    "parts": [
        # 18" round plywood base. Its bottom sits just above the axle (estimated from photos).
        {"name": "base", "shape": "circle", "x": 0.0, "y": 0.0, "r": 9.0, "z": [5.25, 20.0]},
        # Two ~9.5" wooden wheels, 12 3/8" apart center to center (measured), 3/4" thick.
        {"name": "left wheel", "shape": "rect", "x": 0.0, "y": 6.1875, "length": 9.5, "width": 0.75, "z": [0.0, 9.5]},
        {"name": "right wheel", "shape": "rect", "x": 0.0, "y": -6.1875, "length": 9.5, "width": 0.75, "z": [0.0, 9.5]},
        # Caster under the back, below the brain (estimated).
        {"name": "caster", "shape": "rect", "x": -7.0, "y": 0.0, "length": 2.5, "width": 2.0, "z": [0.0, 5.25]},
    ],

    # Ports. Smart ports are 1-21 (as in Ports.PORT1). Three-wire ports are "a"-"h" on the brain.
    # Must match the device setup at the top of your robot code.
    "ports": {
        "left_drive": [1],       # Motor55 smart ports driving the left wheels
        "right_drive": [2],      # Motor55 smart ports driving the right wheels
        "lift": 3,               # Motor55 that raises/lowers the claw
        "claw": "b",             # Servo on brain three-wire port b
        "camera": 5,             # AI Vision sensor smart port
        "lift_pot": None,        # optional Potentiometer three-wire port, e.g. "c"
        "lift_bottom_limit": None,  # optional Limit switch three-wire port, e.g. "d"
    },
    # Set True if that side's motors must be reversed in code to drive forward
    # (matches how the motors are mounted, not what your code does).
    "left_mounted_reversed": False,
    "right_mounted_reversed": True,

    # Drivetrain (2-wire motors through Motor Controller 55, no encoders).
    "top_speed": 24.0,           # PLACEHOLDER in/s at 8 V (motor max voltage) on a full battery
    "track_width": 12.375,       # measured: wheel center to wheel center
    "turn_efficiency": 0.85,     # skid-steer scrub: real turn rate / ideal turn rate
    "deadband_volts": 0.8,       # below this the motors don't overcome friction
    "spinup_time": 0.12,         # seconds to reach ~63% of commanded speed
    "brake_time": 0.06,          # BRAKE stopping time constant
    "coast_time": 0.25,          # COAST stopping time constant
    "side_mismatch": 0.05,       # each run, each side's speed is off by up to this fraction
    "speed_noise": 0.03,         # random wobble in speed, fraction of current speed
    "battery_volts": (12.4, 13.0),  # each run picks a battery voltage in this range

    # Lift and claw. The plate is held level in front of the robot.
    "claw_reach": 9.5,           # ESTIMATE (photos): wheel axle -> plate center
    "lift_min": 0.5,             # PLACEHOLDER plate bottom height at the lowest lift position
    "lift_max": 14.0,            # PLACEHOLDER plate bottom height at the highest lift position
    "lift_speed": 6.0,           # PLACEHOLDER in/s at 8 V
    "lift_start": 5.0,           # plate bottom height when the run starts (above the 3.6" table tops)
    "claw_open_deg": 20,         # servo positions >= this open the claw (servo range is -50..50)
    "claw_start_deg": -30,       # servo position at the start (closed)
    "servo_speed": 300,          # deg/s the servo turns
    "pot_degrees_per_inch": 12.0,  # if lift_pot is set: pot angle change per inch of lift
    "pot_at_lift_min": 40.0,     # pot angle (deg) at the lowest lift position

    # The meal stacked on the plate (blocks the camera if it is in the way).
    "meal_height": 3.0,          # PLACEHOLDER height of ingredients above the plate
}

CAMERA = {
    # Where the AI Vision sensor sits on the robot (up on the claw arm, out over the plate).
    "forward": 8.5,              # measured: lens is 8 1/2" in front of the wheel axle
    "left": -4.1875,             # measured: 2" in from the right wheel = 4 3/16" right of center
    "height": 16.375,            # measured: lens is 16 3/8" above the floor
    "pitch_down": 26.0,          # from the camera recording (3 tags agree within 1 degree); check with a phone level
    "yaw_left": 0.0,             # degrees turned left (0 = straight ahead)

    # Parts of our own robot that cover the image: [u0, v0, u1, v1] pixel boxes.
    # None: from this spot the camera looks out over the plate (nothing of the robot shows in
    # the camera recording).
    "self_mask": [],

    # Sensor optics. 320x240 image, 74 deg horizontal field of view (VEX KB).
    "image_width": 320,
    "image_height": 240,
    "focal_px": 212.3,           # = 160 / tan(37 deg)
    "distortion_k1": 0.0,        # radial lens distortion; unknown, calibrate on the real sensor

    # AprilTag pipeline timing. VEX staff: AprilTag detection runs ~5-15 fps.
    "fps": 10.0,
    "fps_jitter": 0.2,           # +/- fraction of frame period
    "latency": 0.05,             # seconds from capture until take_snapshot can see it (estimate)
    "exposure": 0.012,           # seconds; longer = more motion blur (estimate)
    "boot_time": 1.0,            # no data for this long after the program starts (estimate)

    # Detection limits (estimates; tune against real measurements).
    "min_module_px": 1.6,        # detection starts failing when one tag square is this small...
    "good_module_px": 2.6,       # ...and is reliable once squares are at least this big
    "max_view_angle": 75.0,      # tags seen more edge-on than this are never detected (a guess: the real
                                 # sensor read wall tags out to 68 degrees in our recordings, at least)
    "max_view_angle_flat": 58.0, # the same, for tags lying flat on a table. Much tighter: in our Nov 12
                                 # recording the sensor read a table's tag at 52-58 degrees but not at
                                 # 59-61 (about 20" from the lens), even parked. Lights glare off it.
    "edge_margin_px": 2,         # the whole tag must be at least this far inside the image
    "dropout": 0.03,             # chance a perfectly visible tag is still missed in a frame
    "corner_noise_px": 0.35,     # random jitter on each corner before rounding to whole pixels

    # Sensor behaviors VEX doesn't document. These are guesses: robot code shouldn't depend on
    # them (sim.stress flips each one to check). Set them once camera_probe.py shows the truth.
    # Which printed corner the sensor lists 1st..4th: 0 top-left, 1 top-right, 2 bottom-right,
    # 3 bottom-left. (The AprilTag library's own order would be [3, 2, 1, 0].)
    "corner_order": [0, 1, 2, 3],
    # "frame": timestamp() changes only when the camera has a new frame.
    # "status": it ticks every 10 ms whether or not the picture changed.
    "timestamp": "frame",
    "empty_snapshot_is_none": False,  # take_snapshot gives None (not an empty tuple) with no tags
}
