"""Check that a robot program still works when the real robot isn't quite what the sim assumes.

  python3 -m sim.stress examples/deliver_plate.py
  python3 -m sim.stress examples/deliver_plate.py --runs 100 --only focal

A lot of sim/robot_config.py is estimates and placeholders. Code tuned until it scores in one
simulated robot can fall apart on the real one. This runs the program against a list of "what if
the real robot is like this instead" cases, with a random doorway, start position, and set of
taken tables each run. A case that scores much worse than "as configured" is something to
measure on the real robot (then fix in robot_config.py), or to make the code care less about.
"""
import argparse
import random
from multiprocessing import Pool

from . import robot_config
from .run import run_once
from .world import DOORWAYS

# (name, robot_config.ROBOT changes, robot_config.CAMERA changes)
CASES = [
    ("as configured", {}, {}),
    # The sensor behaviors VEX doesn't document.
    ("camera: corners listed in AprilTag-library order", {}, {"corner_order": [3, 2, 1, 0]}),
    ("camera: corners listed starting one further round", {}, {"corner_order": [1, 2, 3, 0]}),
    ("camera: timestamp ticks every 10 ms", {}, {"timestamp": "status"}),
    ("camera: no tags gives None", {}, {"empty_snapshot_is_none": True}),
    # Camera mounting and lens: how well was it measured?
    ("camera: 1 in lower than measured", {}, {"height": robot_config.CAMERA["height"] - 1}),
    ("camera: 1 in higher than measured", {}, {"height": robot_config.CAMERA["height"] + 1}),
    ("camera: tilted 3 deg less than measured", {}, {"pitch_down": robot_config.CAMERA["pitch_down"] - 3}),
    ("camera: tilted 3 deg more than measured", {}, {"pitch_down": robot_config.CAMERA["pitch_down"] + 3}),
    ("camera: aimed 3 deg left", {}, {"yaw_left": 3}),
    ("camera: aimed 3 deg right", {}, {"yaw_left": -3}),
    ("camera: lens 6% longer (focal_px)", {}, {"focal_px": robot_config.CAMERA["focal_px"] * 1.06}),
    ("camera: lens 6% shorter (focal_px)", {}, {"focal_px": robot_config.CAMERA["focal_px"] * 0.94}),
    ("camera: barrel distortion (k1 -0.12)", {}, {"distortion_k1": -0.12}),
    # How well the sensor really detects tags.
    ("camera: 5 frames/s", {}, {"fps": 5}),
    ("camera: 150 ms behind", {}, {"latency": 0.15}),
    ("camera: misses 20% of frames", {}, {"dropout": 0.2}),
    ("camera: 1 px corner jitter", {}, {"corner_noise_px": 1.0}),
    ("camera: can't read wall tags tilted past 62 deg", {}, {"max_view_angle": 62}),
    ("camera: can't read table tags tilted past 54 deg", {}, {"max_view_angle_flat": 54}),
    ("camera: needs tags 60% bigger", {}, {"min_module_px": 2.6, "good_module_px": 4.0}),
    # The drivetrain.
    ("drive: half as fast", {"top_speed": robot_config.ROBOT["top_speed"] / 2}, {}),
    ("drive: 30% faster", {"top_speed": robot_config.ROBOT["top_speed"] * 1.3}, {}),
    ("drive: motors need 1.6 V to move", {"deadband_volts": 1.6}, {}),
    ("drive: motors move from 0.3 V", {"deadband_volts": 0.3}, {}),
    ("drive: slow to speed up and stop", {"spinup_time": 0.35, "brake_time": 0.25}, {}),
    ("drive: turns scrub a lot", {"turn_efficiency": 0.6}, {}),
    ("drive: one side up to 15% faster", {"side_mismatch": 0.15}, {}),
    ("claw: plate 1 in closer than measured", {"claw_reach": robot_config.ROBOT["claw_reach"] - 1}, {}),
    ("claw: plate 1 in further than measured", {"claw_reach": robot_config.ROBOT["claw_reach"] + 1}, {}),
]


def one(job):
    program, seed, robot, camera, seconds = job
    rng = random.Random(seed)
    x, y, h = DOORWAYS[rng.choice(sorted(DOORWAYS))]
    args = argparse.Namespace(
        door="%f,%f,%f" % (x + rng.uniform(-2, 2), y + rng.uniform(-2, 2), h + rng.uniform(-5, 5)), jitter=False,
        press=["A@0.5"], time=seconds,
        occupied=",".join(str(i) for i in rng.sample(range(9), rng.choice([0, 0, 1, 2, 3, 4, 5, 6]))))
    world = run_once(program, seed, args, echo=False, robot=dict(robot_config.ROBOT, **robot),
                     camera=dict(robot_config.CAMERA, **camera))
    hit = [e["text"] for e in world.events if e["type"] == "collision"]
    return {
        "scored": bool(world.result["covers_tag"]),
        "penalty": any(e["type"] == "penalty" for e in world.events),
        "crashed": bool(world.error),
        "dropped": world.plate == "floor",
        "missed the tag": world.result["placed_on"] is not None and not world.result["covers_tag"],
        "no delivery": world.plate == "held",
        "bumped": bool(hit),
        "bumped a meal": any("on a table" in text for text in hit),
        "time": next((e["t"] for e in world.events if e["type"] == "release"), None),
    }


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("program")
    p.add_argument("--runs", type=int, default=60, help="runs per case")
    p.add_argument("--time", type=float, default=60.0, help="seconds to simulate per run")
    p.add_argument("--only", default="", help="only cases whose name contains this")
    args = p.parse_args()

    print(f"{'case':<50} scored  typical time   problems", flush=True)
    with Pool() as pool:
        for name, robot, camera in CASES:
            if args.only not in name:
                continue
            runs = pool.map(one, [(args.program, seed, robot, camera, args.time) for seed in range(1, args.runs + 1)])
            times = sorted(r["time"] for r in runs if r["scored"])
            problems = [f"{sum(r[k] for r in runs)} {k}" for k in ("penalty", "crashed", "dropped", "missed the tag", "no delivery", "bumped a meal", "bumped")
                        if any(r[k] for r in runs)]
            print(f"{name:<50} {sum(r['scored'] for r in runs):>3}/{args.runs:<4}"
                  f"{'%5.0f s' % times[len(times) // 2] if times else '      -':>10}       {', '.join(problems)}", flush=True)


if __name__ == "__main__":
    main()
