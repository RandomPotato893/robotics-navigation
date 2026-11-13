"""Run a VEXcode V5 Python robot program in the simulator.

  python3 -m sim.run examples/demo_auto.py
  python3 -m sim.run examples/demo_auto.py --door top-right --seed 7
  python3 -m sim.run examples/demo_auto.py --runs 20            # same code, 20 random seeds

Each run writes a replay to runs/ that viewer/index.html can play back.
"""
import argparse
import builtins
import json
import os
import sys
import types

from . import field, robot_config, vex
from .world import DOORWAYS, World


def run_once(program, seed, args, save_to=None, echo=True, robot=None, camera=None):
    """robot / camera: settings to use instead of the ones in robot_config.py."""
    start = DOORWAYS.get(args.door) or tuple(float(v) for v in args.door.split(","))
    if args.jitter:
        rng = __import__("random").Random(seed + 1000)
        start = (start[0] + rng.uniform(-2, 2), start[1] + rng.uniform(-2, 2), start[2] + rng.uniform(-5, 5))
    field.stuck_on = field.LAYOUTS[getattr(args, "field", "official")]
    presses = [(float(t), b, 0.15) for b, t in (p.split("@") for p in args.press)]
    world = World(robot or robot_config.ROBOT, camera or robot_config.CAMERA, start, seed=seed, duration=args.time,
                  presses=presses, occupied=[int(i) for i in args.occupied.split(",") if i])

    vex._world = world
    sys.modules["vex"] = vex
    sys.modules["utime"] = types.SimpleNamespace(
        ticks_ms=lambda: int(world.t * 1000), ticks_us=lambda: int(world.t * 1e6),
        ticks_diff=lambda a, b: a - b, sleep_ms=lambda ms: world.sleep(ms / 1000),
        sleep=lambda s: world.sleep(s), time=lambda: world.t)
    sys.modules["urandom"] = __import__("random")

    def robot_print(*a, sep=" ", end="\n", **kw):
        text = sep.join(str(x) for x in a)
        world.print_line(text)
        if echo:
            builtins.print(f"  [{world.t:6.2f}s] {text}")

    code = compile(open(program).read(), program, "exec")
    world.run(lambda: exec(code, {"__name__": "__main__", "print": robot_print}))

    if save_to:
        os.makedirs(os.path.dirname(save_to) or ".", exist_ok=True)
        with open(save_to, "w") as f:
            json.dump(replay(world, program, start), f, separators=(",", ":"))
    return world


def replay(world, program, start):
    return {
        "program": program, "seed": world.seed, "start": start, "result": world.result,
        "robot": world.cfg, "camera": world.cam,
        "tags": [{"id": i, "center": c, "normal": n, "up": u, "pattern": field.TAG_PATTERNS[i]}
                 for i, (c, n, u) in ((field.stuck_on.get(spot, spot), tag) for spot, tag in field.TAGS.items())],
        "samples": world.samples,     # [t, x, y, heading, lift, claw_deg, plate_state]
        "plate_pos": world.plate_pos, "placed": world.placed,
        "frames": world.frames, "snapshots": world.snapshots,
        "events": world.events, "log": world.log,
    }


def summary(world):
    r = world.result
    if r["error"]:
        return "CRASHED"
    if r["placed_on"] is None:
        return "no meal placed"
    return f"table {r['placed_on']}: " + ("SCORED +50" if r["covers_tag"] else "on table, tag not covered")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("program", help="robot program, e.g. examples/demo_auto.py")
    p.add_argument("--door", default="top-left", help=f"start doorway {list(DOORWAYS)} or x,y,heading")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--runs", type=int, default=1, help="run this many seeds and report the success rate")
    p.add_argument("--time", type=float, default=30.0, help="seconds to simulate")
    p.add_argument("--press", nargs="*", default=["A@0.5"], help="controller presses like A@0.5")
    p.add_argument("--occupied", default="", help="tables that already have a meal, e.g. 4,1")
    p.add_argument("--field", default="official", choices=list(field.LAYOUTS),
                   help="which tags are stuck where: the official map, or our shop practice field")
    p.add_argument("--no-jitter", dest="jitter", action="store_false",
                   help="start exactly at the doorway (default: random +/-2\" and +/-5 deg like a real driver)")
    p.add_argument("--out", default="runs/latest.json")
    args = p.parse_args()

    if args.runs == 1:
        world = run_once(args.program, args.seed, args, save_to=args.out)
        print()
        for e in world.events:
            print(f"  {e['t']:6.2f}s  {e['type']:<10} {e['text']}")
        if world.error:
            print("\n" + world.error)
        print(f"\nResult: {summary(world)}   ({world.result['time']}s, {world.result['collisions']} collisions)")
        print(f"Replay saved to {args.out}. Open viewer/index.html to watch it.")
        return

    scored = 0
    for seed in range(args.seed, args.seed + args.runs):
        out = f"runs/seed-{seed}.json"
        world = run_once(args.program, seed, args, save_to=out, echo=False)
        scored += bool(world.result["covers_tag"])
        print(f"  seed {seed:>4}: {summary(world):<32} {world.result['time']:>6}s  -> {out}")
    print(f"\nScored {scored}/{args.runs} runs ({100 * scored / args.runs:.0f}%)")


if __name__ == "__main__":
    main()
