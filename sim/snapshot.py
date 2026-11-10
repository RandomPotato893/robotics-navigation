"""Print what the simulated AI Vision sensor reports with the robot parked at one spot.

  python3 -m sim.snapshot --pose -54,60,270
  python3 -m sim.snapshot --pose 0,-40,90 --lift 4 --frames 5

Park the real robot at the same spot on your practice field and compare the numbers.
That's how you check (and tune) the camera settings in sim/robot_config.py.
"""
import argparse

from . import camera, robot_config
from .world import World


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--pose", required=True, help="x,y,heading in inches/degrees (field center = 0,0)")
    p.add_argument("--lift", type=float, help="plate height (default: lift_start in robot_config)")
    p.add_argument("--no-plate", action="store_true", help="robot isn't carrying a plate")
    p.add_argument("--frames", type=int, default=3, help="frames to show (noise changes each frame)")
    p.add_argument("--seed", type=int, default=1)
    args = p.parse_args()

    pose = tuple(float(v) for v in args.pose.split(","))
    world = World(robot_config.ROBOT, robot_config.CAMERA, pose, seed=args.seed)
    if args.lift is not None:
        world.lift = args.lift
    if args.no_plate:
        world.plate = "none"
    hit = world.collision(*pose, world.lift)
    if hit:
        print(f"Warning: at this pose the robot would be inside {hit}\n")

    for i in range(args.frames):
        objs, rejected = camera.capture(pose, pose, world.cylinders(), robot_config.CAMERA, world.cam_rng)
        print(f"Frame {i + 1}: {len(objs)} tag(s)")
        if objs:
            print("   id  centerX centerY  width height angle   originX originY   corners (x, y)       true dist")
            for o in objs:
                corners = " ".join(f"({x},{y})" for x, y in zip(o["tag_x"], o["tag_y"]))
                print(f"   {o['id']:>2}  {o['centerX']:>7} {o['centerY']:>7}  {o['width']:>5} {o['height']:>6} "
                      f"{o['angle']:>5}   {o['originX']:>7} {o['originY']:>7}   {corners}   {o['_true_distance']}\"")
        for tag_id, why in rejected:
            print(f"   tag {tag_id:>2} not seen: {why}")
        print()


if __name__ == "__main__":
    main()
