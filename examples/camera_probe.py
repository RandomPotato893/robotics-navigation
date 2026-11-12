# Run this on the REAL robot to measure what the AI Vision sensor reports, then compare with
#   python3 -m sim.snapshot --pose=x,y,heading
# for the same spot. Output goes to the VEXcode terminal (and the sim, if you run it there).
#
# Press A: print every tag the camera sees right now (all fields, including corners).
# Press B: measure the real AprilTag update rate for 5 seconds. Wiggle the robot while it runs.
#
# Things this answers that VEX doesn't document:
#   - Do tags really expose obj.tag.x / obj.tag.y corners in Python? In what order?
#   - What does take_snapshot give when no tag is in view: an empty tuple or None?
#   - Which way does `angle` turn? (Rotate the robot slightly and watch it.)
#   - Is width/height the 4.25" inner square or the whole black ring? (Compare with the sim.)
#   - How many new frames per second do we get? Does timestamp() only change with a new frame?
#
# The lens (focal_px in sim/robot_config.py, FOCAL_PX in deliver_plate.py): park at a spot you
# can measure, say facing wall tag 9 square-on with the wheel axle 20" from the wall, and press
# A. Then ask the sim for the same spot: python3 -m sim.snapshot --pose=-18,46,90
# If the real tag is 5% wider and taller than the sim's, raise both focal numbers by 5%.
#
# How far and how side-on tags still read (the "Detection limits" in sim/robot_config.py): back
# away from a wall tag, then lay a tag flat on a table and back away from that, pressing A as
# you go. The delivery program needs a flat tag to read straight ahead with the wheel axle 23"
# to 29" from the tag's center (any closer and the tag is under the bottom of the image).
from vex import *

brain = Brain()
controller = Controller()
vision = AiVision(Ports.PORT5, AiVision.ALL_TAGS)  # change the port to match your robot


def dump():
    objs = vision.take_snapshot(AiVision.ALL_TAGS)
    if not objs:
        print("---- no tags: take_snapshot returned %s" % repr(objs))
        return
    print("---- t=%d ms, %d tag(s), frame timestamp %d" % (brain.timer.time(MSEC), len(objs), vision.timestamp()))
    for o in objs:
        print("id=%d centerX=%d centerY=%d width=%d height=%d angle=%d originX=%d originY=%d" % (
            o.id, o.centerX, o.centerY, o.width, o.height, o.angle, o.originX, o.originY))
        try:
            print("   corners x=%s y=%s" % (str(o.tag.x), str(o.tag.y)))
        except Exception as e:
            print("   no tag corners:", e)
    if objs:
        print("   attributes:", dir(objs[0]))


def measure_rate():
    stamps = views = 0
    last = vision.timestamp()
    last_view = None
    start = brain.timer.time(MSEC)
    while brain.timer.time(MSEC) - start < 5000:
        now = vision.timestamp()
        if now != last:
            stamps += 1
            last = now
        view = [(o.id, o.centerX, o.centerY) for o in vision.take_snapshot(AiVision.ALL_TAGS) or ()]
        if view != last_view:
            views += 1
            last_view = view
        wait(5, MSEC)
    print("per second: timestamp changed %.1f times, the tags moved %.1f times" % (stamps / 5.0, views / 5.0))
    print("(the second number is the real frame rate, if you wiggled the robot)")


while True:
    if controller.buttonA.pressing():
        dump()
        while controller.buttonA.pressing():
            wait(20, MSEC)
    if controller.buttonB.pressing():
        measure_rate()
    wait(20, MSEC)
