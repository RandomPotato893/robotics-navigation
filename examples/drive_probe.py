# Run this on the REAL robot to measure the three drive numbers at the top of deliver_plate.py
# (DEADBAND, TURN_GAIN, DRIVE_GAIN). Results show on the brain screen and the VEXcode terminal.
# Do it on the field carpet, carrying a plate, with a charged battery.
#
# Park the robot facing a wall tag from about 4 feet away, with 2 feet of clear floor all round.
#
# Press A: measures DEADBAND and TURN_GAIN by itself. It feeds the motors a little more every
#          half second until the camera sees the tag slide sideways (that's the deadband), then
#          spins for a second at 1 V more and times how fast the tag crosses the image.
# Press B: drives straight ahead for 3 seconds at 2 V above the deadband. Measure how far the
#          robot went with a tape measure: DRIVE_GAIN = inches / 6.
#
# Try it in the simulator first:
#   python3 -m sim.run examples/drive_probe.py --door=-18,18,90 --no-jitter --press A@2 B@16 --time 22
from vex import *
import math

brain = Brain()
controller = Controller()
left_drive = Motor55(Ports.PORT1)
right_drive = Motor55(Ports.PORT2, True)
vision = AiVision(Ports.PORT5, AiVision.ALL_TAGS)

FOCAL_PX = 212.3                # keep these two matched to deliver_plate.py
CAM_PITCH = math.radians(26.0)
deadband = 0.8                  # A fills this in; B uses it


def say(text):
    print(text)
    brain.screen.print(text)
    brain.screen.next_row()


def spin(volts):
    """Turn in place, counter-clockwise for positive volts."""
    left_drive.spin(FORWARD, -volts, VOLT)
    right_drive.spin(FORWARD, volts, VOLT)


def halt():
    left_drive.stop(BRAKE)
    right_drive.stop(BRAKE)


def direction(tag_id):
    """Degrees left of straight ahead that the tag is, or None if it isn't in view."""
    for o in vision.take_snapshot(AiVision.ALL_TAGS) or ():
        if o.id == tag_id:
            xn = (sum(o.tag.x) / 4.0 - 160) / FOCAL_PX
            yn = (sum(o.tag.y) / 4.0 - 120) / FOCAL_PX
            return math.degrees(math.atan2(-xn, math.cos(CAM_PITCH) - yn * math.sin(CAM_PITCH)))
    return None


def measure_turning():
    global deadband
    tags = vision.take_snapshot(AiVision.ALL_TAGS) or ()
    if not tags:
        say("no tag in view")
        return
    tag = tags[0].id  # the widest one
    wait(300, MSEC)
    start = direction(tag)
    if start is None:
        say("lost the tag")
        return
    # DEADBAND: a little more every half second until the tag has moved half a degree.
    volts = 0.3
    while volts < 5:
        now = direction(tag)
        if now is not None and abs(now - start) > 0.5:
            break
        volts += 0.1
        spin(volts)
        wait(500, MSEC)
    halt()
    deadband = volts - 0.1
    say("DEADBAND = %.1f" % deadband)
    wait(500, MSEC)
    # TURN_GAIN: spin at 1 V above that for a second, noting the time whenever the camera has
    # a new position for the tag. Skip the first 0.3 s while the motors get up to speed.
    spin(deadband + 1)
    begin = brain.timer.time(MSEC)
    seen = []
    while brain.timer.time(MSEC) - begin < 1000:
        d = direction(tag)
        if d is not None and (not seen or d != seen[-1][1]):
            seen.append((brain.timer.time(MSEC), d))
        wait(10, MSEC)
    seen = [s for s in seen if s[0] - begin > 300]
    spin(-deadband - 1)  # and back again
    wait(1000, MSEC)
    halt()
    if len(seen) < 3:
        say("tag left the view too soon: start with it at the left edge of the view")
        return
    rate = abs(seen[-1][1] - seen[0][1]) / ((seen[-1][0] - seen[0][0]) / 1000.0)
    say("TURN_GAIN = %.0f" % rate)


def drive_straight():
    left_drive.spin(FORWARD, deadband + 2, VOLT)
    right_drive.spin(FORWARD, deadband + 2, VOLT)
    wait(3000, MSEC)
    halt()
    say("DRIVE_GAIN = inches driven / 6")


while True:
    if controller.buttonA.pressing():
        measure_turning()
    if controller.buttonB.pressing():
        drive_straight()
    while controller.buttonA.pressing() or controller.buttonB.pressing():
        wait(20, MSEC)
    wait(20, MSEC)
