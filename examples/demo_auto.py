# Demo Dining Room autonomy: a simple starting point, NOT tuned for a real robot yet.
# Runs unchanged on the V5 brain (VEXcode Python) and in the simulator:
#   python3 -m sim.run examples/demo_auto.py
#
# Plan: start outside the top-left doorway facing in, press A, put the controller down.
#   1. Drive into the room.
#   2. Turn left until table 0's tag shows up.
#   3. Drive at it, steering to keep the tag centered in the camera image.
#   4. The held plate eventually hides the tag, so finish the last bit by time.
#   5. Lower the plate onto the table, open the claw, back out.
from vex import *

brain = Brain()
controller = Controller()
left_drive = Motor55(Ports.PORT1)
right_drive = Motor55(Ports.PORT2, True)
lift = Motor55(Ports.PORT3)
claw = Servo(brain.three_wire_port.b)
vision = AiVision(Ports.PORT5, AiVision.ALL_TAGS)

TARGET_TABLE = 0
IMAGE_CENTER_X = 160
BLIND_PUSH_MS = 2500   # tune: time to drive once the plate hides the tag


def drive(forward, turn):
    """forward and turn in percent (-100..100). Positive turn = turn left."""
    left_drive.spin(FORWARD, (forward - turn) * 0.08, VOLT)
    right_drive.spin(FORWARD, (forward + turn) * 0.08, VOLT)


def stop():
    left_drive.stop(BRAKE)
    right_drive.stop(BRAKE)


def find_tag(tag_id):
    for obj in vision.take_snapshot(AiVision.ALL_TAGS):
        if obj.id == tag_id:
            return obj
    return None


claw.set_position(-30, DEGREES)
while not controller.buttonA.pressing():
    wait(20, MSEC)
print("auto start")
timer = Timer()

# 1. Into the room.
drive(50, 0)
wait(1500, MSEC)

# 2. Look for the table tag.
drive(0, 25)
tag = None
while tag is None and timer.time(MSEC) < 7000:
    tag = find_tag(TARGET_TABLE)
    wait(20, MSEC)
print("found tag" if tag else "never found the tag")

# 3. Steer at the tag until the plate blocks the view.
last_seen = timer.time(MSEC)
while timer.time(MSEC) - last_seen < 400:
    tag = find_tag(TARGET_TABLE)
    if tag:
        last_seen = timer.time(MSEC)
        error = tag.centerX - IMAGE_CENTER_X
        drive(30, -error * 0.15)
        print("tag 0 at x=%d y=%d w=%d" % (tag.centerX, tag.centerY, tag.width))
    wait(20, MSEC)

# 4. Blind push to put the plate over the tag.
drive(30, 0)
wait(BLIND_PUSH_MS, MSEC)
stop()

# 5. Set the meal down and leave.
lift.spin(REVERSE, 4, VOLT)
wait(1200, MSEC)
lift.stop(BRAKE)
claw.set_position(40, DEGREES)
wait(400, MSEC)
drive(-40, 0)
wait(1500, MSEC)
stop()
print("done")
