"""
Robot code that tries every part of the simulated robot. run_in_webots.py runs it as robot.py
in Webots, and looks for the last line it prints.
"""
import math
import sys

from sr.robot3 import *  # noqa: F403  (checks that every name in __all__ exists)
from sr.robot3 import A0, BRAKE, COAST, Colour, I2CError, Note, Robot

assert A0 == 14 and issubclass(I2CError, OSError)
print(f"Python {sys.version.split()[0]} at {sys.executable}")

robot = Robot()
assert robot.is_simulated and robot.zone == 0
left_wheel = robot.brain.dc_motor(20, 21)
right_wheel = robot.brain.dc_motor(19, 4)


def nearest(sightings):
    """The average distance to each marker, by ID."""
    seen = {}
    for markers in sightings:
        for marker in markers:
            seen.setdefault(marker.id, []).append(marker.position.distance)
    return {marker_id: sum(d) / len(d) for marker_id, d in seen.items()}


def look():
    return nearest([robot.camera.see() for _ in range(5)])


before = look()
print("Before driving:", {k: round(v) for k, v in before.items()})
assert before, "The camera can't see any markers"
assert all(100 < distance < 8000 for distance in before.values())

left_wheel.power = right_wheel.power = 0.4
robot.sleep(1)
left_wheel.power = right_wheel.power = BRAKE
robot.sleep(0.3)
after = look()
print("After driving:", {k: round(v) for k, v in after.items()})
closer = [before[i] - after[i] for i in before if i in after]
print("Closer by:", [round(c) for c in closer])
assert closer and max(closer) > 100, "The robot didn't drive forwards"
left_wheel.power = right_wheel.power = COAST

for position in (-1, 1, None):
    for servo in robot.servo_board.servos[:2]:
        servo.position = position
    robot.sleep(0.3)

robot.brain.led.colour = Colour.RED
assert robot.brain.led.colour == Colour.RED
robot.brain.buzzer.buzz(Note.C6, 0.1)
assert 11 < robot.brain.battery_sensor.voltage < 13
assert not math.isnan(robot.time())

picture = robot.usbkey / "seen.jpg"
robot.camera.see(save=picture)
assert picture.stat().st_size > 1000
robot.camera.capture(save=robot.usbkey / "plain")  # .jpg is added
assert (robot.usbkey / "plain.jpg").stat().st_size > 1000
robot.camera.see(save=robot.usbkey / "no such folder" / "seen.jpg")  # only prints a message

for missing in ("arduino", "gamepad"):
    try:
        getattr(robot, missing)
    except NotImplementedError as error:
        print(error)
    else:
        raise AssertionError(f"robot.{missing} should say it isn't in the simulator")

print("ALL CHECKS PASSED")
