"""Robot code for a robot whose Arduino runs the team's own sketch, sketch.ino here."""
import math

from sr.robot3 import Robot

robot = Robot()
drives = {drive.name: drive for drive in robot._drives}
print("At the start:", {name: round(drive.at, 2) for name, drive in drives.items()})
assert drives["Arduino fan"].at > 5, "The sketch should run before the start button"
assert abs(drives["Arduino stepper"].at - 625 * 0.00392699) < 0.05
assert abs(drives["Arduino servo"].at - math.pi / 4) < 0.06

try:
    robot.arduino
except RuntimeError as error:
    print(error)
    assert "own sketch" in str(error)
else:
    raise AssertionError("robot.arduino should say the Arduino runs their sketch")
assert not robot.arduinos

serial = robot.raw_serial_devices["any serial number"]
first = serial.read_until()
assert first == b"Sketch started\r\n", first
while serial.in_waiting:
    serial.read(serial.in_waiting)
serial.write(b"ping\n")
while (line := serial.read_until()) != b"pong\r\n":
    print("Read", line)
    assert line
serial.write(b"flood\n")
robot.sleep(0.5)

wheel = robot.brain.dc_motor(20, 21)  # The brain board's own motors work too
wheel.power = 0.5
before = drives["left wheel"].at
robot.sleep(1)
print("Left wheel turned", round(drives["left wheel"].at - before, 2))
assert drives["left wheel"].at - before > 5
wheel.power = 0
print("ALL CHECKS PASSED")
