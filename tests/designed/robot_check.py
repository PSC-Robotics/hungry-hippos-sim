"""
Robot code that tries every part a robot from Robot Designer can have, on the robot in
make_robot.py. run_designed.py runs it, and looks for the last line it prints.
"""
import math

from sr.robot3 import (
    A0, A1, BRAKE, COAST, INPUT, INPUT_PULLUP, OUTPUT, Colour, Robot,
)

robot = Robot()
brain, arduino = robot.brain, robot.arduino
drives = {drive.name: drive for drive in robot._drives}  # where each motor really is


def says(error, words, action):
    try:
        action()
    except error as problem:
        assert words in str(problem), f"{words!r} isn't in {str(problem)!r}"
    else:
        raise AssertionError(f"It should have said {words!r}")


def turned(name, action):
    before = drives[name].at
    action()
    return drives[name].at - before


def near(value, wanted, within, what):
    print(f"{what}: {value:.3f} (wanted {wanted:.3f})")
    assert abs(value - wanted) <= within, f"{what} is {value}, not {wanted}"


# Cameras
assert list(robot.cameras) == ["camera", "second camera"] and robot.camera is robot.cameras["camera"]
seen = {name: sorted(m.id for m in camera.see()) for name, camera in robot.cameras.items()}
print("Seen:", seen)
assert any(seen.values()) and seen["camera"] != seen["second camera"]

# DC motors: both wheels forwards, whose shafts point opposite ways
left, right = brain.dc_motor(20, 21), brain.dc_motor(4, 19)
started = robot.time()
left.power = right.power = 0.5
robot.sleep(1)
near(drives["left wheel"].speed, 10, 1.2, "Left wheel, half power")
near(drives["right wheel"].speed, -10, 1.2, "Right wheel, half power")
left.power = right.power = BRAKE
robot.sleep(0.5)
assert abs(drives["left wheel"].speed) < 0.2
near(robot.time() - started, 1.5, 0.02, "Time taken")
arm = brain.dc_motor(22, 27)
assert arm is brain.dc_motor(22, 27)
print(f"The arm fell to {drives['arm'].at:.2f}")
assert drives["arm"].at > 0.5  # 0.2 N m of weight, and only the gearbox holds it
arm.power = -0.3  # stall torque 0.12 N m: not enough
robot.sleep(0.5)
assert abs(drives["arm"].speed) < 1, "The arm should stall"
arm.power = -0.75  # 0.3 N m: enough to lift it, but slowly
robot.sleep(0.1)
print(f"Lifting the arm at {drives['arm'].speed:.1f} rad/s, of {0.75 * 20.25:.1f} unloaded")
assert -14 < drives["arm"].speed < -1
arm.power = COAST
hoist = brain.dc_motor(7, 8)
hoist.power = 1  # lifting 4.9 N with 20 N, so it should lose about a quarter of its speed
robot.sleep(0.1)
near(turned("DC lift", lambda: robot.sleep(0.8)) / 0.8, 0.074, 0.008, "DC lift, going up with half a kilogram")
hoist.power = COAST

# Steppers
table = brain.stepper(23, 24, max_speed=800, acceleration=4000)
near(turned("turntable", lambda: table.move(1600)), 2 * math.pi, 0.02, "Turntable, one turn")
assert table.position == 1600 and not table.is_moving
table.move(-800, wait=False)
assert table.is_moving
table.wait()
near(drives["turntable"].at, math.pi, 0.02, "Turntable, half a turn back")
table.speed = 400
robot.sleep(1)
near(drives["turntable"].speed, 400 * 0.00392699, 0.1, "Turntable, turning")
table.stop()
table.acceleration = None
here = drives["turntable"].at
table.move(8000, speed=20000)  # far too fast to start at: it can't follow
gone = (drives["turntable"].at - here) / 0.00392699
print(f"Asked for 8000 steps at 20000 a second, it moved {gone:.0f}")
assert gone < 500
says(ValueError, "(23, 24), (25, 26)", lambda: brain.stepper(9, 10))
says(ValueError, "max_speed must be from 1 to 20000", lambda: brain.stepper(23, 24, max_speed=0))
says(ValueError, "already used by another motor", lambda: brain.stepper(20, 24))
near(turned("turntable", lambda: brain.stepper_move(23, 24, 200, direction=False)), -200 * 0.00392699,
     0.02, "Turntable, the old way")

# A lift, sent home to its switch
switch = brain.pins[6]
switch.mode = INPUT_PULLUP
assert switch.digital_read() is False, "The lift starts on its switch"
lift = brain.stepper(25, 26, max_speed=8000, acceleration=20000)
lift.move(10000)
near(drives["lift"].at, 0.05, 0.0005, "Lift, 50 mm up")
assert switch.digital_read() is True
lift.speed = -4000
while switch.digital_read():  # without a sleep, as many programs do
    pass
lift.stop()
near(drives["lift"].at, 0, 0.012, "Lift, home")
lift.position = 0
assert brain.pins[12].digital_read() is False
brain.pins[12].mode = INPUT_PULLUP
assert brain.pins[12].digital_read() is True
says(IOError, "mode = OUTPUT first", lambda: brain.pins[12].digital_write(True))
says(ValueError, "already used by another motor", lambda: setattr(brain.pins[20], "mode", INPUT))
says(ValueError, "start button", lambda: brain.pins[5])

# Servo board
servos = robot.servo_board.servos
servos[0].position = 1
robot.sleep(1)
near(drives["tilt servo"].at, math.pi / 4, 0.06, "Servo at 1, 1000 to 2000 microseconds")
servos[0].set_duty_limits(500, 2500)
servos[0].position = 1
robot.sleep(1)
near(drives["tilt servo"].at, math.pi / 2, 0.06, "Servo at 1, 500 to 2500 microseconds")
servos[1].position = 1
robot.sleep(0.5)
near(drives["spinner"].speed, 6.1, 0.5, "Endless servo at 1")
servos[1].position = None
robot.sleep(0.5)
assert abs(drives["spinner"].speed) < 0.1
servos[7].position = 0  # nothing there: it only says so
says(IndexError, "0 to 15", lambda: servos[16])

# A servo board without USB, on two pins
driver = brain.servo_driver(sda=17, scl=16)
assert driver is brain.servo_driver(sda=17, scl=16)
driver.servos[3].position = -1
robot.sleep(1)
near(drives["pin servo"].at, -math.pi / 4, 0.06, "Servo at -1, on a board without USB")
driver.servos[4].position = 0  # nothing there: it only says so
says(IndexError, "0 to 15", lambda: driver.servos[16])
says(ValueError, "sda=17, scl=16", lambda: brain.servo_driver(sda=16, scl=17))
says(ValueError, "already used by a servo driver", lambda: brain.stepper(17, 24))

# Arduino, with the kit's program
fan = arduino.dc_motor(6, 5)
fan.power = 1
robot.sleep(0.5)
near(drives["Arduino fan"].speed, -20, 1.5, "Arduino motor, wires swapped")
fan.power = COAST
says(ValueError, "pins 9 and 10", lambda: (arduino.servo(9), arduino.dc_motor(9, 10)))
arduino.servo(9).set_duty_limits(500, 2500)
arduino.servo(9).position = -0.5
robot.sleep(0.5)
near(drives["Arduino servo"].at, -math.pi / 4, 0.06, "Arduino servo at -0.5")
motor = arduino.stepper(2, 3, acceleration=4000)
motor.move_to(400, wait=False)
assert motor.is_moving
motor.wait()
near(drives["Arduino stepper"].at, 400 * 0.00392699, 0.02, "Arduino stepper")
coils = [arduino.pins[pin] for pin in (10, 11, 12, 13)]
for pin in coils:
    pin.mode = OUTPUT
for i in range(65):
    for number, pin in enumerate(coils):
        pin.digital_write(number in ((0,), (0, 1), (1,), (1, 2), (2,), (2, 3), (3,), (3, 0))[i % 8])
    robot.sleep(0.002)
robot.sleep(0.1)
near(drives["28BYJ"].at, 64 * 0.00153398, 0.004, "28BYJ-48, 64 half steps by hand")
distance = arduino.ultrasound_measure(7, 8)
print("Sonar:", distance, "mm")
assert 3000 < distance < 4000 and arduino.ultrasound_measure(8, 7) == 0
volts = arduino.pins[A0].analog_read()
near(volts, 1.8, 0.4, "IR, about 15 cm from the wall")
print("Line sensor over the floor:", arduino.pins[A1].analog_read(), "V")
assert 0 < arduino.pins[A1].analog_read() <= 5
arduino.pins[4].mode = INPUT_PULLUP
assert arduino.pins[4].digital_read() is True
says(IOError, "analog read", lambda: arduino.pins[4 + 1].analog_read())
says(NotImplementedError, "i2c_bus", arduino.i2c_bus)
says(ValueError, "Invalid pulse pin", lambda: arduino.ultrasound_measure(1, 8))
assert not robot.raw_serial_devices and list(robot.arduinos) == ["sim"]

brain.led.colour = Colour.GREEN
assert 11 < brain.battery_sensor.voltage < 13
print("ALL CHECKS PASSED")
