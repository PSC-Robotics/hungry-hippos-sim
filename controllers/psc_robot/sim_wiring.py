"""
How the simulated robot is wired: which pins each part is connected to.

This is the simulator's version of the wiring on a real robot. Your code uses the same
pins as on the real robot, and this table says which simulated part each one drives.
To wire something differently, change it here, as you would move the wires on the HAT.

A robot made in Robot Designer (design.psc-robotics.uk) brings its own tables in place of
DC_MOTORS and SERVO_DRIVERS, with each motor's speed and pull, and more tables for the parts this
robot doesn't have. Change its wiring there, not here.
"""

# DC motors, through motor drivers on the HAT's motor pads, as on the real brain board:
#   robot.brain.dc_motor(in1_pin=20, in2_pin=21)  ->  the left wheel
#   robot.brain.dc_motor(in1_pin=19, in2_pin=4)   ->  the right wheel
# Swapping in1_pin and in2_pin in your code turns the wheel the other way, as on the robot.
DC_MOTORS = {
    (20, 21): "left wheel motor",
    (19, 4): "right wheel motor",
}

# The grabber's servos are on the kit's servo board, a PCA9685 servo driver on a USB adapter:
#   robot.servo_board.servos[0]  ->  the grabber's left jaw
#   robot.servo_board.servos[1]  ->  the grabber's right jaw
# The same driver can also be reached as a servo driver wired to two GPIO pins, by the pins
# its SDA and SCL are on and its I2C address: robot.brain.servo_driver(sda=17, scl=27).
# For each servo: its device in the robot model, and its angle (radians) at position -1
# and at position 1. Both jaws are fitted so that -1 is open and 1 is closed.
SERVO_DRIVERS = {
    (17, 27, 0x40): {
        0: ("grabber left servo", 0.6, -0.6),
        1: ("grabber right servo", -0.6, 0.6),
    },
}

# The pins the robot uses itself, as on the real robot (see the Brain GPIO API docs).
RESERVED_PINS = {
    0: "the HAT's EEPROM", 1: "the HAT's EEPROM",
    2: "I2C (SDA), with the battery sensor", 3: "I2C (SCL), with the battery sensor",
    5: "the start button: use robot.brain.start_button",
    13: "the buzzer: use robot.brain.buzzer.buzz()",
    14: "the serial port (bus servos)", 15: "the serial port (bus servos)",
    18: "the LEDs (WS2812 data): use robot.brain.led",
}

# The wheels' top speed, in radians per second, at power 1 (the robot model's maxVelocity).
WHEEL_MAX_SPEED = 15.0

# The arena's markers, for the camera: their IDs and sizes (the black square, in metres),
# as built by tools/build_arena.py from the rule book.
MARKER_SIZES = {
    range(0, 20): 0.150,    # wall markers
    range(20, 101): 0.080,  # tokens
}

# Realism. Real motors, servos, cameras and batteries aren't perfect, so the simulated ones
# aren't either: code that works here should cope with a real robot. Each time the simulation
# is reset, each wheel gets a slightly different strength, and every reading varies a little.
# Set a level to 0 to turn that part off, or REALISM to False to turn all of it off.
REALISM = True
MOTOR_STRENGTH_SPREAD = 0.05   # each wheel's top speed is up to 5% above or below the other's
MOTOR_JITTER = 0.02            # while driving, a wheel's speed wobbles by about 2%
MOTOR_DEADBAND = 0.08          # below this power, a motor can't overcome friction and stays still
SERVO_ERROR = 0.03             # radians: a servo stops up to about this far off its target
CAMERA_DISTANCE_ERROR = 0.015  # each distance the camera measures is off by about 1.5%
CAMERA_ANGLE_ERROR = 0.008     # radians (about half a degree) of error in each angle
CAMERA_MISS_RATE = 0.03        # a marker is sometimes missed, more often when it's far away
CAMERA_PIXEL_NOISE = 4         # grey levels of noise in each picture, like a real webcam's
SENSOR_ERROR = 0.01            # distance and line sensors, which some designed robots have: about 1%
BATTERY_SAG = 0.4              # volts the battery drops while both wheels are at full power
RANDOM_SEED = None             # a number gives the same randomness every time
