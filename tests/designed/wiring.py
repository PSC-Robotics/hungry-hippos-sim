
# --- robot design
DESIGN = "One of everything"
BATTERY = 12.0
DC_MOTORS = {
    (20, 21): {"motor": "left wheel", "speed": 20.25, "torque": 1.16, "slide": False},
    (19, 4): {"motor": "right wheel", "speed": 20.25, "torque": 1.16, "slide": False},
    (7, 8): {"motor": "DC lift", "speed": 0.1, "torque": 20, "slide": True},
    (22, 27): {"motor": "arm", "speed": 20.25, "torque": 0.4, "slide": False},
}
STEPPERS = {
    (23, 24): {"motor": "turntable", "step": 0.00392699, "full": 8, "torque": 0.28, "top": 75.4, "slide": False},
    (25, 26): {"motor": "lift", "step": 5e-06, "full": 8, "torque": 77, "top": 0.096, "slide": True},
}
SERVO_DRIVERS = {
    (17, 16, 0x40): {
        3: {"motor": "pin servo", "travel": 3.14159, "speed": 7, "torque": 1.08, "endless": False},
    },
}
SERVO_BOARD = {
    0: {"motor": "tilt servo", "travel": 3.14159, "speed": 7, "torque": 1.08, "endless": False},
    1: {"motor": "spinner", "travel": 0, "speed": 6.3, "torque": 0.95, "endless": True},
}
BRAIN_PINS = {
    6: {"switch": "lift switch"},
}
PRESSED_BY = {
    "lift switch": [("lift", -0.001, 0.001)],
}
CAMERAS = ["camera", "second camera"]
ARDUINO = {
    "mode": "psc",
    "dc": {(5, 6): {"motor": "Arduino fan", "speed": 20.25, "torque": 0.7, "slide": False}},
    "steppers": {(2, 3): {"motor": "Arduino stepper", "step": 0.00392699, "full": 8, "torque": 0.28, "top": 75.4}},
    "steppers4": {(10, 11, 12, 13): {"motor": "28BYJ", "step": 0.00153398, "full": 2, "torque": 0.024, "top": 1.76}},
    "servos": {9: {"motor": "Arduino servo", "travel": 3.14159, "speed": 10.5, "torque": 0.18, "endless": False}},
    "sonar": {(7, 8): "ears"},
    "analog": {14: {"ir": "side eye"}, 15: {"line": "line eye"}},
    "switches": {4: "bumper"},
}
# --- end of robot design
