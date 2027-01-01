"""
The parts of a robot made in Robot Designer: motors with a real motor's pull, stepper motors, a
servo board, switches, several cameras and an Arduino. Their pins are in the tables a design adds
to sim_wiring.py. The simulator's own robot has none of those tables and doesn't use this file.

Each motor is in two halves. A "drive" is the motor itself: before each step of the simulation it
sets how fast and how hard the Webots motor may turn, and after it reads what the motor did. The
classes your code uses only tell a drive what to do, as the real library only sets pins.
"""
from __future__ import annotations

import atexit
import json
import math
import os
import queue
import shutil
import subprocess
import tempfile
import threading
import warnings
from collections import namedtuple
from collections.abc import Mapping
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Callable, Optional

import sim_wiring

from . import (
    COAST, INPUT, INPUT_PULLUP, OUTPUT, BatterySensor, Brain, DCMotor, GPIOPinMode, Robot,
    ServoBoard, ServoDriver, _check_pin, _MatchOver, _not_in_sim, _realism, _TIMESTEP, _webots,
)

DT = _TIMESTEP / 1000
FRICTION = 0.08         # a gearbox rubs with about this much of its motor's stall torque
SONAR_MOST = 3999       # mm: past this an ultrasonic sensor hears nothing
PRESSED = 4             # mm: a switch is pressed by anything nearer than this
BRAIN_PIN_TIME = 0.0002  # seconds a pin takes to read, so a loop that only reads one can't hang
ARDUINO_TIME = 0.002    # seconds the real Arduino takes to answer
CONTROLLER = Path(__file__).resolve().parents[2]

DESIGN = getattr(sim_wiring, "DESIGN", "This robot")
BATTERY = float(getattr(sim_wiring, "BATTERY", 12.0))
_Identity = namedtuple("BoardIdentity", "manufacturer board_type asset_tag sw_version")
_said: set = set()


def _table(name: str) -> dict:
    return getattr(sim_wiring, name, None) or {}


def _say_once(text: str) -> None:
    if text not in _said:
        _said.add(text)
        print(text, flush=True)


def _device(name: str) -> Any:
    device = _webots.getDevice(name)
    if device is None:
        raise RuntimeError(f'sim_wiring.py has a part called "{name}", but the robot in the arena '
                           "doesn't. Send the robot from Robot Designer again")
    return device


def _wired(what: str, pins, table, where: str = "") -> ValueError:
    """The error for pins with nothing on them, which says what is wired."""
    known = ", ".join(str(key) for key in table)
    return ValueError(f"No {what} is wired to {where}{pins} on this robot. " +
                      (f"It has: {known}" if known else f"It has no {what}s there") +
                      ". The wiring is set in Robot Designer")


# ------------------------------------------------------------------------ the motors themselves
class _Drive:
    """A Webots motor and the sensor that measures how far it has turned (or slid)."""

    def __init__(self, row: dict) -> None:
        self.name = row["motor"]
        self.device = _device(self.name)
        self._sensor = _device(f"{self.name} sensor")
        self._sensor.enable(_TIMESTEP)
        self.slide = slide = bool(row.get("slide", False))
        self._most = self.device.getMaxForce() if slide else self.device.getMaxTorque()
        self._allow = self.device.setAvailableForce if slide else self.device.setAvailableTorque
        self._fastest = self.device.getMaxVelocity()
        self.torque = float(row["torque"])
        self.at = self.speed = 0.0

    def pull(self, torque: float) -> None:
        self._allow(max(0.0, min(self._most, torque)))

    def turn_at(self, speed: float) -> None:
        self.device.setVelocity(max(-self._fastest, min(self._fastest, speed)))

    def drive(self) -> None:
        """Before each step of the simulation."""

    def read(self) -> None:
        """After each step."""
        at = self._sensor.getValue()
        if not math.isnan(at):
            self.speed += ((at - self.at) / DT - self.speed) / 2
            self.at = at


class DCDrive(_Drive):
    """
    A DC motor. Its pull falls in a straight line from its stall torque when it's still to
    nothing at its top speed, so it slows down under a load and stalls under a bigger one.
    """

    def __init__(self, row: dict) -> None:
        super().__init__(row)
        self.power: float = COAST
        self._top = float(row["speed"]) * (
            1 - abs(_realism.uniform(_realism.level("MOTOR_STRENGTH_SPREAD"))))
        self._pull, self._wobble, self._steps, self._load = 0.0, 1.0, 0, 0.0
        (self.device.enableForceFeedback if self.slide else self.device.enableTorqueFeedback)(round(DT * 1000))
        self.device.setPosition(math.inf)
        self.drive()

    def drive(self) -> None:
        power = 0.0 if self.power == COAST else self.power
        if abs(power) < _realism.level("MOTOR_DEADBAND"):
            power = 0.0  # Too little to overcome friction
        if self._steps % 6 == 0:  # The speed wobbles a little, about 10 times a second
            self._wobble = 1 + _realism.gauss(_realism.level("MOTOR_JITTER"))
        self._steps += 1
        # With no power, a turning motor is a generator: braking joins its wires, so it slows
        # itself down. Coasting leaves them open, and only the gearbox slows it.
        if not power:
            pull = 0.0 if self.power == COAST else self.torque * abs(self.speed / self._top)
            self._pull += (pull - self._pull) / 2
            self._load = 0.0
            self.pull(max(self._pull, FRICTION * self.torque))
            self.turn_at(0)
            return
        # The speed it settles at depends on what it's pulling, which is measured and smoothed.
        # It may use a little more than that speed's pull to get there, but never more than when still.
        way, most = math.copysign(1, power), abs(power) * self.torque
        self._load += (max(-most, min(most, self.pulling() * way)) - self._load) * 0.15
        line = self.torque * abs(power - self.speed / self._top)
        self.pull(max(min(most, line + 0.3 * most), FRICTION * self.torque))
        self.turn_at(way * max(0.0, abs(power) - self._load / self.torque) * self._top * self._wobble)

    def pulling(self) -> float:
        """What it pulled with in the last step."""
        return self.device.getForceFeedback() if self.slide else self.device.getTorqueFeedback()


class StepperDrive(_Drive):
    """
    A stepper motor and its driver, which turns one step for each pulse. It pulls less the
    faster it goes. When it falls more than two full steps behind, it slips to another place
    in its magnets' pattern, four full steps away, and never makes them up.
    """

    def __init__(self, row: dict) -> None:
        super().__init__(row)
        self._step = float(row["step"])
        self._full = float(row.get("full", 1)) * self._step
        self._top = float(row["top"])
        self._goal = 0.0
        self._slipped = False
        self._pulses = 0
        self._phase: Optional[int] = None
        low, high = self.device.getMinPosition(), self.device.getMaxPosition()
        self._ends = (low, high) if high > low else (-math.inf, math.inf)
        self.device.setControlPID(1 / DT, 0, 0)  # keeps up with the pulses within one step
        self.drive()

    def turn(self, pulses: int) -> None:
        self._pulses += pulses

    def coils(self, on: tuple) -> None:
        """The four coils of a 28BYJ-48 are switched on or off: half steps go round in eights."""
        order = ((1, 0, 0, 0), (1, 1, 0, 0), (0, 1, 0, 0), (0, 1, 1, 0),
                 (0, 0, 1, 0), (0, 0, 1, 1), (0, 0, 0, 1), (1, 0, 0, 1))
        if on not in order:
            return
        phase = order.index(on)
        if self._phase is not None and abs(moved := (phase - self._phase + 4) % 8 - 4) < 4:
            self.turn(moved)
        self._phase = phase

    def drive(self) -> None:
        moved, self._pulses = self._pulses * self._step, 0
        self._goal += moved
        share = 1 - abs(moved) / DT / self._top
        if share <= 0 or self._slipped:  # Out of step, its pulls one way and the other cancel out
            self._slipped = False
            self.pull(FRICTION * self.torque)
            self.turn_at(0)
            return
        self.pull(self.torque * share)
        self.turn_at(self._fastest)
        self.device.setPosition(max(self._ends[0], min(self._ends[1], self._goal)))

    def read(self) -> None:
        super().read()
        behind = self._goal - self.at
        if abs(behind) > 2 * self._full:
            self._slipped = True
            slip = 4 * self._full
            self._goal -= math.copysign(max(1, round(abs(behind) / slip)) * slip, behind)
            _say_once(f"The stepper motor {self.name} lost steps: it was too fast for it, it sped up "
                      "too quickly, or something held it. Your code still counts them, as on a "
                      "real robot")


class ServoDrive(_Drive):
    """A servo, which turns to the angle its pulses ask for. 1500 microseconds is the middle."""

    def __init__(self, row: dict) -> None:
        super().__init__(row)
        self._travel, self._speed = float(row.get("travel", 0)), float(row["speed"])
        self._pulse: Any = 0
        self.pulse(None)

    def pulse(self, length: Optional[float]) -> None:
        if length == self._pulse:
            return
        self._pulse = length
        if length is None:  # Limp: only its gears hold it
            self.device.setPosition(math.inf)
            self.turn_at(0)
            self.pull(FRICTION * self.torque)
            return
        share = (max(500, min(2500, length)) - 1500) / 2000
        # A real servo stops a little off its target
        angle = share * self._travel + _realism.gauss(_realism.level("SERVO_ERROR") / 2)
        low, high = self.device.getMinPosition(), self.device.getMaxPosition()
        self.device.setPosition(max(low, min(high, angle)) if high > low else angle)
        self.turn_at(self._speed)
        self.pull(self.torque)


class EndlessServoDrive(DCDrive):
    """A servo that turns all the way round: the pulse sets its speed."""

    def pulse(self, length: Optional[float]) -> None:
        self.power = COAST if length is None else max(-1.0, min(1.0, (length - 1500) / 500))


def _servo_drive(row: dict):
    return EndlessServoDrive(row) if row.get("endless") else ServoDrive(row)


# ------------------------------------------------------------------------ sensors
class _Sensor:
    def __init__(self, name: str) -> None:
        self._device = _device(name)
        self._device.enable(_TIMESTEP)

    def value(self, blur: float = 1.0) -> float:
        value = self._device.getValue()
        if math.isnan(value):  # Not measured yet
            return self._device.getMaxValue()
        return value * (1 + _realism.gauss(_realism.level("SENSOR_ERROR") * blur))


class Sonar(_Sensor):
    def distance(self) -> Optional[int]:
        """In mm, or None when there's nothing to hear."""
        return None if self.value(0) >= SONAR_MOST else max(20, round(self.value()))


class Switch(_Sensor):
    """
    A limit switch. Webots' sensors don't see the robot they're on, so where one of the robot's
    own motors presses it, a design says between which positions: PRESSED_BY in sim_wiring.py.
    """

    def __init__(self, name: str, robot: "DesignedRobot") -> None:
        super().__init__(name)
        self._robot, self._by = robot, _table("PRESSED_BY").get(name, ())

    def pressed(self) -> bool:
        if self.value(0) < PRESSED:
            return True
        at = {drive.name: drive.at for drive in self._robot._drives} if self._by else {}
        return any(low <= at.get(motor, 0.0) <= high for motor, low, high in self._by)


class Infrared(_Sensor):
    """A Sharp GP2Y0A21. Its voltage falls as things get further away, and falls again when
    they're nearer than about 7 cm, as the real one's does."""

    def volts(self) -> float:
        distance = self.value() / 10
        if distance >= 79:
            return 0.25
        return (27.86 / max(distance, 6.5)) ** (1 / 1.15) * min(1, 0.15 + 0.85 * distance / 6.5)


class Line(_Sensor):
    """A line sensor: 0 V over black and 5 V over white."""

    def volts(self) -> float:
        return self.value() / 200


# ------------------------------------------------------------------------ what your code uses
class PinMotor(DCMotor):
    """A DC motor through a two-input driver: power from -1 to 1, BRAKE or COAST."""

    def __init__(self, drive: DCDrive, direction: int, description: str) -> None:
        self._drive, self._direction, self._description = drive, direction, description
        self._power = COAST

    def _apply(self) -> None:
        self._drive.power = COAST if self._power == COAST else self._direction * self._power


class Stepper:
    """
    A stepper motor connected through a step/direction driver, as in the real library: move it
    with move(steps), or keep it turning with speed. It counts its position in steps. Several
    can move at once, and wait=False lets your code carry on while one moves.
    """
    _TIME = BRAIN_PIN_TIME
    _FASTEST_DELAY, _SLOWEST_DELAY = 50, 1_000_000

    def __init__(self, robot: "DesignedRobot", drive: StepperDrive, description: str) -> None:
        self._robot, self._drive, self._description = robot, drive, description
        self._step_delay_us = 1000
        self._position = 0
        self._mode: Optional[str] = None  # None (stopped), 'move' or 'speed'
        self._target, self._run_delay, self._target_speed = 0, 1000, 0.0
        self._accel: Optional[float] = None
        self._v = 0.0
        self._last = self._since = 0.0  # when its last step was and when it was told to go, in µs
        self._closed = False
        robot._steppers.append(self)

    # The checks and their messages are the real library's
    def _check_delay(self, step_delay_us: int) -> int:
        if (not isinstance(step_delay_us, int) or isinstance(step_delay_us, bool)
                or not self._FASTEST_DELAY <= step_delay_us <= self._SLOWEST_DELAY):
            raise ValueError(f"step_delay_us must be an integer from {self._FASTEST_DELAY} "
                             f"to {self._SLOWEST_DELAY}")
        return step_delay_us

    def _check_speed(self, speed: float, name: str) -> int:
        low, high = 1_000_000 / self._SLOWEST_DELAY, 1_000_000 / self._FASTEST_DELAY
        if (not isinstance(speed, (int, float)) or isinstance(speed, bool)
                or not math.isfinite(speed) or not low <= speed <= high):
            raise ValueError(f"{name} must be from {low:g} to {high:g} steps per second")
        return min(self._SLOWEST_DELAY, max(self._FASTEST_DELAY, round(1_000_000 / speed)))

    def _move_delay(self, speed: Optional[float], step_delay_us: Optional[int]) -> int:
        if speed is not None and step_delay_us is not None:
            raise ValueError("give speed or step_delay_us, not both")
        if speed is not None:
            return self._check_speed(speed, "speed")
        return self._step_delay_us if step_delay_us is None else self._check_delay(step_delay_us)

    @staticmethod
    def _check_steps(steps: int, name: str = "steps") -> int:
        if not isinstance(steps, int) or isinstance(steps, bool):
            raise ValueError(f"{name} must be an integer")
        return steps

    def _check_position(self, position: int) -> None:
        """The brain board can count any number of steps."""

    @property
    def max_speed(self) -> float:
        """The speed moves use when they don't give one, in steps per second."""
        return 1_000_000 / self._step_delay_us

    @max_speed.setter
    def max_speed(self, value: float) -> None:
        self._step_delay_us = self._check_speed(value, "max_speed")

    @property
    def step_delay_us(self) -> int:
        """The time between steps, in microseconds: the same setting as max_speed, as a time."""
        return self._step_delay_us

    @step_delay_us.setter
    def step_delay_us(self, value: int) -> None:
        self._step_delay_us = self._check_delay(value)

    @property
    def acceleration(self) -> Optional[float]:
        """How quickly it speeds up and slows down, in steps per second per second. None (the
        default) starts and stops at full speed."""
        return self._accel

    @acceleration.setter
    def acceleration(self, value: Optional[float]) -> None:
        if value is not None and (not isinstance(value, (int, float)) or isinstance(value, bool)
                                  or not math.isfinite(value) or not 1 <= value <= 1_000_000):
            raise ValueError(
                "acceleration must be None, or from 1 to 1000000 steps per second per second")
        self._accel = None if value is None else float(value)

    @property
    def speed(self) -> float:
        """How fast it's turning, in steps per second; negative is backwards. Setting it keeps
        the motor turning at that speed until it's changed."""
        self._robot._spend(self._TIME)
        return self._v

    @speed.setter
    def speed(self, value: float) -> None:
        if (not isinstance(value, (int, float)) or isinstance(value, bool)
                or not math.isfinite(value)):
            raise ValueError("speed must be a number of steps per second")
        high = 1_000_000 / self._FASTEST_DELAY
        if abs(value) > high:
            raise ValueError(f"speed must be from {-high:g} to {high:g} steps per second")
        self._raise_if_closed()
        value = 0.0 if abs(value) < 1 else float(value)
        if value == 0 and self._mode is None:
            return
        self._target_speed = value
        self._start("speed")

    @property
    def is_moving(self) -> bool:
        """Whether the motor is moving, or slowing down to stop."""
        self._robot._spend(self._TIME)
        return self._mode is not None

    def wait(self) -> None:
        """Wait until the motor has finished moving."""
        while self._mode is not None and not self._closed:
            self._robot._step()
        self._raise_if_closed()

    def stop(self) -> None:
        """Stop, slowing down first with an acceleration, and wait until it has stopped."""
        if self._mode is None:
            return
        if self._accel is None:
            self._mode, self._v = None, 0.0
        else:
            self._mode, self._target_speed = "speed", 0.0
        self.wait()

    @property
    def position(self) -> int:
        """The steps moved since the motor was made or the position was set."""
        self._robot._spend(self._TIME)
        return self._position

    @position.setter
    def position(self, value: int) -> None:
        self._check_steps(value, "position")
        self._check_position(value)
        if self._mode is not None:
            raise RuntimeError("the position can't be set while the motor is moving")
        self._position = value

    def move(self, steps: int, *, speed: Optional[float] = None, wait: bool = True,
             step_delay_us: Optional[int] = None) -> None:
        """Move by a number of steps from where it is now; negative steps go the other way."""
        self._go_to(self._position + self._check_steps(steps), speed, step_delay_us, wait)

    def move_to(self, position: int, *, speed: Optional[float] = None, wait: bool = True,
                step_delay_us: Optional[int] = None) -> None:
        """Move to a position, in steps."""
        self._go_to(self._check_steps(position, "position"), speed, step_delay_us, wait)

    def _go_to(self, target: int, speed, step_delay_us, wait: bool) -> None:
        delay = self._move_delay(speed, step_delay_us)
        self._check_position(target)
        self._raise_if_closed()
        if target != self._position or self._mode is not None:
            self._target, self._run_delay = target, delay
            self._start("move")
        if wait:
            self.wait()

    def _raise_if_closed(self) -> None:
        if self._closed:
            raise RuntimeError("the stepper motor was stopped because the code is ending")

    def _start(self, mode: str) -> None:
        if self._mode is None:
            self._since = _webots.getTime() * 1e6
        self._mode = mode

    def _close(self) -> None:
        self._closed, self._mode, self._v = True, None, 0.0

    def _ramp(self, v: float, want: float) -> float:
        """The speed for the next step, changing from v toward want by one step's worth."""
        accel = self._accel
        assert accel is not None
        if v == 0 or (want != 0 and (v > 0) == (want > 0) and abs(want) > abs(v)):
            return math.copysign(min(math.sqrt(v * v + 2 * accel), abs(want)), want if v == 0 else v)
        floor = abs(want) if want != 0 and (v > 0) == (want > 0) else 0.0
        squared = v * v - 2 * accel
        new = max(math.sqrt(squared) if squared > accel else 0.0, floor)
        return math.copysign(new, v) if new > 0 else 0.0

    def _plan(self) -> Optional[float]:
        """The speed of the next step, or None when the motor should stop."""
        v, accel = self._v, self._accel
        if self._mode == "speed":
            want = self._target_speed
            if accel is None:
                return want or None
            new = self._ramp(v, want)
            if new == 0 and want != 0:
                new = self._ramp(0.0, want)  # Stopped while reversing: set off the other way
            return new or None
        to_go = self._target - self._position
        top = 1_000_000 / self._run_delay
        if accel is None:
            return math.copysign(top, to_go) if to_go else None
        start = min(math.sqrt(2 * accel), top)
        if to_go == 0 and (abs(v) <= start or v * v <= 4 * accel):
            return None
        if to_go == 0 or (v != 0 and (v > 0) != (to_go > 0)):
            want = 0.0  # Going the wrong way, or past the end: slow down first
        elif v * v / (2 * accel) > abs(to_go) - 2:
            want = 0.0  # Close enough to the end to start slowing down
        else:
            want = math.copysign(top, to_go)
        new = self._ramp(v, want)
        if new == 0 and to_go:
            new = math.copysign(start, to_go)  # Keep creeping until the end
        return new

    def _advance(self, until: float) -> None:
        """Take the steps due before a time, in microseconds."""
        while self._mode is not None:
            speed = self._plan()
            if speed is None:
                self._mode, self._v = None, 0.0
                return
            wait = min(self._SLOWEST_DELAY, max(self._FASTEST_DELAY, round(1_000_000 / abs(speed))))
            due = max(self._since, self._last + wait)
            if due >= until:
                return
            self._last, self._v = due, speed
            self._position += 1 if speed > 0 else -1
            self._drive.turn(1 if speed > 0 else -1)

    def __repr__(self) -> str:
        return f"<{self.__class__.__qualname__} {self._description} position={self._position}>"


class BrainStepper(Stepper):
    """A stepper motor driven from the brain board's GPIO pins."""


class ArduinoStepper(Stepper):
    """A stepper motor that the Arduino steps itself, as firmware version 8 does."""
    _TIME = ARDUINO_TIME

    def _check_position(self, position: int) -> None:
        if abs(position) > 999_999_999:
            raise ValueError("positions must be from -999999999 to 999999999 steps")


class _OldStepper(Stepper):
    """What stepper_move on an Arduino uses, which can be told to step faster."""
    _FASTEST_DELAY = 2


class Servo:
    """One servo: position from -1 to 1, or None to go limp. The pulse lengths of -1 and 1 are
    1000 and 2000 µs unless set_duty_limits() changes them, so they set how far it turns."""

    def __init__(self, drive, number: int, message: str, longest: int, check: str) -> None:
        self._drive, self._number, self._message, self._longest = drive, number, message, longest
        self._check = check
        self._position: Optional[float] = None
        self._duty_min, self._duty_max = 1000, 2000

    def set_duty_limits(self, lower: int, upper: int) -> None:
        """Set the pulse lengths of positions -1 and 1, in µs. Used from the next move."""
        if any(not isinstance(limit, int) or isinstance(limit, bool) for limit in (lower, upper)):
            raise TypeError(self._check)
        if not (500 <= lower <= self._longest and 500 <= upper <= self._longest):
            raise ValueError(self._check)
        self._duty_min, self._duty_max = lower, upper

    def get_duty_limits(self) -> tuple[int, int]:
        """The pulse lengths of positions -1 and 1, in µs."""
        return self._duty_min, self._duty_max

    @property
    def position(self) -> Optional[float]:
        """Where the servo was told to go, from -1 to 1, or None if it's limp."""
        return self._position

    @position.setter
    def position(self, value: Optional[float]) -> None:
        if value is None:
            self.disable()
            return
        help_text = "Servo position is a float between -1.0 and 1.0"
        try:
            value = float(value)
        except ValueError:
            raise TypeError(help_text) from None
        if not -1 <= value <= 1:
            raise ValueError(help_text)
        self._position = value
        if self._drive is None:
            _say_once(self._message)
        else:
            self._drive.pulse(int((value + 1) * (self._duty_max - self._duty_min) / 2 + self._duty_min))

    def disable(self) -> None:
        """Stop sending pulses, so the servo goes limp or a continuous one stops."""
        self._position = None
        if self._drive is not None:
            self._drive.pulse(None)

    def __repr__(self) -> str:
        return f"<{self.__class__.__qualname__} {self._number}>"


class _Ports(tuple):
    def __getitem__(self, port):
        try:
            return super().__getitem__(port)
        except IndexError:
            raise IndexError(f"Servo port {port} doesn't exist: the ports are 0 to "
                             f"{len(self) - 1}") from None


class _Outputs:
    """Pins your code switches itself with digital_write. A driver on them does what they say."""

    def __init__(self, dc: dict, steppers: dict, coils: dict) -> None:
        self._dc, self._steppers, self._coils = dc, steppers, coils
        self.levels: dict[int, bool] = {}

    def write(self, pin: int, high: bool) -> None:
        rising = high and not self.levels.get(pin, False)
        self.levels[pin] = high
        for pins, drive in self._dc.items():
            if pin in pins:
                in1, in2 = (self.levels.get(p, False) for p in pins)
                drive.power = float(in1 - in2) if in1 or in2 else COAST
        for (step, way), drive in self._steppers.items():
            if pin == step and rising:
                drive.turn(1 if self.levels.get(way, False) else -1)
        for pins, drive in self._coils.items():
            if pin in pins:
                drive.coils(tuple(int(self.levels.get(p, False)) for p in pins))


def _read_switch(switch: Switch, mode: GPIOPinMode, where: str) -> bool:
    if switch.pressed():
        return False
    if mode == INPUT_PULLUP:
        return True
    _say_once(f"The switch on {where} needs INPUT_PULLUP: with INPUT, nothing holds its pin high "
              "when it isn't pressed")
    return False


# ------------------------------------------------------------------------ the brain board
class BrainPin:
    """One of the brain board's GPIO pins: set its mode to INPUT, INPUT_PULLUP or OUTPUT, then
    use digital_read() or digital_write()."""

    def __init__(self, brain: "DesignedBrain", pin: int) -> None:
        self._brain, self._pin = brain, pin

    @property
    def mode(self) -> GPIOPinMode:
        """The pin's mode: INPUT (the default), INPUT_PULLUP or OUTPUT."""
        return self._brain._modes.get(self._pin, INPUT)

    @mode.setter
    def mode(self, value: GPIOPinMode) -> None:
        if not isinstance(value, GPIOPinMode):
            raise IOError("Pin mode only supports being set to a GPIOPinMode")
        self._brain._take(("pin", self._pin), (self._pin,), ("pin",))
        self._brain._modes[self._pin] = value
        if value == OUTPUT:
            self._brain._outputs.write(self._pin, False)

    def digital_read(self) -> bool:
        """True if the pin is high (3.3 V), False if it's low (0 V)."""
        if self._pin not in self._brain._modes:
            self.mode = INPUT
        self._brain._robot._spend(BRAIN_PIN_TIME)
        if self.mode == OUTPUT:
            return self._brain._outputs.levels.get(self._pin, False)
        switch = self._brain._switches.get(self._pin)
        if switch is not None:
            return _read_switch(switch, self.mode, f"GPIO {self._pin}")
        return self.mode == INPUT_PULLUP

    def digital_write(self, value: bool) -> None:
        """Set the pin high (True) or low (False)."""
        if self.mode != OUTPUT:
            raise IOError(f"Digital write is not supported in {self.mode.value}: set "
                          f"robot.brain.pins[{self._pin}].mode = OUTPUT first")
        self._brain._robot._spend(BRAIN_PIN_TIME)
        self._brain._outputs.write(self._pin, bool(value))

    def __repr__(self) -> str:
        return f"<{self.__class__.__qualname__} GPIO {self._pin} mode={self.mode.value}>"


class BrainPins:
    """The brain board's GPIO pins, by BCM number: robot.brain.pins[17]."""

    def __init__(self, brain: "DesignedBrain") -> None:
        self._brain, self._pins = brain, {}

    def __getitem__(self, pin: int) -> BrainPin:
        _check_pin(pin, "pin")
        return self._pins.setdefault(pin, BrainPin(self._brain, pin))


class _Battery(BatterySensor):
    @property
    def voltage(self) -> float:
        """The battery's voltage, which drops while the motors work hard."""
        load = sum(abs(d.power) for d in self._brain._robot._drives
                   if isinstance(d, DCDrive) and d.power != COAST)
        sag = _realism.level("BATTERY_SAG") * min(1.5, load / 2)
        full = (self._start - 0.0015 * _webots.getTime() - sag) * BATTERY / 12
        return round(full + _realism.gauss(0.01 if sag else 0), 3)

    @property
    def low(self) -> bool:
        return self.voltage < 10.5 * BATTERY / 12


def _user(owner: tuple) -> str:
    return {"pin": f"robot.brain.pins[{owner[1]}]", "i2c": "a servo driver"}.get(owner[0], "another motor")


def _pin_drivers() -> dict:
    """The servo drivers on two of the brain board's pins, for a robot that was designed."""
    return {key: rows for key, rows in _table("SERVO_DRIVERS").items()
            if all(isinstance(row, dict) for row in rows.values())}


def _sixteen(robot: "DesignedRobot", rows: dict) -> _Ports:
    return _Ports(
        Servo(robot._add(_servo_drive(rows[channel])) if channel in rows else None, channel,
              f"Servo {channel} isn't connected to anything in the simulator (see sim_wiring.py)",
              4000, "Servo pulse limits are ints in µs, in the range 500 to 4000")
        for channel in range(16))


class PinServoDriver(ServoDriver):
    """A servo board without USB, on two of the brain board's pins."""

    def __init__(self, servos: _Ports) -> None:
        self.servos = servos


class DesignedBrain(Brain):
    """robot.brain: everything on the brain board."""

    def __init__(self, robot: "DesignedRobot") -> None:
        super().__init__(robot)
        self._robot = robot
        self._battery = _Battery(self)
        self._owners: dict[int, tuple] = {}
        self._modes: dict[int, GPIOPinMode] = {}
        self._movers: dict[tuple, BrainStepper] = {}
        self._dc = {pins: robot._add(DCDrive(row)) for pins, row in _table("DC_MOTORS").items()
                    if isinstance(row, dict)}
        self._stepping = {pins: robot._add(StepperDrive(row))
                          for pins, row in _table("STEPPERS").items()}
        self._switches = {pin: Switch(row["switch"], robot) for pin, row in _table("BRAIN_PINS").items()
                          if "switch" in row}
        self._on_pins = {key: PinServoDriver(_sixteen(robot, rows)) for key, rows in _pin_drivers().items()}
        self._outputs = _Outputs(self._dc, self._stepping, {})
        self.pins = BrainPins(self)

    def _take(self, key: tuple, pins: tuple, names: tuple) -> None:
        for pin, name in zip(pins, names):
            _check_pin(pin, name)
        if len(set(pins)) != len(pins):
            raise ValueError(f"{' and '.join(names)} must be different")
        for pin in pins:
            owner = self._owners.get(pin, key)
            if owner != key:
                raise ValueError(f"GPIO {pin} is already used by {_user(owner)}")
        for pin in pins:
            self._owners[pin] = key

    def dc_motor(self, in1_pin: int, in2_pin: int) -> DCMotor:
        """A DC motor connected through a two-input driver. Set its power from -1 to 1, or to
        BRAKE or COAST."""
        key = (in1_pin, in2_pin)
        if key not in self._motors:
            table = _table("DC_MOTORS")
            if isinstance(table.get(key, table.get(key[::-1])), str):
                return super().dc_motor(in1_pin, in2_pin)
            self._take(("dc", *key), key, ("in1_pin", "in2_pin"))
            self._motors[key] = _pin_motor(self._dc, key, "GPIO ", self._owners)
        return self._motors[key]

    def stepper(self, step_pin: int, direction_pin: int, *, max_speed: Optional[float] = None,
                acceleration: Optional[float] = None,
                step_delay_us: Optional[int] = None) -> BrainStepper:
        """A stepper motor connected through a step/direction driver. Move it with move(steps),
        or keep it turning with speed; it counts its position in steps."""
        if max_speed is not None and step_delay_us is not None:
            raise ValueError("give max_speed or step_delay_us, not both")
        key = (step_pin, direction_pin)
        if key not in self._movers:
            self._take(("stepper", *key), key, ("step_pin", "direction_pin"))
            if key not in self._stepping:
                _release(self._owners, key)
                raise _wired("stepper motor", key, self._stepping, "GPIO ")
            self._movers[key] = BrainStepper(self._robot, self._stepping[key],
                                             f"STEP=GPIO {step_pin} DIR=GPIO {direction_pin}")
        return _set_up(self._movers[key], max_speed, step_delay_us, acceleration)

    def stepper_move(self, step_pin: int, direction_pin: int, steps: int, *,
                     direction: bool = True, step_delay_us: int = 1000) -> None:
        """Deprecated: use robot.brain.stepper(step_pin, direction_pin).move(steps)."""
        _old_way("brain", step_pin, direction_pin, steps, direction)
        _check_pin(step_pin, "step_pin")
        _check_pin(direction_pin, "direction_pin")
        if step_pin == direction_pin:
            raise ValueError("step_pin and direction_pin must be different")
        _check_old_move(steps, direction, step_delay_us, 1_000_000, 50, 1_000_000)
        for pin in (step_pin, direction_pin):
            owner = self._owners.get(pin)
            if owner is not None and owner[0] != "stepper":
                raise ValueError(f"GPIO {pin} is already used by {_user(owner)}")
        if (step_pin, direction_pin) not in self._stepping:
            raise _wired("stepper motor", (step_pin, direction_pin), self._stepping, "GPIO ")
        self._robot._move_once(Stepper, self._stepping[step_pin, direction_pin],
                               steps if direction else -steps, step_delay_us)

    def servo_driver(self, *, sda: int, scl: int, address: int = 0x40):
        """A servo board without USB, by the pins its SDA and SCL are on. Its servos are
        servos[0] to servos[15]."""
        key = (sda, scl, address)
        if key in self._on_pins:
            self._take(("i2c", *key), (sda, scl), ("sda", "scl"))
            return self._on_pins[key]
        if self._on_pins:
            _check_pin(sda, "sda")
            _check_pin(scl, "scl")
            a, b, c = next(iter(self._on_pins))
            raise ValueError(f"No servo driver is wired to SDA=GPIO {sda}, SCL=GPIO {scl} at address "
                             f"{address:#x} on this robot. It has one on sda={a}, scl={b}, address={c:#x}")
        if not _table("SERVO_DRIVERS"):
            raise ValueError("No servo driver is wired to the brain board's pins on this robot. Its "
                             "servos are on the servo board: robot.servo_board.servos[0]")
        return super().servo_driver(sda=sda, scl=scl, address=address)


def _pin_motor(drives: dict, key: tuple, where: str, owners: dict) -> PinMotor:
    description = f"IN1={where or 'pin '}{key[0]} IN2={where or 'pin '}{key[1]}"
    if key in drives:
        return PinMotor(drives[key], 1, description)
    if key[::-1] in drives:  # Swapped wires turn it the other way
        return PinMotor(drives[key[::-1]], -1, description)
    _release(owners, key)
    raise _wired("DC motor", key, drives, where)


def _release(owners: dict, pins: tuple) -> None:
    for pin in pins:
        owners.pop(pin, None)


def _set_up(motor, max_speed, step_delay_us, acceleration):
    if max_speed is not None:
        motor.max_speed = max_speed
    if step_delay_us is not None:
        motor.step_delay_us = step_delay_us
    if acceleration is not None:
        motor.acceleration = acceleration
    return motor


def _old_way(board: str, step_pin, direction_pin, steps, direction) -> None:
    warnings.warn(f"stepper_move() is deprecated: use robot.{board}.stepper({step_pin}, "
                  f"{direction_pin}).move({steps if direction else f'-{steps}'}) instead",
                  DeprecationWarning, stacklevel=3)


def _check_old_move(steps, direction, delay, most: int, fastest: int, slowest: int) -> None:
    if not isinstance(steps, int) or isinstance(steps, bool) or not 1 <= steps <= most:
        raise ValueError(f"steps must be an integer from 1 to {most}")
    if not isinstance(direction, bool):
        raise ValueError("direction must be a bool")
    if not isinstance(delay, int) or isinstance(delay, bool) or not fastest <= delay <= slowest:
        raise ValueError(f"step_delay_us must be an integer from {fastest} to {slowest}")


# ------------------------------------------------------------------------ the Arduino
class _Wires:
    """What's wired to the Arduino, whichever program it runs."""

    def __init__(self, robot: "DesignedRobot", table: dict) -> None:
        def drives(name: str, make: Callable) -> dict:
            return {pins: robot._add(make(row)) for pins, row in (table.get(name) or {}).items()}

        self.dc = drives("dc", DCDrive)
        self.steppers = drives("steppers", StepperDrive)
        self.coils = drives("steppers4", StepperDrive)
        self.servos = drives("servos", _servo_drive)
        self.sonar = {pins: Sonar(name) for pins, name in (table.get("sonar") or {}).items()}
        self.analog: dict[int, Any] = {
            pin: Infrared(row["ir"]) if "ir" in row else Line(row["line"])
            for pin, row in (table.get("analog") or {}).items()}
        self.switches = {pin: Switch(name, robot) for pin, name in (table.get("switches") or {}).items()}


class ArduinoPin:
    """A pin on the Arduino: set its mode, then use digital_read(), digital_write() or
    analog_read(), which gives volts."""

    def __init__(self, arduino: "Arduino", index: int) -> None:
        self._arduino, self._index = arduino, index
        self._mode = INPUT

    def _check(self) -> None:
        if self._index < 2:  # The Arduino talks to the brain board with these
            raise IOError("This pin cannot be controlled.")

    @property
    def mode(self) -> GPIOPinMode:
        """INPUT, INPUT_PULLUP or OUTPUT."""
        self._check()
        return self._mode

    @mode.setter
    def mode(self, value: GPIOPinMode) -> None:
        self._check()
        if not isinstance(value, GPIOPinMode):
            raise IOError("Pin mode only supports being set to a GPIOPinMode")
        self._mode = value

    def _volts(self) -> Optional[float]:
        part = self._arduino._wires.analog.get(self._index)
        return None if part is None else max(0.0, min(5.0, part.volts()))

    def digital_read(self) -> bool:
        """True if the pin is high (5 V), False if it's low (0 V)."""
        self._check()
        self._arduino._robot._spend(ARDUINO_TIME)
        if self._mode == OUTPUT:
            return self._arduino._outputs.levels.get(self._index, False)
        switch = self._arduino._wires.switches.get(self._index)
        if switch is not None:
            return _read_switch(switch, self._mode, f"the Arduino's pin {self._index}")
        volts = self._volts()
        return self._mode == INPUT_PULLUP if volts is None else volts > 2.5

    def digital_write(self, value: bool) -> None:
        """Set the pin high (True) or low (False)."""
        self._check()
        if self._mode != OUTPUT:
            raise IOError(f"Digital write is not supported in {self._mode}")
        self._arduino._robot._spend(ARDUINO_TIME / 4)  # it doesn't wait for an answer
        self._arduino._outputs.write(self._index, bool(value))

    def analog_read(self) -> float:
        """The voltage on the pin, from 0 to 5 V. Only pins A0 to A5 can do this."""
        self._check()
        if self._mode != INPUT:
            raise IOError(f"Analog read is not supported in {self._mode}")
        if self._index < 14:
            raise IOError("Pin does not support analog read")
        self._arduino._robot._spend(ARDUINO_TIME)
        return round(round((self._volts() or 0.0) / 5 * 1023) * 5 / 1023, 3)

    def __repr__(self) -> str:
        return f"<{self.__class__.__qualname__} index={self._index} analog={self._index >= 14}>"


class Arduino:
    """robot.arduino: an Arduino with the kit's own program on it, used from Python."""

    def __init__(self, robot: "DesignedRobot", wires: _Wires) -> None:
        self._robot, self._wires = robot, wires
        self.pins = tuple(ArduinoPin(self, index) for index in range(20))
        self._outputs = _Outputs(wires.dc, wires.steppers, wires.coils)
        self._motors: dict[tuple, Any] = {}
        self._claims: dict[int, tuple] = {}

    def identify(self):
        """The board's name and its program's version."""
        return _Identity("Student Robotics", "SRduino", "sim", "9.0")

    def map_pin_number(self, pin_number: int) -> str:
        """The pin as the letter the Arduino's program knows it by."""
        try:
            self.pins[pin_number]._check()
        except (IndexError, IOError):
            raise ValueError("Invalid pin provided") from None
        return chr(pin_number + ord("a"))

    def command(self, command: str) -> str:
        """Commands typed for the Arduino's program."""
        raise _not_in_sim("robot.arduino.command")

    def _claim(self, key: tuple, pins: tuple, names: tuple) -> None:
        for pin, name in zip(pins, names):
            if isinstance(pin, int) and self._claims.get(pin, key) != key:
                raise ValueError(f"Pin {pin} is already used by another motor or servo")
            try:
                self.map_pin_number(pin)
            except (TypeError, ValueError):
                raise ValueError(f"Invalid {name.replace('_', ' ')} provided") from None
        if len(set(pins)) != len(pins):
            raise ValueError(f"{' and '.join(names)} must be different")
        for pin in pins:
            self._claims[pin] = key

    def _check_timer(self, pins, uses: str) -> None:
        if {9, 10} & set(pins) and any(key[0] == uses for key in self._motors):
            raise ValueError(
                "On most Arduinos, such as the Uno, servos use the timer that makes the PWM on pins 9 "
                "and 10, so pins 9 and 10 can't drive DC motors while a servo is in use. Use pins 3, "
                "5, 6 or 11 for DC motors.")

    def ultrasound_measure(self, pulse_pin: int, echo_pin: int) -> int:
        """The distance an ultrasonic sensor measures, in mm, or 0 if nothing is within 4 m."""
        for pin, name in ((pulse_pin, "pulse"), (echo_pin, "echo")):
            try:
                self.map_pin_number(pin)
            except ValueError:
                raise ValueError(f"Invalid {name} pin provided") from None
        self._robot._spend(0.02)  # sound takes 6 ms to go a metre and back
        sonar = self._wires.sonar.get((pulse_pin, echo_pin))
        if sonar is None:
            known = ", ".join(f"ultrasound_measure{pins}" for pins in self._wires.sonar) or "none"
            _say_once(f"No ultrasonic sensor is wired to pulse pin {pulse_pin} and echo pin "
                      f"{echo_pin}, so it reads 0. This robot has: {known}")
            return 0
        return sonar.distance() or 0

    def dc_motor(self, in1_pin: int, in2_pin: int) -> DCMotor:
        """A DC motor connected through a two-input driver. Set its power from -1 to 1, or to
        BRAKE or COAST."""
        key = ("dc", in1_pin, in2_pin)
        if key not in self._motors:
            self._check_timer(key[1:], "servo")
            self._claim(key, key[1:], ("in1_pin", "in2_pin"))
            self._motors[key] = _pin_motor(self._wires.dc, key[1:], "", self._claims)
        return self._motors[key]

    def stepper(self, step_pin: int, direction_pin: int, *, max_speed: Optional[float] = None,
                step_delay_us: Optional[int] = None,
                acceleration: Optional[float] = None) -> ArduinoStepper:
        """A stepper motor connected through a step/direction driver, as on the brain board. An
        Arduino can move four at once."""
        if max_speed is not None and step_delay_us is not None:
            raise ValueError("give max_speed or step_delay_us, not both")
        key = ("stepper", step_pin, direction_pin)
        if key not in self._motors:
            self._claim(key, key[1:], ("step_pin", "direction_pin"))
            problem: Optional[Exception] = None
            if key[1:] not in self._wires.steppers:
                problem = _wired("stepper motor", key[1:], self._wires.steppers)
            elif sum(isinstance(motor, Stepper) for motor in self._motors.values()) >= 4:
                problem = RuntimeError(f"The Arduino couldn't control the stepper on pin {step_pin}: an "
                                       "Arduino can drive up to 4 stepper motors at once")
            if problem is not None:
                _release(self._claims, key[1:])
                raise problem
            self._motors[key] = ArduinoStepper(self._robot, self._wires.steppers[key[1:]],
                                               f"STEP=pin {step_pin} DIR=pin {direction_pin}")
        return _set_up(self._motors[key], max_speed, step_delay_us, acceleration)

    def stepper_move(self, step_pin: int, direction_pin: int, steps: int, *,
                     direction: bool = True, step_delay_us: int = 1000) -> None:
        """Deprecated: use robot.arduino.stepper(step_pin, direction_pin).move(steps)."""
        _old_way("arduino", step_pin, direction_pin, steps, direction)
        _check_old_move(steps, direction, step_delay_us, 99999, 2, 10_000)
        if steps * (step_delay_us + 100) > 350_000:
            raise ValueError("stepper move is too long for one serial command; use smaller moves")
        if step_pin == direction_pin:
            raise ValueError("step_pin and direction_pin must be different")
        for pin, name in ((step_pin, "step"), (direction_pin, "direction")):
            if self._claims.get(pin, ("stepper",))[0] != "stepper":
                raise ValueError(f"Pin {pin} is already used by another motor or servo")
            try:
                self.map_pin_number(pin)
            except (TypeError, ValueError):
                raise ValueError(f"Invalid {name} pin provided") from None
        if (step_pin, direction_pin) not in self._wires.steppers:
            raise _wired("stepper motor", (step_pin, direction_pin), self._wires.steppers)
        self._robot._move_once(_OldStepper, self._wires.steppers[step_pin, direction_pin],
                               steps if direction else -steps, step_delay_us)

    def servo(self, pin: int) -> Servo:
        """A servo with its signal wire on a pin. Set its position from -1 to 1, or to None to
        let it go limp."""
        key = ("servo", pin)
        if key not in self._motors:
            for motor in self._motors:
                if motor[0] == "dc":
                    self._check_timer(motor[1:], "dc")
            self._claim(key, (pin,), ("pin",))
            if pin not in self._wires.servos:
                _release(self._claims, (pin,))
                raise _wired("servo", pin, self._wires.servos, "pin ")
            self._motors[key] = Servo(self._wires.servos[pin], pin, "", 2500,
                                      "Arduino servo pulse limits are ints in µs, in the range 500 to 2500")
        return self._motors[key]

    def i2c_bus(self, *args, **kwargs):
        """I2C devices aren't in the simulator."""
        raise _not_in_sim("robot.arduino.i2c_bus")

    def servo_driver(self, *args, **kwargs):
        """I2C devices aren't in the simulator."""
        raise _not_in_sim("robot.arduino.servo_driver")

    def _finish(self) -> None:
        for motor in self._motors.values():
            if isinstance(motor, Servo):
                motor.disable()
            elif isinstance(motor, DCMotor):
                motor.power = COAST


# ------------------------------------------------------------------------ the team's own sketch
def _node() -> Optional[str]:
    """Node.js. An app opened from the Mac's Finder isn't told where Homebrew or nvm put it."""
    found = shutil.which("node")
    if found:
        return found
    homes = [Path("/opt/homebrew/bin"), Path("/usr/local/bin"),
             *sorted(Path.home().glob(".nvm/versions/node/*/bin"), reverse=True)]
    return next((str(home / "node") for home in homes if (home / "node").exists()), None)


class Sketch:
    """
    An Arduino running the team's own sketch, which another program (arduino-run.mjs) works
    through instruction by instruction. After each step of the simulation it's told what the
    sensors read, and before the next one it answers with what the sketch did in that time.
    """

    def __init__(self, robot: "DesignedRobot", wires: _Wires) -> None:
        self._robot, self._wires = robot, wires
        self._process: Optional[subprocess.Popen] = None
        self._answers: queue.Queue = queue.Queue()
        self._asked = False
        self._to_send = ""
        self._line = ""
        self._printed: list[float] = []
        self.received = bytearray()
        self._servos = {drive.name: drive for drive in wires.servos.values()}
        self._dc = {drive.name: (pins, drive) for pins, drive in wires.dc.items()}
        self._steppers = {drive.name: drive
                          for drive in (*wires.steppers.values(), *wires.coils.values())}
        self._inputs: dict[str, Callable] = {}
        parts = [{"id": name, "type": kind, "pins": list(pins)} for kind, found in (
            ("servo", {(pin,): d.name for pin, d in wires.servos.items()}),
            ("dc", {pins: d.name for pins, d in wires.dc.items()}),
            ("step", {pins: d.name for pins, d in wires.steppers.items()}),
            ("step4", {pins: d.name for pins, d in wires.coils.items()})) for pins, name in found.items()]
        for kind, sensors, read in (("sonar", wires.sonar, "distance"), ("analog", wires.analog, "volts"),
                                    ("digital", wires.switches, "pressed")):
            for pins, sensor in sensors.items():
                name = sensor._device.getName()
                self._inputs[name] = getattr(sensor, read)
                parts.append({"id": name, "type": kind,
                              "pins": list(pins) if isinstance(pins, tuple) else [pins]})
        self._open(parts)
        self.ask()

    def _open(self, parts: list) -> None:
        sketch = CONTROLLER / "sketch.hex"
        node = _node()
        places = (os.environ.get("PSC_ARDUINO_RUN"), "/opt/psc-sim/run/arduino-run.mjs",
                  CONTROLLER / "arduino-run.mjs")
        runner = next((str(place) for place in places if place and Path(place).is_file()), None)
        why = ("the sketch hasn't been compiled: do that in Robot Designer and send the robot again"
               if not sketch.is_file() else
               "it needs Node.js, from nodejs.org, on this computer" if node is None else
               "arduino-run.mjs isn't on this computer" if runner is None else "")
        if why:
            print(f"Your Arduino sketch can't run here: {why}. Everything else works.", flush=True)
            return
        file, name = tempfile.mkstemp(".json", "psc-arduino-")
        with os.fdopen(file, "w", encoding="utf-8") as out:
            json.dump(parts, out)
        self._errors = tempfile.TemporaryFile()
        try:
            self._process = subprocess.Popen(
                [str(node), str(runner), str(sketch), name], stdin=subprocess.PIPE,
                stdout=subprocess.PIPE, stderr=self._errors, encoding="utf-8", errors="replace",
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        except OSError as error:
            print(f"Your Arduino sketch can't run here: {error}. Everything else works.", flush=True)
            return
        finally:
            atexit.register(lambda: Path(name).unlink(missing_ok=True))
        atexit.register(self.close)
        threading.Thread(target=self._listen, args=(self._process,), daemon=True).start()

    def _listen(self, process) -> None:
        for line in process.stdout:
            self._answers.put(line)
        self._answers.put(None)

    def close(self) -> None:
        if self._process is not None:
            self._process.kill()
            self._process = None

    def _stop(self, why: str) -> None:
        self._errors.seek(0)
        lines = self._errors.read().decode("utf-8", "replace").strip().splitlines()
        errors = [line.partition("Error: ")[2] for line in lines if "Error: " in line]
        print(f"Your Arduino sketch stopped: {errors[0] if errors else why}", flush=True)
        self.close()
        for _, drive in self._dc.values():
            drive.power = COAST

    def ask(self) -> None:
        """Tell it what the sensors read, and let it work out the next step meanwhile."""
        if self._process is None or self._asked:
            return
        message: dict[str, Any] = {"dt": DT, "in": {name: read() for name, read in self._inputs.items()}}
        if self._to_send:
            message["serial"], self._to_send = self._to_send, ""
        try:
            self._process.stdin.write(json.dumps(message) + "\n")
            self._process.stdin.flush()
            self._asked = True
        except OSError:
            self._stop("its program closed")

    def answer(self) -> None:
        """Do what the sketch did."""
        if self._process is None or not self._asked:
            return
        self._asked = False
        try:
            line = self._answers.get(timeout=20)
            out = None if line is None else json.loads(line)
        except (queue.Empty, ValueError):
            out = None
        if not isinstance(out, dict) or "error" in out:
            self._stop(str(out["error"]) if isinstance(out, dict) else "its program didn't answer")
            return
        levels = out.get("pins") or [1] * 20
        for name, value in (out.get("parts") or {}).items():
            if name in self._servos:
                self._servos[name].pulse(value)
            elif name in self._dc:
                pins, drive = self._dc[name]
                drive.power = max(-1.0, min(1.0, value or 0.0)) if any(levels[p] for p in pins) else COAST
            elif name in self._steppers and value:
                self._steppers[name].turn(value)
        if out.get("serial"):
            self._show(out["serial"])

    def _show(self, text: str) -> None:
        self.received += text.encode("latin-1", "replace")
        del self.received[:-65536]
        *lines, self._line = (self._line + text).split("\n")
        if len(self._line) > 500:
            lines.append(self._line)
            self._line = ""
        now = _webots.getTime()
        for line in lines:
            self._printed = [when for when in self._printed if when > now - 1]
            if len(self._printed) < 20:
                self._printed.append(now)
                print("Arduino:", line.rstrip("\r"), flush=True)
            else:
                _say_once("Arduino: (it prints more than 20 lines a second, so some aren't shown)")

    def send(self, data: bytes) -> None:
        self._to_send += data.decode("latin-1")


class RawSerial:
    """The USB lead to an Arduino running its own sketch: what the sketch prints with Serial is
    read here, and what's written here is what Serial.read() gives the sketch."""

    def __init__(self, robot: "DesignedRobot", sketch: Sketch) -> None:
        self._robot, self._sketch = robot, sketch

    @property
    def port(self) -> "RawSerial":
        """The serial port, with the parts of pySerial's Serial that sketches need."""
        return self

    @property
    def in_waiting(self) -> int:
        self._robot._spend(BRAIN_PIN_TIME)
        return len(self._sketch.received)

    def reset_input_buffer(self) -> None:
        self._sketch.received.clear()

    def flush(self) -> None:
        """Everything is sent straight away."""

    def identify(self):
        """The board's name."""
        return _Identity("Arduino", "Arduino Uno", "arduino", "2341:0043")

    def write(self, data: bytes) -> None:
        """Send bytes to the sketch."""
        if isinstance(data, str):
            raise TypeError(f"unicode strings are not supported, please encode to bytes: {data!r}")
        self._sketch.send(bytes(data))

    def _wait_for(self, enough: Callable[[], Optional[int]]) -> bytes:
        end = _webots.getTime() + 0.5  # as on the robot, it gives up after half a second
        self._robot._spend(BRAIN_PIN_TIME)
        while (size := enough()) is None and _webots.getTime() < end:
            self._robot._step()
        size = len(self._sketch.received) if size is None else size
        data = bytes(self._sketch.received[:size])
        del self._sketch.received[:size]
        return data

    def read(self, size: int = 1) -> bytes:
        """Read a number of bytes, or fewer if they don't come within half a second."""
        data = self._wait_for(lambda: size if len(self._sketch.received) >= size else None)
        if len(data) > size:
            self._sketch.received[:0] = data[size:]
        return data[:size]

    def read_until(self, terminator: bytes = b"\n") -> bytes:
        """Read up to and including a terminator, or what there is after half a second."""
        def enough() -> Optional[int]:
            found = self._sketch.received.find(terminator)
            return None if found < 0 else found + len(terminator)
        return self._wait_for(enough)

    readline = read_until


class _AnyName(Mapping):
    """One serial device, whichever serial number is asked for: a design doesn't have one."""

    def __init__(self, device: RawSerial) -> None:
        self._device = device

    def __getitem__(self, name) -> RawSerial:
        return self._device

    def __iter__(self):
        return iter(("arduino",))

    def __len__(self) -> int:
        return 1


# ------------------------------------------------------------------------ the robot
class DesignedRobot(Robot):
    """A robot made in Robot Designer. Waits for the start button unless wait_for_start=False."""

    def __init__(self, *, wait_for_start: bool = True, **ignored) -> None:
        self._drives: list[_Drive] = []
        self._steppers: list[Stepper] = []
        self._debt = 0.0
        self._sketch: Optional[Sketch] = None
        self._arduino: Optional[Arduino] = None
        super().__init__(wait_for_start=wait_for_start, **ignored)

    def _make_brain(self) -> Brain:
        brain = DesignedBrain(self)
        self._servo_board = None
        rows = _table("SERVO_BOARD")
        if rows:
            self._servo_board = ServoBoard(SimpleNamespace(servos=_sixteen(self, rows)))
        table = getattr(sim_wiring, "ARDUINO", None)
        if table is not None:
            wires = _Wires(self, table)
            if table.get("mode") == "own":
                self._sketch = Sketch(self, wires)
            else:
                self._arduino = Arduino(self, wires)
        return brain

    def _make_cameras(self) -> dict:
        names = getattr(sim_wiring, "CAMERAS", None) or []
        if not names:
            return {}
        from .camera import SimCamera
        return {name: SimCamera(_device(name), self, _TIMESTEP) for name in names}

    def _add(self, drive):
        self._drives.append(drive)
        return drive

    # ---- time
    def _step(self) -> None:
        until = (_webots.getTime() + DT) * 1e6
        if self._sketch is not None:
            self._sketch.answer()
        for stepper in self._steppers:
            stepper._advance(until)
        for drive in self._drives:
            drive.drive()
        try:
            super()._step()
        except _MatchOver:
            self._after_step()
            raise
        self._after_step()

    def _after_step(self) -> None:
        for drive in self._drives:
            drive.read()
        if self._sketch is not None:
            self._sketch.ask()

    def _spend(self, secs: float) -> None:
        """Let simulated time pass. Times shorter than a step of the simulation add up."""
        self._debt += secs
        while self._debt >= DT - 1e-9:
            self._debt -= DT
            self._step()

    def sleep(self, secs: float) -> None:
        """Wait in simulated time. Everything else (motors, servos) carries on."""
        self._spend(max(0.0005, float(secs)))

    def time(self) -> float:
        """Simulated seconds since the simulation started."""
        return _webots.getTime() + max(0.0, self._debt)

    def _move_once(self, kind: type, drive: StepperDrive, steps: int, delay: int) -> None:
        stepper = kind(self, drive, "")
        try:
            stepper.move(steps, step_delay_us=delay)
        finally:
            self._steppers.remove(stepper)

    def _finish(self) -> None:
        for stepper in self._steppers:
            stepper._close()
        if self._servo_board is not None:
            self._servo_board.reset()
        for driver in self._brain._on_pins.values():
            for servo in driver.servos:
                servo.disable()
        if self._arduino is not None:
            self._arduino._finish()
        super()._finish()

    # ---- boards
    @property
    def servo_boards(self) -> dict:
        """The servo boards, by name: a robot can have one, "sim"."""
        if self._servo_board is None:
            return super().servo_boards if _table("SERVO_DRIVERS") and not _pin_drivers() else {}
        return {"sim": self._servo_board}

    @property
    def servo_board(self) -> ServoBoard:
        """The servo board: robot.servo_board.servos[0].position."""
        boards = self.servo_boards
        for sda, scl, _ in () if boards else _pin_drivers():
            raise RuntimeError("This robot's servo board has no USB, so it isn't robot.servo_board. Use "
                               f"robot.brain.servo_driver(sda={sda}, scl={scl})")
        if not boards:
            raise RuntimeError("Nothing is plugged into a servo board on this robot. Wire its "
                               "servos to one in Robot Designer")
        return boards["sim"]

    @property
    def camera(self):
        """The robot's first camera: robot.camera.see() for the markers it can see."""
        if not self._cameras:
            raise RuntimeError("This robot has no camera. Add one in Robot Designer")
        return next(iter(self._cameras.values()))

    @property
    def arduinos(self) -> dict:
        """The Arduinos used from Python, by name: a robot can have one, "sim"."""
        return {} if self._arduino is None else {"sim": self._arduino}

    @property
    def arduino(self) -> Arduino:
        """The Arduino, with the kit's own program on it."""
        if self._arduino is not None:
            return self._arduino
        if self._sketch is not None:
            raise RuntimeError(
                "This robot's Arduino runs your own sketch, so robot.arduino can't control it. Talk to "
                'the sketch with robot.raw_serial_devices["arduino"], or choose the kit\'s program for '
                "the Arduino in Robot Designer")
        raise RuntimeError("This robot has no Arduino. Add one in Robot Designer")

    @property
    def raw_serial_devices(self) -> Mapping:
        """The Arduino, when it runs your own sketch: any name gives it."""
        return {} if self._sketch is None else _AnyName(RawSerial(self, self._sketch))
