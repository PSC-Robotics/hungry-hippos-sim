"""
Names from the real robot library for parts the simulator doesn't have, so that code which
imports them, such as `from sr.robot3 import A0, I2CError, Robot`, still runs here.
"""
from __future__ import annotations

from enum import IntEnum
from typing import NamedTuple


class AnalogPins(IntEnum):
    """The analog pins on the Arduino."""
    A0 = 14
    A1 = 15
    A2 = 16
    A3 = 17
    A4 = 18
    A5 = 19


class PowerOutputPosition(IntEnum):
    """The outputs of Student Robotics' power board."""
    H0 = 0
    H1 = 1
    L0 = 2
    L1 = 3
    L2 = 4
    L3 = 5
    FIVE_VOLT = 6


A0, A1, A2, A3, A4, A5 = AnalogPins
OUT_H0 = PowerOutputPosition.H0
OUT_H1 = PowerOutputPosition.H1
OUT_L0 = PowerOutputPosition.L0
OUT_L1 = PowerOutputPosition.L1
OUT_L3 = PowerOutputPosition.L3
OUT_FIVE_VOLT = PowerOutputPosition.FIVE_VOLT


class MetadataKeyError(KeyError):
    """Raised when trying to access a metadata key for which no value exists."""


class MetadataNotReadyError(RuntimeError):
    """Raised when trying to access metadata before wait_start has been called."""


class BoardDisconnectionError(IOError):
    """Raised when communication to a board fails and cannot be reestablished."""


class I2CError(IOError):
    """Raised when an I2C device can't be reached."""


class BatteryMonitorError(RuntimeError):
    """Raised when the battery voltage can't be read."""


class RawSerialDevice(NamedTuple):
    """A serial device to look for by serial number."""
    serial_number: str
    baudrate: int = 115200


def list_ports() -> None:
    """Print the connected USB serial ports: the simulated robot has none."""
    print("VID:PID - Manufacturer - Product - Serial Number")
