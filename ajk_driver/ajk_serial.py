"""Serial transport for the TWE-Lite link to the AJK."""

from collections.abc import Callable
from glob import glob
import time

import serial


class PortNotFoundError(RuntimeError):
    """Raised when automatic discovery finds no matching serial port."""


class MultiplePortsFoundError(RuntimeError):
    """Raised when automatic discovery finds more than one matching port."""


def resolve_serial_port(
        serial_port: str,
        serial_port_pattern: str,
        glob_fn: Callable[[str], list[str]] = glob) -> str:
    """Resolve an explicit serial port or discover a single matching port."""
    if serial_port != 'auto':
        return serial_port

    matches = sorted(glob_fn(serial_port_pattern))
    if not matches:
        raise PortNotFoundError(
            f'no serial port matches {serial_port_pattern}')
    if len(matches) > 1:
        raise MultiplePortsFoundError(
            'multiple serial ports match '
            f'{serial_port_pattern}: {", ".join(matches)}')
    return matches[0]


class AjkSerial:
    """Write AJK frames one byte at a time with a fixed inter-byte gap."""

    def __init__(
            self,
            baud_rate: int,
            char_interval: float,
            serial_factory: Callable[..., serial.Serial] = serial.Serial,
            sleep_fn: Callable[[float], None] = time.sleep) -> None:
        self._baud_rate = baud_rate
        self._char_interval = char_interval
        self._serial_factory = serial_factory
        self._sleep = sleep_fn
        self._serial: serial.Serial | None = None
        self.port: str | None = None

    @property
    def is_open(self) -> bool:
        """Return whether the serial transport is open."""
        return self._serial is not None and self._serial.is_open

    def connect(self, port: str) -> None:
        """Open the given port as an 8N1 link."""
        self.close()
        self._serial = self._serial_factory(
            port=port,
            baudrate=self._baud_rate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.0,
            write_timeout=0.05,
        )
        self.port = port

    def write_frame(self, frame: bytes) -> None:
        """
        Send a frame byte by byte, flushing and pausing after each byte.

        The AJK receiver was found to need about 0.8 ms between bytes; the
        ROS 1 controller used the same pacing.
        """
        if not self.is_open or self._serial is None:
            raise serial.SerialException('serial port is not open')

        for index in range(len(frame)):
            written = self._serial.write(frame[index:index + 1])
            if written != 1:
                raise serial.SerialTimeoutException(
                    f'serial write failed at byte {index}/{len(frame)}')
            self._serial.flush()
            if self._char_interval > 0.0:
                self._sleep(self._char_interval)

    def discard_input(self) -> None:
        """Discard any bytes received from the radio module."""
        if not self.is_open or self._serial is None:
            return
        waiting = self._serial.in_waiting
        if waiting > 0:
            self._serial.read(waiting)

    def close(self) -> None:
        """Close the serial port if it is open."""
        connection = self._serial
        self._serial = None
        self.port = None
        if connection is None:
            return
        try:
            connection.close()
        except (serial.SerialException, OSError):
            pass
