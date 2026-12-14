"""Unit tests for the TWE-Lite serial transport."""

from ajk_driver.ajk_driver_node import parameter_value_is_on
from ajk_driver.ajk_serial import AjkSerial
from ajk_driver.ajk_serial import MultiplePortsFoundError
from ajk_driver.ajk_serial import PortNotFoundError
from ajk_driver.ajk_serial import resolve_serial_port
import pytest
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.msg import ParameterValue
import serial


class FakeSerial:

    def __init__(self, write_result=None, **kwargs):
        self.kwargs = kwargs
        self.is_open = True
        self.events = []
        self.write_result = write_result
        self.in_waiting = 0

    def write(self, data):
        self.events.append(('write', bytes(data)))
        return len(data) if self.write_result is None else self.write_result

    def flush(self):
        self.events.append(('flush',))

    def read(self, size):
        self.events.append(('read', size))
        return b'x' * size

    def close(self):
        self.is_open = False


def make_transport(char_interval=0.0008, **fake_kwargs):
    sleeps = []
    fakes = []

    def factory(**kwargs):
        fake = FakeSerial(**fake_kwargs, **kwargs)
        fakes.append(fake)
        return fake

    transport = AjkSerial(
        115200, char_interval, serial_factory=factory,
        sleep_fn=sleeps.append)
    return transport, fakes, sleeps


def test_connect_uses_8n1():
    transport, fakes, _ = make_transport()
    transport.connect('/dev/ttyUSB0')
    assert transport.is_open
    assert fakes[0].kwargs['port'] == '/dev/ttyUSB0'
    assert fakes[0].kwargs['baudrate'] == 115200
    assert fakes[0].kwargs['bytesize'] == serial.EIGHTBITS
    assert fakes[0].kwargs['parity'] == serial.PARITY_NONE
    assert fakes[0].kwargs['stopbits'] == serial.STOPBITS_ONE


def test_write_frame_sends_one_byte_at_a_time_with_gap():
    transport, fakes, sleeps = make_transport()
    transport.connect('/dev/ttyUSB0')
    transport.write_frame(b'ST\r\n')
    assert fakes[0].events == [
        ('write', b'S'), ('flush',),
        ('write', b'T'), ('flush',),
        ('write', b'\r'), ('flush',),
        ('write', b'\n'), ('flush',),
    ]
    assert sleeps == [0.0008] * 4


def test_write_frame_without_gap_does_not_sleep():
    transport, _, sleeps = make_transport(char_interval=0.0)
    transport.connect('/dev/ttyUSB0')
    transport.write_frame(b'ST')
    assert sleeps == []


def test_write_frame_requires_open_port():
    transport, _, _ = make_transport()
    with pytest.raises(serial.SerialException):
        transport.write_frame(b'ST')


def test_failed_byte_write_raises():
    transport, _, _ = make_transport(write_result=0)
    transport.connect('/dev/ttyUSB0')
    with pytest.raises(serial.SerialTimeoutException):
        transport.write_frame(b'ST')


def test_discard_input_reads_waiting_bytes():
    transport, fakes, _ = make_transport()
    transport.connect('/dev/ttyUSB0')
    fakes[0].in_waiting = 3
    transport.discard_input()
    assert fakes[0].events == [('read', 3)]


def test_close_marks_transport_closed():
    transport, fakes, _ = make_transport()
    transport.connect('/dev/ttyUSB0')
    transport.close()
    assert not transport.is_open
    assert not fakes[0].is_open


def test_explicit_serial_port_does_not_use_discovery():
    result = resolve_serial_port(
        '/dev/ttyUSB3', '/not/used/*',
        glob_fn=lambda pattern: pytest.fail(pattern))
    assert result == '/dev/ttyUSB3'


def test_auto_discovery_returns_single_match():
    result = resolve_serial_port(
        'auto', '/dev/serial/by-id/usb-TOCOS_TWE-Lite-R_*',
        glob_fn=lambda pattern: ['/dev/serial/by-id/usb-TOCOS_TWE-Lite-R_A'])
    assert result == '/dev/serial/by-id/usb-TOCOS_TWE-Lite-R_A'


def test_auto_discovery_rejects_missing_port():
    with pytest.raises(PortNotFoundError):
        resolve_serial_port('auto', '/dev/none*', glob_fn=lambda _: [])


def test_auto_discovery_rejects_multiple_ports():
    with pytest.raises(MultiplePortsFoundError):
        resolve_serial_port(
            'auto', '/dev/twe*', glob_fn=lambda _: ['/dev/a', '/dev/b'])


@pytest.mark.parametrize(('value', 'expected'), [
    (ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=1.0),
     True),
    (ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=0.0),
     False),
    (ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=0.4),
     False),
    (ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=1),
     True),
    (ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True),
     True),
    (ParameterValue(type=ParameterType.PARAMETER_STRING, string_value='1'),
     None),
])
def test_parameter_value_is_on(value, expected):
    assert parameter_value_is_on(value) is expected
