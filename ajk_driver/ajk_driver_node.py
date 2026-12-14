"""ROS 2 driver sending ``/rc_pwm`` left/right commands to the AJK."""

import signal
import threading
import time

from ajk_driver.ajk_protocol import AJK_MAX_DEVIATION
from ajk_driver.ajk_protocol import AJK_NEUTRAL
from ajk_driver.ajk_protocol import build_frame
from ajk_driver.ajk_protocol import command_has_timed_out
from ajk_driver.ajk_protocol import FRAME_LENGTH
from ajk_driver.ajk_protocol import mix_to_ajk
from ajk_driver.ajk_protocol import neutral_frame
from ajk_driver.ajk_protocol import parse_hex_word
from ajk_driver.ajk_serial import AjkSerial
from ajk_driver.ajk_serial import MultiplePortsFoundError
from ajk_driver.ajk_serial import PortNotFoundError
from ajk_driver.ajk_serial import resolve_serial_port
from ajk_driver.engine_state import EngineState
from rcl_interfaces.msg import ParameterEvent
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.msg import ParameterValue
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_parameter_events
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
import serial
from std_msgs.msg import UInt16MultiArray


SHUTDOWN_STOP_FRAMES = 3


def parameter_value_is_on(value: ParameterValue) -> bool | None:
    """
    Interpret a numeric or boolean parameter value as engine on/off.

    Returns ``None`` when the value type cannot represent an on/off switch.
    """
    if value.type == ParameterType.PARAMETER_DOUBLE:
        return value.double_value >= 0.5
    if value.type == ParameterType.PARAMETER_INTEGER:
        return value.integer_value != 0
    if value.type == ParameterType.PARAMETER_BOOL:
        return value.bool_value
    return None


class AjkDriverNode(Node):
    """Translate ``/rc_pwm`` [left, right] into AJK frames over TWE-Lite."""

    def __init__(self) -> None:
        super().__init__('ajk_driver_node')

        self.declare_parameter('serial_port', 'auto')
        self.declare_parameter(
            'serial_port_pattern',
            '/dev/serial/by-id/usb-TOCOS_TWE-Lite-R_*',
        )
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('reconnect_interval', 1.0)
        self.declare_parameter('pwm_center', 1500)
        self.declare_parameter('pwm_range', 500)
        self.declare_parameter('translation_max', 300)
        self.declare_parameter('steering_max', 288)
        self.declare_parameter('translation_reverse', False)
        self.declare_parameter('steering_reverse', False)
        self.declare_parameter('reverse_steering_flip', True)
        self.declare_parameter('failsafe_timeout', 1.0)
        self.declare_parameter('engine_speed', '0E0E')
        self.declare_parameter('maxspeed_limit', '0050')
        self.declare_parameter('char_interval', 0.0008)
        self.declare_parameter('frame_period', 0.060)
        self.declare_parameter('engine_param_node', '/mavlink_bridge_node')
        self.declare_parameter('engine_param_name', 'ajk_engine')
        self.declare_parameter('engine_poll_period', 1.0)
        self.declare_parameter('engine_poll_timeout', 2.0)

        self.serial_port = str(self.get_parameter('serial_port').value)
        self.serial_port_pattern = str(
            self.get_parameter('serial_port_pattern').value)
        self.baud_rate = int(self.get_parameter('baud_rate').value)
        self.reconnect_interval = float(
            self.get_parameter('reconnect_interval').value)
        self.pwm_center = int(self.get_parameter('pwm_center').value)
        self.pwm_range = int(self.get_parameter('pwm_range').value)
        self.translation_max = int(
            self.get_parameter('translation_max').value)
        self.steering_max = int(self.get_parameter('steering_max').value)
        self.translation_reverse = bool(
            self.get_parameter('translation_reverse').value)
        self.steering_reverse = bool(
            self.get_parameter('steering_reverse').value)
        self.reverse_steering_flip = bool(
            self.get_parameter('reverse_steering_flip').value)
        self.failsafe_timeout = float(
            self.get_parameter('failsafe_timeout').value)
        self.engine_speed = parse_hex_word(
            self.get_parameter('engine_speed').value)
        self.maxspeed_limit = parse_hex_word(
            self.get_parameter('maxspeed_limit').value)
        self.char_interval = float(self.get_parameter('char_interval').value)
        self.frame_period = float(self.get_parameter('frame_period').value)
        self.engine_param_node = str(
            self.get_parameter('engine_param_node').value)
        self.engine_param_name = str(
            self.get_parameter('engine_param_name').value)
        self.engine_poll_period = float(
            self.get_parameter('engine_poll_period').value)
        self.engine_poll_timeout = float(
            self.get_parameter('engine_poll_timeout').value)

        self._validate_parameters()

        self._transport = AjkSerial(self.baud_rate, self.char_interval)
        self._lock = threading.Lock()
        self._translation = AJK_NEUTRAL
        self._steering = AJK_NEUTRAL
        self._last_command_time: float | None = None
        self._engine = EngineState()
        self._failsafe_active = True
        self._engine_future = None
        self._engine_request_time = 0.0
        self._engine_undeclared_logged = False

        rc_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            UInt16MultiArray, 'rc_pwm', self._rc_pwm_callback, rc_qos)
        self.create_subscription(
            ParameterEvent,
            '/parameter_events',
            self._parameter_event_callback,
            qos_profile_parameter_events,
        )
        self._engine_client = self.create_client(
            GetParameters, f'{self.engine_param_node}/get_parameters')
        self.create_timer(self.engine_poll_period, self._poll_engine)

        self.get_logger().info(
            'AJK driver started '
            f'(port={self.serial_port}, pattern={self.serial_port_pattern}, '
            f'engine source={self.engine_param_node}:'
            f'{self.engine_param_name})')

    def _validate_parameters(self) -> None:
        """Reject invalid safety-critical parameters at startup."""
        if not self.serial_port:
            raise ValueError('serial_port must not be empty')
        if not self.serial_port_pattern:
            raise ValueError('serial_port_pattern must not be empty')
        if self.baud_rate <= 0:
            raise ValueError('baud_rate must be greater than zero')
        if self.reconnect_interval <= 0.0:
            raise ValueError('reconnect_interval must be greater than zero')
        if self.pwm_range <= 0:
            raise ValueError('pwm_range must be greater than zero')
        for name, value in (
                ('translation_max', self.translation_max),
                ('steering_max', self.steering_max)):
            if not 0 <= value <= AJK_MAX_DEVIATION:
                raise ValueError(
                    f'{name} must be within 0-{AJK_MAX_DEVIATION}')
        if self.failsafe_timeout <= 0.0:
            raise ValueError('failsafe_timeout must be greater than zero')
        if self.char_interval < 0.0:
            raise ValueError('char_interval must not be negative')
        if self.engine_poll_period <= 0.0:
            raise ValueError('engine_poll_period must be greater than zero')
        if self.engine_poll_timeout <= 0.0:
            raise ValueError('engine_poll_timeout must be greater than zero')
        if self.frame_period <= self.char_interval * FRAME_LENGTH:
            raise ValueError(
                'frame_period must be longer than one frame transmission '
                f'({self.char_interval * FRAME_LENGTH:.3f}s)')

    def _rc_pwm_callback(self, msg: UInt16MultiArray) -> None:
        """Store the latest left/right command converted to AJK values."""
        if len(msg.data) < 2:
            self.get_logger().warn(
                'Received /rc_pwm with fewer than two elements; ignoring',
                throttle_duration_sec=1.0,
            )
            return

        translation, steering = mix_to_ajk(
            msg.data[0],
            msg.data[1],
            self.pwm_center,
            self.pwm_range,
            self.translation_max,
            self.steering_max,
            self.translation_reverse,
            self.steering_reverse,
            self.reverse_steering_flip,
        )
        with self._lock:
            self._translation = translation
            self._steering = steering
            self._last_command_time = time.monotonic()

    def _parameter_event_callback(self, msg: ParameterEvent) -> None:
        """Follow the engine switch parameter published by the bridge."""
        if msg.node != self.engine_param_node:
            return
        for parameter in list(msg.new_parameters) + list(
                msg.changed_parameters):
            if parameter.name != self.engine_param_name:
                continue
            engine_on = parameter_value_is_on(parameter.value)
            if engine_on is None:
                self.get_logger().warn(
                    f'Ignoring {self.engine_param_name}: unsupported type '
                    f'{parameter.value.type}')
                continue
            now = time.monotonic()
            self._update_engine(
                lambda: self._engine.apply_event(engine_on, now),
                'parameter event')

    def _poll_engine(self) -> None:
        """
        Ask the bridge for the engine parameter; switch off if it is gone.

        Events alone are not enough: a restarted bridge declares the
        parameter (value 0) before this node has matched its event
        publisher, so that event can be lost and the engine would stay on.
        """
        now = time.monotonic()
        future = self._engine_future
        if future is not None and not future.done():
            if now - self._engine_request_time < self.engine_poll_timeout:
                return
            future.cancel()
            self._engine_future = None
            self._update_engine(
                self._engine.force_off,
                f'no answer from {self.engine_param_node}')

        if not self._engine_client.service_is_ready():
            self._update_engine(
                self._engine.force_off,
                f'{self.engine_param_node} not available')
            return

        request = GetParameters.Request(names=[self.engine_param_name])
        self._engine_request_time = now
        self._engine_future = self._engine_client.call_async(request)
        self._engine_future.add_done_callback(
            lambda done, sent=now: self._on_engine_poll(done, sent))

    def _on_engine_poll(self, future, request_time: float) -> None:
        """Apply a poll answer; an undeclared parameter means engine off."""
        if future.cancelled():
            return
        try:
            response = future.result()
        except Exception as error:  # noqa: B902 - any failure means no answer
            self.get_logger().warn(
                f'Engine parameter query failed: {error}',
                throttle_duration_sec=5.0)
            return

        values = list(response.values) if response is not None else []
        engine_on = parameter_value_is_on(values[0]) if values else None
        if engine_on is None:
            if not self._engine_undeclared_logged:
                self.get_logger().warn(
                    f'{self.engine_param_name} is not available on '
                    f'{self.engine_param_node} (enable_ajk_params:=true?); '
                    'engine stays OFF')
                self._engine_undeclared_logged = True
            engine_on = False
            reason = f'{self.engine_param_name} not declared'
        else:
            self._engine_undeclared_logged = False
            reason = 'bridge parameter sync'
        self._update_engine(
            lambda: self._engine.apply_poll(engine_on, request_time), reason)

    def _update_engine(self, update, reason: str) -> None:
        """Run one EngineState update under the lock and log transitions."""
        with self._lock:
            changed = update()
            engine_on = self._engine.on
        if changed:
            state = 'ON' if engine_on else 'OFF'
            self.get_logger().info(f'Engine {state} ({reason})')

    def _current_frame(self, now: float) -> bytes:
        """Build the frame for the current command, applying the failsafe."""
        with self._lock:
            timed_out = command_has_timed_out(
                self._last_command_time, now, self.failsafe_timeout)
            translation = self._translation
            steering = self._steering
            engine_on = self._engine.on
            entering_failsafe = timed_out and not self._failsafe_active
            leaving_failsafe = not timed_out and self._failsafe_active
            self._failsafe_active = timed_out

        if entering_failsafe:
            self.get_logger().warn(
                f'Failsafe: no /rc_pwm for {self.failsafe_timeout:.2f}s; '
                'sending neutral')
        elif leaving_failsafe:
            self.get_logger().info('Fresh /rc_pwm received; leaving failsafe')

        if timed_out:
            return neutral_frame(
                engine_on, self.engine_speed, self.maxspeed_limit)
        return build_frame(
            translation,
            steering,
            engine_on,
            self.engine_speed,
            self.maxspeed_limit,
        )

    def _reset_command_state(self) -> None:
        """Forget the last command and switch the engine off."""
        with self._lock:
            self._last_command_time = None
            self._translation = AJK_NEUTRAL
            self._steering = AJK_NEUTRAL
        self._update_engine(self._engine.force_off, 'serial (re)connect')

    def _connect(self) -> bool:
        """Discover and open the TWE-Lite port; start neutral and engine off."""
        try:
            port = resolve_serial_port(
                self.serial_port, self.serial_port_pattern)
            self._transport.connect(port)
        except (PortNotFoundError, MultiplePortsFoundError) as error:
            self.get_logger().error(
                f'TWE-Lite discovery failed: {error}',
                throttle_duration_sec=5.0,
            )
            return False
        except (serial.SerialException, OSError) as error:
            self._handle_serial_error(error)
            return False

        self._reset_command_state()
        self.get_logger().info(
            f'Connected to TWE-Lite at {port}; engine OFF until '
            f'{self.engine_param_name} is set again')
        return True

    def _handle_serial_error(self, error: Exception) -> None:
        """Close a failed connection so that the run loop reconnects."""
        self.get_logger().error(
            f'TWE-Lite serial error: {error}', throttle_duration_sec=1.0)
        self._transport.close()

    def run(self, stop_event: threading.Event) -> None:
        """
        Send frames at a fixed period until a stop is requested.

        The stop request is only checked between frames, so a frame that has
        started is always transmitted completely.
        """
        next_time = time.monotonic()
        while rclpy.ok() and not stop_event.is_set():
            if not self._transport.is_open and not self._connect():
                stop_event.wait(self.reconnect_interval)
                next_time = time.monotonic()
                continue

            try:
                self._transport.write_frame(
                    self._current_frame(time.monotonic()))
                self._transport.discard_input()
            except (serial.SerialException, OSError) as error:
                self._handle_serial_error(error)
                continue

            next_time += self.frame_period
            delay = next_time - time.monotonic()
            if delay > 0.0:
                stop_event.wait(delay)
            else:
                self.get_logger().warn(
                    f'Frame period overrun by {-delay * 1000.0:.1f} ms',
                    throttle_duration_sec=5.0,
                )
                next_time = time.monotonic()

    def send_stop(self) -> None:
        """Best-effort neutral frames with the engine off, then close."""
        if self._transport.is_open:
            self.get_logger().info(
                'Shutting down; sending neutral with engine OFF')
            frame = neutral_frame(
                False, self.engine_speed, self.maxspeed_limit)
            try:
                for _ in range(SHUTDOWN_STOP_FRAMES):
                    self._transport.write_frame(frame)
                    time.sleep(self.frame_period)
            except (serial.SerialException, OSError):
                pass
        self._transport.close()


def main(args: list[str] | None = None) -> None:
    """
    Run the driver: ROS callbacks on a thread, serial output on main.

    SIGINT and SIGTERM only request a stop, so repeated signals (Ctrl+C plus
    the one forwarded by ros2 launch, or systemd stopping the whole control
    group) cannot cut a frame or the final stop frames short.
    """
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop_event = threading.Event()

    def request_stop(signum, frame):
        stop_event.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    node = AjkDriverNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        node.run(stop_event)
    finally:
        node.send_stop()
        executor.shutdown(timeout_sec=1.0)
        spin_thread.join(timeout=1.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
