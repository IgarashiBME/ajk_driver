"""Launch the AJK driver with configurable serial settings."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


ARGUMENTS = [
    # (name, default, type, description)
    ('serial_port', 'auto', str,
     'Explicit serial port or "auto" for discovery'),
    ('serial_port_pattern', '/dev/serial/by-id/usb-TOCOS_TWE-Lite-R_*', str,
     'Glob used when serial_port is "auto"'),
    ('baud_rate', '115200', int, 'TWE-Lite serial baud rate'),
    ('reconnect_interval', '1.0', float,
     'Seconds between serial reconnection attempts'),
    ('pwm_center', '1500', int, 'Neutral RC PWM value in microseconds'),
    ('pwm_range', '500', int,
     'RC PWM deviation corresponding to full command'),
    ('translation_max', '300', int,
     'AJK translation deviation from 512 at full command'),
    ('steering_max', '288', int,
     'AJK steering deviation from 512 at full command'),
    ('translation_reverse', 'false', bool, 'Reverse translation'),
    ('steering_reverse', 'false', bool, 'Reverse steering'),
    ('reverse_steering_flip', 'true', bool,
     'Mirror steering while backing up (AJK steering keeps its left/right '
     'meaning in reverse)'),
    ('failsafe_timeout', '1.0', float,
     'Seconds without /rc_pwm before sending neutral'),
    ('engine_speed', '0E0E', str, 'Engine speed word (4 hex digits)'),
    ('maxspeed_limit', '0050', str, 'Max speed limit word (4 hex digits)'),
    ('char_interval', '0.0008', float, 'Seconds between transmitted bytes'),
    ('frame_period', '0.060', float, 'Seconds between frame starts'),
    ('engine_param_node', '/mavlink_bridge_node', str,
     'Node whose parameter switches the engine'),
    ('engine_param_name', 'ajk_engine', str,
     'Parameter that switches the engine (>= 0.5 means on)'),
    ('engine_poll_period', '1.0', float,
     'Seconds between engine parameter queries to the bridge'),
    ('engine_poll_timeout', '2.0', float,
     'Seconds without a query answer before the engine is switched off'),
]


def generate_launch_description():
    """Create the AJK driver launch description."""
    arguments = [
        DeclareLaunchArgument(name, default_value=default,
                              description=description)
        for name, default, _, description in ARGUMENTS
    ]

    node = Node(
        package='ajk_driver',
        executable='ajk_driver_node',
        name='ajk_driver_node',
        parameters=[{
            name: ParameterValue(LaunchConfiguration(name), value_type=kind)
            for name, _, kind, _ in ARGUMENTS
        }],
        output='screen',
    )

    return LaunchDescription(arguments + [node])
