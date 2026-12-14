"""
AJK command protocol helpers independent of ROS.

One AJK command frame is 36 ASCII bytes::

    ST + translation + steering + engine_speed + engine + autonomous
       + maxspeed_limit + correction_a + correction_b + CR LF

Every field is a four-digit upper-case hexadecimal word. Translation and
steering use 512 (0x0200) as neutral and must stay within 170-852.
Translation above neutral drives forward; steering above neutral turns left.
"""

AJK_NEUTRAL = 512
AJK_MIN = 170
AJK_MAX = 852
AJK_MAX_DEVIATION = min(AJK_MAX - AJK_NEUTRAL, AJK_NEUTRAL - AJK_MIN)

ENGINE_ON = 0x0080
ENGINE_OFF = 0x0000
AUTONOMOUS_OFF = 0x0000
CORRECTION_A = 0x0000
CORRECTION_B = 0x0000

FRAME_START = b'ST'
FRAME_END = b'\r\n'
FRAME_LENGTH = 36


def clamp_ajk(value: int) -> int:
    """Clamp a translation or steering value to the AJK accepted range."""
    return max(AJK_MIN, min(AJK_MAX, int(value)))


def normalize_pwm(pwm: int, pwm_center: int, pwm_range: int) -> float:
    """Convert an RC PWM value to a clamped value in [-1.0, 1.0]."""
    if pwm_range <= 0:
        raise ValueError('pwm_range must be greater than zero')
    normalized = (int(pwm) - pwm_center) / pwm_range
    return max(-1.0, min(1.0, normalized))


def mix_to_ajk(
        left_pwm: int,
        right_pwm: int,
        pwm_center: int,
        pwm_range: int,
        translation_max: int,
        steering_max: int,
        translation_reverse: bool = False,
        steering_reverse: bool = False,
        reverse_steering_flip: bool = False) -> tuple[int, int]:
    """
    Convert left/right RC PWM to AJK translation and steering values.

    ``translation = (left + right) / 2`` and ``steering = (right - left) / 2``
    in normalized units, so a faster right side (counter-clockwise, ENU
    positive yaw) produces steering above neutral, which turns the AJK left.

    The AJK steering value keeps its left/right meaning while backing up, so
    the machine then rotates the other way, like a car's steering wheel.
    With ``reverse_steering_flip`` the steering is mirrored around neutral
    whenever the resulting translation is backward, so ``[left, right]``
    keeps meaning the rotation seen from above in both directions (as the
    ROS 1 controller did). A pivot turn (neutral translation) is not flipped.
    """
    for name, value in (
            ('translation_max', translation_max),
            ('steering_max', steering_max)):
        if not 0 <= value <= AJK_MAX_DEVIATION:
            raise ValueError(
                f'{name} must be within 0-{AJK_MAX_DEVIATION}')

    left = normalize_pwm(left_pwm, pwm_center, pwm_range)
    right = normalize_pwm(right_pwm, pwm_center, pwm_range)
    translation = (left + right) / 2.0
    steering = (right - left) / 2.0
    if translation_reverse:
        translation = -translation
    if steering_reverse:
        steering = -steering

    translation_value = clamp_ajk(
        AJK_NEUTRAL + round(translation * translation_max))
    if reverse_steering_flip and translation_value < AJK_NEUTRAL:
        steering = -steering

    return (
        translation_value,
        clamp_ajk(AJK_NEUTRAL + round(steering * steering_max)),
    )


def parse_hex_word(text: str) -> int:
    """Parse a four-digit hexadecimal protocol word such as ``0E0E``."""
    text = str(text).strip()
    if len(text) != 4:
        raise ValueError(f'expected four hexadecimal digits: {text!r}')
    try:
        return int(text, 16)
    except ValueError as error:
        raise ValueError(
            f'expected four hexadecimal digits: {text!r}') from error


def format_word(value: int) -> bytes:
    """Format a protocol word as four upper-case hexadecimal ASCII bytes."""
    value = int(value)
    if not 0 <= value <= 0xFFFF:
        raise ValueError(f'protocol word out of range: {value}')
    return f'{value:04X}'.encode('ascii')


def build_frame(
        translation: int,
        steering: int,
        engine_on: bool,
        engine_speed: int,
        maxspeed_limit: int) -> bytes:
    """Build one 36-byte AJK command frame."""
    for name, value in (('translation', translation), ('steering', steering)):
        if not AJK_MIN <= value <= AJK_MAX:
            raise ValueError(
                f'{name} must be within {AJK_MIN}-{AJK_MAX}: {value}')

    frame = b''.join((
        FRAME_START,
        format_word(translation),
        format_word(steering),
        format_word(engine_speed),
        format_word(ENGINE_ON if engine_on else ENGINE_OFF),
        format_word(AUTONOMOUS_OFF),
        format_word(maxspeed_limit),
        format_word(CORRECTION_A),
        format_word(CORRECTION_B),
        FRAME_END,
    ))
    assert len(frame) == FRAME_LENGTH
    return frame


def neutral_frame(
        engine_on: bool,
        engine_speed: int,
        maxspeed_limit: int) -> bytes:
    """Build a frame with translation and steering at neutral."""
    return build_frame(
        AJK_NEUTRAL, AJK_NEUTRAL, engine_on, engine_speed, maxspeed_limit)


def command_has_timed_out(
        last_command_time: float | None,
        now: float,
        timeout: float) -> bool:
    """Return whether the command stream is missing or has expired."""
    if last_command_time is None:
        return True
    return now - last_command_time >= timeout
