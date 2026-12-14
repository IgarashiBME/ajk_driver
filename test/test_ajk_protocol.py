"""Unit tests for the hardware-independent AJK protocol helpers."""

from ajk_driver.ajk_protocol import AJK_MAX
from ajk_driver.ajk_protocol import AJK_MIN
from ajk_driver.ajk_protocol import AJK_NEUTRAL
from ajk_driver.ajk_protocol import build_frame
from ajk_driver.ajk_protocol import clamp_ajk
from ajk_driver.ajk_protocol import command_has_timed_out
from ajk_driver.ajk_protocol import FRAME_LENGTH
from ajk_driver.ajk_protocol import mix_to_ajk
from ajk_driver.ajk_protocol import neutral_frame
from ajk_driver.ajk_protocol import normalize_pwm
from ajk_driver.ajk_protocol import parse_hex_word
import pytest


def mix(left, right, **kwargs):
    options = {
        'pwm_center': 1500,
        'pwm_range': 500,
        'translation_max': 300,
        'steering_max': 288,
    }
    options.update(kwargs)
    return mix_to_ajk(left, right, **options)


def test_neutral_frame_matches_ros1_controller():
    # ROS 1: "ST" "0200" "0200" "0E0E" "0000" "0000" "0050" "0000" "0000" CRLF
    assert neutral_frame(False, 0x0E0E, 0x0050) == (
        b'ST020002000E0E0000000000500000' b'0000\r\n')


def test_engine_on_word():
    frame = neutral_frame(True, 0x0E0E, 0x0050)
    assert frame[14:18] == b'0080'


def test_frame_length_and_upper_case_hex():
    frame = build_frame(732, 692, True, 0x0E0E, 0x0050)
    assert len(frame) == FRAME_LENGTH
    assert frame == b'ST02DC02B40E0E0080000000500000' b'0000\r\n'


@pytest.mark.parametrize('value', [AJK_MIN - 1, AJK_MAX + 1])
def test_build_frame_rejects_out_of_range_values(value):
    with pytest.raises(ValueError):
        build_frame(value, AJK_NEUTRAL, False, 0x0E0E, 0x0050)


def test_clamp_ajk():
    assert clamp_ajk(0) == AJK_MIN
    assert clamp_ajk(1000) == AJK_MAX
    assert clamp_ajk(600) == 600


@pytest.mark.parametrize(('pwm', 'expected'), [
    (900, -1.0), (1000, -1.0), (1250, -0.5), (1500, 0.0),
    (1750, 0.5), (2000, 1.0), (2100, 1.0),
])
def test_normalize_pwm(pwm, expected):
    assert normalize_pwm(pwm, 1500, 500) == expected


def test_neutral_input_gives_neutral_output():
    assert mix(1500, 1500) == (AJK_NEUTRAL, AJK_NEUTRAL)


def test_straight_forward_and_backward():
    assert mix(2000, 2000) == (AJK_NEUTRAL + 300, AJK_NEUTRAL)
    assert mix(1750, 1750) == (AJK_NEUTRAL + 150, AJK_NEUTRAL)
    assert mix(1000, 1000) == (AJK_NEUTRAL - 300, AJK_NEUTRAL)


def test_faster_right_side_turns_left():
    # look_ahead_control differential: left = t - s, right = t + s,
    # positive s is counter-clockwise; AJK steering above 512 is left.
    translation, steering = mix(1700, 1800)
    assert translation == AJK_NEUTRAL + 150
    assert steering > AJK_NEUTRAL


def test_pivot_turns_have_no_translation():
    assert mix(1250, 1750) == (AJK_NEUTRAL, AJK_NEUTRAL + 144)
    assert mix(1750, 1250) == (AJK_NEUTRAL, AJK_NEUTRAL - 144)


def test_full_pivot_uses_steering_max():
    assert mix(1000, 2000) == (AJK_NEUTRAL, AJK_NEUTRAL + 288)


def test_reverse_options():
    assert mix(1750, 1750, translation_reverse=True) == (
        AJK_NEUTRAL - 150, AJK_NEUTRAL)
    assert mix(1250, 1750, steering_reverse=True) == (
        AJK_NEUTRAL, AJK_NEUTRAL - 144)


@pytest.mark.parametrize('kwargs', [
    {'translation_max': -1},
    {'translation_max': 400},
    {'steering_max': 400},
    {'pwm_range': 0},
])
def test_mix_rejects_invalid_settings(kwargs):
    with pytest.raises(ValueError):
        mix(1500, 1500, **kwargs)


def test_parse_hex_word():
    assert parse_hex_word('0E0E') == 0x0E0E
    assert parse_hex_word('0050') == 0x50
    assert parse_hex_word('0e0e') == 0x0E0E


@pytest.mark.parametrize('text', ['', '50', '00500', 'XYZW'])
def test_parse_hex_word_rejects_invalid_text(text):
    with pytest.raises(ValueError):
        parse_hex_word(text)


def test_command_timeout():
    assert command_has_timed_out(None, 10.0, 1.0)
    assert not command_has_timed_out(9.5, 10.0, 1.0)
    assert command_has_timed_out(9.0, 10.0, 1.0)


def test_forward_steering_is_not_flipped():
    # forward, right side faster (counter-clockwise): steering above neutral
    translation, steering = mix(1650, 1750, reverse_steering_flip=True)
    assert translation > AJK_NEUTRAL
    assert steering > AJK_NEUTRAL


def test_backward_steering_is_flipped():
    # backward, right side faster (counter-clockwise seen from above): the
    # AJK needs steering below neutral to rotate this way while reversing
    translation, steering = mix(1350, 1450, reverse_steering_flip=True)
    assert translation < AJK_NEUTRAL
    assert steering < AJK_NEUTRAL
    assert mix(1350, 1450)[1] == 2 * AJK_NEUTRAL - steering


def test_pivot_is_not_flipped():
    assert mix(1250, 1750, reverse_steering_flip=True) == mix(1250, 1750)


def test_backward_flip_uses_translation_after_translation_reverse():
    # physically forward after translation_reverse: no flip
    translation, steering = mix(
        1350, 1450, translation_reverse=True, reverse_steering_flip=True)
    assert translation > AJK_NEUTRAL
    assert steering > AJK_NEUTRAL
