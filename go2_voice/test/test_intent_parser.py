"""Unit tests for the Vietnamese intent parser.

    python3 -m pytest go2_voice/test/test_intent_parser.py -q
"""

import math

import pytest

from go2_voice.intent_parser import Action, parse


@pytest.mark.parametrize('text,action', [
    ('đi thẳng', Action.FORWARD),
    ('DI THANG', Action.FORWARD),                 # no diacritics, upper case
    ('tiến lên nào', Action.FORWARD),
    ('lùi lại', Action.BACKWARD),
    ('rẽ trái', Action.TURN_LEFT),
    ('quay phải', Action.TURN_RIGHT),
    ('sang trái', Action.STRAFE_LEFT),
    ('dịch phải', Action.STRAFE_RIGHT),
    ('quay đầu', Action.TURN_AROUND),
    ('dừng lại', Action.STOP),
    ('stop', Action.STOP),
    ('nhanh lên', Action.SPEED_UP),
    ('chậm lại', Action.SLOW_DOWN),
])
def test_basic_commands(text, action):
    assert parse(text).action is action


def test_strafe_beats_turn():
    # "sang trái" (strafe) must not be swallowed by "trái" of "rẽ trái".
    assert parse('sang trái').action is Action.STRAFE_LEFT


def test_stop_dominates():
    assert parse('đi thẳng dừng lại').action is Action.STOP


@pytest.mark.parametrize('text', [
    'rẽ trái rẽ phải',
    'đi thẳng rồi lùi lại',
    'nhanh lên chậm lại',
])
def test_conflicts_are_ambiguous(text):
    assert parse(text).action is Action.AMBIGUOUS


@pytest.mark.parametrize('text', [
    '', '   ', 'ơ kìa', 'hôm nay trời đẹp quá', 'asdkjfhaksjdhf',
    'trái', 'phải',                       # a bare direction is not a command
])
def test_unknown_never_moves(text):
    intent = parse(text)
    assert intent.action is Action.UNKNOWN
    assert not intent.is_motion


def test_distance_parsing():
    assert parse('đi thẳng 2 mét').distance_m == pytest.approx(2.0)
    assert parse('lùi lại 50 cm').distance_m == pytest.approx(0.5)
    assert parse('đi thẳng nửa mét').distance_m == pytest.approx(0.5)
    # No magnitude spoken -> the caller's default.
    assert parse('đi thẳng', default_distance=1.7).distance_m == pytest.approx(1.7)


def test_angle_parsing():
    assert parse('rẽ trái 45 độ').angle_rad == pytest.approx(math.radians(45))
    assert parse('quay đầu').angle_rad == pytest.approx(math.pi)


def test_absurd_and_negative_magnitudes_are_rejected():
    # Both found by the fuzz harness; see FINDINGS.md F8.
    assert parse('đi thẳng 999999 mét').action is Action.UNKNOWN
    assert parse('đi thẳng -5 mét').action is Action.UNKNOWN


def test_speed_modifier_with_movement():
    intent = parse('đi thẳng nhanh lên')
    assert intent.action is Action.FORWARD
    assert intent.speed_scale > 1.0


def test_parser_never_raises():
    for text in (None, '', '🤖🤖', 'a' * 5000, '\n\t', '123456', '-,.'):
        parse(text)          # must not raise
