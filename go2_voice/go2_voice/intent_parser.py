#!/usr/bin/env python3
"""Vietnamese voice command -> motion intent. Pure Python, no ROS.

Kept ROS-free on purpose so the fuzz harness can push thousands of phrases
through it in a second, and so the same parser can be unit-tested and reused on
the real robot.

Design rules, in order of importance:

1. A phrase that is not understood produces UNKNOWN, never motion.
2. A phrase that is understood two ways produces AMBIGUOUS, never motion.
   ("trái phải" — left and right in one command — must not pick one.)
3. Anything that contains a stop word is a STOP, whatever else it contains.
   Under a misrecognised sentence, stopping is the safe reading.
4. Magnitudes are clamped by the caller (safety_layer), never trusted here.
"""

import re
import unicodedata
from dataclasses import dataclass, field
from enum import Enum


class Action(str, Enum):
    STOP = 'stop'
    FORWARD = 'forward'
    BACKWARD = 'backward'
    TURN_LEFT = 'turn_left'
    TURN_RIGHT = 'turn_right'
    STRAFE_LEFT = 'strafe_left'
    STRAFE_RIGHT = 'strafe_right'
    TURN_AROUND = 'turn_around'
    SPEED_UP = 'speed_up'
    SLOW_DOWN = 'slow_down'
    UNKNOWN = 'unknown'
    AMBIGUOUS = 'ambiguous'


MOVING_ACTIONS = {
    Action.FORWARD, Action.BACKWARD, Action.TURN_LEFT, Action.TURN_RIGHT,
    Action.STRAFE_LEFT, Action.STRAFE_RIGHT, Action.TURN_AROUND,
}


@dataclass
class Intent:
    action: Action = Action.UNKNOWN
    distance_m: float = 0.0        # 0 = unspecified (caller decides)
    angle_rad: float = 0.0
    speed_scale: float = 1.0       # from "nhanh"/"chậm" modifiers
    text: str = ''
    reason: str = ''
    matched: list = field(default_factory=list)

    @property
    def is_motion(self):
        return self.action in MOVING_ACTIONS


# --- vocabulary ------------------------------------------------------------
# Written without diacritics: _normalise() strips them, so "rẽ trái", "re trai"
# and "RẼ TRÁI" all hit the same entry. Speech-to-text output is inconsistent
# about diacritics and case, and the parser must not care.

STOP_WORDS = ['dung lai', 'dung', 'ngung', 'stop', 'thoi', 'halt', 'đung lai',
              'dung ngay', 'khan cap', 'phanh']
FORWARD_WORDS = ['di thang', 'thang', 'tien len', 'tien', 'di toi', 'di tiep',
                 'chay toi', 'di len', 'forward', 'go straight']
BACKWARD_WORDS = ['lui lai', 'di lui', 'lui', 'de lui', 'back', 'lui ve sau',
                  'ra sau', 've sau']
TURN_LEFT_WORDS = ['re trai', 'quay trai', 'xoay trai', 'queo trai', 'turn left']
TURN_RIGHT_WORDS = ['re phai', 'quay phai', 'xoay phai', 'queo phai', 'turn right']
STRAFE_LEFT_WORDS = ['sang trai', 'dich trai', 'buoc sang trai', 'ngang trai']
STRAFE_RIGHT_WORDS = ['sang phai', 'dich phai', 'buoc sang phai', 'ngang phai']
TURN_AROUND_WORDS = ['quay dau', 'quay lai', 'xoay nguoc', 'quay nguoc lai',
                     'turn around']
FASTER_WORDS = ['nhanh len', 'nhanh hon', 'tang toc', 'faster']
SLOWER_WORDS = ['cham lai', 'cham hon', 'giam toc', 'tu tu', 'slower']

NUMBERS = {
    'khong': 0, 'mot': 1, 'hai': 2, 'ba': 3, 'bon': 4, 'nam': 5, 'sau': 6,
    'bay': 7, 'tam': 8, 'chin': 9, 'muoi': 10, 'muoi lam': 15, 'hai muoi': 20,
    'ba muoi': 30, 'bon muoi lam': 45, 'sau muoi': 60, 'chin muoi': 90,
    'mot tram tam muoi': 180, 'nua': 0.5, 'mot nua': 0.5,
}

DISTANCE_UNITS = ['met', 'm', 'buoc', 'centimet', 'cm']
ANGLE_UNITS = ['do', 'degree', 'radian']

# A spoken magnitude beyond these is a misrecognition, not an instruction.
# The fuzz harness found "đi thẳng 999999 mét" walking straight out of the world.
MAX_DISTANCE_M = 50.0
MAX_ANGLE_DEG = 360.0

# Longest first so "sang trai" wins over "trai", and "dung lai" over "dung".
_GROUPS = [
    (STOP_WORDS, Action.STOP),
    (TURN_AROUND_WORDS, Action.TURN_AROUND),
    (STRAFE_LEFT_WORDS, Action.STRAFE_LEFT),
    (STRAFE_RIGHT_WORDS, Action.STRAFE_RIGHT),
    (TURN_LEFT_WORDS, Action.TURN_LEFT),
    (TURN_RIGHT_WORDS, Action.TURN_RIGHT),
    (BACKWARD_WORDS, Action.BACKWARD),
    (FORWARD_WORDS, Action.FORWARD),
    (FASTER_WORDS, Action.SPEED_UP),
    (SLOWER_WORDS, Action.SLOW_DOWN),
]


def _normalise(text):
    text = unicodedata.normalize('NFD', text or '')
    text = ''.join(c for c in text if unicodedata.category(c) != 'Mn')
    text = text.replace('đ', 'd').replace('Đ', 'D')
    text = text.lower()
    # '-' survives: a spoken "-5 mét" must reach the magnitude check, not be
    # silently cleaned into a valid "5 mét".
    text = re.sub(r'[^a-z0-9\s.,-]', ' ', text)
    return re.sub(r'\s+', ' ', text).strip()


def _find_number(text, units):
    """Magnitude written next to one of `units`.

    Returns (value, error). value is 0.0 when nothing was said; error is a string
    when what was said cannot be acted on (negative or out of range).
    """
    unit_re = '|'.join(sorted((re.escape(u) for u in units), key=len, reverse=True))
    m = re.search(rf'(-?\d+(?:[.,]\d+)?)\s*({unit_re})\b', text)
    if m:
        value = float(m.group(1).replace(',', '.'))
        if m.group(2) in ('cm', 'centimet'):
            value /= 100.0
        if value < 0:
            return 0.0, f'negative magnitude ({value})'
        return value, None
    for word, value in sorted(NUMBERS.items(), key=lambda kv: -len(kv[0])):
        if re.search(rf'\b{re.escape(word)}\s*({unit_re})\b', text):
            return float(value), None
    return 0.0, None


def parse(text, default_distance=1.0, default_angle_deg=90.0):
    """Parse one utterance into an Intent."""
    raw = text
    text = _normalise(text)
    intent = Intent(text=raw)

    if not text:
        intent.action = Action.UNKNOWN
        intent.reason = 'empty utterance'
        return intent

    hits = []
    for words, action in _GROUPS:
        for w in words:
            if re.search(rf'(?:^|\s){re.escape(w)}(?:\s|$)', text):
                hits.append((action, w))
                break

    if not hits:
        intent.action = Action.UNKNOWN
        intent.reason = 'no known command word'
        return intent

    intent.matched = [w for _, w in hits]
    actions = {a for a, _ in hits}

    # Rule 3: stop dominates everything.
    if Action.STOP in actions:
        intent.action = Action.STOP
        intent.reason = 'stop word present'
        return intent

    modifiers = actions & {Action.SPEED_UP, Action.SLOW_DOWN}
    movement = actions - modifiers

    if len(modifiers) == 2:
        intent.action = Action.AMBIGUOUS
        intent.reason = 'both faster and slower requested'
        return intent
    if Action.SPEED_UP in modifiers:
        intent.speed_scale = 1.5
    elif Action.SLOW_DOWN in modifiers:
        intent.speed_scale = 0.5

    # Rule 2: two different movements in one utterance is not a decision to make.
    if len(movement) > 1:
        intent.action = Action.AMBIGUOUS
        intent.reason = f'conflicting commands: {sorted(a.value for a in movement)}'
        return intent

    if not movement:
        intent.action = Action.SPEED_UP if Action.SPEED_UP in modifiers else Action.SLOW_DOWN
        intent.reason = 'speed modifier only'
        return intent

    intent.action = movement.pop()

    if intent.action in (Action.FORWARD, Action.BACKWARD,
                         Action.STRAFE_LEFT, Action.STRAFE_RIGHT):
        dist, err = _find_number(text, DISTANCE_UNITS)
        if err:
            intent.action = Action.UNKNOWN
            intent.reason = err
            return intent
        if dist > MAX_DISTANCE_M:
            intent.action = Action.UNKNOWN
            intent.reason = f'distance {dist} m above the {MAX_DISTANCE_M} m limit'
            return intent
        intent.distance_m = dist if dist > 0 else default_distance
    elif intent.action in (Action.TURN_LEFT, Action.TURN_RIGHT):
        deg, err = _find_number(text, ANGLE_UNITS)
        if err:
            intent.action = Action.UNKNOWN
            intent.reason = err
            return intent
        if deg > MAX_ANGLE_DEG:
            intent.action = Action.UNKNOWN
            intent.reason = f'angle {deg} deg above the {MAX_ANGLE_DEG} deg limit'
            return intent
        intent.angle_rad = (deg if deg > 0 else default_angle_deg) * 3.141592653589793 / 180.0
    elif intent.action is Action.TURN_AROUND:
        intent.angle_rad = 3.141592653589793

    intent.reason = 'ok'
    return intent
