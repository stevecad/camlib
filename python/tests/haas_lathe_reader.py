"""An independent reader of two-axis Haas lathe programs, written from the manual.

It imports nothing of camlib: not the post, its dialect, its decoder or any
motion type. What a word means is here because the page beside it says so:
Haas Lathe Operator's Manual, Next Generation Control, 96-8910 revision T,
March 2023, by printed page (LOM), and Haas Lathe Programming Workbook, 2015
(LPW). It reads the manual's own sample programs as well as camlib's, so it
takes more than the post writes (modal motion, several G codes in a block,
undotted numbers under either setting, G53).

``Reader(...).read(text)`` gives the moves in the order the machine makes
them, each a dict:

- ``code``: 0, 1, 2, 3 or 32; ``start``, ``end``: (radius, z) in millimetres
  of the tool's programmed point, None where only the control knows it;
- ``center`` for an arc; ``feed`` (mm) and ``per_rev`` (whether that is per
  revolution, or per minute); ``rpm(radius)``: how fast the spindle turns
  there, or None when it stands;
- ``tool``, ``offset``, ``comp`` (None, 41 or 42), ``exact`` (G61).

No claim about a real control: a nominal reading of the manual.
"""

import math
import re

# LOM p. 298-303: the group of each code, and p. 167: "You cannot place two
# G-codes from the same group in a program block."
GROUP = {
    **dict.fromkeys((0, 1, 2, 3, 32), 1),
    **dict.fromkeys((17, 18, 19), 2),
    **dict.fromkeys((20, 21), 6),
    **dict.fromkeys((40, 41, 42), 7),
    80: 9,
    **dict.fromkeys((98, 99), 10),
    **dict.fromkeys((54, 55, 56, 57, 58, 59), 12),
    **dict.fromkeys((96, 97), 13),
    **dict.fromkeys((61, 64), 15),
}
ONCE = (4, 50, 53)  # group 00, for their own block
M_CODES = (0, 1, 3, 4, 5, 8, 9, 30)


class Reader:
    def __init__(self, start, *, offsets=None, unit="mm", default_to_float=False, scale_integer_f=None):
        """``start``: (radius, z) of the first tool's point when the program
        starts. ``offsets``: each offset number's (radius, z) from the turret
        to the tool's point, None where only the control has them.
        ``default_to_float``: Setting 162; ``scale_integer_f``: Setting 77,
        what a whole F counts in, None its DEFAULT."""
        self.at = list(start)
        self.offsets = offsets
        self.unit = {"mm": 1.0, "inch": 25.4}[unit]
        # LOM p. 443, "Minimum programmable dimension".
        self.step, self.places = {"mm": (0.001, 3), "inch": (0.0001, 4)}[unit]
        self.setting_9 = {"mm": 21, "inch": 20}[unit]
        self.default_to_float, self.scale_integer_f = default_to_float, scale_integer_f
        self.moves, self.dwells, self.stops = [], [], []
        self.motion = 0  # LOM p. 303: G00 is the group's default
        self.per_rev = self.offset_code = self.speed = self.speed_mode = None
        self.limit = self.direction = self.comp = self.feed = None
        self.exact = self.coolant = self.ended = False
        self.tool = self.offset = None

    def read(self, text):
        lines = [re.sub(r"\([^()]*\)", "", line.partition(";")[0]).strip().upper() for line in text.splitlines()]
        lines = [line for line in lines if line]
        # LOM p. 168, 170: % begins and ends a program; the O number is the
        # letter O and five digits.
        if lines[0] != "%" or lines[-1] != "%" or "%" in lines[1:-1]:
            raise ValueError("a program stands between two %")
        if not re.fullmatch(r"O\d{5}", lines[1]):
            raise ValueError("the program's name is O and five digits")
        for line in lines[2:-1]:
            if self.ended:
                raise ValueError("a block after M30")
            self.block(line)
        if not self.ended:
            raise ValueError("no M30")
        return self.moves

    def number(self, letter, text, codes):
        value, dotted = float(text), "." in text
        if letter in "XZIKUW":
            if dotted and len(text.partition(".")[2]) > self.places:
                raise ValueError(f"{letter}{text}: finer than the control reads (LPW p. 24-26)")
            # LOM p. 461, Setting 162.
            return value if dotted or self.default_to_float else value * self.step
        if letter == "F":
            if len(text.partition(".")[2]) > 6:
                raise ValueError(f"F{text}: F has six decimals (LPW p. 24)")
            # LOM p. 450, Setting 77.
            return value if dotted else value * (self.scale_integer_f or self.step)
        if letter == "P" and 4 in codes:
            return value if dotted else value / 1000  # LOM p. 316
        return value

    def block(self, line):
        words = re.findall(r"([A-Z])([+-]?(?:\d+\.?\d*|\.\d+))", line.replace(" ", ""))
        if "".join(a + b for a, b in words) != line.replace(" ", ""):
            raise ValueError(f"{line}: not words of a letter and a number")
        codes = [float(b) for a, b in words if a == "G"]
        actions = [int(b) for a, b in words if a == "M"]
        if any(c not in GROUP and c not in ONCE for c in codes) or any(m not in M_CODES for m in actions):
            raise ValueError(f"{line}: a code this reader has no page for")
        groups = [GROUP[c] for c in codes if c in GROUP]
        if len(set(groups)) != len(groups):
            raise ValueError(f"{line}: two G codes of one group (LOM p. 167)")
        if len(actions) > 1:
            raise ValueError(f"{line}: only one M code a block (LOM p. 405)")
        letters = [a for a, _ in words if a not in "GM"]
        if len(set(letters)) != len(letters) or not set(letters) <= set("NXZIKFSPT"):
            raise ValueError(f"{line}: unread or repeated words")
        value = {a: self.number(a, b, codes) for a, b in words if a not in "GM"}
        value.pop("N", None)
        self.modes(line, codes)
        if "T" in value:
            self.change(value.pop("T"))
        if 50 in codes:
            # LOM p. 326: G50 S limits the spindle; with an axis word it would
            # move the global coordinate instead (p. 327).
            if set(value) != {"S"}:
                raise ValueError(f"{line}: G50 with more than its S")
            self.limit = value.pop("S")
        if "S" in value:
            self.speed = value.pop("S")
            if self.speed != int(self.speed):
                raise ValueError(f"{line}: S is a whole number (LOM p. 169)")
        if "F" in value:
            self.feed = value.pop("F") * self.unit
        if 4 in codes:
            self.dwells.append(value.pop("P"))
        elif "X" in value or "Z" in value:
            self.move(line, value, 53 in codes)
        if value:
            raise ValueError(f"{line}: words with nothing to do {sorted(value)}")
        # LOM p. 405: "All M-codes take effect at the end of the block."
        for action in actions:
            self.act(line, action)

    def modes(self, line, codes):
        for code in codes:
            if code in (20, 21) and code != self.setting_9:
                raise ValueError(f"{line}: alarm, Setting 9 is the other unit (LOM p. 321)")
            if code in (17, 19):
                raise ValueError(f"{line}: turning is in G18")
            if GROUP.get(code) == 1:
                self.motion = int(code)
            elif GROUP.get(code) == 7:
                self.comp = None if code == 40 else int(code)
            elif GROUP.get(code) == 10:
                self.per_rev = code == 99
            elif GROUP.get(code) == 12:
                self.offset_code = int(code)
            elif GROUP.get(code) == 13:
                self.speed_mode = int(code)
            elif GROUP.get(code) == 15:
                self.exact = code == 61

    def change(self, word):
        tool, offset = int(word) // 100, int(word) % 100  # LOM p. 171
        if not tool or not offset:
            raise ValueError("a T word without a tool or an offset")
        if self.tool is not None:
            # The turret turns where it stands and the offset is added to the
            # work offset (LOM p. 172, 171): the point moves by the difference.
            if self.offsets is None:
                self.at = [None, None]
            else:
                self.at = [p + b - a for p, a, b in zip(self.at, self.offsets[self.offset], self.offsets[offset])]
        self.tool, self.offset = tool, offset

    def rpm(self):
        """How fast the spindle turns at a radius, as the words stand now."""
        if self.direction is None:
            return None
        speed, mode, limit = self.speed, self.speed_mode, self.limit

        def turning(radius):
            free = speed
            if mode == 96:
                # LOM p. 363: S is feet or metres a minute at the tool's tip.
                along = speed * (12 * 25.4 if self.unit != 1 else 1000)
                free = math.inf if radius == 0 else along / (math.tau * abs(radius))
            # LOM p. 326: G50 holds the spindle, whatever set its speed.
            return free if limit is None else min(free, limit)

        return turning

    def move(self, line, value, machine):
        end = list(self.at)
        for i, axis in enumerate("XZ"):
            if axis in value:
                # LOM p. 470, Setting 285: X is a diameter.
                end[i] = value.pop(axis) * self.unit / (2 if axis == "X" else 1)
                if machine:
                    end[i] = None  # LOM p. 327: G53 ignores the offsets
        common = dict(tool=self.tool, offset=self.offset, comp=self.comp, exact=self.exact, rpm=self.rpm())
        if machine:
            self.at = end
            return
        if self.tool is None or self.offset_code is None:
            raise ValueError(f"{line}: a move before its tool and work offset")
        code, center = self.motion, None
        start = tuple(self.at)
        if code in (2, 3):
            if {"G40", "G41", "G42"} & set(re.findall(r"G\d+", line)):
                raise ValueError(f"{line}: compensation starts and ends on a straight move (LOM p. 179)")
            # LOM p. 315: I and K are the signed distances from the start to
            # the centre, the one left out zero. I is a radius (p. 314).
            center = (start[0] + value.pop("I", 0) * self.unit, start[1] + value.pop("K", 0) * self.unit)
            if abs(math.dist(start, center) - math.dist(end, center)) > 1e-6:
                raise ValueError(f"{line}: its ends are not on one circle")
        feed = None
        if code:
            feed = self.feed
            if feed is None or self.per_rev is None:
                raise ValueError(f"{line}: a feed move without F and G98 or G99")
            if (self.per_rev or code == 32) and common["rpm"] is None:
                raise ValueError(f"{line}: a feed per revolution with the spindle stopped")
        if code == 32 and (not self.per_rev or self.speed_mode != 97):
            raise ValueError(f"{line}: G32 needs G99 and a steady spindle (LOM p. 323)")
        self.moves.append(
            dict(common, code=code, start=start, end=tuple(end), center=center, feed=feed, per_rev=self.per_rev)
        )
        self.at = end

    def act(self, line, action):
        if action in (3, 4):
            if self.speed is None or self.speed_mode is None:
                raise ValueError(f"{line}: the spindle starts without its S and G96 or G97")
            if self.speed_mode == 96 and self.limit is None:
                raise ValueError(f"{line}: G96 without a G50 limit (LOM p. 363, warning)")
            self.direction = action
        elif action == 5:
            self.direction = None
        elif action in (8, 9):
            self.coolant = action == 8
        elif action in (0, 1):
            self.stops.append(action)
        elif action == 30:
            self.ended = True


def turned(move):
    """How far an arc turns, in degrees, positive from +Z toward +X: G03 is
    counterclockwise with X+ up and Z+ to the right (LOM p. 314, turret
    lathes)."""
    (x0, z0), (x1, z1), (cx, cz) = move["start"], move["end"], move["center"]
    angle = math.degrees(math.atan2(x1 - cx, z1 - cz) - math.atan2(x0 - cx, z0 - cz)) % 360
    return angle if move["code"] == 3 else angle - 360
