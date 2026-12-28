"""Haas lathe post, Next Generation Control: two-axis turning (ST, TL and similar lathes).

References, by printed page:

- [LOM] Haas Lathe Operator's Manual, Next Generation Control, 96-8910
  revision T, March 2023 (its December 2018 edition, revision J, has the
  same G00, G04, G32, G50, G61, T and M rules).
- [LPW] Haas Lathe Programming Workbook, Haas Automation, copyright 2015:
  the decimals of each address (p. 24-26).
- [MOM] Haas Mill Operator's Manual, Next Generation Control, 96-8210
  revision T, March 2023: the unit of G187's E (p. 334).
- [LOM05] Haas Lathe Operator's Manual, 96-8700 revision L, June 2005 (the
  control before this one): how a tapered thread's leads are measured (p. 128).

Live tools, the C axis and Y are examples/haas_millturn_post.py's, for the
same control. See docs/haas-lathe-post.md.

Program shape:

    %
    O01001                         the letter O and five digits (LOM p. 168)
    G21 G18 G40 G80 G97 G98 G61    one code a block
    M5, M9, G54                    one M code a block (LOM p. 405)
    T0101                          tool 01 with offset 01 (LOM p. 171)
    G0 X.. Z..                     to the start position
    G50 S3000 / G96 S200 M3        constant surface speed with its limit
    (or G50 S4000 / G97 S600 M3)
    G99 F0.25                      feed per revolution
    M8
    G0 X.. / G0 Z..                one axis a rapid
    G1/G2/G3 X Z [I K] F           X a diameter; I, K radius values
    G99 / G32 X Z F<lead>          threading
    M9, M5, M30
    %

What the manual says, and what this post does about it:

- G00: "Generally, rapid motion will not be in a straight line" (LOM p. 305;
  Setting 335 can make it one, p. 474): rapids move one axis at a time.
- G61: "Rapid and interpolated moves will decelerate to an exact stop before
  another block is processed" (LOM p. 328). Without it the control may round
  a corner by up to Setting 85, 0.05 in as delivered (p. 452). G187 E, in the
  program's unit ("E0.002 (inch) or E0.05 (metric)", MOM p. 334), would bound
  that rounding instead of removing it. It is not written: the rounding comes
  on top of what the check has already allowed the words, and at an E of a
  turned part's tolerance the control may "operate as if it is in exact stop
  mode" all the same (LOM p. 379). See docs/haas-lathe-post.md, Exact stop.
- G50 S: "The control will not allow the spindle to exceed the S address
  value", and "To cancel this command, use another G50 and specify the
  maximum spindle RPM for the machine" (LOM p. 326-327). So the limit of a
  constant surface speed cut would hold back a later drill: a spindle speed
  above the limit in force gets a new G50 first.
- G32: "G99 (Feed per Revolution) must be active", F is the lead, and on a
  taper "set the feedrate to the larger of the two leads" (LOM p. 323), the
  one along X a "Radius value" (LOM05 p. 128, the same rule and figure with
  its legend): the lead along Z up to 45 degrees a side.
- F takes six decimals in inches and in millimetres: "on this control you can
  specify F to six place accuracy" (LPW p. 24; 12 threads an inch are
  F.083333, p. 109). X, Z, I and K take four in inches and three in
  millimetres (LPW p. 24-26; LOM p. 443, "Minimum programmable dimension").
- Every dimensional word has its decimal point: without one Settings 77 and
  162 decide what it means (LOM p. 450, 461).
- G04: "G04 P10. is a dwell of 10 seconds; G04 P10 is a dwell of 10
  milliseconds" (LOM p. 316).
- T<nn><oo> turns the turret where it stands ("you must position X or Z to a
  safe location prior to a tool change", LOM p. 172; even G200 "completes the
  tool change at this position", p. 385), and the new offset is "added to the
  work offsets" (p. 171). The new tool's tip is then not where the old one's
  was. An unclamping turret comes toward the spindle "a tiny amount (perhaps
  .1-.2")" (p. 385): keep the tool change position that much further clear.
- So after its first T word too the program goes to its start position
  before anything else, X and Z in one rapid. The first T word finds the
  turret where the last part left it, with the last tool's tip at the start
  position: the first tool's is off it by the difference of the two offsets,
  and a move along one axis alone would run at whatever the other then is.
- S is a whole number (LOM p. 169, "Snnnn"): a speed that is not one in the
  program's units is refused, naming the nearest.
- G41/G42 start in the block of a straight X or Z move and G40 ends them in
  one (LOM p. 179).

Premises (declared, not checked on the machine):
- Setting 9 is the program's unit: "G20 in a program causes an alarm if
  Setting 9 is not set to inch" (LOM p. 321).
- Setting 285 is TRUE: X words are diameters (LOM p. 470).
- Settings 45 and 47 are OFF and no G101 is in force: no mirror image (LOM
  p. 364, 447). No G391: X and Z words are absolute (p. 402). No G52 (M30,
  reset and power off remove it, p. 206), and the global coordinate (G50 with
  an axis word, p. 327) is as it was when the tools were touched off.
- Tools are touched off on a diameter and a face (LOM p. 128-129): the
  program moves each tool's imaginary tip (TurningSetup
  controlled_point="tip").
- Settings 337 to 339 (Safe Tool Change Location) are inactive, or the
  machine is declared with tool_change_position_mode="table" and where each
  tool is after its change: with them the control moves the turret itself at
  every tool change (LOM p. 475).
- X+ points from the spindle axis toward the tool, as on a turret lathe (LOM
  p. 314).
- Tool-nose compensation (compensation="wear"): the program is the nose path
  already. The offset's Radius holds only the wear, with Radius Wear at zero:
  "If the value of any tool nose radius offset is set to zero, no
  compensation is generated for that tool" (LOM p. 180). Its Tip Direction
  is set (3 outside, 2 inside for right-hand tools, p. 192).
- On a lathe with a gearbox the gear is chosen before the program runs: M41
  and M42 are not written (LOM p. 169, 414).
No controller connection; verify on the machine before cutting.
"""

from dataclasses import dataclass, replace
import math
import re

from camlib.post import Machine, GCodeDialect, GCodePost, NativeGCodeDecoder

_REFERENCE = "Haas Lathe Operator's Manual NGC, 96-8910 rev. T, March 2023; Haas Lathe Programming Workbook, 2015"

# LPW p. 24: "you can specify F to six place accuracy".
_FEED_DECIMALS = 6
# LOM p. 443: .0001 in and .001 mm are the "Minimum programmable dimension".
_AXIS_DECIMALS = {"mm": 3, "inch": 4}
# LOM p. 123: "There is a maximum of 99 tool offsets available"; T holds two
# digits of each. (Page 171 says offsets 1 to 50: use the first fifty on a
# control whose offset page ends there.)
_MAX_TOOL_WORD = 99
# How far a computed S may be from its whole number: a binary64 conversion
# from m/min, not a different speed (0.001 ft/min is 0.0003 m/min).
_WHOLE_SPEED = 1e-3


def _dialect(dwell_max_s=None):
    commands = (
        GCodeDialect()
        .with_commands(
            absolute=None,
            center_incremental=None,
            feed_per_minute="G98",
            frame_reset=None,
            exact_stop="G61",
            length_on=None,
            length_off=None,
            tool_change=None,
            mist=None,
            end="M30",
            tap_synchronized=None,
            drill_cycle=None,
            drill_dwell_cycle=None,
            peck_cycle=None,
            chip_break_cycle=None,
            cycle_return_initial=None,
            bore_cycle=None,
            bore_dwell_cycle=None,
            bore_stop_cycle=None,
            thread_synchronized="G32",
            css_on="G96",
            css_limit="G50",
            feed_per_rev="G99",
        )
        .commands
    )
    return replace(
        GCodeDialect(),
        commands=commands,
        parentheses_comments=True,
        radius_tolerance_mm=0,
        fixed_modes=("absolute", "center_incremental", "frame_reset"),
        x_diameter=True,
        tool_change="lathe_t",
        thread_lead_word="F",
        # LOM p. 323: on a taper F is "the larger of the two leads"; LOM05
        # p. 128: "Lx = Lead along X axis (Radius value)".
        thread_taper_lead="long_axis",
        # LOM p. 179: G41/G42 with the approach move, G40 with the departure
        # move; the T word's offset holds the nose radius (p. 326).
        compensation_with_move=True,
        compensation_register=False,
        dwell_max_s=dwell_max_s,
    )


@dataclass(frozen=True, kw_only=True)
class HaasLatheMachine(Machine):
    program_number: int = 1001
    reference: str = _REFERENCE

    def __post_init__(self):
        super().__post_init__()
        if self.dialect != _dialect(self.dialect.dwell_max_s) or self.planes != ("xz",):
            raise ValueError("dialect differs from the Haas lathe subset (XZ arcs, diameter X, T<nn><oo>)")
        if (
            self.tool_change_position_mode not in ("table", "preserve_carriage")
            or self.traverse_feed_mm_min is not None
        ):
            raise ValueError(
                'a Haas T word moves no axis: declare tool_change_position_mode="preserve_carriage", with each '
                "ToolSetting.carriage_to_tip_mm or the turret's tool_change_tip_within_mm (\"table\", each tool's "
                "position after its change, where Settings 337 to 339 move the turret); rapids are G0"
            )
        if type(self.program_number) is not int or not 1 <= self.program_number <= 99999:
            raise ValueError("Haas program numbers are O00001 to O99999")
        most = _AXIS_DECIMALS[self.output_units]
        if self.decimals > most:
            raise ValueError(
                f"the control reads axis words to {most} decimals of {'an inch' if most == 4 else 'a millimetre'}: "
                f"declare decimals={most}, not {self.decimals}"
            )
        if self.thread_lead_decimals != _FEED_DECIMALS:
            raise ValueError(f"the control reads F to {_FEED_DECIMALS} decimals: thread_lead_decimals={_FEED_DECIMALS}")
        if any(t.number > _MAX_TOOL_WORD or t.length_register > _MAX_TOOL_WORD for t in self.tools):
            raise ValueError("T<nn><oo> holds tool and offset numbers 1 to 99")
        if self.max_spindle_rpm < 1:
            raise ValueError("max_spindle_rpm must be at least 1: S is a whole number")


def define_machine(name, tools, *, program_number=1001, dwell_max_s=None, mist=False, **settings):
    """``tools``: ToolSetting per turret station (number = nn, length_register
    = oo). A Haas T word moves no axis, so the machine is
    tool_change_position_mode="preserve_carriage" unless said otherwise: state
    each tool's carriage_to_tip_mm, or, when the offsets are only in the
    control's offset table, tool_change_tip_within_mm=(x radius, z) for the
    turret. ``dwell_max_s``: the longest dwell the program may ask for; the
    manual states none, so without it a dwell is refused by name."""
    return HaasLatheMachine(
        name,
        tuple(tools),
        dialect=_dialect(dwell_max_s),
        planes=("xz",),
        program_number=program_number,
        mist=mist,
        **{"tool_change_position_mode": "preserve_carriage", "thread_lead_decimals": _FEED_DECIMALS, **settings},
    )


class HaasLathePost(GCodePost):
    version = "haas-lathe-ngc-1"

    def word(self, address, value, *, dimensional=True):
        d = self.machine.dialect
        if address == d.speed_word:
            whole = round(value)
            if whole < 1 or abs(value - whole) > _WHOLE_SPEED:
                raise ValueError(
                    f"S is a whole number on this control, and {value:g} is not one: the nearest is S{max(whole, 1)}"
                )
            return f"{address}{whole:d}"
        if address == d.feed_word:
            unit = 25.4 if dimensional and self.machine.output_units == "inch" else 1
            result = address + (f"{value / unit:.{_FEED_DECIMALS}f}".rstrip("0"))
        else:
            result = super().word(address, value, dimensional=dimensional)
        return result if not dimensional or "." in result else result + "."

    def circular_values(self, curve):
        # The axis and centre words keep the standard formatter's values (only
        # a decimal point is added), so arcs get the standard search for
        # exactly consistent end and I/K words (radius_tolerance_mm=0). An
        # arc without such words is refused, or lowered to lines with
        # LoweringOptions(native_arcs=True).
        return self.exact_circular_values(curve)

    def on_begin(self, program):
        d = self.machine.dialect
        self.geometry_tolerance_mm = program.tolerance_mm
        self.emit("%")
        self.emit(f"O{self.machine.program_number:05d}")
        for effect in (
            "units_mm" if self.machine.output_units == "mm" else "units_inch",
            "plane_xz",
            "radius_off",
            "cycles_off",
            "rpm_mode",
            "feed_per_minute",
            "exact_stop",
            "spindle_off",
            "coolant_off",
        ):
            self.emit(d.code(effect))
        self._spindle_on = False
        self._coolant_mode = "off"
        # The G50 limit in force (None: an earlier program's, unknown), and
        # whether G99 is.
        self._limit_rpm = None
        self._per_rev = False

    def on_tool_change(self, event):
        # G99 was for the thread alone: the new tool feeds per minute.
        self._feed_per_minute_again()
        first = not getattr(self, "_lathe_tool_mounted", False)
        super().on_tool_change(event)
        if first:
            # The program's own start, stated: nothing before this block says
            # where the axes stand (the generic post leaves an axis that its
            # first moves keep without a word).
            d, p = self.machine.dialect, event.position_after_mm
            self.emit(d.code("rapid"), *self.words((d.axes[0], d.axes[2]), (p[0], p[2])))

    def _feed_per_minute_again(self):
        if self._per_rev and not getattr(self, "_feed_rev", None):
            self.emit(self.machine.dialect.code("feed_per_minute"))
            self._per_rev = False

    def on_spindle(self, event):
        if event.rpm == 0:
            return super().on_spindle(event)
        d = self.machine.dialect
        speed = self.word(d.speed_word, event.rpm, dimensional=False)
        if self._limit_rpm is None or event.rpm > self._limit_rpm:
            if getattr(self, "_css", False):
                # Out of constant surface speed before its limit is lifted.
                self.emit(d.code("rpm_mode"))
            self._limit_rpm = math.floor(self.machine.max_spindle_rpm)
            self.emit(d.code("css_limit"), self.word(d.speed_word, self._limit_rpm, dimensional=False))
        self.emit(d.code("rpm_mode"), speed, d.code("spindle_" + event.direction))
        self._css = False
        self._spindle_on = True
        self._rpm = event.rpm
        self._spindle_direction = event.direction

    def on_surface_speed(self, event):
        super().on_surface_speed(event)
        self._limit_rpm = event.max_rpm

    def on_feed_per_rev(self, event):
        super().on_feed_per_rev(event)
        self._per_rev = event.mm_rev != 0

    def on_coolant(self, event):
        if event.mode == "mist":
            raise self.unwritten("mist coolant", "writes none: the lathe manual names no mist", "use flood")
        super().on_coolant(event)

    def on_motion(self, motion):
        c = motion.curve
        if c.start[1] != 0 or c.end[1] != 0:
            raise ValueError("two-axis turning has no Y: every move stays at y = 0")
        if motion.kind in ("rapid", "shift") and c.end[0] != c.start[0] and c.end[2] != c.start[2]:
            raise ValueError("G00 may run each axis to its own end: a lathe rapid moves along X or Z only")
        if motion.kind == "thread":
            if not self._per_rev:
                self.emit(self.machine.dialect.code("feed_per_rev"))
                self._per_rev = True
        elif motion.feed_mm_min is not None:
            self._feed_per_minute_again()
        super().on_motion(motion)

    def on_finish(self):
        d = self.machine.dialect
        if getattr(self, "_coolant_mode", None) != "off":
            self.emit(d.code("coolant_off"))
        if getattr(self, "_spindle_on", False):
            self.emit(d.code("spindle_off"))
        self.emit(d.code("end"))
        self.emit("%")


class HaasLatheDecoder(NativeGCodeDecoder):
    """Reads the Haas lathe words back into the generic decoder's model."""

    version = "haas-lathe-ngc-nominal-1"

    def __init__(self, machine, program):
        super().__init__(machine, program)
        # No length codes: the T word applies the offset before any motion.
        self.ready.add("length")
        self.opened = self.numbered = self.closed = False
        # G99 alone, for a thread in a program that feeds per minute.
        self.lead_mode = False
        # The first T word is read and its rapid to the start is not yet.
        self.start_due = False
        self._axis_decimals = _AXIS_DECIMALS[machine.output_units]

    def validate_initialized(self):
        super().validate_initialized()
        if not (self.opened and self.numbered):
            raise ValueError("Haas % and O-number framing is missing")

    def _check_words(self, text):
        """What the manual says of a block's numbers, before they are read."""
        words = re.findall(r"([A-Z])\s*([+-]?[0-9.]+)", text.upper())
        if sum(address == "M" for address, _ in words) > 1:
            raise ValueError("only one M code in a block")
        dwell = any(address == "G" and float(number) == 4 for address, number in words)
        for address, number in words:
            places = len(number.partition(".")[2])
            if address in "XZIKF" and "." not in number:
                raise ValueError(f"dimensional word without a decimal point: {address}{number}")
            if address in "XZIK" and places > self._axis_decimals:
                raise ValueError(f"{address}{number}: the control reads {self._axis_decimals} decimals of it")
            if address == "F" and places > _FEED_DECIMALS:
                raise ValueError(f"F{number}: the control reads {_FEED_DECIMALS} decimals of it")
            if address == "S" and float(number) != int(float(number)):
                raise ValueError(f"S{number} is not a whole number")
            if address == "P" and dwell and "." not in number:
                raise ValueError(f"G4 P{number} without a decimal point is milliseconds; seconds need the point")

    def read_line(self, line, context=None):
        d = self.machine.dialect
        text = re.sub(r"\([^()]*\)", " ", line.partition(";")[0]).strip()
        if self.closed:
            raise ValueError("NC after the closing %")
        if not text:
            return super().read_line(line, context)  # a comment alone
        if text == "%":
            if self.opened and self.ended:
                self.closed = True
            elif self.opened:
                raise ValueError("% only opens and closes the program")
            self.opened = True
            return []
        if re.fullmatch(r"O\d{5}", text):
            if not self.opened or self.numbered or int(text[1:]) != self.machine.program_number:
                raise ValueError("the O number follows the opening % and matches the machine's program number")
            self.numbered = True
            return []
        self._check_words(text)
        words = text.split(" ")
        if self.start_due:
            return self._read_start(words)
        if text == d.code("feed_per_rev"):
            self.lead_mode = True
            return []
        if words[0] == d.code("feed_per_rev") or text == d.code("feed_per_minute"):
            self.lead_mode = False
        elif words[0] == d.code("thread_synchronized"):
            if not self.lead_mode and self.feed_rev is None:
                raise ValueError("G32 needs feed per revolution (G99): its F is the lead")
        elif self.lead_mode and any(w.startswith(d.feed_word) for w in words):
            raise ValueError("a feed after G99 without its own F is read per revolution: G98 is missing")
        start = re.fullmatch(r"G97 (S\d+) (M[34])", text)
        if start:
            super().read_line("G97", context)
            events = super().read_line(f"{start[2]} {start[1]}", context)
            if self.css_max is None or self.rpm > self.css_max:
                raise ValueError(f"the spindle is held to the last G50 S ({self.css_max}): S{self.rpm:g} is above it")
            return events
        if words[0] in ("M3", "M4"):
            raise ValueError("the spindle starts in a block of G97 or G96, which says what its S is")
        # (The regroup rapid after a T word under tool_change_tip_within_mm
        # is the one rapid that moves both axes: the tool was checked over
        # the whole box that holds every path it can take. The generic
        # decoder reads it and refuses anything else in its place.)
        if words[0] == d.code("rapid") and not self.regroup_pending:
            x = next((float(w[1:]) for w in words if w.startswith("X")), None)
            z = next((float(w[1:]) for w in words if w.startswith("Z")), None)
            if (
                x is not None
                and z is not None
                # Each axis at its own rate keeps the tool inside the rectangle
                # of the two moves. Where the smaller side is within the
                # machine's tolerance (an axis only settling onto its rounded
                # word), every path in it is within that of the straight line.
                and min(abs(x * self.units / 2 - self.position[0]), abs(z * self.units - self.position[2]))
                > self.machine.tolerance_mm
            ):
                raise ValueError("G00 moving X and Z together may not follow a straight line")
        if text == d.code("end"):
            # The offset stays with the tool; the program ends.
            self.length = None
        first = self.active is None
        events = super().read_line(line, context)
        self.start_due = first and self.active is not None
        return events

    def _read_start(self, words):
        """The block after the first T word: the rapid of X and Z to where
        the program starts, whatever the turret stood at. It is no move of
        the plan, which starts there."""
        self.validate_initialized()
        d = self.machine.dialect
        values = {w[0]: float(w[1:]) * self.units for w in words[1:]}
        if (
            words[0] != d.code("rapid")
            or len(words) != 3
            or set(values) != {"X", "Z"}
            or abs(values["X"] / 2 - self.position[0]) > self.machine.tolerance_mm
            or abs(values["Z"] - self.position[2]) > self.machine.tolerance_mm
        ):
            raise ValueError("the first T word is followed by the rapid of X and Z to the program's start position")
        self.start_due = False
        return []
