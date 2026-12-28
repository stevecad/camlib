"""Bevel programs (``BevelCut``) for a laser on a head that turns and tilts, on a SINUMERIK 840D sl. See
docs/multi-axis-controllers.md, section 2.6, and docs/posts.md, "Bevel heads".

The nozzle runs under ``TRAORI`` as ``siemens840d_rotary_post.py`` has it, with the rotary axes linear (``ORIMKS``). The
order of a cut, the head turned with the beam off and the comparison with the plan are
``bevel_head_post.BevelEngine``'s. What the laser adds, each from Siemens' manuals:

- The beam and its power are NC outputs written by the program. "The analog NCK outputs are used in particular for
  grinding and laser machines" and take millivolts ([FB2, 31, 43, 46]); a digital one is set "block-synchronously"
  ([FBSP, 748]). What is wired to them is the machine's.
- A power that changes from one pass to the next is a synchronized action of the next block, ``WHEN TRUE DO``: "applies
  as long as the main run block following the synchronized action is active" ([FBSY, 20]), "executed once" ([FBSY, 21]).
  An output on a block of its own is no path movement, at which "the axis stops between the two blocks" ([PG, 316]).
- With the beam on the path runs on (``G642``) within ``CTOL`` and ``OTOL`` ([PG, 309, 315], [PGA, 488-489]), both
  counted in every block; with it off every block ends in ``G60``, and ``STOPRE`` ends the last cut "in exact stop (as
  with G9)" ([PGA, 467]) before the beam goes off.
- The height sensor's clearance control moves the head along a programmed vector, straight up from the sheet:
  ``CLC(3)`` ([FBSP, 739]). Along the tool, its usual way, "the machining point on the workpiece surface is shifted" as
  soon as the beam leans ([FBSP, 729]). ``CLC`` itself "will induce a drop in velocity" ([FBSP, 740]), so it is
  switched with the beam off, and held and let go by its gain, which acts from the next block ([FBSP, 745]).
- What the program has set stays set where it is stopped: "At the end of the program or on RESET, a specific default
  value can be assigned by the PLC user program to every digital output" ([FB2, 36]), and by nothing else. The PLC has
  to stop the beam then, and in an NC stop, and a machine must say that it does (``beam_off_when_stopped``).
- The path-synchronous switching signal ``CC_FASTON`` is not used: it "will only run correctly with deactivated
  transformation" ([FBSP, 902]).

[PG] SINUMERIK 840D sl/828D Fundamentals, 03/2013, 6FC5398-1BP40-3BA1; [PGA] Job Planning, 03/2013,
6FC5398-2BP40-3BA1; [FBSY] Synchronized Actions, 07/2021, 6FC5397-5BP40-6BA5; [FBSP] Special Functions, 08/2018,
6FC5397-2BP40-6BA2; [FB2] Extended Functions, 09/2011, 6FC5397-1BP40-2BA0; all from cache.industry.siemens.com.

What a machine must say about itself is asked for by name; nothing is assumed. No controller connection or machine
qualification: verify on the machine before cutting.
"""

from dataclasses import replace
from decimal import ROUND_CEILING
import math
import re

from camlib.motion import Beam, BeamPower, BeamStart, Dwell, HeightControl
from camlib.multiaxis_post import _Row, post_setups
from camlib.post import _event_data
from bevel_head_post import LaserBevelEngine, _BeamWatch, laser_control
from siemens840d_rotary_post import Siemens840DRotaryDecoder, Siemens840DRotaryPost, define_machine, rotary_words

_NUMBER = r'[0-9]+(?:\.[0-9]+)?'
_OUTPUT = re.compile(r'\$A_OUT\[([0-9]+)\]=([01])')
_POWER = re.compile(rf'(WHEN TRUE DO )?\$A_OUTA\[([0-9]+)\]=({_NUMBER})')


def _checked_gas(gas, beam_output):
    if gas is None:
        return None
    gas = tuple(gas)
    if len(gas) == 2 and all(re.fullmatch(r'M[0-9]+', word) for word in gas) and gas[0] != gas[1]:
        return gas
    pair = [_OUTPUT.fullmatch(word) for word in gas]
    if len(gas) == 2 and all(pair) and [m[2] for m in pair] == ['1', '0'] and pair[0][1] == pair[1][1]:
        if int(pair[0][1]) == beam_output:
            raise ValueError('the assist gas and the beam are on one output')
        return gas
    raise ValueError(
        "gas is the pair of blocks that open and shut it: a digital output ('$A_OUT[2]=1', '$A_OUT[2]=0'), or the "
        "builder's own M codes"
    )


def laser_words(
    kinematics,
    *,
    decimals,
    axis_tolerance_deg,
    inverse_time_max,
    inverse_time_decimals,
    orientation,
    smoothing,
    beam_output,
    power_output,
    power_at_full_mv,
    beam_off_when_stopped,
    gas,
    gas_flow_s=0.0,
    clearance=None,
):
    """What a program needs from the control's machine data and options.

    ``orientation``: as :func:`siemens840d_rotary_post.rotary_words`'s, with ``law="joints"``. ``smoothing`` =
    dict(ctol_mm, otol_deg, contour_and_orientation): ``CTOL`` and ``OTOL`` of ``G642``, and True when MD20480
    $MC_SMOOTHING_MODE has it keep those two in place of the axes' own ("only supported on systems featuring the
    'Polynomial interpolation' option", [PG, 309]). ``axis_tolerance_deg`` holds ``otol_deg`` too.

    ``beam_output``: n of the digital output ``$A_OUT[n]`` that lets the beam out; ``power_output``: m of the analog
    output ``$A_OUTA[m]`` that sets its power; ``power_at_full_mv``: its value, in millivolts, at full power.
    ``beam_off_when_stopped``: True when the PLC takes the beam's output back (DB10 DBB4 or DBB130, "disable digital NCK
    outputs", [FB2, 35]) while the program is stopped, at a RESET, an alarm and an emergency stop. ``gas``:
    the pair of blocks that open and shut the assist gas, or None when the program does not work it; ``gas_flow_s``: how
    long it takes to flow, waited for before the beam is fired.

    ``clearance`` = dict(height_sensor_max_tilt_deg, direction_axes), for a plan with ``height_control``: the greatest
    tilt the height sensor's maker says it reads the sheet at, which is no more than MD65520
    $MC_CLC_PROG_ORI_MAX_ANGLE, and the names of the three axes MD62528 $MC_CLC_PROG_ORI_AX_MASK takes the vector from,
    in its order X, Y, Z. It needs the clearance control compile cycle, set up for the transformation (MD62500 = -1 or
    -2)."""
    if orientation.get('law') != 'joints':
        raise ValueError('a bevel is posted with the rotary axes linear: orientation needs law="joints"')
    ctol, otol = smoothing.get('ctol_mm'), smoothing.get('otol_deg')
    if not all(isinstance(v, (int, float)) and math.isfinite(v) and v > 0 for v in (ctol, otol)):
        raise ValueError('smoothing needs ctol_mm and otol_deg, the contour and orientation tolerance of G642')
    if smoothing.get('contour_and_orientation') is not True:
        raise ValueError(
            'G642 keeps CTOL and OTOL only where MD20480 $MC_SMOOTHING_MODE says so: set it and declare '
            'contour_and_orientation=True in smoothing'
        )
    if not otol < axis_tolerance_deg:
        raise ValueError('axis_tolerance_deg holds the orientation tolerance and the words: more than otol_deg')
    for name, value in (('beam_output', beam_output), ('power_output', power_output)):
        if type(value) is not int or value < 1:
            raise ValueError(f'{name} is the number of an NC output, from 1')
    if not (math.isfinite(power_at_full_mv) and power_at_full_mv > 0):
        raise ValueError('power_at_full_mv is the analog output\'s value at full power, in millivolts')
    most, axes = None, None
    if clearance is not None:
        most, axes = clearance.get('height_sensor_max_tilt_deg'), tuple(clearance.get('direction_axes', ()))
        if most is None or len(set(axes)) != 3 or not all(re.fullmatch(r'[A-Z][A-Z0-9_]+', a) for a in axes):
            raise ValueError(
                'clearance needs height_sensor_max_tilt_deg and direction_axes, the names of the three axes the '
                'direction of the clearance control is programmed with (MD62528)'
            )
    words = rotary_words(
        kinematics,
        control='840D',
        decimals=decimals,
        axis_tolerance_deg=axis_tolerance_deg - otol,
        modes=('joints', 'tool_centre_point'),
        inverse_time_max=inverse_time_max,
        inverse_time_decimals=inverse_time_decimals,
        orientation=orientation,
    )
    control = dict(words.control)
    control.update(
        laser_control(
            beam_off_when_stopped=beam_off_when_stopped,
            gas=_checked_gas(gas, beam_output),
            gas_flow_s=gas_flow_s,
            height_sensor_max_tilt_deg=most,
        ),
        beam_output=beam_output,
        power_output=power_output,
        power_at_full_mv=float(power_at_full_mv),
        ctol_mm=float(ctol),
        otol_deg=float(otol),
        direction_axes=axes,
    )
    return replace(words, control=control, tool_centre_deviation_mm=float(ctol))


def laser_machine(name, head, kinematics, words, *, tool_change, **settings):
    """``head``: the laser head's ToolSetting; ``tool_change``: ``'m6'`` or ``'direct_t'``, how the control takes its
    tool data; ``settings`` are ``camlib.post.Machine``'s."""
    if settings.get('output_units') != 'mm':
        raise ValueError('this post writes millimetres (G710), which CTOL is in too: output_units="mm"')
    return define_machine(
        name,
        (head,),
        kinematics,
        words,
        # Never written: the beam and the gas have their own words.
        coolant_codes={'off': 'M9'},
        tool_change=tool_change,
        flood=False,
        mist=False,
        **settings,
    )


def _text(value):
    return f'{value:.6f}'.rstrip('0').rstrip('.')


class Siemens840DLaserEngine(LaserBevelEngine):
    """The laser's bevel engine for a control whose power word belongs to the block after it."""

    def _begin_setup(self, program, setup, row):
        # The clearance control moves the head by the transformation, which a sheet no edge of which leans is otherwise
        # cut without.
        if setup.mode in (None, 'joints') and any(_event_data(e)['kind'] == 'height_control' for e in program.events):
            setup = replace(setup, mode='tool_centre_point')
        return super()._begin_setup(program, setup, row)

    def _cut_whole(self, waiting, run):
        self.post.sensing = any(isinstance(e, HeightControl) for e in run)
        yield from super()._cut_whole(waiting, run)

    def _control(self, event):
        if isinstance(event, (Beam, BeamStart, BeamPower)):
            self._power = event.power_percent
        if not isinstance(event, BeamPower):
            return super()._control(event)
        # Written with the move, which is held to it.
        self.post.next_power = event.power_percent
        self.setups[-1]['events'].append(event)
        self._rows.append(_Row([], effects=[event.to_dict()]))

    def _pose_block(self, out):
        super()._pose_block(out)
        self._hold_power()

    def _fixed(self, motion):
        super()._fixed(motion)
        self._hold_power()

    def _hold_power(self):
        if not self.decoder.blocks or not self.decoder.rpm:
            return
        read = self.decoder.power
        if abs(read - self._power) > min(0.5, 0.05 * self._power):
            raise ValueError(
                f'{self._operation}: the program cuts at {read:g} % power here, the plan at {self._power:g} %'
            )


class Siemens840DLaserBevelPost(Siemens840DRotaryPost):
    version = 'sinumerik-840d-bevel-laser-1'
    engine_type = Siemens840DLaserEngine

    # Whether this cut has the clearance control, and the power of the next
    # block, where it changes.
    sensing = False
    next_power = None

    def premises(self):
        rw = self.rw
        texts = (
            f'$A_OUT[{rw.option("beam_output")}] = 1 lets the beam out and 0 stops it; '
            f'$A_OUTA[{rw.option("power_output")}] is its power, {rw.option("power_at_full_mv"):g} mV at full power',
            'the PLC stops the beam while the program is stopped, at a RESET, an alarm and an emergency stop: the '
            'output keeps its value by itself',
            'the focus stays where the head holds it from its nozzle: along the beam, the same at every tilt',
        )
        if rw.option('gas') is None:
            texts += ('the assist gas flows before the program starts: it does not work it',)
        if rw.option('direction_axes') is not None:
            texts += (
                'the clearance control\'s setpoint is the planned cut height, and its three direction axes are '
                'referenced and enabled',
                'CLC(3) does not evaluate the sensor\'s collision signal: the machine stops for it by other means',
            )
        return texts

    def _beam(self, on):
        return f'$A_OUT[{self.rw.option("beam_output")}]={int(on)}'

    def _power(self, percent):
        rw = self.rw
        return f'$A_OUTA[{rw.option("power_output")}]=' + _text(percent * rw.option('power_at_full_mv') / 100)

    def on_begin(self, program):
        super().on_begin(program)
        d, gas = self.machine.dialect, self.rw.option('gas')
        own = {
            d.code('spindle_off'): self._beam(False),
            d.code('coolant_off'): None if gas is None else gas[1],
        }
        self._lines = [line for line in (own.get(v, v) for v in self._lines) if line is not None]
        self.emit('CTOL=' + _text(self.rw.option('ctol_mm')))
        self.emit('OTOL=' + _text(self.rw.option('otol_deg')))

    def on_beam(self, event):
        rw, gas = self.rw, self.rw.option('gas')
        self.next_power = None
        if event.power_percent:
            if self.sensing:
                a, b, c = rw.option('direction_axes')
                self.emit(f'G0 {a}=0 {b}=0 {c}=1')
                self.emit('CLC_GAIN=0')
                self.emit('CLC(3)')
            if gas is not None:
                self.emit(gas[0])
                if rw.option('gas_flow_s'):
                    self.emit('G4 F' + _text(rw.option('gas_flow_s')))
            self.emit(self._power(event.power_percent))
            self.emit(self._beam(True))
            self.emit('G642')
            return
        self.emit('STOPRE')
        self.emit(self._beam(False))
        self.emit(self.machine.dialect.code('exact_stop'))
        if gas is not None:
            self.emit(gas[1])
        if self.sensing:
            self.emit('CLC(-1)')

    def on_dwell(self, event):
        """ "The dwell time is programmed in seconds at address F" ([PG, 387])."""
        self.emit('G4', 'F' + self.fixed(event.seconds, 3, ROUND_CEILING)[0])

    def on_height_control(self, event):
        self.emit(f'CLC_GAIN={int(event.on)}')

    def _change_power(self):
        power, self.next_power = self.next_power, None
        if power is not None:
            self.emit('WHEN TRUE DO ' + self._power(power))

    def on_straight(self, rapid, axes, values, rotary, feed):
        self._change_power()
        super().on_straight(rapid, axes, values, rotary, feed)

    def on_motion(self, motion):
        # An arc of an upright cut.
        self._change_power()
        super().on_motion(motion)


class Siemens840DLaserBevelDecoder(_BeamWatch, Siemens840DRotaryDecoder):
    """Reads the program back from its blocks alone: the beam, its power and its gas, the path mode it runs in, and what
    the height sensor may move, beside the nozzle and its tilt."""

    version = 'sinumerik-840d-bevel-laser-1'

    def __init__(self, machine, program):
        super().__init__(machine, program)
        # Per cent, as the analog output was last set.
        self.power = None
        # Open or shut; None before the program has said.
        self.gas = None
        if self.rw.option('gas') is None:
            self.ready.add('coolant_off')
        # Whether the path runs on through block ends (G642).
        self.smooth = None
        self.tolerances = set()
        # Clearance control: None off, False held (gain 0), True following.
        self.clearance = None
        self._gain = None
        self._upward = False
        # What the next block has to be: (its pattern, what is wrong
        # otherwise, whether it says nothing more).
        self._next = None

    def validate_initialized(self):
        super().validate_initialized()
        if self.tolerances != {'CTOL', 'OTOL'} or self.smooth is None:
            raise ValueError('NC begins without its contour and orientation tolerance (CTOL, OTOL) or its path mode')

    def mode_block(self, body, context):
        rw, gas = self.rw, self.rw.option('gas')
        if self._next is not None:
            (pattern, wrong, whole), self._next = self._next, None
            if not re.fullmatch(pattern, body):
                raise ValueError(wrong)
            if whole:
                return []
        if gas is not None and body in gas:
            return self._gas(body == gas[0])
        found = _OUTPUT.fullmatch(body)
        if found is not None and int(found[1]) == rw.option('beam_output'):
            return self._switch(found[2] == '1')
        found = _POWER.fullmatch(body)
        if found is not None and int(found[2]) == rw.option('power_output'):
            return self._set_power(100 * float(found[3]) / rw.option('power_at_full_mv'), found[1] is not None)
        found = re.fullmatch(rf'(CTOL|OTOL)=({_NUMBER})', body)
        if found is not None:
            declared = rw.option('ctol_mm' if found[1] == 'CTOL' else 'otol_deg')
            if self.active is not None or abs(float(found[2]) - declared) > 1e-6:
                raise ValueError(f'NC {body}: the declared tolerance is stated once, where the program begins')
            self.tolerances.add(found[1])
            return []
        if body == 'STOPRE':
            if not self.rpm:
                raise ValueError('NC preprocessing stop (STOPRE) with the beam off, where nothing waits for it')
            off = re.escape(f'$A_OUT[{rw.option("beam_output")}]=0')
            self._next = (off, 'STOPRE stops the machine with the beam on: the block after it stops the beam', False)
            self._halted = True
            return []
        if body == 'G642':
            if not self.rpm:
                raise ValueError('NC smooths the path (G642) with the beam off: the head would not stop where it fires')
            self.smooth = True
            return []
        if body == self.machine.dialect.code('exact_stop'):
            if self.rpm:
                raise ValueError('NC exact stop with the beam on: it would stand still at every block end')
            self.smooth = False
        found = re.fullmatch(rf'G4 F({_NUMBER})', body)
        if found is not None:
            return [Dwell(float(found[1]))]
        read = self._clearance(body)
        return super().mode_block(body, context) if read is None else read

    _halted = False

    def _gas(self, opened):
        if self.active is None:
            if opened:
                raise ValueError('NC opens the assist gas before its tool is selected')
            self.gas = False
            self.ready.add('coolant_off')
            return []
        if self.rpm or self.gas is opened:
            raise ValueError('NC works the assist gas with the beam on, or to what it is')
        self.gas = opened
        flow = self.rw.option('gas_flow_s')
        if opened and flow:
            wait = 'G4 F' + _text(flow)
            self._next = (re.escape(wait), f'the assist gas is opened and not waited for: {wait!r} is missing', True)
        return []

    def _switch(self, on):
        halted, self._halted = self._halted, False
        if self.active is None:
            if on:
                raise ValueError('NC lets the beam out before its tool is selected')
            self.ready.add('spindle_off')
            return []
        if on:
            if self.rpm or self.power is None or self.smooth is not False:
                raise ValueError('NC beam on twice, before its power is set, or out of exact stop')
            if self.rw.option('gas') is not None and not self.gas:
                raise ValueError('the beam is fired without its assist gas')
            self.rpm = 1
            return [Beam(self.power)]
        if not self.rpm or not halted:
            raise ValueError('NC beam off with it off, or before the cut has come to its end (STOPRE)')
        if self.clearance:
            raise ValueError('the beam is stopped with the clearance control following')
        self.rpm = 0
        self.power = None
        return [Beam(0)]

    def _set_power(self, percent, with_next):
        if not 0 < percent <= 100 or with_next != bool(self.rpm):
            raise ValueError(
                'NC beam power outside the output\'s range, set at once with the beam on, or with the next block and '
                'the beam off'
            )
        self.power = percent
        if with_next:
            # A block without a path movement would run it, and stop there.
            self._next = (r'G[123] .*', 'the power that changes with the next block needs a cut there', False)
        return []

    def _clearance(self, body):
        """The clearance control's words; None for any other block."""
        axes = self.rw.option('direction_axes')
        if axes is None:
            return None
        if body == 'G0 {}=0 {}=0 {}=1'.format(*axes):
            if self.rpm or self.clearance is not None:
                raise ValueError('NC turns the clearance control\'s direction while it is active')
            self._upward = True
            return []
        if body in ('CLC_GAIN=0', 'CLC_GAIN=1'):
            on = body.endswith('1')
            if self.clearance is None:
                if on:
                    raise ValueError('NC lets the clearance control follow before it is active (CLC)')
                self._gain = 0
                return []
            if not self.rpm or self.clearance is on:
                raise ValueError('NC changes the clearance control with the beam off, or to what it is')
            self.clearance = on
            return [HeightControl(on)]
        if body == 'CLC(3)':
            if self.rpm or self.clearance is not None or self._gain != 0 or not self._upward:
                raise ValueError(
                    'NC activates the clearance control with the beam on, with a gain, or without its direction'
                )
            if self.mode != 'tool_centre_point':
                raise ValueError('NC activates the clearance control before the transformation it moves the head by')
            self.clearance = False
            return []
        if body == 'CLC(-1)':
            if self.rpm or self.clearance is None:
                raise ValueError('NC ends the clearance control with the beam on, or with none active')
            self.clearance = self._gain = None
            return []
        return None

    def _in_path_mode(self):
        if self.rpm and not self.smooth:
            raise ValueError('NC cuts in exact stop: the beam would stand still at every block end (G642 first)')

    def _placed(self, motion, context):
        self._in_path_mode()
        return super()._placed(motion, context)

    def straight(self, rapid, machine, values, angles, context):
        self._in_path_mode()
        if not self.rpm and self.smooth:
            raise ValueError('NC moves to where the beam fires out of exact stop (G60 first)')
        if not self.rpm and self.clearance is not None:
            raise ValueError('NC moves the head off the cut with the clearance control active: CLC(-1) first')
        return super().straight(rapid, machine, values, angles, context)

    def check_end(self):
        super().check_end()
        if self.gas or self.clearance is not None or self._next is not None:
            raise ValueError('the program ends with the assist gas open or the clearance control active')


def post_siemens_laser_bevel(setups, machine, **options):
    """One program from ``(program, RotarySetup)`` pairs; the setups need an ``index_position_mm``, where the head turns
    before the first cut and back after the last."""
    return post_setups(setups, machine, post=Siemens840DLaserBevelPost, decoder=Siemens840DLaserBevelDecoder, **options)
