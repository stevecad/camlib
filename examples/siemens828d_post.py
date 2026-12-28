"""Ordinary Python reference post for SINUMERIK 828D, 840D sl and ONE native milling on three axes.

Sources, the maker's own: SINUMERIK 840D sl / 828D Fundamentals (PG) and Job Planning (PGA), Programming Manuals,
03/2013, 6FC5398-1BP40-3BA1 and 6FC5398-2BP40-3BA1; Cycles (PGZ), Programming Manual, 11/2006, 6FC5398-3BP20-0BA0;
SINUMERIK 828D NC programming (NC828), Programming Manual, 04/2026, A5E48764001B AL, software 5.25.
See docs/siemens828d-post.md. These controls read the native language siemens808d_post.py writes, so this module holds
only what their manuals say differently. Tool change and coolant bindings are required inputs. A machine with rotary
axes is posted by siemens840d_rotary_post.py. This example never connects to a machine.
"""

from dataclasses import dataclass, replace
import re

from camlib.post import LoweringOptions, post_events
import siemens808d_post
from siemens808d_post import NATIVE_COMMANDS, Siemens808DDecoder, Siemens808DPost, native_dialect

CONTROLS = ('828D', '840D', 'ONE')
# The 5th and 6th stored work offset: "with G58 or G59. The commands G505 and
# G506 are therefore not available for SINUMERIK 828D"; on 840D sl G58 and G59
# replace parts of the programmable offset instead (PG 150-151, 330-331).
STORED_OFFSETS = {
    '828D': ('G54', 'G55', 'G56', 'G57', 'G58', 'G59'),
    '840D': ('G54', 'G55', 'G56', 'G57', 'G505', 'G506'),
    'ONE': ('G54', 'G55', 'G56', 'G57', 'G505', 'G506'),
}


@dataclass(frozen=True, kw_only=True)
class ReferenceMachine(siemens808d_post.ReferenceMachine):
    control: str
    # Whether the control has NC block compression. COMPOF, the word that ends
    # it, comes with it: an option on every 828D in the 03/2013 edition (PG
    # 458), standard on its mills in software 5.25 (NC828 1146).
    compressor: bool
    reference: str = '840D sl/828D Fundamentals 6FC5398-1BP40-3BA1, Job Planning 6FC5398-2BP40-3BA1, 03/2013'

    # "Cutting edges 1 to 8 (with active TOOLMAN 12)" (PG 73): the edges every
    # configuration has.
    largest_edge = 8

    @property
    def stored_offsets(self):
        return STORED_OFFSETS[self.control]

    def native_commands(self):
        # M30: "End of program" (PG 360, 469), as Siemens' own examples end.
        expected = {**NATIVE_COMMANDS, 'end': 'M30'}
        if not self.compressor:
            del expected['compression_off']
        return expected

    def __post_init__(self):
        if self.control not in CONTROLS:
            raise ValueError("control must be '828D', '840D' or 'ONE'")
        if type(self.compressor) is not bool:
            raise ValueError(
                'declare compressor: True where the control has NC block compression (COMPON, COMPCURV, COMPCAD: '
                'standard on an 828D mill in software 5.25, an option in older software), so the program ends it with '
                'COMPOF; False where it has none, and COMPOF is no word of it'
            )
        if self.control != '828D' and not self.compressor:
            raise ValueError('COMPOF is written on 840D sl and ONE: compressor=False belongs to an 828D without it')
        super().__post_init__()
        if not self.compressor and any(c.effect == 'compression_off' for c in self.dialect.commands):
            raise ValueError('an 828D without block compression does not know COMPOF')


def define_machine(
    name,
    tools,
    *,
    control,
    tool_change,
    coolant_codes,
    work_to_machine,
    compressor=None,
    curve_policy='linear',
    stop_window='fine',
    **settings,
):
    """Define the machine in Python; the arguments shared with siemens808d_post.define_machine mean the same.

    ``control``: ``'828D'``, ``'840D'`` (840D sl) or ``'ONE'``. ``compressor``: whether the control has NC block
    compression, which an 828D may not have, so it must be declared there; 840D sl and ONE are written with COMPOF.
    T names a tool number, or with tool management the magazine location that holds the tool (PG 55, 57-59).
    """
    if compressor is None and control != '828D':
        compressor = True
    return ReferenceMachine(
        name,
        tools,
        dialect=replace(
            native_dialect(
                tool_change=tool_change,
                coolant_codes=coolant_codes,
                end='M30',
                **({} if compressor else {'compression_off': None}),
            ),
            work_offsets=STORED_OFFSETS.get(control, STORED_OFFSETS['828D']),
        ),
        control=control,
        compressor=compressor,
        planes=('xy',),
        arcs=curve_policy == 'exact_ijk',
        helices=curve_policy == 'exact_ijk',
        max_tool_number=32000,
        max_length_register=ReferenceMachine.largest_edge,
        flood='flood' in coolant_codes,
        mist='mist' in coolant_codes,
        work_to_machine=work_to_machine,
        curve_policy=curve_policy,
        stop_window=stop_window,
        **settings,
    )


def define_828d_machine(name, tools, **settings):
    """A SINUMERIK 828D mill: ``define_machine(..., control='828D')``."""
    return define_machine(name, tools, control='828D', **settings)


def define_840d_machine(name, tools, **settings):
    """A SINUMERIK 840D sl mill: ``define_machine(..., control='840D')``."""
    return define_machine(name, tools, control='840D', **settings)


class Siemens828DPost(Siemens808DPost):
    version = 'sinumerik-828d-840d-native-1'
    # CYCLE84's parameters 14 and 15 (PGA 650): _PITA 1, "Pitch in mm" (0 is
    # the active measuring system in the older cycles, PGZ 57), and _TECHNO 0,
    # exact stop, feedforward and acceleration "as before cycle call".
    tap_internal = ('1', '0')

    def on_begin(self, program):
        super().on_begin(program)
        # "Linear interpolation (path axes are interpolated together)" for G0;
        # RTLIOF would run each axis on its own (PG 186-189).
        self.emit('RTLION')


class Siemens828DDecoder(Siemens808DDecoder):
    """Reads the same strict native subset, by these controls' own words.

    G0 counts as a straight line only once RTLION is read, and COMPOF is
    required exactly where the machine declares block compression.
    """

    version = 'sinumerik-828d-840d-native-model-1'
    tap_internal = (1, 0)

    def __init__(self, machine, program):
        super().__init__(machine, program)
        self.rapids_together = False

    def validate_initialized(self):
        super().validate_initialized()
        if not self.rapids_together:
            raise ValueError('RTLION must be explicit: without it G0 may run each axis on its own')

    def read_line(self, line, context=None):
        body = re.sub(r'^N[0-9]{1,8}(?![0-9])', '', line.split(';', 1)[0].strip().upper()).strip()
        if body == 'RTLION' and self.native_mode and not self.ended and self.tap_return is None:
            self.rapids_together = True
            return []
        return super().read_line(line, context)


def post_828d(program, machine, *, lowering=None, **options):
    return post_events_828d(program, program.events, machine, lowering=lowering, **options)


def post_events_828d(header, events, machine, *, lowering=None, **options):
    if lowering is None and machine.curve_policy == 'linear':
        lowering = LoweringOptions()
    return post_events(
        header, events, machine=machine, post=Siemens828DPost, decoder=Siemens828DDecoder, lowering=lowering, **options
    )
