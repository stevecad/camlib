"""Literal reading of the 828D / 840D sl words; imports no post, dialect or decoder code.

SINUMERIK 840D sl / 828D Fundamentals (PG) and Job Planning (PGA), 03/2013, by page. What these controls read as the
808D does is read by its oracle; only the differences are here. Not Siemens firmware, not machine qualification.
"""

import re

from siemens808d_oracle import Oracle as Oracle808D

# PG 150-151 and 330-331, typed from the manual: G54 to G57 on both, then G58
# and G59 on 828D, G505 and G506 on 840D sl.
OFFSETS = {
    '828D': {'G54': 1, 'G55': 2, 'G56': 3, 'G57': 4, 'G58': 5, 'G59': 6},
    '840D': {'G54': 1, 'G55': 2, 'G56': 3, 'G57': 4, 'G505': 5, 'G506': 6},
}


class Oracle(Oracle808D):
    def __init__(self, *, control, compressor, tools, **given):
        if any(not 1 <= t.length_register <= 8 for t in tools):
            raise ValueError('oracle: cutting edges are 1 to 8 (PG 73)')
        super().__init__(tools=tools, **given)
        self.offsets = OFFSETS[control]
        self.compressor = compressor
        self.interpolated = False  # G0 along a line: RTLION (PG 186)
        if not compressor:
            self.ready.add('compression')  # nothing to end

    def read(self, line):
        text = re.sub(r'^N[0-9]{1,8}\s*', '', line.partition(';')[0].strip().upper())
        if text == 'RTLION':
            if 'native' not in self.ready or self.ended:
                raise ValueError('oracle: RTLION outside the native program')
            self.interpolated = True
            return []
        if text == 'COMPOF' and not self.compressor:
            raise ValueError('oracle: COMPOF is an option this 828D does not have (PG 458)')
        if re.fullmatch(r'G5(?:[4-9]|0[0-9])', text):
            if self.offsets.get(text) != self.work_offset:
                raise ValueError('oracle: not the stored offset of the setup')
            self.offset = self.work_offset
            return []
        if text == 'M2':
            raise ValueError('oracle: M30 ends these programs')
        if text == 'M30':
            return super().read('M2')
        if re.match(r'G0?0(?![0-9])', text) and not self.interpolated:
            raise ValueError('oracle: G0 with no law stated')
        return super().read(line)

    def cycle84(self, text):
        # PGA 650: parameter 14 is _PITA (1, pitch in mm), 15 _TECHNO (0, as
        # before the call), 16 _VARI. The 808D's two are internal and 0.
        fields = text[len('CYCLE84(') : -1].split(',')
        if len(fields) < 16 or [float(f or 0) for f in fields[13:15]] != [1.0, 0.0]:
            raise ValueError('oracle: the pitch is stated in mm, the technology as before the call')
        return super().cycle84('CYCLE84(' + ','.join([*fields[:13], '0', '0', *fields[15:]]) + ')')
