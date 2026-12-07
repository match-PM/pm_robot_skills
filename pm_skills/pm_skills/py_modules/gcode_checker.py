"""
Format check for glue G-code programs, run before a program is sent to the robot.

The program is executed by the G-code interpreter on the Windows OPC UA server
(path: pm_skills -> pm_opcua_skills_controller -> OPC UA -> Windows). An error in the
middle of a program would leave a half-glued part, so the whole program is checked
here first, before anything moves.

Dialect (one command per line, parameters separated by spaces, e.g. "G40 T100"):
    G10 X Y Z FX FY FZ                          move, glue off
    G20 X Y Z FX FY FZ MT TF                    glue line: glue on at the start,
                                                off TF ms before the end of the move
    G30 X Y Z FXD FYD FZD FXU FYU FZU T         dip down, rest T ms, back up
    G40 T                                       wait T ms
    G50 A                                       glue valve: A1 = on, A0 = off
Units: X/Y/Z absolute axis positions in mm, speeds in mm/s (the sign is ignored by
the server), times (T, MT, TF) in ms.

Not checked here: axis limits and maximum speeds. Only the OPC UA node can read them
from the server.
"""

import re
from typing import Dict, List

# Parameters each command needs, in the order the path generator writes them.
REQUIRED_PARAMETERS: Dict[str, tuple] = {
    'G10': ('X', 'Y', 'Z', 'FX', 'FY', 'FZ'),
    'G20': ('X', 'Y', 'Z', 'FX', 'FY', 'FZ', 'MT', 'TF'),
    'G30': ('X', 'Y', 'Z', 'FXD', 'FYD', 'FZD', 'FXU', 'FYU', 'FZU', 'T'),
    'G40': ('T',),
    'G50': ('A',),
}

# Plain decimal number: "12", "-3.5", "+0.25". Not allowed: "5e-05", ".5", "1.", "nan".
_PLAIN_NUMBER = re.compile(r'[+-]?\d+(\.\d+)?')
# One parameter word: upper-case name followed directly by the value, e.g. "FX4.5".
_PARAMETER_WORD = re.compile(r'([A-Z]+)(.*)')


class GCodeFormatError(ValueError):
    """A G-code program that must not be sent to the robot."""

    def __init__(self, line_number: int, line: str, reason: str):
        self.line_number = line_number
        if line_number > 0:
            super().__init__(f"G-code line {line_number} '{line}': {reason}")
        else:
            super().__init__(f'G-code program: {reason}')


def check_gcode(gcode: str) -> List[str]:
    """
    Checks a whole G-code program.

    Args:
        gcode: the program as one string, one command per line.
    Returns:
        The program as a list of command lines, with surrounding spaces and empty
        lines removed. Send "\\n".join(result) to the robot, so that the line numbers
        the server reports match this list (line 1 = result[0]).
    Raises:
        GCodeFormatError: for the first line that breaks a rule.
    """
    lines = [line.strip() for line in gcode.splitlines()]
    lines = [line for line in lines if line]
    if not lines:
        raise GCodeFormatError(0, '', 'program is empty')

    valve_on = False  # state of the glue valve after G50 commands
    for line_number, line in enumerate(lines, start=1):
        command, values = _parse_line(line_number, line)
        _check_values(line_number, line, command, values)
        if command == 'G50':
            valve_on = values['A'] == 1.0

    # G20 switches the glue off by itself; only G50 A1 can leave it on.
    if valve_on:
        raise GCodeFormatError(len(lines), lines[-1],
                               'glue valve is still on at the end (G50 A1 without G50 A0)')
    return lines


def _parse_line(line_number: int, line: str):
    """Splits one line into the command and its parameter values."""
    words = line.split()
    command = words[0]
    if command not in REQUIRED_PARAMETERS:
        raise GCodeFormatError(line_number, line,
                               f"unknown command '{command}', allowed: "
                               f"{', '.join(REQUIRED_PARAMETERS)}")
    allowed = REQUIRED_PARAMETERS[command]

    values: Dict[str, float] = {}
    for word in words[1:]:
        match = _PARAMETER_WORD.fullmatch(word)
        if match is None:
            raise GCodeFormatError(line_number, line,
                                   f"'{word}' is not a parameter like X12.5")
        name, text = match.groups()
        if name not in allowed:
            raise GCodeFormatError(line_number, line,
                                   f"{command} has no parameter '{name}', "
                                   f"expected: {' '.join(allowed)}")
        if name in values:
            raise GCodeFormatError(line_number, line, f"parameter '{name}' given twice")
        if not _PLAIN_NUMBER.fullmatch(text):
            raise GCodeFormatError(line_number, line,
                                   f"'{word}': value must be a plain number like 12.5 "
                                   f"(no exponent like 5e-05)")
        values[name] = float(text)

    missing = [name for name in allowed if name not in values]
    if missing:
        raise GCodeFormatError(line_number, line, f"missing parameter(s): {' '.join(missing)}")
    return command, values


def _check_values(line_number: int, line: str, command: str, values: Dict[str, float]):
    """Checks the value ranges of one command."""
    def fail(reason: str):
        raise GCodeFormatError(line_number, line, reason)

    def all_zero(*names: str) -> bool:
        return all(values[name] == 0.0 for name in names)

    if command in ('G10', 'G20') and all_zero('FX', 'FY', 'FZ'):
        fail('all speeds FX, FY, FZ are 0, the axes would never arrive')

    if command == 'G20':
        if values['MT'] <= 0.0:
            fail('move time MT must be greater than 0 ms')
        if not 0.0 <= values['TF'] <= values['MT']:
            fail('turn-off time TF must be between 0 and MT ms')

    if command == 'G30':
        if all_zero('FXD', 'FYD', 'FZD'):
            fail('all down speeds FXD, FYD, FZD are 0')
        if all_zero('FXU', 'FYU', 'FZU'):
            fail('all up speeds FXU, FYU, FZU are 0')

    if command in ('G30', 'G40') and values['T'] < 0.0:
        fail('time T must not be negative')

    if command == 'G50' and values['A'] not in (0.0, 1.0):
        fail('A must be 0 (glue off) or 1 (glue on)')
