"""Format check for glue G-code programs (pm_skills.py_modules.gcode_checker)."""

import pytest

from pm_skills.py_modules.gcode_checker import GCodeFormatError, check_gcode

# Start of the G-code the path generator wrote for hyena_dispense_path_m1.pmdispp.
HYENA_M1 = """G10 X100.0 Y200.0 Z27.5 FX0.0 FY0.0 FZ-10.0
G20 X100.0 Y218.0 Z27.5 FX0.0 FY5.0 FZ0.0 MT3600.0 TF0.0
G10 X100.0 Y209.0 Z27.5 FX0.0 FY-10.0 FZ0.0
G20 X121.0 Y209.0 Z27.5 FX5.0 FY0.0 FZ0.0 MT4200.0 TF0.0
"""

# Every command once, as the generator writes them today (float noise, trailing space).
ALL_COMMANDS = (
    'G10 X125.4567 Y201.0 Z30.099999999999998 FX4.47 FY2.23 FZ0.0 \n'
    'G50 A1\n'
    'G20 X135.4567 Y201.3 Z30.1 FX1.99 FY0.06 FZ0.0 MT5002.25 TF500.0\n'
    'G40 T0.5\n'
    'G30 X135.4567 Y201.3 Z30.3 FXD0.0 FYD0.0 FZD1.0 FXU0.0 FYU0.0 FZU2.0 T0.3\n'
    'G50 A0\n'
)


def test_generator_output_is_accepted():
    assert len(check_gcode(HYENA_M1)) == 4
    assert len(check_gcode(ALL_COMMANDS)) == 6


def test_empty_lines_and_spaces_are_removed():
    lines = check_gcode('\n  G40 T100  \n\n\nG40 T5\n\n')
    assert lines == ['G40 T100', 'G40 T5']


@pytest.mark.parametrize('program, reason', [
    ('', 'program is empty'),
    ('   \n\n', 'program is empty'),
    ('G99 T1', "unknown command 'G99'"),
    ('g40 t100', "unknown command 'g40'"),
    ('G40 T100 ; wait', "';' is not a parameter"),
    ('G40', 'missing parameter(s): T'),
    ('G10 X1 Y2 Z3 FX1 FY0', 'missing parameter(s): FZ'),
    ('G40 X100', "G40 has no parameter 'X'"),
    ('G40 T1 T2', "parameter 'T' given twice"),
    ('G40 T5e-05', 'plain number'),
    ('G40 T.5', 'plain number'),
    ('G40 Tnan', 'plain number'),
    ('G10 X1 Y2 Z3 FX0 FY0 FZ0', 'all speeds FX, FY, FZ are 0'),
    ('G20 X1 Y2 Z3 FX1 FY0 FZ0 MT0 TF0', 'MT must be greater than 0'),
    ('G20 X1 Y2 Z3 FX1 FY0 FZ0 MT100 TF200', 'TF must be between 0 and MT'),
    ('G20 X1 Y2 Z3 FX1 FY0 FZ0 MT100 TF-1', 'TF must be between 0 and MT'),
    ('G30 X1 Y2 Z3 FXD0 FYD0 FZD0 FXU0 FYU0 FZU1 T0', 'all down speeds'),
    ('G30 X1 Y2 Z3 FXD0 FYD0 FZD1 FXU0 FYU0 FZU0 T0', 'all up speeds'),
    ('G40 T-1', 'T must not be negative'),
    ('G50 A2', 'A must be 0 (glue off) or 1 (glue on)'),
    ('G50 A1', 'glue valve is still on at the end'),
    ('G50 A1\nG40 T10\nG50 A0\nG50 A1', 'glue valve is still on at the end'),
])
def test_invalid_programs_are_rejected(program, reason):
    with pytest.raises(GCodeFormatError, match=reason.replace('(', r'\(').replace(')', r'\)')):
        check_gcode(program)


def test_error_names_the_line():
    with pytest.raises(GCodeFormatError) as error:
        check_gcode('G40 T1\n\nG40 T2\nG40 T-3')
    # Line numbers count command lines only (empty lines are removed before sending).
    assert error.value.line_number == 3
    assert "line 3 'G40 T-3'" in str(error.value)


def test_valve_switched_off_again_is_accepted():
    assert len(check_gcode('G50 A1\nG40 T100\nG50 A0')) == 3
