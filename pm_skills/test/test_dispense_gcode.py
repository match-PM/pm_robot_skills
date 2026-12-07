"""DispenseGCode skill: order of controller, program, valve, and the error handling."""

from unittest.mock import MagicMock

import pm_opcua_skills_msgs.srv as opcua_srv
import pm_skills_interfaces.srv as skill_srv
import std_msgs.msg as std_msg

from pm_robot_primitive_skills.py_modules.PmRobotError import PmRobotError
from pm_skills.py_modules.pm_dispensing_skills import PmDispensingSkills

REAL_MODE, UNITY_MODE = 0, 1
PROGRAM = 'G40 T100\n\n  G40 T200  \n'      # 2 command lines after cleaning
CLEANED_PROGRAM = 'G40 T100\nG40 T200'


class FakeFuture:
    """Stands in for the rclpy future of ExecuteGCode."""

    def __init__(self, response=None):
        self.response = response

    def done(self):
        return self.response is not None

    def result(self):
        return self.response


def make_skills(mode=REAL_MODE, success=True, last_line=2, message='ok', answers=True,
                valve_ok=True, service_ready=True):
    """PmDispensingSkills on a mocked node. calls records the order of robot actions."""
    calls = []
    node = MagicMock()
    utils = node.pm_robot_utils
    utils.REAL_MODE, utils.UNITY_MODE = REAL_MODE, UNITY_MODE
    utils.get_mode.return_value = mode
    utils.set_controller_activation.side_effect = (
        lambda name, activate: calls.append(('controller', activate)))

    def valve_call(name):
        def call(request):
            calls.append(('valve_off', name))
            return MagicMock(success=valve_ok)
        return call

    for name in ('client_dips_1k_off', 'client_dips_2k_off'):
        valve = getattr(utils, name)
        valve.srv_name = name
        valve.wait_for_service.return_value = True
        valve.call.side_effect = valve_call(name)

    skills = PmDispensingSkills(node)
    skills.EXECUTE_GCODE_CALL_TIMEOUT_S = 0.05
    published = []
    skills.dispense_gcode_progress_pub.publish.side_effect = (
        lambda msg: published.append((msg.current_line, msg.total_lines, msg.progress_percent)))

    def call_async(request):
        calls.append(('execute', request.gcode, request.use_1k))
        # A progress line arrives while the program runs.
        skills.gcode_line_callback(std_msg.UInt32(data=1))
        if not answers:
            return FakeFuture()
        response = opcua_srv.ExecuteGCode.Response()
        response.success, response.last_line, response.message = success, last_line, message
        return FakeFuture(response)

    client = skills.execute_gcode_client
    client.srv_name = '/pm_opcua_skills_controller/ExecuteGCode'
    client.wait_for_service.return_value = service_ready
    client.call_async.side_effect = call_async
    return skills, calls, published


def run(skills, gcode=PROGRAM, use_1k=False):
    request = skill_srv.DispenseGCode.Request(gcode=gcode, use_1k=use_1k)
    return skills.dispense_gcode_callback(request, skill_srv.DispenseGCode.Response())


def test_success_runs_steps_in_order_and_reports_progress():
    skills, calls, published = make_skills()
    response = run(skills)

    assert response.success, response.message
    assert response.last_line == 2
    assert calls == [('controller', False),
                     ('execute', CLEANED_PROGRAM, False),
                     ('valve_off', 'client_dips_2k_off'),
                     ('controller', True)]
    # start 0 %, line 1 of 2 = 50 %, end 100 %
    assert published == [(0, 2, 0.0), (1, 2, 50.0), (2, 2, 100.0)]


def test_1k_closes_the_1k_valve():
    skills, calls, _ = make_skills()
    assert run(skills, use_1k=True).success
    assert ('execute', CLEANED_PROGRAM, True) in calls
    assert ('valve_off', 'client_dips_1k_off') in calls


def test_only_on_the_real_robot():
    skills, calls, _ = make_skills(mode=UNITY_MODE)
    response = run(skills)
    assert not response.success
    assert 'only available on the real robot' in response.message
    assert calls == []


def test_bad_gcode_is_rejected_before_anything_moves():
    skills, calls, _ = make_skills()
    response = run(skills, gcode='G40 T100\nG50 A1')
    assert not response.success
    assert 'glue valve is still on' in response.message
    assert calls == []


def test_missing_opcua_node_is_reported_before_anything_moves():
    skills, calls, _ = make_skills(service_ready=False)
    response = run(skills)
    assert not response.success
    assert 'ExecuteGCode' in response.message
    assert calls == []


def test_failed_program_still_closes_valve_and_reactivates_controller():
    skills, calls, _ = make_skills(success=False, last_line=1, message='axis error')
    response = run(skills)
    assert not response.success
    assert response.last_line == 1
    assert 'failed at line 1: axis error' in response.message
    assert calls[-2:] == [('valve_off', 'client_dips_2k_off'), ('controller', True)]


def test_no_answer_leaves_controller_off():
    skills, calls, _ = make_skills(answers=False)
    response = run(skills)
    assert not response.success
    assert 'did not answer' in response.message
    assert 'left OFF' in response.message
    # Switched off once, never on again; the valve is still closed.
    assert [c for c in calls if c[0] == 'controller'] == [('controller', False)]
    assert ('valve_off', 'client_dips_2k_off') in calls


def test_valve_problem_after_success_is_an_error():
    skills, calls, _ = make_skills(valve_ok=False)
    response = run(skills)
    assert not response.success
    assert 'closing the glue valve failed' in response.message
    assert calls[-1] == ('controller', True)


def test_controller_switch_failure_means_nothing_runs():
    skills, calls, _ = make_skills()
    skills.pm_robot_utils.set_controller_activation.side_effect = PmRobotError('switch failed')
    response = run(skills)
    assert not response.success
    assert 'switch failed' in response.message
    assert not any(c[0] == 'execute' for c in calls)


def test_progress_is_ignored_when_no_program_runs():
    skills, _, published = make_skills()
    skills.gcode_line_callback(std_msg.UInt32(data=3))
    assert published == []
