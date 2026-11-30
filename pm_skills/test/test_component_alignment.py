"""Component alignment chooses its goniometer and supports checks without motion."""

from types import SimpleNamespace
from unittest.mock import MagicMock
import math

import pm_moveit_interfaces.srv as moveit_srv
import pm_skills_interfaces.srv as skill_srv
import pytest

from assembly_scene_publisher.py_modules.scene_errors import (
    ComponentNotFoundError,
    GrippingFrameNotFoundError,
)
from pm_skills.py_modules.pm_gonio_skills import PmGonioSkills


@pytest.fixture
def skill():
    domain = object.__new__(PmGonioSkills)
    analyzer = MagicMock()
    analyzer.is_object_on_gonio_left.return_value = True
    analyzer.is_object_on_gonio_right.return_value = False
    analyzer.get_gripping_frame_of_component.return_value = 'part_grip'
    domain.pm_robot_utils = SimpleNamespace(
        wait_for_initial_scene_update=MagicMock(),
        assembly_scene_analyzer=analyzer,
        client_align_gonio_left=MagicMock(),
        client_align_gonio_right=MagicMock(),
        get_current_joint_state=MagicMock(return_value=0.0),
        GONIO_LEFT_STAGE_1='l1', GONIO_LEFT_STAGE_2='l2',
        GONIO_RIGHT_STAGE_1='r1', GONIO_RIGHT_STAGE_2='r2',
    )
    for side, client in zip(('left', 'right'), clients(domain)):
        prefix = side[0]
        client.call.return_value = moveit_srv.AlignGonio.Response(
            success=True, joint_names=[prefix + '1', prefix + '2'], joint_values=[0.0, 0.0])
    domain.node = SimpleNamespace(gripper_skills=MagicMock())
    domain.PM_ROBOT_GRIPPER_FRAME = 'PM_Robot_Tool_TCP'
    domain.GONIO_ALIGNMENT_RETRACT_THRESHOLD_DEG = 1.0
    domain.GONIO_ALIGNMENT_RETRACT_DISTANCE_M = 0.02
    domain.logger = MagicMock()
    return domain


def clients(skill):
    return (skill.pm_robot_utils.client_align_gonio_left,
            skill.pm_robot_utils.client_align_gonio_right)


def invoke(skill, execute):
    if execute:
        return skill.align_component_to_gripper_callback(
            skill_srv.AlignComponentToGripper.Request(component_name='part'),
            skill_srv.AlignComponentToGripper.Response())
    return skill.check_gripper_is_alignable_callback(
        skill_srv.CheckGripperIsAlignable.Request(component_name='part'),
        skill_srv.CheckGripperIsAlignable.Response())


@pytest.mark.parametrize('execute', [True, False])
@pytest.mark.parametrize('side', ['left', 'right'])
def test_alignment_routes_to_the_components_goniometer(skill, side, execute):
    analyzer = skill.pm_robot_utils.assembly_scene_analyzer
    analyzer.is_object_on_gonio_left.return_value = side == 'left'
    analyzer.is_object_on_gonio_right.return_value = side == 'right'
    # The configured target frame must be used, rather than the helper's default.
    skill.PM_ROBOT_GRIPPER_FRAME = 'configured_gripper_tcp'

    response = invoke(skill, execute)

    assert response.success
    assert side in response.message
    skill.pm_robot_utils.wait_for_initial_scene_update.assert_called_once_with()
    analyzer.get_gripping_frame_of_component.assert_called_once_with('part')
    chosen = getattr(skill.pm_robot_utils, f'client_align_gonio_{side}')
    chosen.wait_for_service.assert_called_once_with(timeout_sec=1.0)
    assert chosen.call.call_count == (2 if execute else 1)
    assert chosen.call.call_args_list[0].args[0].execute_movement is False
    request = chosen.call.call_args.args[0]
    assert request.endeffector_frame_override == 'part_grip'
    assert request.target_frame == 'configured_gripper_tcp'
    assert request.execute_movement is execute
    other_side = 'right' if side == 'left' else 'left'
    getattr(skill.pm_robot_utils, f'client_align_gonio_{other_side}').call.assert_not_called()
    if not execute:
        assert 'No movement was executed' in response.message


@pytest.mark.parametrize('execute', [True, False])
@pytest.mark.parametrize('invalid', ['missing_component', 'not_on_gonio', 'missing_grip_frame'])
def test_invalid_component_does_not_call_moveit(skill, execute, invalid):
    analyzer = skill.pm_robot_utils.assembly_scene_analyzer
    if invalid == 'missing_component':
        analyzer.check_object_exists.return_value = False
    elif invalid == 'not_on_gonio':
        analyzer.is_object_on_gonio_left.return_value = False
        analyzer.is_object_on_gonio_right.return_value = False
    else:
        analyzer.get_gripping_frame_of_component.side_effect = (
            GrippingFrameNotFoundError('No gripping frame found'))

    response = invoke(skill, execute)

    assert not response.success
    assert response.message
    for client in clients(skill):
        client.call.assert_not_called()


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('failure', ['unavailable', 'no_response', 'rejected', 'disconnected'])
@pytest.mark.parametrize('execute', [True, False])
def test_moveit_failures_are_reported_without_switching_goniometers(skill, side, failure, execute):
    skill.pm_robot_utils.assembly_scene_analyzer.is_object_on_gonio_left.return_value = side == 'left'
    skill.pm_robot_utils.assembly_scene_analyzer.is_object_on_gonio_right.return_value = side == 'right'
    chosen = getattr(skill.pm_robot_utils, f'client_align_gonio_{side}')
    if failure == 'unavailable':
        chosen.wait_for_service.return_value = False
    elif failure == 'no_response':
        chosen.call.return_value = None
    elif failure == 'rejected':
        chosen.call.return_value = moveit_srv.AlignGonio.Response(
            success=False, message='Alignment not reachable')
    else:
        chosen.call.side_effect = RuntimeError('Planner disconnected')

    response = invoke(skill, execute)

    assert not response.success
    assert response.message
    if failure == 'rejected':
        assert 'Alignment not reachable' in response.message
    if failure == 'disconnected':
        assert 'Planner disconnected' in response.message
    other_side = 'right' if side == 'left' else 'left'
    getattr(skill.pm_robot_utils, f'client_align_gonio_{other_side}').call.assert_not_called()


def test_scene_lookup_error_returns_failure(skill):
    skill.pm_robot_utils.assembly_scene_analyzer.check_object_exists.side_effect = (
        ComponentNotFoundError('part'))

    assert not invoke(skill, execute=False).success
    for client in clients(skill):
        client.call.assert_not_called()


@pytest.mark.parametrize('side', ['left', 'right'])
def test_existing_goniometer_helpers_execute_by_default(skill, side):
    success, _ = getattr(skill, f'align_gonio_{side}')('part_grip')

    assert success
    request = getattr(skill.pm_robot_utils, f'client_align_gonio_{side}').call.call_args.args[0]
    assert request.execute_movement is True
    assert request.target_frame == 'PM_Robot_Tool_TCP'


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('angle_deg', [0.0, 0.9, 1.0, 1.01, -2.0])
@pytest.mark.parametrize('stage', [1, 2])
def test_retracts_only_above_joint_change_threshold(skill, side, angle_deg, stage):
    client = getattr(skill.pm_robot_utils, f'client_align_gonio_{side}')
    names = [side[0] + '2', side[0] + '1']  # Returned order need not match stage order.
    positions = {name: 0.1 for name in names}
    skill.pm_robot_utils.get_current_joint_state.side_effect = positions.get
    targets = [positions[name] + (math.radians(angle_deg) if name.endswith(str(stage)) else 0)
               for name in names]
    events = []

    def align(request):
        events.append('execute' if request.execute_movement else 'plan')
        return moveit_srv.AlignGonio.Response(
            success=True, joint_names=names, joint_values=targets)

    client.call.side_effect = align
    lift = skill.node.gripper_skills.lift_gripper_relative
    lift.side_effect = lambda distance: (events.append('lift') or True, '')
    success, message = getattr(skill, f'align_gonio_{side}')('part_grip', 'target')
    assert success, message
    if abs(angle_deg) > 1:
        assert events == ['plan', 'lift', 'execute']
        lift.assert_called_once_with(0.02)
    else:
        assert events == ['plan', 'execute']
        lift.assert_not_called()
    assert all(call.args[0].target_frame == 'target' for call in client.call.call_args_list)


@pytest.mark.parametrize('plan_success', [True, False])
def test_large_alignment_can_retract_after_blocked_plan(skill, plan_success):
    client = skill.pm_robot_utils.client_align_gonio_left
    client.call.side_effect = [
        moveit_srv.AlignGonio.Response(
            success=plan_success, message='Collision blocks initial trajectory',
            joint_names=['l1', 'l2'], joint_values=[math.radians(3), 0.0]),
        moveit_srv.AlignGonio.Response(success=True, message='Aligned'),
    ]
    skill.node.gripper_skills.lift_gripper_relative.return_value = (True, '')
    skill.GONIO_ALIGNMENT_RETRACT_DISTANCE_M = 0.035
    assert skill.align_gonio_left('part_grip') == (True, 'Aligned')
    skill.node.gripper_skills.lift_gripper_relative.assert_called_once_with(0.035)


@pytest.mark.parametrize('execute', [True, False])
def test_blocked_small_alignment_stops_without_lift(skill, execute):
    client = skill.pm_robot_utils.client_align_gonio_left
    client.call.return_value = moveit_srv.AlignGonio.Response(
        success=False, message='Blocked', joint_names=['l1', 'l2'], joint_values=[0.0, 0.0])
    assert skill.align_gonio_left('part_grip', execute_movement=execute) == (False, 'Blocked')
    client.call.assert_called_once()
    skill.node.gripper_skills.lift_gripper_relative.assert_not_called()


def test_check_only_large_alignment_never_lifts(skill):
    client = skill.pm_robot_utils.client_align_gonio_left
    client.call.return_value = moveit_srv.AlignGonio.Response(
        success=True, joint_names=['l1', 'l2'], joint_values=[math.radians(5), 0.0])
    assert skill.align_gonio_left('part_grip', execute_movement=False)[0]
    client.call.assert_called_once()
    skill.node.gripper_skills.lift_gripper_relative.assert_not_called()
    skill.pm_robot_utils.get_current_joint_state.assert_not_called()


@pytest.mark.parametrize('problem', ['missing', 'mismatch', 'duplicate', 'wrong_side',
                                     'nan_target', 'nan_current', 'missing_current'])
def test_invalid_joint_data_stops_without_motion(skill, problem):
    names, values = ['l1', 'l2'], [0.1, 0.0]
    if problem == 'missing':
        names, values = [], []
    elif problem == 'mismatch':
        values = [0.1]
    elif problem == 'duplicate':
        names = ['l1', 'l1']
    elif problem == 'wrong_side':
        names = ['r1', 'r2']
    elif problem == 'nan_target':
        values[0] = float('nan')
    else:
        skill.pm_robot_utils.get_current_joint_state.return_value = (
            None if problem == 'missing_current' else float('nan'))
    client = skill.pm_robot_utils.client_align_gonio_left
    client.call.return_value = moveit_srv.AlignGonio.Response(
        success=True, joint_names=names, joint_values=values)
    assert not skill.align_gonio_left('part_grip')[0]
    client.call.assert_called_once()
    skill.node.gripper_skills.lift_gripper_relative.assert_not_called()


def test_failed_lift_prevents_alignment_execution(skill):
    client = skill.pm_robot_utils.client_align_gonio_left
    client.call.return_value = moveit_srv.AlignGonio.Response(
        success=True, joint_names=['l1', 'l2'], joint_values=[0.1, 0.0])
    skill.node.gripper_skills.lift_gripper_relative.return_value = (False, 'Lift blocked')
    success, message = skill.align_gonio_left('part_grip')
    assert not success and 'Lift blocked' in message
    client.call.assert_called_once()


def test_execution_failure_is_returned_after_lift(skill):
    client = skill.pm_robot_utils.client_align_gonio_left
    client.call.side_effect = [
        moveit_srv.AlignGonio.Response(
            success=True, joint_names=['l1', 'l2'], joint_values=[0.1, 0.0]),
        moveit_srv.AlignGonio.Response(success=False, message='Still blocked'),
    ]
    skill.node.gripper_skills.lift_gripper_relative.return_value = (True, '')
    assert skill.align_gonio_left('part_grip') == (False, 'Still blocked')
    skill.node.gripper_skills.lift_gripper_relative.assert_called_once()


def test_configured_threshold_is_used(skill):
    client = skill.pm_robot_utils.client_align_gonio_left
    client.call.return_value = moveit_srv.AlignGonio.Response(
        success=True, joint_names=['l1', 'l2'], joint_values=[math.radians(1.5), 0.0])
    skill.GONIO_ALIGNMENT_RETRACT_THRESHOLD_DEG = 2.0
    assert skill.align_gonio_left('part_grip')[0]
    skill.node.gripper_skills.lift_gripper_relative.assert_not_called()
