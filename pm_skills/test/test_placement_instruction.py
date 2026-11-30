"""Placement follows instruction frames even when the part exports several frames."""

from types import SimpleNamespace
from unittest.mock import MagicMock, call

import assembly_manager_interfaces.msg as msg
import pm_skills_interfaces.srv as skill_srv
import pytest
from pm_msgs.srv import EmptyWithSuccess

from assembly_scene_publisher.py_modules.AssemblySceneAnalyzerAdv import AssemblySceneAnalyzerAdv
from pm_robot_modules.submodules.pm_robot_config import VacuumGripperConfig
from pm_skills.py_modules.pm_gripper_skills import PmGripperSkills


@pytest.fixture(params=['frame', 'plane_first_moves', 'plane_second_moves'])
def skill(request):
    scene = msg.ObjectScene()
    part = msg.Object(obj_name='part', parent_frame='PM_Robot_Tool_TCP')
    part.properties.is_gripped = True
    base = msg.Object(obj_name='base')
    for name in ('part_edge', 'part_bottom', 'part_grip', 'assembly_frame_mount'):
        frame = msg.RefFrame(frame_name=name, parent_frame='part')
        frame.properties.assembly_frame_properties.is_assembly_frame = True
        part.ref_frames.append(frame)
    for name in ('base_site', 'target_frame_mount'):
        base.ref_frames.append(msg.RefFrame(frame_name=name, parent_frame='base'))
    scene.objects_in_scene.extend([part, base])
    if request.param == 'frame':
        instruction = msg.FrameAssemblyInstruction(id='mount')
        instruction.frame_match.assembly_frame.component = 'part'
        instruction.frame_match.assembly_frame.frame = 'bottom'
        instruction.frame_match.target_frame.component = 'base'
        instruction.frame_match.target_frame.frame = 'site'
        scene.frame_assembly_instructions.append(instruction)
        assembly, target = 'part_bottom', 'base_site'
    else:
        first_moves = request.param == 'plane_first_moves'
        instruction = msg.AssemblyInstruction(
            id='mount', component_1='part' if first_moves else 'base',
            component_2='base' if first_moves else 'part',
            component_1_is_moving_part=first_moves)
        scene.assembly_instructions.append(instruction)
        assembly, target = 'assembly_frame_mount', 'target_frame_mount'
    # A separate instruction uses the gripped part as the stationary component.
    scene.assembly_instructions.append(msg.AssemblyInstruction(
        id='other', component_1='other', component_2='part',
        component_1_is_moving_part=True))
    analyzer = AssemblySceneAnalyzerAdv(scene)
    analyzer.is_object_on_gonio_left = MagicMock(return_value=False)
    analyzer.is_object_on_gonio_right = MagicMock(return_value=True)
    # These ambiguous component-wide lookups must not be used by place or release.
    analyzer.get_assembly_frame_for_component = MagicMock(side_effect=AssertionError)
    analyzer.get_target_frame_for_component = MagicMock(side_effect=AssertionError)
    domain = object.__new__(PmGripperSkills)
    domain.pm_robot_utils = SimpleNamespace(
        assembly_scene_analyzer=analyzer,
        recalculate_assembly_instruction=MagicMock(),
        set_component_properties=MagicMock(return_value=SimpleNamespace(success=True)),
        set_tool_vaccum=MagicMock(return_value=True),
        set_gripper_component_collision=MagicMock(),
        pm_robot_config=SimpleNamespace(tool=SimpleNamespace(
            get_active_tool_type=lambda: VacuumGripperConfig.TOOL_VACUUM_IDENT)),
    )
    domain.node = SimpleNamespace(gonio_skills=MagicMock())
    domain.node.gonio_skills.align_gonio_right.return_value = (True, '')
    domain.logger = MagicMock()
    domain.RELEASE_LIFT_DISTANCE = 0.01
    domain.move_gripper_to_frame = MagicMock(return_value=(True, ''))
    domain._create_place_offset_frame = MagicMock(return_value=target)
    domain.attach_component_to_component = MagicMock(return_value=True)
    domain.lift_gripper_relative = MagicMock(return_value=(True, ''))
    return domain, scene, assembly, target


def place(domain):
    return domain.place_component_callback(
        skill_srv.PlaceComponent.Request(align_orientation=True),
        skill_srv.PlaceComponent.Response())


def test_place_uses_instruction_frames(skill):
    domain, _, assembly, target = skill
    response = place(domain)
    assert response.success, response.message
    domain.pm_robot_utils.recalculate_assembly_instruction.assert_called_once_with(
        instruction_id='mount')
    domain.node.gonio_skills.align_gonio_right.assert_called_once_with(
        endeffector_override=target, alignment_frame=assembly)
    assert domain.move_gripper_to_frame.call_args_list == [
        call(target, endeffector_override=assembly, z_offset=0.01),
        call(target, endeffector_override=assembly, z_offset=0.0),
    ]


def test_release_uses_same_instruction_target(skill):
    domain, _, _, _ = skill
    response = domain.release_component_callback(
        EmptyWithSuccess.Request(), EmptyWithSuccess.Response())
    assert response.success, response.message
    domain.attach_component_to_component.assert_called_once_with('part', 'base')
    domain.pm_robot_utils.set_tool_vaccum.assert_called_once_with(False)


@pytest.mark.parametrize('problem', ['missing', 'ambiguous', 'missing_frame'])
@pytest.mark.parametrize('operation', ['place', 'release'])
def test_unresolved_instruction_fails_before_motion_or_release(skill, problem, operation):
    domain, scene, assembly, _ = skill
    if problem == 'missing':
        scene.assembly_instructions.clear()
        scene.frame_assembly_instructions.clear()
    elif problem == 'ambiguous':
        scene.assembly_instructions.append(msg.AssemblyInstruction(
            id='alternative', component_1='part', component_2='base',
            component_1_is_moving_part=True))
    else:
        part = scene.objects_in_scene[0]
        part.ref_frames = [frame for frame in part.ref_frames if frame.frame_name != assembly]
    if operation == 'place':
        response = place(domain)
    else:
        response = domain.release_component_callback(
            EmptyWithSuccess.Request(), EmptyWithSuccess.Response())
    assert not response.success
    if problem == 'ambiguous':
        assert 'mount' in response.message and 'alternative' in response.message
    domain.move_gripper_to_frame.assert_not_called()
    domain.node.gonio_skills.align_gonio_right.assert_not_called()
    domain.attach_component_to_component.assert_not_called()
    domain.pm_robot_utils.set_tool_vaccum.assert_not_called()
    domain.pm_robot_utils.recalculate_assembly_instruction.assert_not_called()
