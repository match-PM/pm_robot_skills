"""Laser failures return service errors without terminating the skills node."""

from unittest.mock import MagicMock

import pm_skills_interfaces.srv as skill_srv
import pytest

from pm_skills.py_modules.PmRobotUtils import PmRobotUtils
from pm_skills.py_modules.pm_measurement_skills import PmMeasurementSkills


@pytest.mark.parametrize('failure', ['gazebo', 'service_unavailable'])
def test_laser_callback_returns_failure(failure):
    utils = object.__new__(PmRobotUtils)
    utils._node = MagicMock()
    utils.get_mode = MagicMock(return_value=(
        utils.GAZEBO_MODE if failure == 'gazebo' else utils.REAL_MODE))
    utils.client_get_laser_mes = MagicMock()
    utils.client_get_laser_mes.srv_name = '/pm_sensor_controller/Laser/GetMeasurement'
    utils.client_get_laser_mes.wait_for_service.return_value = False
    utils.send_xyz_trajectory_goal_relative = MagicMock()
    utils.assembly_scene_analyzer = MagicMock()
    utils.assembly_scene_analyzer.get_component_by_name.return_value.uuid = 'part-id'
    utils.assembly_scene_analyzer.get_component_for_frame_name.return_value = 'part'

    domain = MagicMock()
    domain.pm_robot_utils = utils
    domain.node.gripper_skills.move_laser_to_frame.return_value = (True, '')

    result = PmMeasurementSkills.measure_with_laser_callback(
        domain,
        skill_srv.CorrectFrameLaser.Request(frame_name='part_measurement'),
        skill_srv.CorrectFrameLaser.Response(),
    )

    assert not result.success
    if failure == 'gazebo':
        assert f'robot mode {utils.GAZEBO_MODE}' in result.message
        utils.client_get_laser_mes.wait_for_service.assert_not_called()
    else:
        assert utils.client_get_laser_mes.srv_name in result.message
        assert 'not available' in result.message
    utils.client_get_laser_mes.call.assert_not_called()
    utils.send_xyz_trajectory_goal_relative.assert_not_called()
    domain.node.gripper_skills.move_laser_to_frame.assert_called_once_with('part_measurement')
