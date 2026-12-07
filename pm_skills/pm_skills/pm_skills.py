import threading

import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

import assembly_manager_interfaces.srv as ami_srv
import pm_moveit_interfaces.srv as pm_moveit_srv
import pm_msgs.srv as pm_msg_srv
import pm_opcua_skills_msgs.srv as pm_opcua_srv
import pm_skills_interfaces.msg as pm_skill_msg
import pm_skills_interfaces.srv as pm_skill_srv
import pm_skills_interfaces.action as pm_skill_action
import std_msgs.msg as std_msg
from pm_msgs.srv import EmptyWithSuccess

from pm_skills.py_modules.PmRobotUtils import PmRobotUtils
from pm_skills.py_modules.pm_alignment_search_skills import PmAlignmentSearchSkills
from pm_skills.py_modules.pm_dispensing_skills import PmDispensingSkills
from pm_skills.py_modules.pm_force_skills import PmForceSkills
from pm_skills.py_modules.pm_gonio_skills import PmGonioSkills
from pm_skills.py_modules.pm_gripper_skills import PmGripperSkills
from pm_skills.py_modules.pm_laser_line_scan_skills import PmLineScanSkills
from pm_skills.py_modules.pm_measurement_skills import PmMeasurementSkills
from pm_skills.py_modules.pm_uv_skills import PmUvSkills
from pm_skills.skill_parameters import SkillParameters, load_skill_parameters


class PmSkills(Node):
    PM_ROBOT_GONIO_LEFT_FRAME_INDICATOR = 'Gonio_Left_Part'
    PM_ROBOT_GONIO_RIGHT_FRAME_INDICATOR = 'Gonio_Right_Part'
    ASSEMBLY_FRAME_INDICATOR = 'assembly_frame_Description'
    TARGET_FRAME_INDICATOR = 'target_frame_Description'

    def _apply_skill_parameters(self, parameters: SkillParameters) -> None:
        self.PM_ROBOT_GRIPPER_FRAME = parameters.gripper_frame
        self.GRIP_RELATIVE_LIFT_DISTANCE = parameters.grip.lift_distance
        self.GRIP_APPROACH_OFFSET = parameters.grip.approach_offset
        self.GRIP_SENSING_START_OFFSET = parameters.grip.sensing_start_offset
        self.GRIP_SENSING_END_OFFSET = parameters.grip.sensing_end_offset
        self.GRIP_SENSING_END_ROUGH = parameters.grip.sensing_end_rough
        self.GRIPPING_OFFSET = parameters.grip.gripping_offset
        self.RELEASE_LIFT_DISTANCE = parameters.release.lift_distance
        self.GONIO_ALIGNMENT_RETRACT_THRESHOLD_DEG = parameters.gonio_alignment.retract_threshold_deg
        self.GONIO_ALIGNMENT_RETRACT_DISTANCE_M = parameters.gonio_alignment.retract_distance_m

    def __init__(self) -> None:
        super().__init__('pm_skills')

        # Motion parameters shared with the planner (config/skill_parameters.yaml).
        # They must be set before the skill domains below copy them.
        self.skill_parameters = load_skill_parameters()
        self._apply_skill_parameters(self.skill_parameters)
        self.get_logger().info(f'Skill parameters from {self.skill_parameters.path} '
                               f'(sha256 {self.skill_parameters.sha256[:12]})')

        self.callback_group_me = MutuallyExclusiveCallbackGroup()
        self.callback_group_re = ReentrantCallbackGroup()
        self.pm_robot_utils = PmRobotUtils(self)
        self.pm_robot_utils.start_object_scene_subscribtion()

        # Shared clients and state must exist before constructing the skill
        # domains, which receive explicit typed references to them.
        self.attach_component = self.create_client(ami_srv.ChangeParentFrame, '/assembly_manager/change_obj_parent_frame')
        self.smart_gripper_force_client = self.create_client(pm_msg_srv.GripperGetForces, '/SmarAct_Gripper/GetForces')
        self.dispense_2k_unity_client = self.create_client(pm_skill_srv.DispensePathUnity, '/unity_skills/dispense_2k_unity')
        self.dispense_2k_unity_done_event = threading.Event()
        self.adapt_frame_client = self.create_client(ami_srv.ModifyPoseAbsolut, '/assembly_manager/modify_frame_absolut')
        self.client_move_robot_tool_to_frame = self.create_client(pm_moveit_srv.MoveToFrame, "/pm_moveit_server/move_tool_to_frame")
        # G-code dispensing: the OPC UA node that runs the program on the Windows server.
        # Reentrant group, so its answer can arrive while dispense_gcode_callback waits.
        self.execute_gcode_client = self.create_client(pm_opcua_srv.ExecuteGCode, '/pm_opcua_skills_controller/ExecuteGCode', callback_group=self.callback_group_re)
        # G-code dispensing: progress of the running program (line X of N, percent).
        self.dispense_gcode_progress_pub = self.create_publisher(pm_skill_msg.DispenseGCodeProgress, self.get_name() + '/dispense_gcode_progress', 10)
        self.logger = self.get_logger()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.force_skills = PmForceSkills(self)
        self.gonio_skills = PmGonioSkills(self)
        self.gripper_skills = PmGripperSkills(self)
        self.measurement_skills = PmMeasurementSkills(self)
        self.line_scan_skills = PmLineScanSkills(self)
        self.alignment_search_skills = PmAlignmentSearchSkills(self)
        self.dispensing_skills = PmDispensingSkills(self)
        self.uv_skills = PmUvSkills(self)
        self.skill_domains = (
            self.force_skills,
            self.gonio_skills,
            self.gripper_skills,
            self.measurement_skills,
            self.line_scan_skills,
            self.alignment_search_skills,
            self.dispensing_skills,
            self.uv_skills,
        )
        
        # services
        self.grip_component_srv = self.create_service(pm_skill_srv.GripComponent, "pm_skills/grip_component", self.gripper_skills.grip_component_callback,callback_group=self.callback_group_me)
        self.check_component_grippable_srv = self.create_service(
            pm_skill_srv.CheckComponentGrippable,
            '/pm_skills_planning/check_component_grippable',
            self.gripper_skills.check_component_grippable_callback,
            callback_group=self.callback_group_me,
        )
        self.force_grip_component_srv = self.create_service(pm_skill_srv.GripComponent, "pm_skills/force_grip_component", self.gripper_skills.force_grip_component_callback,callback_group=self.callback_group_me)
        self.align_component_to_gripper_srv = self.create_service(
            pm_skill_srv.AlignComponentToGripper,
            '/pm_skills/align_component_to_gripper',
            self.gonio_skills.align_component_to_gripper_callback,
            callback_group=self.callback_group_me,
        )
        self.check_gripper_is_alignable_srv = self.create_service(
            pm_skill_srv.CheckGripperIsAlignable,
            '/pm_skills_planning/check_gripper_is_alignable',
            self.gonio_skills.check_gripper_is_alignable_callback,
            callback_group=self.callback_group_me,
        )

        self.place_component_srv = self.create_service(pm_skill_srv.PlaceComponent, "pm_skills/place_component", self.gripper_skills.place_component_callback,callback_group=self.callback_group_me)
        self.release_component_srv = self.create_service(EmptyWithSuccess, "pm_skills/release_component", self.gripper_skills.release_component_callback,callback_group=self.callback_group_me)

        #self.assemble_srv  = self.create_service(EmptyWithSuccess, "pm_skills/assemble", self.assemble_callback,callback_group=self.callback_group_me)
        
        self.vacuum_gripper_on_service = self.create_service(EmptyWithSuccess, "pm_skills/vacuum_gripper/vacuum_on", self.gripper_skills.vaccum_gripper_on_callback, callback_group=self.callback_group_me)
        self.vacuum_gripper_off_service = self.create_service(EmptyWithSuccess, "pm_skills/vacuum_gripper/vacuum_off", self.gripper_skills.vaccum_gripper_off_callback, callback_group=self.callback_group_me)
            
        # dummy
        #self.dispenser_service = self.create_service(pm_skill_srv.DispenseAdhesive, "pm_skills/dispense_adhesive", self.dispenser_callback)
        #self.confocal_laser_service = self.create_service(pm_skill_srv.ConfocalLaser, "pm_skills/confocal_laser", self.confocal_laser_callback)
        #self.vision_service = self.create_service(pm_skill_srv.ExecuteVision, "pm_skills/execute_vision", self.vision_callback)

        self.move_uv_in_curing_position_service = self.create_service(pm_msg_srv.EmptyWithSuccess, "/pm_skills"+"/move_uv_in_curing_position", self.uv_skills.move_uv_in_curing_position_service_callback,callback_group=self.callback_group_me)
        self.move_uv_out_of_curing_position_service = self.create_service(pm_msg_srv.EmptyWithSuccess, "/pm_skills"+"/move_uv_out_of_curing_position", self.uv_skills.move_uv_out_of_curing_position_service_callback,callback_group=self.callback_group_me)

        self.measue_with_laser_srv = self.create_service(pm_skill_srv.CorrectFrameLaser, "pm_skills/measure_with_laser", self.measurement_skills.measure_with_laser_callback, callback_group=self.callback_group_me)
        self.correct_frame_with_laser_srv = self.create_service(pm_skill_srv.CorrectFrameLaser, "pm_skills/correct_frame_with_laser", self.measurement_skills.correct_frame_with_laser, callback_group=self.callback_group_me)

        self.correct_frame_laser_line_scan_action = ActionServer(
            self,
            pm_skill_action.CorrectFrameLineScan,
            '/pm_skills/correct_frame_laser_line_scan',
            execute_callback=self.line_scan_skills.correct_frame_laser_line_scan,
            goal_callback=self.line_scan_skills.goal_callback,
            cancel_callback=self.line_scan_skills.cancel_callback,
            callback_group=self.callback_group_re,
        )
        self.correct_frame_confocal_line_scan_action = ActionServer(
            self,
            pm_skill_action.CorrectFrameLineScan,
            '/pm_skills/correct_frame_confocal_line_scan',
            execute_callback=self.line_scan_skills.correct_frame_confocal_line_scan,
            goal_callback=self.line_scan_skills.goal_callback,
            cancel_callback=self.line_scan_skills.cancel_callback,
            callback_group=self.callback_group_re,
        )
        self.rect_spiral_search_action = ActionServer(
            self,
            pm_skill_action.RectSpiralSearch,
            '/pm_skills/rect_spiral_search',
            execute_callback=self.alignment_search_skills.rect_spiral_search,
            goal_callback=self.alignment_search_skills.goal_callback,
            cancel_callback=self.alignment_search_skills.cancel_callback,
            callback_group=self.callback_group_re,
        )
        
        self.force_sensing_move_srv = self.create_service(pm_msg_srv.GripperForceMove, self.get_name()+'/gripper_force_sensing', self.force_skills.force_sensing_move_callback, callback_group=self.callback_group_me)
        self.force_scan_srv = self.create_service(pm_skill_srv.ForceScan, self.get_name() + "/force_scan", self.force_skills.force_scan_callback, callback_group=self.callback_group_me)
        self.edge_scan_srv = self.create_service(pm_skill_srv.EdgeScan, self.get_name() + "/edge_scan", self.force_skills.edge_scan_callback, callback_group=self.callback_group_me)

        
        self.measure_frame_with_confocal_bottom_srv = self.create_service(pm_skill_srv.CorrectFrameLaser, "pm_skills/measure_frame_with_confocal_bottom", self.measurement_skills.measure_frame_with_confocal_bottom, callback_group=self.callback_group_me)
        self.correct_frame_with_confocal_bottom_srv = self.create_service(pm_skill_srv.CorrectFrameLaser, "pm_skills/correct_frame_with_confocal_bottom", self.measurement_skills.correct_frame_with_confocal_bottom, callback_group=self.callback_group_me)

        self.disp_at_path_srv = self.create_service(pm_msg_srv.DispenseAtPath, self.get_name()+'/dispense_2k_at_path', self.dispensing_skills.dispense_2k_at_path, callback_group=self.callback_group_me)

        self.measure_frame_with_confocal_top_srv = self.create_service(pm_skill_srv.CorrectFrameLaser, "pm_skills/measure_frame_with_confocal_top", self.measurement_skills.measure_frame_with_confocal_top, callback_group=self.callback_group_me)
        self.correct_frame_with_confocal_top_srv = self.create_service(pm_skill_srv.CorrectFrameLaser, "pm_skills/correct_frame_with_confocal_top", self.measurement_skills.correct_frame_with_confocal_top, callback_group=self.callback_group_me)

        self.srv_iter_align_gonio_right = self.create_service(pm_skill_srv.IterativeGonioAlign, self.get_name()+'/iterative_align_gonio_right', self.gonio_skills.iterative_align_gonio_right, callback_group=self.callback_group_me)
        self.srv_iter_align_gonio_left = self.create_service(pm_skill_srv.IterativeGonioAlign, self.get_name()+'/iterative_align_gonio_left', self.gonio_skills.iterative_align_gonio_left, callback_group=self.callback_group_me)
        self.srv_iter_align_component_to_gripper_laser = self.create_service(
            pm_skill_srv.IterativeAlignComponentToGripper,
            '/pm_skills/iterative_align_component_to_gripper_laser',
            self.gonio_skills.iterative_align_component_to_gripper_laser_callback,
            callback_group=self.callback_group_me,
        )
        self.srv_iter_align_component_to_gripper_confocal = self.create_service(
            pm_skill_srv.IterativeAlignComponentToGripper,
            '/pm_skills/iterative_align_component_to_gripper_confocal',
            self.gonio_skills.iterative_align_component_to_gripper_confocal_callback,
            callback_group=self.callback_group_me,
        )
        self.srv_iter_align_assembly_component_to_target_laser = self.create_service(
            pm_skill_srv.IterativeAlignAssemblyComponentToTarget,
            '/pm_skills/iterative_align_assembly_component_to_target_laser',
            self.gonio_skills.iterative_align_assembly_component_to_target_laser_callback,
            callback_group=self.callback_group_me,
        )
        self.srv_iter_align_assembly_component_to_target_confocal = self.create_service(
            pm_skill_srv.IterativeAlignAssemblyComponentToTarget,
            '/pm_skills/iterative_align_assembly_component_to_target_confocal',
            self.gonio_skills.iterative_align_assembly_component_to_target_confocal_callback,
            callback_group=self.callback_group_me,
        )

        self.srv_check_frame_measureble_confocal_top = self.create_service(pm_skill_srv.CheckFrameMeasurable, '/pm_skills_planning/check_frame_measureble_confocal_top', self.measurement_skills.check_frame_mes_confocal_top, callback_group=self.callback_group_me)
        self.srv_check_frame_measureble_laser_top = self.create_service(pm_skill_srv.CheckFrameMeasurable, '/pm_skills_planning/check_frame_measureble_laser_top', self.measurement_skills.check_frame_mes_laser_top, callback_group=self.callback_group_me)
        self.srv_check_frame_measureble_confocal_bottom = self.create_service(pm_skill_srv.CheckFrameMeasurable, '/pm_skills_planning/check_frame_measureble_confocal_bottom', self.measurement_skills.check_frame_mes_confocal_bottom, callback_group=self.callback_group_me)

        self.srv_dispense_at_points = self.create_service(pm_msg_srv.DispenseAtPoints, self.get_name()+'/dispense_at_frames', self.dispensing_skills.dispense_at_frames_callback, callback_group=self.callback_group_me)

        self.srv_dispense_at_points_adv = self.create_service(pm_skill_srv.DispenseAtPointsAdv, self.get_name()+'/dispense_at_frames_adv', self.dispensing_skills.dispense_at_frames_adv_callback, callback_group=self.callback_group_me)

        # Same skills for the 2K dispenser. It has no protection lid and is moved down/up
        # with the '2K_Dispenser_Joint' cylinder only.
        self.srv_dispense_2k_at_points = self.create_service(pm_msg_srv.DispenseAtPoints, self.get_name()+'/dispense_2k_at_frames', self.dispensing_skills.dispense_2k_at_frames_callback, callback_group=self.callback_group_me)

        self.srv_dispense_2k_at_points_adv = self.create_service(pm_skill_srv.DispenseAtPointsAdv, self.get_name()+'/dispense_2k_at_frames_adv', self.dispensing_skills.dispense_2k_at_frames_adv_callback, callback_group=self.callback_group_me)
        self.srv_uv_cure_adv = self.create_service(pm_msg_srv.UVCuringSkill, self.get_name()+'/uv_cure', self.uv_skills.uv_cure_adv_callback, callback_group=self.callback_group_me)

        # G-code dispensing on the real robot: /pm_skills/dispense_gcode runs a glue program
        # through pm_opcua_skills_controller. The line topic of that node is turned into
        # /pm_skills/dispense_gcode_progress (reentrant, so it fires while the service waits).
        self.srv_dispense_gcode = self.create_service(pm_skill_srv.DispenseGCode, self.get_name()+'/dispense_gcode', self.dispensing_skills.dispense_gcode_callback, callback_group=self.callback_group_me)
        self.gcode_line_subscriber = self.create_subscription(std_msg.UInt32, '/pm_opcua_skills_controller/gcode_line', self.dispensing_skills.gcode_line_callback, 10, callback_group=self.callback_group_re)

        # Passes the dispense start frame to Unity in the request so Unity can attach
        # the visualized adhesive bead to that frame's parent component.
        # Completion arrives on this topic. The subscription is reentrant so it
        # can fire while the dispense callback waits on the event.
        self.dispense_2k_unity_done_subscriber = self.create_subscription(std_msg.Bool, '/unity_skills/dispense_2k_done', self.dispensing_skills.dispense_2k_unity_done_callback, 10, callback_group=self.callback_group_re)

        self.simtime_subscriber = self.create_subscription(std_msg.Bool, '/sim_time', self.gripper_skills.simtime_callback, 10, callback_group=self.callback_group_re)


def main(args=None):
    rclpy.init(args=args)
    node = PmSkills()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
