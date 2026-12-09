
import math
from platform import node
from typing import Callable, Sequence

from rclpy.node import Node
import sys
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
import pm_skills_interfaces.srv as skills_srv
from pm_moveit_interfaces.srv import MoveToPose,  MoveToFrame, AlignGonio, MoveRelative
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, StaticTransformBroadcaster
from pm_vision_interfaces.srv import ExecuteVision
import pm_vision_interfaces.msg as vision_msg
from geometry_msgs.msg import Vector3, TransformStamped, Pose, PoseStamped, Quaternion, Transform
from example_interfaces.srv import SetBool
from controller_manager_msgs.srv import SwitchController
from pm_vision_manager.va_py_modules.vision_assistant_class import VisionProcessClass

import assembly_manager_interfaces.srv as ami_srv
import assembly_manager_interfaces.msg as ami_msg

import pm_skills_interfaces.srv as pm_skill_srv

from std_msgs.msg import Float64MultiArray

from assembly_scene_publisher.py_modules.tf_functions import get_transform_for_frame_in_world, get_transform_for_frame
from assembly_scene_publisher.py_modules.geometry_functions import multiply_ros_transforms, inverse_ros_transform

import time

from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient

from builtin_interfaces.msg import Duration
from builtin_interfaces.msg import Duration as MsgDuration

from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import JointState
import pm_msgs.srv as pm_msg_srv

from pm_robot_modules.submodules.pm_robot_config import PmRobotConfig
from enum import Enum
from assembly_scene_publisher.py_modules.AssemblySceneAnalyzerAdv import AssemblySceneAnalyzerAdv
from assembly_scene_publisher.py_modules.AssemblySceneAnalyzer import UnInitializedScene

from assembly_scene_publisher.py_modules.scene_errors import (RefAxisNotFoundError, 
                                                              RefFrameNotFoundError, 
                                                              RefPlaneNotFoundError, 
                                                              TfFrameLookupError,
                                                              ComponentNotFoundError)
# create new error

from pm_robot_primitive_skills.py_modules.PmRobotError import PmRobotError
from pm_robot_primitive_skills.py_modules.PrimitiveSkillsUtils import PrimitiveSkillsUtils

class PmRobotTcps(Enum):
    TCP_LASER = 'Laser_Toolhead_TCP'
    TCP_TOOL = 'PM_Robot_Tool_TCP'
    TCP_CAMERA_TOP = 'Cam1_Toolhead_TCP'
    TCP_CONFOCAL_TOP = 'TCP_Confocal_Sensor_Top'
    TCP_CONFOCAL_TOP_2 = 'TCP_Confocal_Sensor_Top_2'
    TCP_CAMERA_BOTTOM = 'Cam1_Toolhead_TCP'
    TCP_CONFOCAL_BOTTOM = 'TCP_Confocal_Sensor_Bottom'
    
class PmRobotUtils(PrimitiveSkillsUtils):
    X_Axis_JOINT_NAME = 'X_Axis_Joint'
    Y_Axis_JOINT_NAME = 'Y_Axis_Joint'
    Z_Axis_JOINT_NAME = 'Z_Axis_Joint'
    T_Axis_JOINT_NAME = 'T_Axis_Joint'
    GONIO_RIGHT_STAGE_1 = 'Gonio_Right_Stage_1_Joint'
    GONIO_RIGHT_STAGE_2 = 'Gonio_Right_Stage_2_Joint'
    GONIO_LEFT_STAGE_1 = 'Gonio_Left_Stage_1_Joint'
    GONIO_LEFT_STAGE_2 = 'Gonio_Left_Stage_2_Joint'
    
    TCP_LASER = 'Laser_Toolhead_TCP'
    TCP_TOOL = 'PM_Robot_Tool_TCP'
    TCP_CAMERA_TOP = 'Cam1_Toolhead_TCP'
    TCP_CONFOCAL_TOP = 'TCP_Confocal_Sensor_Top'
    TCP_CONFOCAL_TOP_2 = 'TCP_Confocal_Sensor_Top_2'
    TCP_CAMERA_BOTTOM = 'Camera_Station_TCP'
    TCP_CONFOCAL_BOTTOM = 'TCP_Confocal_Sensor_Bottom'
    TCP_1K_DISPENSER = '1K_Dispenser_TCP'

                                                     
    def __init__(self, node:Node):
        super().__init__(node)
        self._node = node
        self.client_execute_vision = self._node.create_client(ExecuteVision, '/pm_vision_manager/ExecuteVision')
        self.client_move_robot_cam1_to_frame = self._node.create_client(MoveToFrame, '/pm_moveit_server/move_cam1_to_frame')
        self.client_move_robot_tool_to_frame = self._node.create_client(MoveToFrame, '/pm_moveit_server/move_tool_to_frame')
        self.client_move_robot_confocal_top_to_frame = self._node.create_client(MoveToFrame, '/pm_moveit_server/move_confocal_head_to_frame')
        self.client_move_robot_1k_dispenser_to_frame = self._node.create_client(MoveToFrame, '/pm_moveit_server/move_1k_dispenser_to_frame')
        self.client_move_robot_confocal_top_to_pose = self._node.create_client(MoveToPose, '/pm_moveit_server/move_confocal_head_to_pose')
        self.client_move_robot_laser_to_pose = self._node.create_client(MoveToPose, '/pm_moveit_server/move_laser_to_pose') 

        self.client_adapt_frame_absolut = self._node.create_client(ami_srv.ModifyPoseAbsolut, '/assembly_manager/modify_frame_absolut')
        self.client_get_laser_mes = self._node.create_client(pm_msg_srv.LaserGetMeasurement, '/pm_sensor_controller/Laser/GetMeasurement')
        self.client_move_robot_laser_to_frame = self._node.create_client(MoveToFrame, '/pm_moveit_server/move_laser_to_frame')
        self.client_move_laser_relative = self._node.create_client(MoveRelative, '/pm_moveit_server/move_laser_relative')
        self.client_move_robot_tool_relative = self._node.create_client(MoveRelative, '/pm_moveit_server/move_tool_relative')

        self.client_set_cam2_coax_light = self._node.create_client(pm_msg_srv.Cam2LightSetState, '/pm_lights_controller/Cam2Light/SetState')
        self.client_set_cam1_coax_light = self._node.create_client(pm_msg_srv.CoaxLightSetState, '/pm_lights_controller/CoaxLight/SetState')
        self.client_set_force_sensor_bias = self._node.create_client(pm_msg_srv.ForceSensorBias,'/pm_sensor_controller/ForceSensor/Bias')
        self.client_get_force_measurement = self._node.create_client(pm_msg_srv.ForceSensorGetMeasurement,'/pm_sensor_controller/ForceSensor/GetMeasurement')
        self.client_align_gonio_right = self._node.create_client(AlignGonio, '/pm_moveit_server/align_gonio_right')
        self.client_align_gonio_left = self._node.create_client(AlignGonio, '/pm_moveit_server/align_gonio_left')
        self.client_set_collision = self._node.create_client(ami_srv.SetCollisionChecking, '/moveit_component_spawner/set_collision_checking')
        self.client_create_ref_frame = self._node.create_client(ami_srv.CreateRefFrame, '/assembly_manager/create_ref_frame')
        self.client_recalculate_assembly_instruction = self._node.create_client(ami_srv.CalculateAssemblyInstructions, '/assembly_manager/calculate_assembly_instructions')
        self.client_set_frame_properties = self._node.create_client(ami_srv.SetFrameProperties, '/assembly_manager/set_frame_properties')
        self.client_switch_controller = self._node.create_client(SwitchController, '/controller_manager/switch_controller')
        self.client_check_reference_cube = self._node.create_client(pm_msg_srv.ReferenceCubeState, '/pm_sensor_controller/ReferenceCube/State')
        self.client_uv_cure = self._node.create_client(pm_msg_srv.UVCuringSkill, '/pm_robot_primitive_skills/uv_curing')

        self.client_turn_on_vacuum_tool_head = self._node.create_client(pm_msg_srv.EmptyWithSuccess, '/pm_nozzle_controller/Head_Nozzle/Vacuum')
        self.client_turn_off_vacuum_tool_head = self._node.create_client(pm_msg_srv.EmptyWithSuccess, '/pm_nozzle_controller/Head_Nozzle/TurnOff')
        self.client_check_line_of_sight = self._node.create_client(ami_srv.CheckLineOfSight, '/assembly_manager/check_line_of_sight')

        self.client_turn_on_gonio_left_vacuum = self._node.create_client(pm_msg_srv.EmptyWithSuccess, '/pm_nozzle_controller/Gonio_Nozzle/Vacuum')
        self.client_turn_off_gonio_left_vacuum = self._node.create_client(pm_msg_srv.EmptyWithSuccess, '/pm_nozzle_controller/Gonio_Nozzle/TurnOff')

        self.client_turn_on_gonio_right_vacuum = self._node.create_client(pm_msg_srv.EmptyWithSuccess, '/pm_nozzle_controller/Nest_Nozzle/Vacuum')
        
        self.client_turn_off_gonio_right_vacuum = self._node.create_client(pm_msg_srv.EmptyWithSuccess, '/pm_nozzle_controller/Nest_Nozzle/TurnOff')

        self.client_set_component_properties = self._node.create_client(ami_srv.SetComponentProperties, '/assembly_manager/set_component_properties')
        
        self.client_dispense_at_points = self._node.create_client(pm_msg_srv.DispenseAtPoints, '/pm_robot_primitive_skills/dispense_at_frames')

        self.client_set_gripper_2_jaws_position = self._node.create_client(pm_msg_srv.Gripper2JawSetPosition, '/pm_robot_primitive_skills/set_gripper_2_jaws_position')
        
        self.object_scene_un= UnInitializedScene()

        self.assembly_scene_analyzer = AssemblySceneAnalyzerAdv(self.object_scene_un, self._node.get_logger())
        
        self.xyz_joint_client = ActionClient(self._node, FollowJointTrajectory, '/pm_robot_xyz_axis_controller/follow_joint_trajectory')
        self.t_joint_client = ActionClient(self._node, FollowJointTrajectory, '/pm_robot_t_axis_controller/follow_joint_trajectory')
        self.smarpod_joint_client = ActionClient(self._node, FollowJointTrajectory, '/smaract_hexapod_controller/follow_joint_trajectory')
        self.joint_state_sub = self._node.create_subscription(
                                JointState,
                                '/joint_states',
                                self.joint_state_callback,
                                10
                                )
        
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=10
        )

        self.tf_static_sub = self._node.create_subscription(TFMessage, '/tf_static', self.tf_static_callback, qos_profile)

        self._current_joint_state_positions = {}

        self._tf_static_msgs = []
        
        self.pm_robot_config = PmRobotConfig()
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self._node)


    def tf_static_callback(self, msg: TFMessage):
        self._tf_static_msgs.extend(msg.transforms)

    def start_object_scene_subscribtion(self):
        self.object_scene_subscriber = self._node.create_subscription(ami_msg.ObjectScene, 
                                                                      '/assembly_manager/scene', 
                                                                      self.object_scene_callback, 
                                                                      10,   
                                                                      callback_group=ReentrantCallbackGroup())

        
    def wait_for_initial_scene_update(self):
        while self.object_scene_un.scene is None:
            self._node.get_logger().warn("Waiting for object scene to be updated...")
            self._node.get_logger().warn("Make sure you started the scene subscribtion...")
            time.sleep(0.5)

    def object_scene_callback(self, msg:ami_msg.ObjectScene)-> str:
        #self._node.get_logger().info("Object scene updated.")
        self.object_scene_un.scene = msg
    
    def set_force_sensor_bias(self):
        """
        Set the force sensor bias. This should be done when the robot is in its zero position and no forces are acting on the sensor.
        Returns:
            None
        Raises:
            PmRobotError: If the service is not available or the request fails.
        """

        if not self.client_set_force_sensor_bias.wait_for_service(1):
            raise PmRobotError(f"Client '{self.client_set_force_sensor_bias.srv_name}' not available!")

        request = pm_msg_srv.ForceSensorBias.Request() 
        request.bias = True
        response:pm_msg_srv.ForceSensorBias.Response = self.client_set_force_sensor_bias.call(request)
        self._node.get_logger().info(f"Force Sensor Bias set!")

    def get_cam_file_name_bottom(self)->str:
        mode = self.get_mode()

        if mode == self.REAL_MODE:
            return 'pm_robot_basler_bottom_cam_2.yaml'
        elif mode == self.UNITY_MODE:
            return 'pm_robot_bottom_cam_2_Unity.yaml'
        else:
            return 'NOT_AVAILABLE'

    def get_cam_file_name_top(self)->str:
        mode = self.get_mode()

        if mode == self.REAL_MODE:
            return 'pm_robot_basler_top_cam_1.yaml'
        elif mode == self.UNITY_MODE:
            return 'pm_robot_top_cam_1_Unity.yaml'
        else:
            return 'NOT_AVAILABLE'
        
    def float_to_ros_duration(self, time_float):
        
        secs = int(time_float)
        nsecs = int((time_float - secs) * 1e9)
        return MsgDuration(sec=secs, nanosec=nsecs)

    def _multi_point_trajectory_goal(
        self,
        joint_names: Sequence[str],
        joint_targets: Sequence[Sequence[float]],
        segment_durations_s: Sequence[float],
    ) -> FollowJointTrajectory.Goal:
        """Build one trajectory with cumulative times for all targets."""
        if not joint_targets:
            raise ValueError('A multi-point trajectory requires at least one target.')
        if len(joint_targets) != len(segment_durations_s):
            raise ValueError('Each trajectory target requires one segment duration.')

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joint_names)
        elapsed_s = 0.0
        for target, duration_s in zip(joint_targets, segment_durations_s):
            if len(target) != len(joint_names):
                raise ValueError('Trajectory target has the wrong joint count.')
            if duration_s <= 0.0:
                raise ValueError('Trajectory segment durations must be positive.')
            elapsed_s += duration_s
            point = JointTrajectoryPoint()
            point.positions = [float(value) for value in target]
            point.time_from_start = self.float_to_ros_duration(elapsed_s)
            goal.trajectory.points.append(point)
        return goal

    def _send_cancellable_trajectory_goal(
        self,
        client: ActionClient,
        goal: FollowJointTrajectory.Goal,
        cancel_requested: Callable[[], bool] | None = None,
    ) -> bool:
        """Send one controller goal and propagate cancellation while it runs."""
        client.wait_for_server()
        send_future = client.send_goal_async(goal)
        while not send_future.done():
            time.sleep(0.02)
        if send_future.exception() is not None:
            raise send_future.exception()
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self._node.get_logger().info('Trajectory goal rejected.')
            return False

        result_future = goal_handle.get_result_async()
        cancellation_sent = False
        while not result_future.done():
            if (
                not cancellation_sent
                and cancel_requested is not None
                and cancel_requested()
            ):
                goal_handle.cancel_goal_async()
                cancellation_sent = True
            time.sleep(0.02)
        if result_future.exception() is not None:
            raise result_future.exception()
        if cancellation_sent:
            return False
        result = result_future.result().result
        return result.error_code == FollowJointTrajectory.Result.SUCCESSFUL

    def send_xyz_trajectory_goal_absolut_multi(
        self,
        joint_targets: Sequence[Sequence[float]],
        segment_durations_s: Sequence[float],
        cancel_requested: Callable[[], bool] | None = None,
    ) -> bool:
        """Execute XYZ targets as one continuous controller trajectory."""
        goal = self._multi_point_trajectory_goal(
            [self.X_Axis_JOINT_NAME, self.Y_Axis_JOINT_NAME, self.Z_Axis_JOINT_NAME],
            joint_targets,
            segment_durations_s,
        )
        return self._send_cancellable_trajectory_goal(
            self.xyz_joint_client,
            goal,
            cancel_requested,
        )

    def send_smarpod_trajectory_goal_absolut_multi(
        self,
        joint_targets: Sequence[Sequence[float]],
        segment_durations_s: Sequence[float],
        cancel_requested: Callable[[], bool] | None = None,
    ) -> bool:
        """Execute SmarPod targets as one continuous controller trajectory."""
        goal = self._multi_point_trajectory_goal(
            ['SP_X_Joint', 'SP_Y_Joint', 'SP_Z_Joint',
             'SP_A_Joint', 'SP_B_Joint', 'SP_C_Joint'],
            joint_targets,
            segment_durations_s,
        )
        return self._send_cancellable_trajectory_goal(
            self.smarpod_joint_client,
            goal,
            cancel_requested,
        )

    def send_xyz_trajectory_goal_absolut(self,  x_joint:float, 
                                        y_joint:float, 
                                        z_joint:float,
                                        time:float = 5)->bool:
        """
        Move the XYZ joints to absolute positions (X, Y, Z axis controller).
        
        Warning:
            - Z axis is defined with gravity vector. Use negative values to move the robot up.
        
        Args:
            x_joint (float): Target X position in meters.
            y_joint (float): Target Y position in meters.
            z_joint (float): Target Z position in meters.
            time (float): Time to reach the target position in seconds. Default: 5 seconds.
        
        Returns:
            bool: True if the movement was successful and target positions were reached, False otherwise.
        
        Note:
            - This method blocks until the joints reach the target positions or timeout occurs.
        """
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['X_Axis_Joint', 'Y_Axis_Joint', 'Z_Axis_Joint']
        point = JointTrajectoryPoint()

        point.positions = [float(x_joint), float(y_joint), float(z_joint)]
        point.time_from_start =self.float_to_ros_duration(time)
        goal.trajectory.points.append(point)
        
        success = self._send_goal_xyz(goal)
        return success

    def send_smarpod_trajectory_goal_absolut(self,  
                                            x_joint:float, 
                                            y_joint:float, 
                                            z_joint:float,
                                            rx_joint_deg:float = 0.0,
                                            ry_joint_deg:float = 0.0,
                                            rz_joint_deg:float = 0.0,
                                            time:float = 5)->bool:
        """
        Move the SmartPod hexapod to absolute position and orientation.
        
        Args:
            x_joint (float): Target X position in meters.
            y_joint (float): Target Y position in meters.
            z_joint (float): Target Z position in meters.
            rx_joint_deg (float): Target rotation around X axis in degrees. Default: 0.0.
            ry_joint_deg (float): Target rotation around Y axis in degrees. Default: 0.0.
            rz_joint_deg (float): Target rotation around Z axis in degrees. Default: 0.0.
            time (float): Time to reach the target position in seconds. Default: 5 seconds.
        
        Returns:
            bool: True if the movement was successful and target positions/orientations were reached, False otherwise.
        
        Raises:
            None
        
        Note:
            - All rotations are in degrees and are automatically converted to radians internally.
            - This method blocks until all joints reach their target positions or timeout occurs.
        """
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['SP_X_Joint', 'SP_Y_Joint', 'SP_Z_Joint',
                                       'SP_A_Joint', 'SP_B_Joint', 'SP_C_Joint']
        point = JointTrajectoryPoint()

        # convert rotation from degree to radian
        point.positions = [float(x_joint), float(y_joint), float(z_joint),
                            float(math.radians(rx_joint_deg)), float(math.radians(ry_joint_deg)), float(math.radians(rz_joint_deg))]
        
        point.time_from_start =self.float_to_ros_duration(time)
        goal.trajectory.points.append(point)
        
        success = self._send_goal_smarpod(goal)
        return success
    
    def send_t_trajectory_goal_absolut(self, t_joint:float, time:float = 5)->bool:
        """
        Move the T (rotation) axis to an absolute position.
        
        Args:
            t_joint (float): Target T axis rotation angle in meters (rotational joint, but in linear units).
            time (float): Time to reach the target position in seconds. Default: 5 seconds.
        
        Returns:
            bool: True if the movement was successful and target position was reached, False otherwise.
        
        Raises:
            None
        
        Note:
            - This method blocks until the joint reaches the target position or timeout occurs.
        """
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [self.T_Axis_JOINT_NAME]
        point = JointTrajectoryPoint()

        point.positions = [float(t_joint)]
        point.time_from_start =self.float_to_ros_duration(time)
        goal.trajectory.points.append(point)
        
        success = self._send_goal_t(goal)
        return success
    
    def send_xyz_trajectory_goal_relative(self, x_joint_rel:float, 
                                        y_joint_rel:float, 
                                        z_joint_rel:float,
                                        time:float = 5)->bool:
        """
        Move the XYZ joints relative to their current positions (X, Y, Z axis controller).
        
        Warning:
            - THIS IS NOT COLLISION SAFE!!! No collision checking is performed. Use with extreme caution.
            - Z axis is defined with gravity vector. Use negative values to move the robot up.
        
        Args:
            x_joint_rel (float): Relative X movement in meters.
            y_joint_rel (float): Relative Y movement in meters.
            z_joint_rel (float): Relative Z movement in meters.
            time (float): Time to complete the relative movement in seconds. Default: 5 seconds.
        
        Returns:
            bool: True if the movement was successful and target positions were reached, False otherwise.
        
        Note:
            - This method blocks until the joints reach their target positions or timeout occurs.
        """

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['X_Axis_Joint', 'Y_Axis_Joint', 'Z_Axis_Joint']
        point = JointTrajectoryPoint()
        # Get the current joint state positions
        current_x = self.get_current_joint_state('X_Axis_Joint')
        current_y = self.get_current_joint_state('Y_Axis_Joint')
        current_z = self.get_current_joint_state('Z_Axis_Joint')
        
        point.positions = [float(current_x + x_joint_rel),
                            float(current_y + y_joint_rel), 
                            float(current_z + z_joint_rel)]
        
        
        point.time_from_start = self.float_to_ros_duration(time)
        goal.trajectory.points.append(point)
        success = self._send_goal_xyz(goal)
        return success
    
    def send_smarpod_trajectory_goal_relative(self, 
                                                x_joint_rel:float, 
                                                y_joint_rel:float, 
                                                z_joint_rel:float,
                                                rx_joint_rel_deg:float = 0.0,
                                                ry_joint_rel_deg:float = 0.0,
                                                rz_joint_rel_deg:float = 0.0,
                                                time:float = 5)->bool:
        """
        Move the SmartPod hexapod relative to its current position and orientation.
        
        Warning:
            - THIS IS NOT COLLISION SAFE!!! No collision checking is performed. Use with extreme caution.
            - All rotation inputs are in degrees and are automatically converted to radians internally.
        
        Args:
            x_joint_rel (float): Relative X movement in meters.
            y_joint_rel (float): Relative Y movement in meters.
            z_joint_rel (float): Relative Z movement in meters.
            rx_joint_rel_deg (float): Relative rotation around X axis in degrees. Default: 0.0.
            ry_joint_rel_deg (float): Relative rotation around Y axis in degrees. Default: 0.0.
            rz_joint_rel_deg (float): Relative rotation around Z axis in degrees. Default: 0.0.
            time (float): Time to complete the relative movement in seconds. Default: 5 seconds.
        
        Returns:
            bool: True if the movement was successful and target positions/orientations were reached, False otherwise.
        
        Note:
            - This method blocks until all joints reach their target positions or timeout occurs.
        """

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['SP_X_Joint', 'SP_Y_Joint', 'SP_Z_Joint',
                                       'SP_A_Joint', 'SP_B_Joint', 'SP_C_Joint']        
        point = JointTrajectoryPoint()
        # Get the current joint state positions
        current_x = self.get_current_joint_state('SP_X_Joint')
        current_y = self.get_current_joint_state('SP_Y_Joint')
        current_z = self.get_current_joint_state('SP_Z_Joint')
        current_rx = self.get_current_joint_state('SP_A_Joint') 
        current_ry = self.get_current_joint_state('SP_B_Joint')
        current_rz = self.get_current_joint_state('SP_C_Joint')
        
        point.positions = [float(current_x + x_joint_rel),
                            float(current_y + y_joint_rel), 
                            float(current_z + z_joint_rel)
                            ,float(current_rx + math.radians(rx_joint_rel_deg)),
                            float(current_ry + math.radians(ry_joint_rel_deg)),
                            float(current_rz + math.radians(rz_joint_rel_deg))]
                
        point.time_from_start = self.float_to_ros_duration(time)
        goal.trajectory.points.append(point)
        success = self._send_goal_smarpod(goal)
        return success
    
    def _send_goal_xyz(self, goal:FollowJointTrajectory.Goal)->bool:
            self.xyz_joint_client.wait_for_server()
            result= self.xyz_joint_client.send_goal(goal)
            result:FollowJointTrajectory.Result = result.result

            if result is None:
                self._node.get_logger().info('Goal rejected.')
                return False
            if result.error_code == FollowJointTrajectory.Result.INVALID_GOAL:
                self._node.get_logger().info('Goal rejected.')
                return False
            if result.error_code == FollowJointTrajectory.Result.INVALID_JOINTS:
                self._node.get_logger().info('Goal rejected. Invalid joints.')
                return False
            
            if result.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
                wait_success = self.wait_for_joints_reached(
                    joint_names=[self.X_Axis_JOINT_NAME, self.Y_Axis_JOINT_NAME, self.Z_Axis_JOINT_NAME],
                    target_joint_values=[goal.trajectory.points[0].positions[0],
                                        goal.trajectory.points[0].positions[1],
                                        goal.trajectory.points[0].positions[2]],
                    tolerance=[0.000001],
                    timeout=5.0)
                time.sleep(1)
                return wait_success
    
    def _send_goal_smarpod(self, goal:FollowJointTrajectory.Goal)->bool:
            self.smarpod_joint_client.wait_for_server()
            result= self.smarpod_joint_client.send_goal(goal)
            result:FollowJointTrajectory.Result = result.result

            if result is None:
                self._node.get_logger().info('Goal rejected.')
                return False
            if result.error_code == FollowJointTrajectory.Result.INVALID_GOAL:
                self._node.get_logger().info('Goal rejected.')
                return False
            if result.error_code == FollowJointTrajectory.Result.INVALID_JOINTS:
                self._node.get_logger().info('Goal rejected. Invalid joints.')
                return False
            
            if result.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
                wait_success = self.wait_for_joints_reached(
                    joint_names=goal.trajectory.joint_names,
                    target_joint_values=goal.trajectory.points[0].positions,
                    tolerance=[0.000001],
                    timeout=5.0)
                time.sleep(1)
                return wait_success
            
    def _send_goal_t(self, goal:FollowJointTrajectory.Goal)->bool:
            self.t_joint_client.wait_for_server()
            result= self.t_joint_client.send_goal(goal)
            result:FollowJointTrajectory.Result = result.result

            if result is None:
                self._node.get_logger().info('Goal rejected.')
                return False
            if result.error_code == FollowJointTrajectory.Result.INVALID_GOAL:
                self._node.get_logger().info('Goal rejected.')
                return False
            if result.error_code == FollowJointTrajectory.Result.INVALID_JOINTS:
                self._node.get_logger().info('Goal rejected. Invalid joints.')
                return False
            
            
            if result.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
                #self._node.get_logger().info('Goal accepted.')
                
                target_joint_value = goal.trajectory.points[0].positions[0]
                self._node._logger.warn(f"Waiting for joints to be reached...{target_joint_value}")
                wait_success = self.wait_for_joints_reached(
                    joint_names=[self.T_Axis_JOINT_NAME],
                    target_joint_values=[target_joint_value],
                    tolerance=[0.0001],
                    timeout=5.0)
                
                return wait_success 
                    

    def _check_for_valid_laser_measurement(self):
        # down movement
        mode = self.get_mode()
        if mode == self.REAL_MODE:
            # values =[]
            # time.sleep(0.2)
            # time_sleep = 0.4
            # values.append(self.get_laser_measurement(unit='um'))
            # time.sleep(time_sleep)
            # values.append(self.get_laser_measurement(unit='um'))
            # time.sleep(time_sleep)
            # values.append(self.get_laser_measurement(unit='um'))
            # time.sleep(time_sleep)
            # values.append(self.get_laser_measurement(unit='um'))
            # time.sleep(time_sleep)
            # values.append(self.get_laser_measurement(unit='um'))

            # if all(v == values[0] for v in values):
            #     #self._node.get_logger().warn(f"Laser Measurement Valid - False")
            #     return False
            # else:
            #     #self._node.get_logger().warn(f"Laser Measurement Valid - True")
            #     return True
            
            # pm_client maps the Keyence out-of-range codes (-9998.99/-9999.99)
            # and bad/stale reads to NaN, so a non-finite value means
            # "not valid" here and must not raise.
            value = self._get_raw_laser_measurement()
            if math.isfinite(value) and value > -9998.99:
                return True
            else:
                self._node.get_logger().warn(f"Laser Measurement Valid - False")
                return False

        elif mode == self.UNITY_MODE:
            value = self._get_raw_laser_measurement()
            if not math.isfinite(value) or (value > 299.0) or (value < -299.0):
                self._node.get_logger().warn(f"Laser Measurement Valid - False")
                return False
            else:
                return True
        else: 
            raise PmRobotError(f"Laser measurement validation not implemented for robot mode {mode}")

    def wait_for_joints_reached(self, 
                                joint_names:list[str], 
                                target_joint_values:list[float], 
                                tolerance:list[float],
                                timeout:float = 5.0)->bool:
        
        """
        Wait for the robot to reach the desired joint positions.
        Args:
            joint_names (list[str]): List of joint names.   
            joint_values (list[float]): List of joint values.
            tolerance (list[float]): List of tolerances for each joint.
            timeout (float): Timeout in seconds.
        Returns:

            bool: True if the robot reached the desired joint positions, False otherwise.
        """
        if len(joint_names) != len(target_joint_values):
            self._node.get_logger().error(
                f"Joint names/target values length mismatch: {len(joint_names)} names, "
                f"{len(target_joint_values)} values."
            )
            return False

        if len(tolerance) == 1 and len(joint_names) > 1:
            tolerance = tolerance * len(joint_names)
        elif len(tolerance) != len(joint_names):
            self._node.get_logger().error(
                f"Joint names/tolerance length mismatch: {len(joint_names)} names, "
                f"{len(tolerance)} tolerances."
            )
            return False

        start_time = time.time()
        while True:
            current_joint_positions = [self.get_current_joint_state(name) for name in joint_names]
            if None in current_joint_positions:
                self._node.get_logger().error("Joint state not available.")
                return False
            
            reached = True
            for i, (current_position, target_position, tol) in enumerate(zip(current_joint_positions, target_joint_values, tolerance)):
                if abs(current_position - target_position) > tol:
                    reached = False
                    break
            
            if reached:
                self._node.get_logger().info("Robot reached the desired joint positions.")
                time.sleep(0.5)
                return True
            
            if time.time() - start_time > timeout:
                self._node.get_logger().error("Timeout waiting for joint positions.")
                return False
    
    def set_cam2_coax_light(self, intensity_value_pct: float)-> bool:

        if not self.client_set_cam2_coax_light.wait_for_service(timeout_sec=1.0):
            self._node.get_logger().error("Service '/pm_lights_controller/CoaxLight/SetState' not available")
            return False
        
        req = pm_msg_srv.Cam2LightSetState.Request()
        req.intensity = intensity_value_pct

        response = self.client_set_cam2_coax_light.call(req)

        return True
    
    def set_cam1_coax_light(self, enable_state: bool)-> bool:

        if not self.client_set_cam1_coax_light.wait_for_service(timeout_sec=1.0):
            self._node.get_logger().error("Service '/pm_lights_controller/CoaxLight/SetState' not available")
            return False
        
        req = pm_msg_srv.CoaxLightSetState.Request()
        req.turn_on = enable_state

        response = self.client_set_cam1_coax_light.call(req)

        return True


    def joint_state_callback(self, msg: JointState):
        for name, position in zip(msg.name, msg.position):
            self._current_joint_state_positions[name] = position

    def get_current_joint_state(self,joint_name:str)->float:
        """
        Get the current joint state of the robot.
        
        Args:
            joint_name (str): Name of the joint.
        
        Returns:
            float: Current joint state.
        """
        return self._current_joint_state_positions.get(joint_name, None)
    
    def _get_raw_laser_measurement(self) -> float:
        """
        Read the raw laser measurement in um without validating it.

        Returns NaN when the sensor is out of range or has no fresh data.
        Raises PmRobotError only if the service itself is not reachable.
        """
        if not self.client_get_laser_mes.wait_for_service(timeout_sec=1.0):
            raise PmRobotError(f"Service '{self.client_get_laser_mes.srv_name}' not available")

        req = pm_msg_srv.LaserGetMeasurement.Request()

        response:pm_msg_srv.LaserGetMeasurement.Response = self.client_get_laser_mes.call(req)

        if response is None:
            raise PmRobotError("Laser measurement service returned no response")

        return response.measurement

    def get_laser_measurement(self, unit:str = "m")-> float:
        """
        Method to get the laser measurement from the laser sensor

        Returns:
            float: measurement in the requested unit

        Raises:
            PmRobotError: if the service is unavailable or the value is not
            finite (sensor out of range or no fresh data). Use
            _check_for_valid_laser_measurement() to test without raising.
        """
        measurement = self._get_raw_laser_measurement()

        if not math.isfinite(measurement):
            raise PmRobotError("Laser measurement is unavailable or invalid")

        multiplier = self._get_multiplier(unit)

        return measurement * multiplier
    
    def get_confocal_top_measurement(self, unit:str = "m")->float:
        """
        Method to get the confocal top measurement from the confocal sensor
        Returns:
            float: confocal top measurement
        Raises:
            PmRobotError: If the service is not available or the mode is not supported.
        """
        response = self.get_confocal_top_mes()

        multiplier =  self._get_multiplier(unit)

        if self.get_mode() == self.REAL_MODE:
            result = response.data * multiplier
        
        elif self.get_mode() == self.UNITY_MODE:
            result = response.data * multiplier
            self._node.get_logger().warn(f"Confocal top measurement in UNITY {result} {unit}")

        else:
            raise PmRobotError(f"Getting confocal top measurement not implemented for mode {self.get_mode()}")
        
        return result

    def check_confocal_top_measurement_in_range(self)->bool:
        response = self.get_confocal_top_mes()

        return response.success
    
    def get_confocal_bottom_measurement(self, unit:str = "m")->float:
        """
        Method to get the confocal bottom measurement from the confocal sensor
        Returns:
            float: confocal bottom measurement
        Raises:
            PmRobotError: If the service is not available or the mode is not supported.
        """
        response = self.get_confocal_bottom_mes()

        multiplier =  self._get_multiplier(unit)
        
        
        if self.get_mode() == self.REAL_MODE:
            result = response.data * multiplier
            self._node.get_logger().warn(f"Confocal bottom measurement in REALITY {result} {unit}")
        
        elif self.get_mode() == self.UNITY_MODE:
            result = response.data * multiplier
            self._node.get_logger().warn(f"Confocal bottom measurement in UNITY {result} {unit}")

        else:
            raise PmRobotError(f"Getting confocal bottom measurement not implemented for mode {self.get_mode()}")
        
        return result

    def check_confocal_bottom_measurement_in_range(self)->bool:
        
        response = self.get_confocal_bottom_mes()

        return response.success

    
    def set_collision(self, link_1, link_2, should_check):
        """
        Set collision checking between two links.
        Args:
            link_1 (str): The first link.
            link_2 (str): The second link.
            should_check (bool): Whether to enable or disable collision checking.
        Raises:
            PmRobotError: If the service is not available or the request fails.
        """
        if not self.client_set_collision.wait_for_service(1):
            raise PmRobotError(f"Client '{self.client_set_collision.srv_name}' not available!")

        set_request = ami_srv.SetCollisionChecking.Request()
        set_request.link_1 = link_1
        set_request.link_2 = link_2
        set_request.should_check = should_check

        set_response:ami_srv.SetCollisionChecking.Response = self.client_set_collision.call(set_request)

        if set_response is None or not set_response.success:
            raise PmRobotError(f"Could not set collision between '{link_1}' and '{link_2}' to '{should_check}'")
    
    def set_tool_vaccum(self, state:bool)->bool:
        if not self.client_turn_on_vacuum_tool_head.wait_for_service(1):
            self._node._logger.error(f"Client '{self.client_turn_on_vacuum_tool_head.srv_name}' not available!")
            return False
        
        if not self.client_turn_off_vacuum_tool_head.wait_for_service(1):
            self._node._logger.error(f"Client '{self.client_turn_off_vacuum_tool_head.srv_name}' not available!")
            return False
        
        request=pm_msg_srv.EmptyWithSuccess.Request()

        if state:
            response:pm_msg_srv.EmptyWithSuccess.Response = self.client_turn_on_vacuum_tool_head.call(request)
        else:
            response:pm_msg_srv.EmptyWithSuccess.Response = self.client_turn_off_vacuum_tool_head.call(request)

        return response.success


    def set_gripper_link_collision(self, part_name:str, state:bool):
        """
        Enable or disable collision between the gripper link and a specified part.
        Args:
            part_name (str): The name of the part to set collision with.
            state (bool): True to enable collision, False to disable.
        Raises:
            PmRobotError: If the setting collision fails or if the tool type is unsupported.
        Returns:
            None
        """
        self.update_pm_robot_config()
        tool_type = self.pm_robot_config.tool.get_active_tool_type()

        if tool_type == self.pm_robot_config.tool._gripper_vacuum.TOOL_VACUUM_IDENT:
            gripper_links = [self.pm_robot_config.tool._gripper_vacuum.TOOL_TIP_LINK_NAME]

        elif tool_type == self.pm_robot_config.tool._gripper_1_jaw.TOOL_GRIPPER_1_JAW_IDENT:
            gripper_links = self.pm_robot_config.tool._gripper_1_jaw.TOOL_GRIPPER_1_JAW_LINK_NAMES

        elif tool_type == self.pm_robot_config.tool._gripper_2_jaw.TOOL_GRIPPER_2_JAW_IDENT:
            gripper_links = self.pm_robot_config.tool._gripper_2_jaw.TOOL_GRIPPER_2_JAW_LINK_NAMES

        else:
            raise PmRobotError(f"Tool type '{tool_type}' not supported for setting gripper link collision!")

        # Disable/enable collision between the part and every gripper link that can contact it
        # (the vacuum tip, or the individual jaws of a parallel gripper).
        for gripper_link in gripper_links:
            self.set_collision(part_name,
                               gripper_link,
                               state)

    def set_gripper_component_collision(self, component_name:str, state:bool):
        """
        Enable or disable collision between the gripped component and a specified part.
        Args:
            part_name (str): The name of the part to set collision with.
            state (bool): True to enable collision, False to disable.
        Raises:
            PmRobotError: If the setting collision fails or if the tool type is unsupported.
            ComponentNotFoundError: If the gripped component is not found.
        Returns:
            None
        """

        self.assembly_scene_analyzer.wait_for_initial_scene_update()
        self.assembly_scene_analyzer.get_component_by_name(component_name)

        self.set_gripper_link_collision(component_name, state)

    def set_gonio_left_vacuum(self, state:bool)->bool:
        if not self.client_turn_on_gonio_left_vacuum.wait_for_service(1):
            self._node._logger.error(f"Client '{self.client_turn_on_gonio_left_vacuum.srv_name}' not available!")
            return False

        if not self.client_turn_off_gonio_left_vacuum.wait_for_service(1):
            self._node._logger.error(f"Client '{self.client_turn_off_gonio_left_vacuum.srv_name}' not available!")
            return False
        
        request=pm_msg_srv.EmptyWithSuccess.Request()

        if state:
            response:pm_msg_srv.EmptyWithSuccess.Response = self.client_turn_on_gonio_left_vacuum.call(request)
        else:
            response:pm_msg_srv.EmptyWithSuccess.Response = self.client_turn_off_gonio_left_vacuum.call(request)

        return response.success
    
    def set_gonio_right_vacuum(self, state:bool)->bool:
        if not self.client_turn_on_gonio_right_vacuum.wait_for_service(1):
            self._node._logger.error(f"Client '{self.client_turn_on_gonio_right_vacuum.srv_name}' not available!")
            return False

        if not self.client_turn_off_gonio_right_vacuum.wait_for_service(1):
            self._node._logger.error(f"Client '{self.client_turn_off_gonio_right_vacuum.srv_name}' not available!")
            return False
        
        request=pm_msg_srv.EmptyWithSuccess.Request()

        if state:
            response:pm_msg_srv.EmptyWithSuccess.Response = self.client_turn_on_gonio_right_vacuum.call(request)
        else:
            response:pm_msg_srv.EmptyWithSuccess.Response = self.client_turn_off_gonio_right_vacuum.call(request)

        return response.success

    def set_gripper_2_jaws_position(self, position: float) -> bool:
        """
        Set the position of the 2-jaw gripper jaws.

        Args:
            position (float): Target jaw position (meters).
                - 0.0  -> jaws fully open
                - 0.1  -> jaws fully closed
        Raises:
            PmRobotError: If the service is not available or the request fails.
        """
        if not self.client_set_gripper_2_jaws_position.wait_for_service(1):
            raise PmRobotError(
                f"Client '{self.client_set_gripper_2_jaws_position.srv_name}' not available!"
            )

        request = pm_msg_srv.Gripper2JawSetPosition.Request()
        request.position = float(position)

        response: pm_msg_srv.Gripper2JawSetPosition.Response = self.client_set_gripper_2_jaws_position.call(request)

        if not response.success:
            raise PmRobotError(f"Failed to set 2-jaw gripper position to '{position}'!")

        self._node.get_logger().info(
            f"2-jaw gripper position set to '{position}'!")
        
        return None

    def open_gripper_2_jaws(self):
        """
        Fully open the 2-jaw gripper (position = 0.0).
        """
        self.set_gripper_2_jaws_position(0.0)

        return None

    def close_gripper_2_jaws(self):
        """
        Fully close the 2-jaw gripper (position = 0.1).
        """
        self.set_gripper_2_jaws_position(0.001)

        return None

    def get_transform_for_frame(self, 
                                frame_name: str, 
                                parent_frame:str) -> Transform:
        # this function adapts the tf for parent_frame changes
        #transform:TransformStamped = tf_buffer.lookup_transform(frame_name, 'world',rclpy.time.Time())
        try:
            
            transform_st:TransformStamped = self.tf_buffer.lookup_transform(parent_frame, frame_name, rclpy.time.Time(),rclpy.duration.Duration(seconds=1.0))
            self._node.get_logger().debug(f"Frame '{frame_name}' and '{parent_frame}' found in TF!")

        except Exception as e:
            transform_st = None
            raise ValueError(f"Frame '{frame_name}' or '{parent_frame}' does not exist in TF! {str(e)}")
        
        transform = Transform()
        transform.translation.x = transform_st.transform.translation.x
        transform.translation.y = transform_st.transform.translation.y
        transform.translation.z = transform_st.transform.translation.z

        transform.rotation.x = transform_st.transform.rotation.x
        transform.rotation.y = transform_st.transform.rotation.y
        transform.rotation.z = transform_st.transform.rotation.z
        transform.rotation.w = transform_st.transform.rotation.w

        return transform

    def move_laser_to_frame(self, frame_name:str, z_offset=0.0, y_offset=0.0, x_offset=0.0)-> bool:
        """
        Move the laser to the specified frame with the given offsets (in m).
        """
        if not self.client_move_robot_laser_to_frame.wait_for_service(timeout_sec=1.0):
            self._node._logger.error("Service '/pm_moveit_server/move_laser_to_frame' not available")
            return False
        
        req = MoveToFrame.Request()
        req.target_frame = frame_name
        req.execute_movement = True

        req.translation.z = z_offset
        req.translation.y = y_offset
        req.translation.x = x_offset

        response:MoveToFrame.Response = self.client_move_robot_laser_to_frame.call(req)
        return response.success

    def recalculate_assembly_instruction(self, instruction_id:str):
        if not self.client_recalculate_assembly_instruction.wait_for_service(timeout_sec=1.0):
            raise PmRobotError(f"Service '{self.client_recalculate_assembly_instruction.srv_name}' not available")
        
        req = ami_srv.CalculateAssemblyInstructions.Request()
        req.instruction_id = instruction_id

        response:ami_srv.CalculateAssemblyInstructions.Response = self.client_recalculate_assembly_instruction.call(req)

        if not response.success:
            raise PmRobotError(f"Failed to recalculate assembly instruction: {instruction_id}")

    def move_confocal_top_to_frame(self, frame_name:str, z_offset=0.0, y_offset=0.0, x_offset=0.0)-> tuple[bool, str]:
        """
        Move the confocal top to the specified frame with the given offsets (in m).
        """
        if not self.client_move_robot_confocal_top_to_frame.wait_for_service(timeout_sec=1.0):
            self._node._logger.error(f"Service '{self.client_move_robot_confocal_top_to_frame.srv_name}' not available")
            return False, f"Service '{self.client_move_robot_confocal_top_to_frame.srv_name}' not available"
        
        req = MoveToFrame.Request()
        req.target_frame = frame_name
        req.execute_movement = True

        req.translation.z = z_offset
        req.translation.y = y_offset
        req.translation.x = x_offset

        response:MoveToFrame.Response = self.client_move_robot_confocal_top_to_frame.call(req)

        return response.success, response.message
    
    def move_camera_top_to_frame(self, frame_name:str, 
                                 z_offset:float = 0.0, 
                                 y_offset:float = 0.0,
                                 x_offset:float = 0.0,
                                 endeffector_override: str = None)-> tuple[bool, str]:
        """
        Move the camera top to the specified frame with the given offsets (in m).
        """
        
        if not self.client_move_robot_cam1_to_frame.wait_for_service(timeout_sec=1.0):
            self._node._logger.error(f"Service '{self.client_move_robot_cam1_to_frame.srv_name}' not available")
            return False, f"Service '{self.client_move_robot_cam1_to_frame.srv_name}' not available"
        
        req = MoveToFrame.Request()
        req.target_frame = frame_name
        req.execute_movement = True

        if endeffector_override is not None:
            req.endeffector_frame_override = endeffector_override

        req.translation.z = z_offset
        req.translation.y = y_offset
        req.translation.x = x_offset

        response:MoveToFrame.Response = self.client_move_robot_cam1_to_frame.call(req)
        
        return response.success, response.message
    
    def create_ref_frame(self, ref_frame_request: ami_srv.CreateRefFrame.Request)->ami_srv.CreateRefFrame.Response:
        """
        Create a reference frame in the assembly manager.
        param ref_frame_request: ami_srv.CreateRefFrame.Request
        return: ami_srv.CreateRefFrame.Response
        Raises PmRobotError if the service call fails or if the response indicates failure.
        """
        if not self.client_create_ref_frame.wait_for_service(timeout_sec=1.0):
            raise PmRobotError(f"Service '{self.client_create_ref_frame.srv_name}' not available")
        
        response:ami_srv.CreateRefFrame.Response = self.client_create_ref_frame.call(ref_frame_request)

        if not response.success:
            raise PmRobotError(f"Failed to create reference frame: {response.message}")

        return response
    
    def move_confocal_top_to_pose(self, request: MoveToPose.Request)-> MoveToPose.Response:
        """
        Move the confocal top to the specified pose.
        param request: MoveToPose.Request
        return: MoveToPose.Response
        Raises PmRobotError if the service call fails or if the response indicates failure.
        """
        if not self.client_move_robot_confocal_top_to_pose.wait_for_service(timeout_sec=1.0):
            raise PmRobotError(f"Service '{self.client_move_robot_confocal_top_to_pose.srv_name}' not available")
        
        response:MoveToPose.Response = self.client_move_robot_confocal_top_to_pose.call(request)

        if not response.success:
            raise PmRobotError(f"Failed to move confocal top to pose: {response.message}")

        return response
    
    def move_laser_to_pose(self, request: MoveToPose.Request)-> MoveToPose.Response:
        """
        Move the laser to the specified pose.
        param request: MoveToPose.Request
        return: MoveToPose.Response
        Raises PmRobotError if the service call fails or if the response indicates failure.
        """
        if not self.client_move_robot_laser_to_pose.wait_for_service(timeout_sec=1.0):
            raise PmRobotError(f"Service '{self.client_move_robot_laser_to_pose.srv_name}' not available")
        
        response:MoveToPose.Response = self.client_move_robot_laser_to_pose.call(request)

        if not response.success:
            raise PmRobotError(f"Failed to move laser to pose: {response.message}")

        return response
    
    def move_1k_dispenser_to_frame(self, frame_name:str, 
                                 z_offset:float = 0.0, 
                                 y_offset:float = 0.0,
                                 x_offset:float = 0.0):
        """
        Move the camera top to the specified frame with the given offsets (in m).
        """
        
        if not self.client_move_robot_1k_dispenser_to_frame.wait_for_service(timeout_sec=1.0):
            raise PmRobotError(f"Service '{self.client_move_robot_1k_dispenser_to_frame.srv_name}' not available")
        
        req = MoveToFrame.Request()
        req.target_frame = frame_name
        req.execute_movement = True

        req.translation.z = z_offset
        req.translation.y = y_offset
        req.translation.x = x_offset

        response:MoveToFrame.Response = self.client_move_robot_1k_dispenser_to_frame.call(req)

        if not response.success:
            raise PmRobotError(f"Failed to move 1k dispenser: {response.message}")

    def check_reference_cube_pressed(self)->bool:

        if not self.client_check_reference_cube.wait_for_service(timeout_sec=1.0):
            raise PmRobotError (f"Service '{self.client_check_reference_cube.srv_name}' not available")

        req = pm_msg_srv.ReferenceCubeState.Request()
        response: pm_msg_srv.ReferenceCubeState.Response = self.client_check_reference_cube.call(req)

        return response.pressed
    
    def update_pm_robot_config(self):
        if self.get_mode() == self.REAL_MODE:
            self.pm_robot_config.set_real_HW(True)
        else:
            self.pm_robot_config.set_real_HW(False)

    def interative_sensing(self,
                           measurement_method:any,
                           measurement_valid_function:any,
                           length: tuple[float, float, float],
                           step_inc: float,
                           total_time: float):
        """_summary_

        Args:
            measurement_method (any): _description_
            measurement_bounds (tuple[float, float]): _description_
            length (tuple[float, float, float]): in mm
            step_inc (float): in mm
            total_time (float): _description_

        Returns:
            _type_: _description_
        """
        abs_length = [abs(length[0]), abs(length[1]), abs(length[2])]
        self._node._logger.warn("abs: " + str(abs_length))

        max_length = max(abs_length)
        self._node._logger.warn("max abs: " + str(max_length))

        total_steps = int(max_length / step_inc)
        self._node._logger.warn("Total steps: " + str(total_steps))

        step_time = total_time / total_steps
        
        x_step = length[0] / total_steps
        y_step = length[1] / total_steps
        z_step = length[2] / total_steps

        # log all the values
        # self._node._logger.warn("Step time: " + str(step_time))
        # self._node._logger.warn("X step: " + str(x_step))
        # self._node._logger.warn("Y step: " + str(y_step))
        # self._node._logger.warn("Z step: " + str(z_step))
        # self._node._logger.warn("Length: " + str(length))
        
        for i in range(total_steps):
            self._node._logger.warn(f"Executing iteration {i}/{total_steps}")
            move_success = self.send_xyz_trajectory_goal_relative(x_joint_rel = x_step*1e-3,
                                                                    y_joint_rel = y_step*1e-3, 
                                                                    z_joint_rel = z_step*1e-3, 
                                                                    time = step_time)
            
            if not move_success:
                self._node._logger.error("Failed to move laser ROUTINE 2")
                return False
            
            time.sleep(0.1)

            #laser_measurement = measurement_method(unit='um')

            if measurement_valid_function():
                current_x_joint_result = self.get_current_joint_state(PmRobotUtils.X_Axis_JOINT_NAME)
                current_y_joint_result = self.get_current_joint_state(PmRobotUtils.Y_Axis_JOINT_NAME)
                current_z_joint_result = self.get_current_joint_state(PmRobotUtils.Z_Axis_JOINT_NAME)

                if measurement_method is not None:
                    measurement = measurement_method(unit='um')
                    self._node._logger.info(f"Measurement is {measurement} um.")

                return (current_x_joint_result, current_y_joint_result, current_z_joint_result)

        return None, None, None

    def set_frame_properties(self, frame_name:str, properties:ami_srv.SetFrameProperties.Request)-> ami_srv.SetFrameProperties.Response:
        """
        Docstring for set_frame_properties
        
        :param self: Description
        :param frame_name: Description
        :type frame_name: str
        :param properties: Description
        :type properties: ami_srv.SetFrameProperties.Request
        raises PmRobotError: 
        """
        if not self.client_set_frame_properties.wait_for_service(timeout_sec=1.0):
            raise PmRobotError(f"Service '{self.client_set_frame_properties.srv_name}' not available")
        
        req = ami_srv.SetFrameProperties.Request()
        req.frame_name = frame_name
        req.properties = properties

        response:ami_srv.SetFrameProperties.Response = self.client_set_frame_properties.call(req)

        return response
    
    def set_component_properties(self, 
                                 component_name:str, 
                                 properties:ami_srv.SetComponentProperties.Request)-> ami_srv.SetComponentProperties.Response:
        """
        Docstring for set_component_properties
        
        :param self: Description
        :param component_name: Description
        :type component_name: str
        :param properties: Description
        :type properties: ami_srv.SetComponentProperties.Request
        raises PmRobotError: 
        """
        if not self.client_set_component_properties.wait_for_service(timeout_sec=1.0):
            raise PmRobotError(f"Service '{self.client_set_component_properties.srv_name}' not available")
        
        req = ami_srv.SetComponentProperties.Request()
        req.component_name = component_name
        req.properties = properties

        response:ami_srv.SetComponentProperties.Response = self.client_set_component_properties.call(req)

        return response

    def line_of_sight_request(self, frame_name, transform_from_frame, sensor_kind):
        """CheckLineOfSight request with the surroundings and tilt tolerance
        of ``sensor_kind`` (camera, laser, confocal) from the shared skill
        parameters (config/skill_parameters.yaml, read once)."""
        from pm_skills.skill_parameters import load_skill_parameters
        if getattr(self, '_line_of_sight_parameters', None) is None:
            self._line_of_sight_parameters = load_skill_parameters().line_of_sight
        radius, tilt = self._line_of_sight_parameters.request_values(sensor_kind)
        return ami_srv.CheckLineOfSight.Request(
            frame_name=frame_name, transform_from_frame=transform_from_frame,
            feature_radius=radius, tilt_tolerance=tilt)

    @staticmethod
    def _line_of_sight_failure(frame_name, response):
        blocked = list(response.blocked_rays)
        detail = f' Blocked rays: {", ".join(blocked)}.' if blocked else ''
        return (f"Assembly manager line-of-sight check failed for frame '{frame_name}': "
                f'the view is blocked or the frame could not be checked.{detail}')

    def check_frame_mes(
        self,
        request: pm_skill_srv.CheckFrameMeasurable.Request,
        offset_m: float,
        move_client,
        sensor_kind: str = 'laser',
        ) -> pm_skill_srv.CheckFrameMeasurable.Response:
        """Check top-sensor reachability and assembly-manager line of sight."""
        response = pm_skill_srv.CheckFrameMeasurable.Response()
        try:
            self.assembly_scene_analyzer.wait_for_initial_scene_update()

            if not self.assembly_scene_analyzer.is_frame_from_scene(request.frame_name):
                raise PmRobotError(f"Frame '{request.frame_name}' is not from the scene")

            # ------------------------
            # Move request
            # ------------------------
            move_request = MoveToFrame.Request()
            move_request.target_frame = request.frame_name
            move_request.execute_movement = False

            if not move_client.wait_for_service(timeout_sec=1.0):
                raise PmRobotError(f"Service '{move_client.srv_name}' not available")

            move_response: MoveToFrame.Response = move_client.call(move_request)

            if move_response is None:
                raise PmRobotError(f"Service '{move_client.srv_name}' returned no response")
            if not move_response.success:
                raise PmRobotError(
                    f"Planning measurement pose for frame '{request.frame_name}' failed: "
                    f'{move_response.message}')

            # ------------------------
            # Line of sight service
            # ------------------------
            if not self.client_check_line_of_sight.wait_for_service(timeout_sec=1.0):
                raise PmRobotError(
                    f"Service '{self.client_check_line_of_sight.srv_name}' not available"
                )

            world_pose_target: TransformStamped = get_transform_for_frame_in_world(
                request.frame_name,
                self.tf_buffer,
                self._node.get_logger()
            )

            # Apply laser offset
            move_response.calculated_endeffector_pose.position.z += offset_m

            line_of_sight_t = multiply_ros_transforms(
                a=inverse_ros_transform(world_pose_target, output_type=Transform),
                b=move_response.calculated_endeffector_pose,
                output_type=Transform
            )

            line_of_sight_request = self.line_of_sight_request(
                request.frame_name, line_of_sight_t, sensor_kind)

            check_response: ami_srv.CheckLineOfSight.Response = (
                self.client_check_line_of_sight.call(line_of_sight_request)
            )

            if check_response is None:
                raise PmRobotError('Assembly manager line-of-sight service returned no response')
            if not check_response.success:
                raise PmRobotError(self._line_of_sight_failure(request.frame_name, check_response))
            response.success = True
            response.message = f"Frame '{request.frame_name}' is reachable with a clear line of sight."

        except (PmRobotError, TfFrameLookupError, ValueError, RuntimeError) as e:
            response.success = False
            response.message = str(e)
            self._node.get_logger().error(response.message)

        return response
    
    def check_frame_mes_bot(
        self,
        request: pm_skill_srv.CheckFrameMeasurable.Request,
        target_tcp_frame:str,
        offset_m: float,
        sensor_kind: str = 'camera',
        ) -> pm_skill_srv.CheckFrameMeasurable.Response:
        """Check bottom-sensor reachability and line of sight at the planned pose."""
        response = pm_skill_srv.CheckFrameMeasurable.Response()
        try:
            self.assembly_scene_analyzer.wait_for_initial_scene_update()

            if not self.assembly_scene_analyzer.is_frame_from_scene(request.frame_name):
                raise PmRobotError(f"Frame '{request.frame_name}' is not from the scene")

            # ------------------------
            # Move request
            # ------------------------
            move_request = MoveToFrame.Request()
            move_request.target_frame = target_tcp_frame
            move_request.execute_movement = False
            move_request.endeffector_frame_override = request.frame_name
            
            if not self.client_move_robot_cam1_to_frame.wait_for_service(timeout_sec=1.0):
                raise PmRobotError(f"Service '{self.client_move_robot_cam1_to_frame.srv_name}' not available")

            move_response: MoveToFrame.Response = self.client_move_robot_cam1_to_frame.call(move_request)

            if move_response is None:
                raise PmRobotError(
                    f"Service '{self.client_move_robot_cam1_to_frame.srv_name}' returned no response")
            if not move_response.success:
                raise PmRobotError(
                    f"Planning measurement pose for frame '{request.frame_name}' failed: "
                    f'{move_response.message}')

            # ------------------------
            # Line of sight service
            # ------------------------
            if not self.client_check_line_of_sight.wait_for_service(timeout_sec=1.0):
                raise PmRobotError(
                    f"Service '{self.client_check_line_of_sight.srv_name}' not available"
                )

            world_tcp_pose: TransformStamped = get_transform_for_frame_in_world(
                target_tcp_frame,
                self.tf_buffer,
                self._node.get_logger()
            )

            world_tcp_pose.transform.translation.z -= offset_m

            relative_transform: TransformStamped = get_transform_for_frame(frame_name=request.frame_name, 
                                                                           parent_frame=PmRobotTcps.TCP_CAMERA_TOP.value,
                                                                           tf_buffer=self.tf_buffer, 
                                                                           logger=self._node.get_logger())

            result_transform = multiply_ros_transforms(move_response.calculated_endeffector_pose, 
                                                       relative_transform, 
                                                       output_type=Transform)

            line_of_sight_t = multiply_ros_transforms(
                a = inverse_ros_transform(result_transform, output_type=Transform),
                b = world_tcp_pose,
                output_type=Transform
            )

            line_of_sight_request = self.line_of_sight_request(
                request.frame_name, line_of_sight_t, sensor_kind)

            check_response: ami_srv.CheckLineOfSight.Response = (
                self.client_check_line_of_sight.call(line_of_sight_request)
            )

            if check_response is None:
                raise PmRobotError('Assembly manager line-of-sight service returned no response')
            if not check_response.success:
                raise PmRobotError(self._line_of_sight_failure(request.frame_name, check_response))
            response.success = True
            response.message = f"Frame '{request.frame_name}' is reachable with a clear line of sight."

        except (PmRobotError, TfFrameLookupError, ValueError, RuntimeError) as e:
            response.success = False
            response.message = str(e)
            self._node.get_logger().error(response.message)

        return response
    
    def set_controller_activation(self, controller_name:str, activate:bool):
        if not self.client_switch_controller.wait_for_service(timeout_sec=1.0):
            raise PmRobotError(f"Service '{self.client_switch_controller.srv_name}' not available")
        
        req = SwitchController.Request()
        if activate:
            req.activate_controllers = [controller_name]
        else:
            req.deactivate_controllers = [controller_name]

        req.strictness = 1

        response:SwitchController.Response = self.client_switch_controller.call(req)

        if not response.ok:
            raise PmRobotError(f"Failed to set controller activation for '{controller_name}' to '{activate}'.")
        
    @staticmethod
    def _transform_to_dict(transform):
        ''' 
        Converts a TransformStamped message to a dictionary format.
        '''
        return {
            'header': {
                'stamp': {
                    'sec': transform.header.stamp.sec,
                    'nanosec': transform.header.stamp.nanosec
                },
                'frame_id': transform.header.frame_id
            },
            'child_frame_id': transform.child_frame_id,
            'transform': {
                'translation': {
                    'x': transform.transform.translation.x,
                    'y': transform.transform.translation.y,
                    'z': transform.transform.translation.z
                },
                'rotation': {
                    'x': transform.transform.rotation.x,
                    'y': transform.transform.rotation.y,
                    'z': transform.transform.rotation.z,
                    'w': transform.transform.rotation.w
                }
            }
        }
    
    def _get_multiplier(self, unit:str)->float:
        """
        Get the multiplier for the unit.
        It should only be used if the initial measurement is in um, which is the case for the laser and confocal measurements.
        
        Args:
            unit (str): Unit of measurement.
        
        Returns:
            float: Multiplier for the unit.
        """
        if unit == "mm":
            return 1e-3
        elif unit == "m":
            return 1e-6
        elif unit == "um":
            return 1.0
        else:
            raise ValueError("Invalid unit used in method")
