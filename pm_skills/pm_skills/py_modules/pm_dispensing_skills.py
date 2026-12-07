import re
import time
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point, Pose
from tf2_ros import ConnectivityException, ExtrapolationException, LookupException

import assembly_manager_interfaces.msg as ami_msg
import pm_moveit_interfaces.srv as pm_moveit_srv
import pm_msgs.msg as pm_msg
import pm_msgs.srv as pm_msg_srv
import pm_opcua_skills_msgs.srv as pm_opcua_srv
import pm_skills_interfaces.msg as pm_skill_msg
import pm_skills_interfaces.srv as pm_skill_srv
import std_msgs.msg as std_msg
from ament_index_python.packages import get_package_share_directory
from assembly_scene_publisher.py_modules.scene_errors import RefFrameNotFoundError
from pm_robot_modules.submodules.pm_dispense_path_generator import DispenseSequenceGenerator
from pm_robot_primitive_skills.py_modules.PmRobotError import PmRobotError
from pm_skills.py_modules.gcode_checker import check_gcode
from pm_skills.py_modules.pm_skill_domain import PmSkillDomain


class PmDispensingSkills(PmSkillDomain):
    # G-code dispensing: axis controller that is switched off while the Windows server
    # moves the axes.
    XYZ_AXIS_CONTROLLER = "pm_robot_xyz_axis_controller"
    # G-code dispensing: safety limit for waiting on ExecuteGCode. Must be longer than the
    # longest allowed gcode_timeout_ms of pm_opcua_skills_controller (1 h), so that node
    # always answers first (it aborts the program itself when its timeout is reached).
    EXECUTE_GCODE_CALL_TIMEOUT_S = 3600.0 + 60.0

    def __init__(self, node) -> None:
        super().__init__(node)
        # Progress of the running G-code program. Written by dispense_gcode_callback,
        # read by gcode_line_callback (another thread).
        self._gcode_running = False
        self._gcode_total_lines = 0

    def dispense_2k_unity_done_callback(self, msg: std_msg.Bool):
        if msg.data:
            self.dispense_2k_unity_done_event.set()

    def dispense_2k_at_path(self, request: pm_msg_srv.DispenseAtPath.Request, response:pm_msg_srv.DispenseAtPath.Response):

        try:
            if not request.sequence_file_path:
                raise PmRobotError("sequence_file_path is empty!")
            disp_gen = DispenseSequenceGenerator()
            disp_gen.load_from_file(request.sequence_file_path)

            self.logger.info(f"Loaded dispense sequence from file '{request.sequence_file_path}'!")
            
            move_request = pm_moveit_srv.MoveToFrame.Request()
            move_request.execute_movement = True
            move_request.target_frame = request.target_frame_disp

            self.pm_robot_utils.set_controller_activation("pm_robot_xyz_axis_controller", activate = True) 

            self.pm_robot_utils.prepare_2k_dispenser(move_request)

            # Keep the dispense height above the frame (along world Z, like the 1K dispensing).
            # Moving the tip exactly onto the frame makes it intersect the component if the
            # component is tilted, so the goal state is in collision and planning fails.
            # The G-code path starts from the resulting joint values, so the gap is kept for the whole path.
            # Raises a PmRobotError if the movement fails
            response_move: pm_moveit_srv.MoveToFrame.Response = self.pm_robot_utils.move_2k_dispenser_to_frame(
                move_request,
                z_offset_m=self.pm_robot_utils.DEFAULT_DISPENSE_HEIGHT * 1e-3)

            start_joints = Point() 
            start_joints.x = response_move.joint_values[0]
            start_joints.y = response_move.joint_values[1]
            start_joints.z = response_move.joint_values[2]

            transform = self.tf_buffer.lookup_transform("world", request.target_frame_disp, rclpy.time.Time())
            
            start_pose = Pose()
            start_pose.position.x = transform.transform.translation.x
            start_pose.position.y = transform.transform.translation.y
            start_pose.position.z = transform.transform.translation.z
            start_pose.orientation = transform.transform.rotation

            g_code = disp_gen.generate_g_code(start_pose=start_pose,
                                            start_joint_values=start_joints)
            
            disp_gen.save_g_code_to_file(start_pose=start_pose,
                                            start_joint_values=start_joints,
                                            file_path=get_package_share_directory("pm_skills") + "/example_g_code")

            if self.pm_robot_utils.get_mode() == self.pm_robot_utils.REAL_MODE:

                self.logger.warn("Switching off controller!")

                self.pm_robot_utils.set_controller_activation("pm_robot_xyz_axis_controller", activate = False) 

                time.sleep(10.0) # wait for controller switch

                self.pm_robot_utils.set_controller_activation("pm_robot_xyz_axis_controller", True) 

                self.logger.warn("Switching on controller!")

            elif self.pm_robot_utils.get_mode() == self.pm_robot_utils.UNITY_MODE:
                self.logger.warn("Unity mode detected!")

                self.logger.warn("Switching off controller!")

                self.pm_robot_utils.set_controller_activation("pm_robot_xyz_axis_controller", activate = False) 

                time.sleep(3.0) # wait for controller switch

                try:
                    # Call the Unity-specific dispensing service. The request carries the
                    # start frame so Unity can attach the adhesive bead to that frame's
                    # parent component. The service only acks that the motion was
                    # accepted/started; completion is signalled later on
                    # '/unity_skills/dispense_2k_done'. Clear the event before calling so we
                    # don't consume a stale signal from a previous run.
                    self.dispense_2k_unity_done_event.clear()
                    unity_request = pm_skill_srv.DispensePathUnity.Request()
                    unity_request.start_frame = request.target_frame_disp
                    unity_response = self.dispense_2k_unity_client.call(unity_request)
                    self.logger.info(f"Unity dispensing service response: success={unity_response.success}, message='{unity_response.message}'")

                    if not unity_response.success:
                        raise PmRobotError(f"Unity dispensing service failed: {unity_response.message}")

                    # Block until Unity reports the dispense motion has finished.
                    self.logger.info("Waiting for Unity to finish the dispense motion...")
                    if not self.dispense_2k_unity_done_event.wait(timeout=600.0):
                        raise PmRobotError("Timed out waiting for Unity dispense completion signal!")
                    self.logger.info("Unity dispense motion finished.")
                finally:
                    # Always re-enable, otherwise every later xyz move fails with
                    # "Controller is not running" (e.g. Unity never sends the done signal).
                    self.pm_robot_utils.set_controller_activation("pm_robot_xyz_axis_controller", True)
                    time.sleep(5.0) # wait for controller switch
            else:
                # only for gazebo
                self._test_gcode(g_code, start_frame=request.target_frame_disp)

            self.logger.info(f"Generated G-code:\n{g_code}")
            response.success = True     

        except (PmRobotError,
            LookupException,
            ConnectivityException,
            ExtrapolationException,
            FileNotFoundError,
            Exception) as e:
            response.success = False
            response.message = f"Error during dispensing at path: {e}"
            self.logger.error(response.message)

        finally:
            
            self.pm_robot_utils.retract_2k_dispenser()

            # success = self.pm_robot_utils.send_xyz_trajectory_goal_relative(0,0,-0.05,time=0.5) # move up after dispensing to be safe
            # if not success:
            #     response.message = response.message + "Failed to move up after dispensing! Please check the robot state!"
            #     self.logger.error(response.message)
            #     response.success = False

        return response

    def _test_gcode(self, g_code: str, start_frame:str):

        def extract_xyzf_from_gcode_meters(gcode: str) -> List[Tuple[float, float, float, float]]:
            """
            Extract X, Y, Z coordinates + speed (F) from G-code and convert to meters.

            Special handling:
                - G30: dip → go to position, then return to previous position

            Returns:
                List of tuples (x, y, z, speed)
                - position in meters
                - speed unchanged
            """

            # Capture G-code + X Y Z + optional F
            pattern = r"(G\d+).*?X([-+]?\d*\.?\d+)\s+Y([-+]?\d*\.?\d+)\s+Z([-+]?\d*\.?\d+)(?:\s+F([-+]?\d*\.?\d+))?"
            
            matches = re.findall(pattern, gcode)

            result = []
            last_point: Optional[Tuple[float, float, float]] = None
            last_speed: float = 0.0

            for cmd, x, y, z, f in matches:
                point = (
                    float(x) * 0.001,
                    float(y) * 0.001,
                    float(z) * 0.001
                )

                speed = float(f) if f else last_speed

                if cmd == "G30":
                    # Move to dip position
                    result.append((point[0], point[1], point[2], speed))

                    # Return to previous position
                    if last_point is not None:
                        result.append((last_point[0], last_point[1], last_point[2], last_speed))

                else:
                    result.append((point[0], point[1], point[2], speed))
                    last_point = point
                    last_speed = speed

            return result
    
        move_off_success = self.pm_robot_utils.move_camera_top_to_frame(frame_name=start_frame,
                                                                        z_offset=0.01)
        
        if not move_off_success:
            raise PmRobotError(f"Failed to move off surface for g-code testing on frame '{start_frame}'")
        
        move_succes = self.pm_robot_utils.move_camera_top_to_frame(frame_name=start_frame)

        if not move_succes:
            raise PmRobotError(f"Failed to move to start frame '{start_frame}' for g-code testing")

        coords = extract_xyzf_from_gcode_meters(g_code)

        for x, y, z, f in coords:
            if f <= 0:
                self.logger.warn(f"Non-positive speed {f} in G-code, using default speed 0.01 m/s")
                f = 10

            # convert mm/s to time
            speed_mm_s = 10 
            time = speed_mm_s/f
            self.logger.info(f"Moving to X:{x}, Y:{y}, Z:{z} from frame '{start_frame}'")
            move_success = self.pm_robot_utils.send_xyz_trajectory_goal_absolut(x, y, z, time=time)
            if not move_success:
                raise PmRobotError(f"Failed to move to X:{x}, Y:{y}, Z:{z} relative to frame '{start_frame}' during g-code testing")

    def dispense_at_frames_callback(self, request: pm_msg_srv.DispenseAtPoints.Request, response:pm_msg_srv.DispenseAtPoints.Response):
        return self._dispense_at_frames(request, response, use_2k_dispenser=False)

    def dispense_2k_at_frames_callback(self, request: pm_msg_srv.DispenseAtPoints.Request, response:pm_msg_srv.DispenseAtPoints.Response):
        return self._dispense_at_frames(request, response, use_2k_dispenser=True)

    def _dispense_at_frames(self, request: pm_msg_srv.DispenseAtPoints.Request,
                            response:pm_msg_srv.DispenseAtPoints.Response,
                            use_2k_dispenser: bool = False):
        """
        Dispenses at all requested frames with either the 1K or the 2K dispenser.

        The sequence is identical for both dispensers (prepare once, dispense at every
        point, retract afterwards). The 2K dispenser has no protection lid, so the
        protection is only handled for the 1K dispenser.
        """
        self.pm_robot_utils.assembly_scene_analyzer.wait_for_initial_scene_update()

        try:
            if len(request.dispense_points) == 0:
                raise PmRobotError("Dispense points list is empty!")

            dispenser_prepared = False

            for dispense_point in request.dispense_points:

                prop = ami_msg.RefFrameProperties()
                prop.glue_pt_frame_properties.dispense_offset_mm = dispense_point.dispense_z_offset_mm
                prop.glue_pt_frame_properties.is_glue_point = True
                prop.glue_pt_frame_properties.time_ms = dispense_point.time_ms
                prop.glue_pt_frame_properties.has_been_placed = True

                dispense_point: pm_msg.DispensePoint
                move_to_frame_request = pm_moveit_srv.MoveToFrame.Request()

                move_to_frame_request.target_frame = dispense_point.frame_name
                move_to_frame_request.execute_movement = True


                if not dispenser_prepared:
                    if use_2k_dispenser:
                        self.pm_robot_utils.prepare_2k_dispenser(move_to_frame_request)
                    else:
                        self.pm_robot_utils.prepare_dispenser(move_to_frame_request)
                    dispenser_prepared = True

                if use_2k_dispenser:
                    self.pm_robot_utils.dispense_2k_at_frame(move_to_frame_request,
                                                    dispense_point.frame_name,
                                                    time_ms=dispense_point.time_ms,
                                                    dispense_z_offset_mm=dispense_point.dispense_z_offset_mm)
                else:
                    self.pm_robot_utils.dispense_at_frame(move_to_frame_request,
                                                    dispense_point.frame_name,
                                                    time=dispense_point.time_ms,
                                                    dispense_z_offset_mm=dispense_point.dispense_z_offset_mm)

                self.pm_robot_utils.set_frame_properties(dispense_point.frame_name, prop)

            if use_2k_dispenser:
                self.pm_robot_utils.retract_2k_dispenser()
            else:
                self.pm_robot_utils.retract_dispenser()
                time.sleep(0.5)
                self.pm_robot_utils.close_protection()

            response.success = True

        except PmRobotError as e:
            self.get_logger().error(f"Error during dispensing at points: {e.message}")
            response.success = False
            response.message = e.message
        return response



    def dispense_at_frames_adv_callback(self, request: pm_skill_srv.DispenseAtPointsAdv.Request, response:pm_skill_srv.DispenseAtPointsAdv.Response):
        return self._dispense_at_frames_adv(request, response, use_2k_dispenser=False)

    def dispense_2k_at_frames_adv_callback(self, request: pm_skill_srv.DispenseAtPointsAdv.Request, response:pm_skill_srv.DispenseAtPointsAdv.Response):
        return self._dispense_at_frames_adv(request, response, use_2k_dispenser=True)

    def _dispense_at_frames_adv(self, request: pm_skill_srv.DispenseAtPointsAdv.Request,
                                response:pm_skill_srv.DispenseAtPointsAdv.Response,
                                use_2k_dispenser: bool = False):
        """
        Dispenses at the given glue point frames, reading dispense time and offset from the
        frame properties of the assembly scene. Uses the 2K dispenser if requested.
        """
        dispense_request = pm_msg_srv.DispenseAtPoints.Request()
        dispense_response = pm_msg_srv.DispenseAtPoints.Response()

        self.pm_robot_utils.assembly_scene_analyzer.wait_for_initial_scene_update()
        try:
            # populate the request
            for dispense_point in request.dispense_points:
                dispense_point_msg = pm_msg.DispensePoint()
                dispense_point_msg.frame_name = dispense_point

                properties = self.pm_robot_utils.assembly_scene_analyzer.get_frame_properties(dispense_point).glue_pt_frame_properties

                if not properties.is_glue_point:
                    raise PmRobotError(f"Frame '{dispense_point}' is not a glue point frame according to the assembly scene analyzer!")

                dispense_point_msg.time_ms = properties.time_ms
                dispense_point_msg.dispense_z_offset_mm = properties.dispense_offset_mm

                if dispense_point_msg.time_ms <= 0:
                    raise PmRobotError(f"Frame '{dispense_point}' has invalid dispense time '{dispense_point_msg.time_ms}' ms. Time must be positive and non-zero!")
            
                if dispense_point_msg.dispense_z_offset_mm <= 0:
                    raise PmRobotError(f"Frame '{dispense_point}' has invalid dispense offset '{dispense_point_msg.dispense_z_offset_mm}' mm. Offset must be positive and non-zero!")

                # THIS IS OPTIONAL DECIDE FOR BEHAVIOUR
                # if properties.has_been_placed:
                #     self._logger.warn(f"Frame '{dispense_point}' has already been marked as placed. Skipping dispensing at this frame to avoid double dispensing!")
                #     continue

                dispense_request.dispense_points.append(dispense_point_msg)

            response_disp = self._dispense_at_frames(dispense_request, dispense_response,
                                                     use_2k_dispenser=use_2k_dispenser)

            response.success = response_disp.success
            response.message = response_disp.message

        except (PmRobotError, RefFrameNotFoundError) as e:
            self.get_logger().error(f"Error during advanced dispensing at points: {e.message}")
            response.success = False
            response.message = str(e)
        return response

    # -------------------------------------------------------------------------------------
    # G-code dispensing: service /pm_skills/dispense_gcode
    #
    #   caller --DispenseGCode--> pm_skills --ExecuteGCode--> pm_opcua_skills_controller
    #                                                          --OPC UA--> Windows interpreter
    #   progress: /pm_opcua_skills_controller/gcode_line --> /pm_skills/dispense_gcode_progress
    # -------------------------------------------------------------------------------------

    def dispense_gcode_callback(self, request: pm_skill_srv.DispenseGCode.Request,
                                response: pm_skill_srv.DispenseGCode.Response):
        """
        Runs a glue G-code program on the real robot.

        Request:  gcode  = the program, one command per line (dialect: gcode_checker.py)
                  use_1k = True -> 1K dispenser, False -> 2K dispenser
        Response: success, message, last_line (line where the program ended)

        The caller must prepare the dispenser first: move it above the start of the
        program, lower it and (1K) open the protection. This skill only runs the program;
        preparing and retracting stay with the caller, as in dispense_2k_at_path.

        Sequence:
          1. Real robot only (Unity and Gazebo have no G-code interpreter).
          2. Format check of the whole program, before anything moves.
          3. Needed services available?
          4. Switch the xyz axis controller off: the Windows server moves the axes now.
          5. ExecuteGCode on pm_opcua_skills_controller; progress is published meanwhile.
          6. Always afterwards: close the glue valve (backup, Windows closes it too) and
             switch the axis controller on again.
        """
        dispenser = '1K' if request.use_1k else '2K'
        response.success = False
        response.last_line = 0
        try:
            # 1. Real robot only.
            if self.pm_robot_utils.get_mode() != self.pm_robot_utils.REAL_MODE:
                raise PmRobotError('G-code dispensing is only available on the real robot')

            # 2. Format check. The cleaned lines are sent, so the line numbers the server
            #    reports match this list (line 1 = lines[0]).
            lines = check_gcode(request.gcode)

            # 3. The OPC UA node and the valve of the selected dispenser must be reachable.
            valve_off_client = (self.pm_robot_utils.client_dips_1k_off if request.use_1k
                                else self.pm_robot_utils.client_dips_2k_off)
            for client in (self.execute_gcode_client, valve_off_client):
                if not client.wait_for_service(timeout_sec=2.0):
                    raise PmRobotError(f"Service '{client.srv_name}' is not available!")

            # 4. Hand the axes over to the Windows server. If this fails, nothing has moved.
            self.logger.info(f'Starting G-code program: {len(lines)} lines, {dispenser} dispenser')
            self.pm_robot_utils.set_controller_activation(self.XYZ_AXIS_CONTROLLER, activate=False)

            # 5. + 6. Run the program; the cleanup runs in every case.
            result = None
            try:
                self._gcode_total_lines = len(lines)
                self._gcode_running = True
                self._publish_gcode_progress(0)
                result = self._call_execute_gcode('\n'.join(lines), request.use_1k)
            finally:
                self._gcode_running = False
                # No answer -> program state unknown -> leave the controller off.
                cleanup_problems = self._gcode_cleanup(valve_off_client,
                                                       reactivate_controller=result is not None)

            if result is None:
                raise PmRobotError('pm_opcua_skills_controller did not answer, the program '
                                   f'state is unknown: {cleanup_problems}')
            response.last_line = result.last_line
            if not result.success:
                raise PmRobotError(f'G-code program failed at line {result.last_line}: '
                                   f'{result.message}'
                                   + (f'; {cleanup_problems}' if cleanup_problems else ''))
            if cleanup_problems:
                raise PmRobotError(f'G-code program finished, but: {cleanup_problems}')

            self._publish_gcode_progress(len(lines))
            response.success = True
            response.message = (f'G-code program finished ({len(lines)} lines, '
                                f'{dispenser} dispenser)')
            self.logger.info(response.message)

        # PmRobotError, GCodeFormatError, and anything unexpected: an exception must not
        # leave this callback, it would stop the whole pm_skills node.
        except Exception as e:
            response.success = False
            response.message = str(e)
            self.logger.error(f'G-code dispensing failed: {response.message}')
        return response

    def _call_execute_gcode(self, program: str, use_1k: bool):
        """
        Calls ExecuteGCode on pm_opcua_skills_controller and waits for the answer, which
        comes when the program has ended.

        Returns the response, or None if the node did not answer within
        EXECUTE_GCODE_CALL_TIMEOUT_S (node crashed or hangs).
        """
        gcode_request = pm_opcua_srv.ExecuteGCode.Request()
        gcode_request.gcode = program
        gcode_request.use_1k = use_1k
        # call_async + own deadline instead of call(): call() would wait forever if the
        # node died during the program.
        future = self.execute_gcode_client.call_async(gcode_request)
        deadline = time.monotonic() + self.EXECUTE_GCODE_CALL_TIMEOUT_S
        while not future.done():
            if time.monotonic() > deadline:
                self.execute_gcode_client.remove_pending_request(future)
                return None
            time.sleep(0.1)
        return future.result()

    def _gcode_cleanup(self, valve_off_client, reactivate_controller: bool) -> str:
        """
        Runs after every G-code program, also after errors. Every step is tried, even if
        an earlier one failed.

        Returns '' if all went well, otherwise what went wrong.
        """
        problems = []

        # Backup only: the Windows server closes the valve itself at every end of a program.
        try:
            valve_response = valve_off_client.call(pm_msg_srv.EmptyWithSuccess.Request())
            if not valve_response.success:
                problems.append(f"closing the glue valve failed ('{valve_off_client.srv_name}')")
        except Exception as e:
            problems.append(f'closing the glue valve failed: {e}')

        if reactivate_controller:
            try:
                self.pm_robot_utils.set_controller_activation(self.XYZ_AXIS_CONTROLLER,
                                                              activate=True)
            except Exception as e:
                problems.append(f'switching {self.XYZ_AXIS_CONTROLLER} on again failed: {e}')
        else:
            # The Windows server may still be moving the axes: ROS must not take them back.
            problems.append(f'{self.XYZ_AXIS_CONTROLLER} was left OFF on purpose; check the '
                            'machine, then switch it on again')

        for problem in problems:
            self.logger.error(problem)
        return '; '.join(problems)

    def gcode_line_callback(self, msg: std_msg.UInt32):
        """
        Topic /pm_opcua_skills_controller/gcode_line: the line the Windows server is
        executing. Turned into the progress topic while a program runs.
        """
        if self._gcode_running:
            self._publish_gcode_progress(msg.data)

    def _publish_gcode_progress(self, line: int):
        """Publishes line X of N and the percentage (working on line 5 of 10 = 50 %)."""
        total = self._gcode_total_lines
        msg = pm_skill_msg.DispenseGCodeProgress()
        msg.current_line = min(int(line), total)
        msg.total_lines = total
        msg.progress_percent = 100.0 * msg.current_line / total if total > 0 else 0.0
        self.dispense_gcode_progress_pub.publish(msg)

