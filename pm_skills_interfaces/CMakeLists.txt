cmake_minimum_required(VERSION 3.8)
project(pm_skills_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pm_vision_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BoolStamped.msg"
  "msg/Float64Stamped.msg"
  "msg/DispenseGCodeProgress.msg"
  "srv/ConfocalLaser.srv"
  "srv/DispenseAdhesive.srv"
  "srv/ExecuteVision.srv"
  "srv/VacuumGripper.srv"
  "srv/GripComponent.srv"
  "srv/CheckComponentGrippable.srv"
  "srv/AlignComponentToGripper.srv"
  "srv/CheckGripperIsAlignable.srv"
  "srv/PlaceComponent.srv"
  "srv/MeasureFrameVision.srv"
  "srv/MeasureFrameLaser.srv"
  "srv/CorrectFrameVision.srv"
  "srv/CorrectFrameLaser.srv"
  "srv/IterativeGonioAlign.srv"
  "srv/IterativeAlignComponentToGripper.srv"
  "srv/IterativeAlignAssemblyComponentToTarget.srv"
  "srv/CheckFrameMeasurable.srv"
  "srv/DispenseAtPointsAdv.srv"
  "srv/ForceScan.srv"
  "srv/EdgeScan.srv"
  "srv/AssessHexapodCalibration.srv"
  "srv/DispensePathUnity.srv"
  "srv/DispenseGCode.srv"
  "action/EmptyCalibration.action"
  "action/SmarpodCalibration.action"
  "action/SmarpodBallRepeatability.action"
  "action/HexapodRepeatability.action"
  "action/TestHexapodCalibration.action"
  "action/CorrectFrameLineScan.action"
  "action/RectSpiralSearch.action"
  DEPENDENCIES geometry_msgs pm_vision_interfaces std_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
