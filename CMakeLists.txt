cmake_minimum_required(VERSION 3.5)
project(my_bot)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY config description launch models worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  my_bot/nodes/mission_manager/MissionManagerNode.py
  my_bot/nodes/route_manager/RouteManagerServer.py
  my_bot/nodes/turn_detection/TurnDetectorNode.py
  my_bot/nodes/signal_manager/SignalManagerNode.py
  my_bot/nodes/HMIBridgeNode.py
  my_bot/nodes/WaypointTaskNode.py
  my_bot/nodes/WalkingPeopleNode.py
  my_bot/nodes/CartModeNode.py
  my_bot/nodes/mode_manager/infrastructure/ModeManagerNode.py
  my_bot/nodes/CouplerNode.py
  my_bot/nodes/SimCouplerHardwareNode.py
  my_bot/nodes/PlanVizNode.py
  my_bot/nodes/PoseSaverNode.py
  DESTINATION lib/${PROJECT_NAME}
)

# Packages naast de scripts in lib/my_bot (import: from mission_manager import ...)
install(
  DIRECTORY my_bot/nodes/mission_manager my_bot/nodes/route_manager my_bot/nodes/turn_detection
    my_bot/nodes/signal_manager my_bot/nodes/hmi_bridge my_bot/nodes/mode_manager my_bot/actions
    my_bot/cart_mode my_bot/coupler
  DESTINATION lib/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

ament_package()
