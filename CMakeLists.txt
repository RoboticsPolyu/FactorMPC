cmake_minimum_required(VERSION 3.16)
project(factor_mpc_ctrl)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(GTSAM REQUIRED)
set(deps_ros rclcpp std_msgs sensor_msgs geometry_msgs nav_msgs mavros_msgs)
foreach(dep IN LISTS deps_ros)
  find_package(${dep} REQUIRED)
endforeach()
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PositionCommand.msg" "msg/TakeoffLand.msg" "msg/Px4ctrlDebug.msg"
  DEPENDENCIES geometry_msgs std_msgs)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
# Ubuntu's GTSAM exports bare -lccolamd. Avoid picking up an older
# /usr/local installation when the distro runtime uses SuiteSparse 7.
find_library(DISTRO_CCOLAMD NAMES libccolamd.so.3 PATHS /usr/lib/${CMAKE_LIBRARY_ARCHITECTURE} NO_DEFAULT_PATH)
if(DISTRO_CCOLAMD)
  get_target_property(deps gtsam INTERFACE_LINK_LIBRARIES)
  list(TRANSFORM deps REPLACE "^ccolamd$" "${DISTRO_CCOLAMD}")
  set_property(TARGET gtsam PROPERTY INTERFACE_LINK_LIBRARIES "${deps}")
endif()

add_executable(controller app/FactorMPC_node.cpp src/controller.cpp src/input.cpp
  src/PX4CtrlFSM.cpp src/PX4CtrlParam.cpp src/lqr_terminal_weight.cpp
  src/terminal_thrust_gyro_setpoint_mpc.cpp)
target_compile_features(controller PRIVATE cxx_std_17)
target_include_directories(controller PRIVATE include)
ament_target_dependencies(controller ${deps_ros})
target_link_libraries(controller gtsam "${typesupport}")
install(TARGETS controller DESTINATION lib/${PROJECT_NAME})
install(FILES config/factor_mpc.yaml DESTINATION share/${PROJECT_NAME}/config)
install(FILES launch/factor_mpc.launch.py DESTINATION share/${PROJECT_NAME}/launch)
ament_package()
