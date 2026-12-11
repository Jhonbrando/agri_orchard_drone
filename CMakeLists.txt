cmake_minimum_required(VERSION 3.8)
project(agri_orchard_drone)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include (FindPkgConfig)
if (PKG_CONFIG_FOUND)
    pkg_check_modules(OGRE OGRE)
    pkg_check_modules(OGRE-Terrain OGRE-Terrain)
endif()

# ---------------------------------------------------------------- dependencias
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(gazebo_plugins REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# ------------------------------------------------ 1. Interfaces (action / msg)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TreeReport.msg"
  "msg/ObstacleAlert.msg"
  "msg/EnvironmentalData.msg"
  "msg/MissionDiagnostics.msg"
  "action/InspectOrchard.action"
  DEPENDENCIES std_msgs geometry_msgs
)

# ------------------------------------- 2. Plugin de Gazebo del dron (C++, src/)
link_directories(${GAZEBO_LIBRARY_DIRS} ${Boost_LIBRARIES} ${PROTOBUF_LIBRARIES} ${OGRE_LIBRARY_DIRS})
include_directories(${Boost_INCLUDE_DIR}
                    ${GAZEBO_INCLUDE_DIRS}
                    ${OGRE_INCLUDE_DIRS}
                    ${OGRE-Terrain_INCLUDE_DIRS}
                    include)

add_library(plugin_drone SHARED
  src/plugin_drone.cpp
  src/plugin_drone_private.cpp
  src/pid_controller.cpp
)
target_compile_features(plugin_drone PUBLIC c_std_99 cxx_std_17)
target_include_directories(plugin_drone PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(plugin_drone
  "rclcpp" "gazebo_ros" "gazebo_plugins" "gazebo_dev"
  "std_msgs" "geometry_msgs" "sensor_msgs" "nav_msgs"
  "tf2" "tf2_ros" "tf2_geometry_msgs"
)
target_compile_definitions(plugin_drone PRIVATE "SJTU_DRONE_BUILDING_LIBRARY")

install(DIRECTORY include/ DESTINATION include)
install(TARGETS plugin_drone
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# --------------------- 3. Libreria Python (src/orchard_lib) y nodos (scripts/)
ament_python_install_package(orchard_lib PACKAGE_DIR src/orchard_lib)

set(PY_NODES
  obstacle_detector
  orchard_inspector_server
  inspect_client
  spawn_drone
  teleop
  teleop_joystick
  open_loop_control
  drone_position_control
  env_sensor_node
  plot_env_map
  diagnostics_node
)
foreach(node ${PY_NODES})
  install(PROGRAMS scripts/${node}.py
    DESTINATION lib/${PROJECT_NAME}
    RENAME ${node})
endforeach()

# ------------------------------------------------------ 4. Recursos instalados
install(DIRECTORY
  urdf
  meshes
  launch
  config
  rviz
  worlds
  models
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_export_include_directories(include)
ament_export_libraries(plugin_drone)
ament_export_targets(export_${PROJECT_NAME})

ament_package()
