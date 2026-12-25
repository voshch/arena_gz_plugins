cmake_minimum_required(VERSION 3.14)
project(arena_gz_plugins)

find_package(ament_cmake REQUIRED)

find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)

# Pose3d / Quaterniond
find_package(gz_math_vendor REQUIRED)
find_package(gz-math REQUIRED)

# gz-common graphics (skin skeleton + idle clip for per-bone actor driving)
find_package(gz_common_vendor REQUIRED)
find_package(gz-common REQUIRED COMPONENTS graphics)

# sdformat (sdf::Root / sdf::Actor, for runtime actor creation)
find_package(sdformat_vendor REQUIRED)
find_package(sdformat REQUIRED)

# ViewportCamera GUI plugin, on the Qt gz-gui links
find_package(gz_gui_vendor REQUIRED)
find_package(gz-gui REQUIRED)
find_package(gz_rendering_vendor REQUIRED)
find_package(gz-rendering REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Core Quick)

# ROS 2
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(arena_people_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(viewport_control_msgs REQUIRED)
find_package(viewport_cutaway REQUIRED)

add_library(PedSkeletonPlugin SHARED
  src/PedSkeletonPlugin.cc
)
target_include_directories(PedSkeletonPlugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(PedSkeletonPlugin PUBLIC
  gz-sim::gz-sim
  gz-math::gz-math
  gz-common::graphics
  sdformat::sdformat
  rclcpp::rclcpp
  ${arena_people_msgs_TARGETS}
)

# components::BoneTransforms comes from the gz-sim overlay (arena feature gazebo update)
include(CheckCXXSourceCompiles)
set(CMAKE_REQUIRED_LIBRARIES gz-sim::gz-sim)
check_cxx_source_compiles("
#include <gz/sim/components/Actor.hh>
int main() { gz::sim::components::BoneTransforms bones; return 0; }
" GZ_SIM_HAS_BONE_TRANSFORMS)
unset(CMAKE_REQUIRED_LIBRARIES)
if(GZ_SIM_HAS_BONE_TRANSFORMS)
  target_compile_definitions(PedSkeletonPlugin PRIVATE ARENA_GZ_BONE_TRANSFORMS)
else()
  message(WARNING "gz-sim has no BoneTransforms component, PedSkeletonPlugin "
    "scrubs actor clips only. `arena feature gazebo update` builds the overlay.")
endif()

install(TARGETS PedSkeletonPlugin
  LIBRARY DESTINATION lib
)

add_library(ArticulatedDrive SHARED
  src/ArticulatedDrive.cc
)
target_include_directories(ArticulatedDrive PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(ArticulatedDrive PUBLIC
  gz-sim::gz-sim
)
install(TARGETS ArticulatedDrive
  LIBRARY DESTINATION lib
)

add_library(CarryWeld SHARED
  src/CarryWeld.cc
)
target_include_directories(CarryWeld PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(CarryWeld PUBLIC
  gz-sim::gz-sim
  gz-math::gz-math
  sdformat::sdformat
)
install(TARGETS CarryWeld
  LIBRARY DESTINATION lib
)

add_library(RobotTeleport SHARED
  src/RobotTeleport.cc
)
target_include_directories(RobotTeleport PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(RobotTeleport PUBLIC
  gz-sim::gz-sim
  gz-math::gz-math
  sdformat::sdformat
)
install(TARGETS RobotTeleport
  LIBRARY DESTINATION lib
)

add_library(ObjectPoses SHARED
  src/ObjectPoses.cc
)
target_include_directories(ObjectPoses PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(ObjectPoses PUBLIC
  gz-sim::gz-sim
  gz-math::gz-math
  rclcpp::rclcpp
  ${tf2_msgs_TARGETS}
)
install(TARGETS ObjectPoses
  LIBRARY DESTINATION lib
)

add_library(RenderPoses SHARED
  src/RenderPoses.cc
)
target_include_directories(RenderPoses PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(RenderPoses PUBLIC
  gz-sim::gz-sim
  gz-math::gz-math
  rclcpp::rclcpp
  ${tf2_msgs_TARGETS}
  ${builtin_interfaces_TARGETS}
)
install(TARGETS RenderPoses
  LIBRARY DESTINATION lib
)

add_executable(render_restamp
  src/render_restamp.cc
)
target_include_directories(render_restamp PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(render_restamp
  rclcpp::rclcpp
  ${builtin_interfaces_TARGETS}
)
install(TARGETS render_restamp
  DESTINATION lib/${PROJECT_NAME}
)

add_library(ClockPublisher SHARED
  src/ClockPublisher.cc
)
target_include_directories(ClockPublisher PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(ClockPublisher PUBLIC
  gz-sim::gz-sim
  rclcpp::rclcpp
  ${rosgraph_msgs_TARGETS}
)
install(TARGETS ClockPublisher
  LIBRARY DESTINATION lib
)

# GUI plugin: moc the Q_OBJECT header explicitly so its meta-object, vtable and
# typeinfo are emitted (gz dlopens the plugin and resolves its typeinfo); qrc embeds
# the card QML.
qt6_wrap_cpp(VIEWPORT_CAMERA_MOC include/arena_gz_plugins/ViewportCamera.hh)
qt6_add_resources(VIEWPORT_CAMERA_RCC src/ViewportCamera.qrc)
add_library(ViewportCamera SHARED
  src/ViewportCamera.cc
  ${VIEWPORT_CAMERA_MOC}
  ${VIEWPORT_CAMERA_RCC}
)
target_include_directories(ViewportCamera PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(ViewportCamera PUBLIC
  gz-sim::gz-sim
  gz-gui::gz-gui
  gz-rendering::gz-rendering
  gz-math::gz-math
  sdformat::sdformat
  Qt6::Core
  Qt6::Quick
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${builtin_interfaces_TARGETS}
  ${viewport_control_msgs_TARGETS}
  viewport_cutaway::viewport_cutaway
)
install(TARGETS ViewportCamera
  LIBRARY DESTINATION lib
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_gtest(test_clock_gate test/test_clock_gate.cc)
  target_include_directories(test_clock_gate PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_add_gtest(test_render_barrier test/test_render_barrier.cc)
  target_include_directories(test_render_barrier PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_add_gtest(test_render_restamp test/test_render_restamp.cc)
  target_include_directories(test_render_restamp PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_render_restamp
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
  )
  ament_add_ros_isolated_gtest(test_clock_publisher test/test_clock_publisher.cc
    ENV
      GZ_PARTITION=arena_gz_plugins_test
      GZ_SIM_SYSTEM_PLUGIN_PATH=$<TARGET_FILE_DIR:ClockPublisher>
  )
  add_dependencies(test_clock_publisher ClockPublisher)
  target_link_libraries(test_clock_publisher
    gz-sim::gz-sim
    rclcpp::rclcpp
    ${rosgraph_msgs_TARGETS}
  )
  ament_add_ros_isolated_gtest(test_object_poses test/test_object_poses.cc
    ENV
      GZ_PARTITION=arena_gz_plugins_object_poses_test
      GZ_SIM_SYSTEM_PLUGIN_PATH=$<TARGET_FILE_DIR:ObjectPoses>
  )
  add_dependencies(test_object_poses ObjectPoses)
  target_link_libraries(test_object_poses
    gz-sim::gz-sim
    rclcpp::rclcpp
    ${tf2_msgs_TARGETS}
  )
endif()

ament_package()
