cmake_minimum_required(VERSION 2.8.3)
project(dmp_haptic_guidance)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rosbag
  std_msgs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  tf
  tf2
  urdf
  dmp
  omni_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES gbd vis_plan dmp_client
  CATKIN_DEPENDS roscpp rosbag std_msgs geometry_msgs sensor_msgs visualization_msgs tf tf2 urdf dmp omni_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

# DMP segmentation, client, and visualization libraries
add_library(gbd src/gbd.cpp)
add_dependencies(gbd ${catkin_EXPORTED_TARGETS})
target_link_libraries(gbd ${catkin_LIBRARIES})

add_library(vis_plan src/vis_plan.cpp)
add_dependencies(vis_plan ${catkin_EXPORTED_TARGETS})
target_link_libraries(vis_plan ${catkin_LIBRARIES})

add_library(dmp_client src/dmp_client.cpp)
add_dependencies(dmp_client ${catkin_EXPORTED_TARGETS})
target_link_libraries(dmp_client ${catkin_LIBRARIES})

# Main DMP learning, planning, and haptic wrench publisher node
add_executable(dmp_run src/dmp_run.cpp)
add_dependencies(dmp_run ${catkin_EXPORTED_TARGETS})
target_link_libraries(dmp_run dmp_client gbd vis_plan ${catkin_LIBRARIES})

# Planned trajectory RViz visualizer
add_executable(vis_plan2 src/vis_plan2.cpp)
add_dependencies(vis_plan2 ${catkin_EXPORTED_TARGETS})
target_link_libraries(vis_plan2 ${catkin_LIBRARIES})

# RViz task and shape marker nodes
add_executable(suturing_task src/line.cpp)
target_link_libraries(suturing_task ${catkin_LIBRARIES})

add_executable(line_straight src/line_straight.cpp)
target_link_libraries(line_straight ${catkin_LIBRARIES})

add_executable(circle src/circle.cpp)
target_link_libraries(circle ${catkin_LIBRARIES})

add_executable(square src/square.cpp)
target_link_libraries(square ${catkin_LIBRARIES})

# PHANToM Omni haptic driver with /dmp/wrench feedback (requires OpenHaptics SDK)
find_path(OPENHAPTICS_INCLUDE_DIR NAMES HD/hd.h HL/hl.h HDU/hdu.h)
if(OPENHAPTICS_INCLUDE_DIR)
  include_directories(${OPENHAPTICS_INCLUDE_DIR})
  add_executable(omni_test src/omni_test.cpp)
  add_dependencies(omni_test ${catkin_EXPORTED_TARGETS})
  target_link_libraries(omni_test HD HDU rt ncurses ${catkin_LIBRARIES})
else()
  message(STATUS "OpenHaptics SDK not found; skipping omni_test driver target.")
endif()
