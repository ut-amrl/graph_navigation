cmake_minimum_required(VERSION 3.16)
project(graph_navigation)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall)
if("${CMAKE_BUILD_TYPE}" MATCHES "Release")
  add_compile_options(-O2)
  add_definitions(-DNDEBUG)
endif()
add_definitions(-DROS2)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(amrl_msgs REQUIRED)
find_package(foxglove_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Workspace packages (not submodules): amrl_shared_lib (math, util, ros helpers) and config_reader (Lua configs).
find_package(amrl_shared_lib REQUIRED)
find_package(config_reader REQUIRED)
find_package(Lua 5.2 EXACT REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Boost REQUIRED COMPONENTS date_time filesystem iostreams system thread)
find_package(TBB REQUIRED)
find_package(ZLIB REQUIRED)

# LibTorch from the image's pip torch (the cost-map and terrain evaluators use it).
find_package(Python3 REQUIRED COMPONENTS Interpreter)
execute_process(COMMAND ${Python3_EXECUTABLE} -c "import torch; print(torch.utils.cmake_prefix_path)"
                OUTPUT_VARIABLE TORCH_PREFIX OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE TORCH_RESULT)
if(NOT TORCH_RESULT EQUAL 0)
  message(FATAL_ERROR "python3 cannot import torch; build inside the container image")
endif()
list(APPEND CMAKE_PREFIX_PATH ${TORCH_PREFIX})
find_package(Torch REQUIRED)

# libosrm from /opt/osrm (static; its Boost/TBB dependencies are linked below).
find_library(OSRM_LIBRARY osrm HINTS /opt/osrm/lib REQUIRED)
find_path(OSRM_INCLUDE_DIR osrm/osrm.hpp HINTS /opt/osrm/include REQUIRED)

include_directories(src src/third_party ${amrl_shared_lib_INCLUDE_DIRS} ${config_reader_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS} ${LUA_INCLUDE_DIR}
                    ${OSRM_INCLUDE_DIR} ${OSRM_INCLUDE_DIR}/osrm)
add_definitions(-DBOOST_SPIRIT_USE_PHOENIX_V3 -DBOOST_RESULT_OF_USE_DECLTYPE -DBOOST_PHOENIX_STL_TUPLE_H_)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/GraphNavSrv.srv"
  DEPENDENCIES amrl_msgs
)

add_library(shared_library
  src/visualization/visualization.cc
  src/vector_map/vector_map.cc
)
target_link_libraries(shared_library PUBLIC ${amrl_shared_lib_LIBRARIES})
ament_target_dependencies(shared_library PUBLIC rclcpp amrl_msgs geometry_msgs visualization_msgs std_msgs)

add_executable(navigation
  src/navigation/navigation_main.cc
  src/navigation/navigation.cc
  src/navigation/motion_primitives.cc
  src/navigation/ackermann_motion_primitives.cc
  src/navigation/constant_curvature_arcs.cc
  src/navigation/linear_evaluator.cc
  src/navigation/image_tiler.cc
  src/navigation/deep_cost_map_evaluator.cc
  src/navigation/deep_cost_map_evaluator_service.cc
  src/navigation/image_based_evaluator.cc
  src/navigation/carrot_service.cc
  src/navigation/waypoint_planner_service.cc
  src/navigation/terrain_evaluator.cc
  src/navigation/ros2_adapter.cc
  src/navigation/recovery_service.cc
)
target_link_libraries(navigation
  shared_library
  ${TORCH_LIBRARIES}
  ${OpenCV_LIBS}
  ${OSRM_LIBRARY}
  Boost::date_time Boost::filesystem Boost::iostreams Boost::system Boost::thread
  TBB::tbb ZLIB::ZLIB rt
  ${LUA_LIBRARIES}
  glog gflags pthread
)
ament_target_dependencies(navigation
  rclcpp rclcpp_action std_msgs std_srvs sensor_msgs geometry_msgs nav_msgs visualization_msgs
  amrl_msgs foxglove_msgs ament_index_cpp cv_bridge tf2 tf2_ros
)
# pip torch and libosrm's dependencies live outside the default library path.
set_target_properties(navigation PROPERTIES INSTALL_RPATH "${TORCH_PREFIX}/../../lib;$ORIGIN/../"
                      INSTALL_RPATH_USE_LINK_PATH TRUE)

# The typesupport library of this package's own interfaces, if navigation ever uses them.
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

install(TARGETS navigation DESTINATION lib/${PROJECT_NAME})
install(TARGETS shared_library ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

# osrm_maps (-> memo_ws/data/osrm, scripts/download_osm_texas.sh) is symlinked next to the configs, which name
# their OSRM data relative to share/graph_navigation.
install(CODE "
  if(EXISTS \"${CMAKE_SOURCE_DIR}/osrm_maps\")
    execute_process(COMMAND ln -sfn \"${CMAKE_SOURCE_DIR}/osrm_maps\" \"\${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/osrm_maps\")
  endif()")

if(BUILD_TESTING)
  enable_testing()
  add_executable(carrot_service_test test/carrot_service_test.cc src/navigation/carrot_service.cc)
  ament_target_dependencies(carrot_service_test rclcpp amrl_msgs nav_msgs)
  target_link_libraries(carrot_service_test ${amrl_shared_lib_LIBRARIES} ${OpenCV_LIBS} gflags glog pthread)
  add_test(NAME carrot_service_test COMMAND carrot_service_test)
  set_tests_properties(carrot_service_test PROPERTIES TIMEOUT 20)
  add_executable(waypoint_plan_test test/waypoint_plan_test.cc)
  add_test(NAME waypoint_plan_test COMMAND waypoint_plan_test)
  add_executable(polyline_tracking_test test/polyline_tracking_test.cc)
  add_test(NAME polyline_tracking_test COMMAND polyline_tracking_test)
  add_executable(linear_evaluator_test test/linear_evaluator_test.cc
                 src/navigation/linear_evaluator.cc
                 src/navigation/ackermann_motion_primitives.cc
                 src/navigation/constant_curvature_arcs.cc
                 src/navigation/motion_primitives.cc)
  target_link_libraries(linear_evaluator_test ${OpenCV_LIBS} ${LUA_LIBRARIES} gflags glog pthread)
  add_test(NAME linear_evaluator_test COMMAND linear_evaluator_test
           "${CMAKE_CURRENT_SOURCE_DIR}/config/navigation_spot.lua")
  add_executable(waypoint_planner_service_test test/waypoint_planner_service_test.cc
                 src/navigation/waypoint_planner_service.cc)
  ament_target_dependencies(waypoint_planner_service_test rclcpp rclcpp_action amrl_msgs)
  add_test(NAME waypoint_planner_service_test COMMAND waypoint_planner_service_test)
  set_tests_properties(waypoint_planner_service_test PROPERTIES TIMEOUT 15)
endif()

ament_package()
