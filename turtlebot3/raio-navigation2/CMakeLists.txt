cmake_minimum_required(VERSION 3.24)
project(raio_navigation2 LANGUAGES C CXX)
include(FetchContent)

set(native_dir "${CMAKE_CURRENT_SOURCE_DIR}/native")
find_package(Python3 REQUIRED COMPONENTS Interpreter)

function(prepare_nav2 script)
  set(path "${CMAKE_CURRENT_SOURCE_DIR}/cmake/${script}.py")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${path}")
  execute_process(COMMAND "${Python3_EXECUTABLE}" "${path}" ${ARGN} COMMAND_ERROR_IS_FATAL ANY)
endfunction()

FetchContent_Declare(navigation2
  URL https://codeload.github.com/ros-navigation/navigation2/tar.gz/refs/tags/1.3.14
  URL_HASH SHA256=fc2c952ce93629e5d046adef18edacc841556f8bdb92b6c8cd85a9fe8ed8a7a4
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(navigation2)
set(amcl "${navigation2_SOURCE_DIR}/nav2_amcl")
set(navfn "${navigation2_SOURCE_DIR}/nav2_navfn_planner")

# Remove the ROS logging include and the plugin registration from build copies.
# The numerical implementations and original source notices remain intact.
file(READ "${navfn}/src/navfn.cpp" planner)
string(REPLACE "#include \"rclcpp/rclcpp.hpp\""
  "#define RCLCPP_DEBUG(...) ((void)0)" planner "${planner}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/navfn.cpp" "${planner}")
file(READ "${amcl}/src/motion_model/differential_motion_model.cpp" motion)
string(REPLACE "#include <pluginlib/class_list_macros.hpp>" "" motion "${motion}")
string(REPLACE "PLUGINLIB_EXPORT_CLASS(nav2_amcl::DifferentialMotionModel, nav2_amcl::MotionModel)"
  "" motion "${motion}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/motion.cpp" "${motion}")

add_library(raio_nav2 SHARED
  "${native_dir}/bindings.cpp"
  "${CMAKE_CURRENT_BINARY_DIR}/navfn.cpp"
  "${CMAKE_CURRENT_BINARY_DIR}/motion.cpp"
  "${amcl}/src/pf/pf.c"
  "${amcl}/src/pf/pf_kdtree.c"
  "${amcl}/src/pf/pf_pdf.c"
  "${amcl}/src/pf/pf_vector.c"
  "${amcl}/src/pf/eig3.c"
  "${amcl}/src/map/map.c"
  "${amcl}/src/map/map_cspace.cpp"
  "${amcl}/src/sensors/laser/laser.cpp"
  "${amcl}/src/sensors/laser/likelihood_field_model.cpp")
target_compile_features(raio_nav2 PRIVATE cxx_std_17)
target_compile_definitions(raio_nav2 PRIVATE HAVE_DRAND48)
target_include_directories(raio_nav2 PRIVATE "${amcl}/include" "${navfn}/include"
  "${navigation2_SOURCE_DIR}/nav2_core/include")
target_link_libraries(raio_nav2 PRIVATE m)
install(TARGETS raio_nav2 LIBRARY DESTINATION raio_navigation2)
install(FILES "${navigation2_SOURCE_DIR}/LICENSE" LICENSE.LGPL-2.1
  DESTINATION raio_navigation2/licenses)
install(DIRECTORY "${amcl}/include/" "${navfn}/include/"
  DESTINATION raio_navigation2/licenses/headers FILES_MATCHING PATTERN "*.hpp")
install(DIRECTORY "${amcl}/src/pf/" "${amcl}/src/map/" "${amcl}/src/sensors/"
  DESTINATION raio_navigation2/licenses/source
  FILES_MATCHING PATTERN "*.c" PATTERN "*.cpp")
install(FILES "${navfn}/src/navfn.cpp" "${amcl}/src/motion_model/differential_motion_model.cpp"
  "${navigation2_SOURCE_DIR}/nav2_core/include/nav2_core/planner_exceptions.hpp"
  DESTINATION raio_navigation2/licenses/source)

set(costmap "${navigation2_SOURCE_DIR}/nav2_costmap_2d")
set(port_headers "${CMAKE_CURRENT_BINARY_DIR}/portable")
prepare_nav2(prepare_costmap "${costmap}" "${port_headers}")
target_sources(raio_nav2 PRIVATE "${native_dir}/costmap_bindings.cpp" "${costmap}/src/costmap_2d.cpp")
target_include_directories(raio_nav2 PRIVATE "${port_headers}" "${native_dir}"
  "${costmap}/include" "${navigation2_SOURCE_DIR}/nav2_util/include")
install(FILES "${costmap}/src/costmap_2d.cpp" "${costmap}/plugins/inflation_layer.cpp"
  "${costmap}/include/nav2_costmap_2d/costmap_2d.hpp"
  "${costmap}/include/nav2_costmap_2d/cost_values.hpp"
  "${costmap}/include/nav2_costmap_2d/inflation_layer.hpp"
  "${navigation2_SOURCE_DIR}/nav2_util/include/nav2_util/occ_grid_values.hpp"
  DESTINATION raio_navigation2/licenses/source/costmap)

set(smoother_source "${navigation2_SOURCE_DIR}/nav2_velocity_smoother/src/velocity_smoother.cpp")
prepare_nav2(prepare_smoother "${smoother_source}" "${port_headers}/smoother_upstream.inc")
target_sources(raio_nav2 PRIVATE "${native_dir}/smoother_bindings.cpp")
install(FILES "${smoother_source}" DESTINATION raio_navigation2/licenses/source/smoother)

prepare_nav2(prepare_observation_layers "${navigation2_SOURCE_DIR}" "${port_headers}")
target_sources(raio_nav2 PRIVATE "${native_dir}/observation_bindings.cpp"
  "${port_headers}/voxel_grid.cpp" "${port_headers}/layered_costmap.cpp")
install(FILES "${costmap}/plugins/obstacle_layer.cpp" "${costmap}/plugins/voxel_layer.cpp"
  "${costmap}/src/layered_costmap.cpp" "${costmap}/src/costmap_layer.cpp" "${costmap}/src/footprint.cpp"
  "${costmap}/include/nav2_costmap_2d/layered_costmap.hpp"
  "${costmap}/include/nav2_costmap_2d/costmap_math.hpp"
  "${costmap}/include/nav2_costmap_2d/voxel_layer.hpp"
  "${navigation2_SOURCE_DIR}/nav2_voxel_grid/src/voxel_grid.cpp"
  "${navigation2_SOURCE_DIR}/nav2_voxel_grid/include/nav2_voxel_grid/voxel_grid.hpp"
  DESTINATION raio_navigation2/licenses/source/costmap_observations)
target_sources(raio_nav2 PRIVATE "${costmap}/src/costmap_math.cpp")
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_options(raio_nav2 PRIVATE "LINKER:--no-undefined")
endif()
install(FILES "${costmap}/src/costmap_math.cpp" DESTINATION raio_navigation2/licenses/source/costmap_observations)
install(FILES "${costmap}/plugins/static_layer.cpp" DESTINATION raio_navigation2/licenses/source/costmap_observations)

set(mppi "${navigation2_SOURCE_DIR}/nav2_mppi_controller")
set(mppi_generated "${CMAKE_CURRENT_BINARY_DIR}/mppi")
prepare_nav2(prepare_mppi "${navigation2_SOURCE_DIR}" "${mppi_generated}")
find_package(Threads REQUIRED)
FetchContent_Declare(xtensor_headers
  URL https://codeload.github.com/xtensor-stack/xtensor/tar.gz/refs/tags/0.25.0
  URL_HASH SHA256=32d5d9fd23998c57e746c375a544edf544b74f0a18ad6bc3c38cbba968d5e6c7
  SOURCE_SUBDIR headers-only DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_Declare(xtl_headers
  URL https://codeload.github.com/xtensor-stack/xtl/tar.gz/refs/tags/0.7.5
  URL_HASH SHA256=3286fef5fee5d58f82f7b91375cd449c819848584bae9367893501114d923cbe
  SOURCE_SUBDIR headers-only DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_Declare(xsimd_headers
  URL https://codeload.github.com/xtensor-stack/xsimd/tar.gz/refs/tags/12.1.1
  URL_HASH SHA256=73f94a051278ef3da4533b691d31244d12074d5d71107473a9fd8d7be15f0110
  SOURCE_SUBDIR headers-only DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(xtensor_headers xtl_headers xsimd_headers)
set(collision "${navigation2_SOURCE_DIR}/nav2_collision_monitor")
set(mppi_sources "${native_dir}/mppi_bindings.cpp" "${native_dir}/native_controller.cpp" "${native_dir}/native_navfn.cpp" "${native_dir}/native_collision.cpp"
  "${collision}/src/kinematics.cpp")
foreach(source optimizer noise_generator critic_manager path_handler footprint_collision_checker
    critics/constraint_critic critics/cost_critic critics/goal_critic critics/goal_angle_critic
    critics/path_align_critic critics/path_follow_critic critics/path_angle_critic
    critics/prefer_forward_critic)
  list(APPEND mppi_sources "${mppi_generated}/${source}.cpp")
endforeach()
add_library(raio_mppi SHARED ${mppi_sources})
target_link_libraries(raio_mppi PRIVATE raio_nav2 Threads::Threads)
target_compile_features(raio_mppi PRIVATE cxx_std_17)
target_compile_definitions(raio_mppi PRIVATE XTENSOR_ENABLE_XSIMD XTENSOR_USE_XSIMD)
target_include_directories(raio_mppi PRIVATE "${mppi_generated}" "${port_headers}"
  "${native_dir}" "${costmap}/include" "${navigation2_SOURCE_DIR}/nav2_util/include"
  "${navfn}/include" "${navigation2_SOURCE_DIR}/nav2_core/include"
  "${collision}/include")
target_include_directories(raio_mppi SYSTEM PRIVATE
  "${xtensor_headers_SOURCE_DIR}/include" "${xtl_headers_SOURCE_DIR}/include"
  "${xsimd_headers_SOURCE_DIR}/include")
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  target_compile_options(raio_mppi PRIVATE -O3 -finline-limit=10000000 -ffp-contract=fast
    -ffast-math -mtune=generic -fconcepts)
endif()
option(RAIO_MPPI_AVX2 "Build MPPI with the stock x86 SIMD flags" OFF)
if(RAIO_MPPI_AVX2)
  target_compile_options(raio_mppi PRIVATE -mno-avx512f -msse4.2 -mavx2 -mfma)
endif()
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_options(raio_mppi PRIVATE "LINKER:--no-undefined")
endif()
set_target_properties(raio_mppi PROPERTIES INSTALL_RPATH "$ORIGIN")
install(TARGETS raio_mppi LIBRARY DESTINATION raio_navigation2)
foreach(dependency xtensor xtl xsimd)
  install(FILES "${${dependency}_headers_SOURCE_DIR}/LICENSE"
    DESTINATION raio_navigation2/licenses RENAME "${dependency}.LICENSE")
endforeach()
install(DIRECTORY "${mppi}/include/" "${mppi}/src/"
  DESTINATION raio_navigation2/licenses/source/mppi)
install(FILES "${costmap}/src/footprint_collision_checker.cpp"
  "${costmap}/include/nav2_costmap_2d/footprint_collision_checker.hpp"
  "${navigation2_SOURCE_DIR}/nav2_util/include/nav2_util/line_iterator.hpp"
  DESTINATION raio_navigation2/licenses/source/mppi)

install(FILES "${navfn}/src/navfn_planner.cpp"
  "${navfn}/include/nav2_navfn_planner/navfn_planner.hpp"
  "${navigation2_SOURCE_DIR}/nav2_controller/plugins/simple_goal_checker.cpp"
  "${navigation2_SOURCE_DIR}/nav2_controller/plugins/simple_progress_checker.cpp"
  "${navigation2_SOURCE_DIR}/nav2_util/include/nav2_util/geometry_utils.hpp"
  DESTINATION raio_navigation2/licenses/source/mppi)

install(FILES "${collision}/src/collision_monitor_node.cpp" "${collision}/src/polygon.cpp"
  "${collision}/src/kinematics.cpp"
  "${collision}/include/nav2_collision_monitor/types.hpp"
  "${collision}/include/nav2_collision_monitor/kinematics.hpp"
  DESTINATION raio_navigation2/licenses/source/mppi)

FetchContent_Declare(behaviortree_cpp
  URL https://codeload.github.com/BehaviorTree/BehaviorTree.CPP/tar.gz/refs/tags/4.11.0
  URL_HASH SHA256=90a57a10c31beb95e8c5acc34521fc6bc55ce2c662ddba8cd2d53358b37586e7
  SOURCE_SUBDIR downloaded-only DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(behaviortree_cpp)
set(CMAKE_DISABLE_FIND_PACKAGE_ament_cmake TRUE)
set(BTCPP_BUILD_TOOLS OFF CACHE BOOL "")
set(BTCPP_EXAMPLES OFF CACHE BOOL "")
set(BTCPP_GROOT_INTERFACE OFF CACHE BOOL "")
set(BTCPP_SQLITE_LOGGING OFF CACHE BOOL "")
set(BUILD_TESTING OFF CACHE BOOL "")
add_subdirectory("${behaviortree_cpp_SOURCE_DIR}" "${behaviortree_cpp_BINARY_DIR}" EXCLUDE_FROM_ALL)
set(nav2_bt "${navigation2_SOURCE_DIR}/nav2_behavior_tree")
set(generated_tree "${CMAKE_CURRENT_BINARY_DIR}/native-tree")
prepare_nav2(prepare_tree "${nav2_bt}" "${generated_tree}")
add_library(raio_nav2_bt SHARED "${native_dir}/native_tree.cpp" "${generated_tree}/pipeline_sequence.cpp"
  "${generated_tree}/recovery_node.cpp" "${generated_tree}/round_robin_node.cpp"
  "${generated_tree}/rate_controller.cpp")
target_compile_features(raio_nav2_bt PRIVATE cxx_std_17)
target_link_libraries(raio_nav2_bt PRIVATE behaviortree_cpp)
target_include_directories(raio_nav2_bt PRIVATE "${nav2_bt}/include")
set_target_properties(raio_nav2_bt PROPERTIES INSTALL_RPATH "$ORIGIN")
install(TARGETS raio_nav2_bt behaviortree_cpp LIBRARY DESTINATION raio_navigation2)
install(FILES "${navigation2_SOURCE_DIR}/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml"
  DESTINATION raio_navigation2)
install(FILES "${behaviortree_cpp_SOURCE_DIR}/LICENSE" DESTINATION raio_navigation2/licenses
  RENAME behaviortree_cpp.LICENSE)
install(DIRECTORY "${nav2_bt}/plugins/control/" "${nav2_bt}/plugins/decorator/"
  DESTINATION raio_navigation2/licenses/source/tree FILES_MATCHING PATTERN "*.cpp")

prepare_nav2(prepare_recovery "${navigation2_SOURCE_DIR}" "${mppi_generated}")
target_sources(raio_mppi PRIVATE "${native_dir}/native_recovery.cpp")
install(FILES "${navigation2_SOURCE_DIR}/nav2_behaviors/plugins/spin.cpp"
  "${navigation2_SOURCE_DIR}/nav2_behaviors/plugins/wait.cpp"
  "${navigation2_SOURCE_DIR}/nav2_behaviors/plugins/back_up.cpp"
  "${navigation2_SOURCE_DIR}/nav2_behaviors/include/nav2_behaviors/plugins/drive_on_heading.hpp"
  DESTINATION raio_navigation2/licenses/source/recovery)
