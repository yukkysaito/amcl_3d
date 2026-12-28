cmake_minimum_required(VERSION 3.14)
project(amcl_3d_mapping VERSION 0.1.0 LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Eigen3 REQUIRED)
find_package(OpenMP)

# Optional CUDA backend of the scan registration, as amcl_3d_core's.
option(AMCL3D_USE_CUDA "Build the CUDA backend" OFF)
if(AMCL3D_USE_CUDA)
  if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    if(CMAKE_VERSION VERSION_LESS 3.24)
      message(FATAL_ERROR "Set CMAKE_CUDA_ARCHITECTURES (e.g. 86) or use CMake >= 3.24")
    endif()
    set(CMAKE_CUDA_ARCHITECTURES native)  # the GPU of the build machine
  endif()
  enable_language(CUDA)
  find_package(CUDAToolkit REQUIRED)
endif()

# amcl_3d_core: the installed package (colcon), or else the one next to this package, built with
# it (a standalone build, with or without ROS in the environment).
find_package(ament_cmake QUIET)
find_package(amcl_3d_core QUIET)
if(NOT amcl_3d_core_FOUND)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../amcl_3d_core ${CMAKE_CURRENT_BINARY_DIR}/amcl_3d_core)
endif()

# The library: plain C++ (Eigen and amcl_3d_core); ROS is not required.
add_library(${PROJECT_NAME} SHARED
  src/lidar_odometry.cpp
  src/loop_closure.cpp
  src/map_change.cpp
  src/map_database.cpp
  src/map_matching.cpp
  src/map_quality.cpp
  src/pose_graph.cpp
  src/scan_registration.cpp
  src/submap_alignment.cpp
  src/submap_optimization.cpp
  src/submap_store.cpp
  src/tile_map.cpp
  src/voxel_moments_map.cpp
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_options(${PROJECT_NAME} PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-Wall -Wextra -Wpedantic>)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
if(AMCL3D_USE_CUDA)
  target_sources(${PROJECT_NAME} PRIVATE src/cuda/device_registration.cu)
  target_compile_options(${PROJECT_NAME} PRIVATE
    $<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=-Wall,-Wextra>)
  target_link_libraries(${PROJECT_NAME} PRIVATE CUDA::cudart)
else()
  target_sources(${PROJECT_NAME} PRIVATE src/cuda/device_registration_stub.cpp)
endif()
target_link_libraries(${PROJECT_NAME} PUBLIC amcl_3d_core::amcl_3d_core Eigen3::Eigen)
if(OpenMP_CXX_FOUND)
  target_link_libraries(${PROJECT_NAME} PRIVATE OpenMP::OpenMP_CXX)
else()
  target_compile_options(${PROJECT_NAME} PRIVATE -Wno-unknown-pragmas)
endif()

# The tools on Autoware bags and KITTI (amcl_3d_core's dataset readers)
option(AMCL3D_BUILD_TOOLS "Build the mapping tools" ON)
if(AMCL3D_BUILD_TOOLS)
  add_executable(autoware_mapping tools/autoware_mapping.cpp)
  add_executable(autoware_map_optimization tools/autoware_map_optimization.cpp tools/scan_reader.cpp
    tools/geoid.cpp)
  add_executable(autoware_map_database tools/autoware_map_database.cpp tools/scan_reader.cpp
    tools/geoid.cpp)
  add_executable(kitti_mapping tools/kitti_mapping.cpp)
  add_executable(map_quality tools/map_quality.cpp)
  add_executable(newer_college_mapping tools/newer_college_mapping.cpp)
  foreach(tool autoware_mapping autoware_map_optimization autoware_map_database kitti_mapping
      map_quality newer_college_mapping)
    target_link_libraries(${tool} ${PROJECT_NAME} amcl_3d_core::amcl_3d_datasets)
  endforeach()
  # Optional: the geoid models of GNSS heights (height=geoid)
  find_path(GEOGRAPHICLIB_INCLUDE_DIR GeographicLib/Geoid.hpp)
  find_library(GEOGRAPHICLIB_LIBRARY NAMES GeographicLib Geographic)
  if(GEOGRAPHICLIB_INCLUDE_DIR AND GEOGRAPHICLIB_LIBRARY)
    message(STATUS "amcl_3d_mapping: GeographicLib found, the tools take height=geoid")
    foreach(tool autoware_map_optimization autoware_map_database)
      target_compile_definitions(${tool} PRIVATE AMCL3D_HAS_GEOGRAPHICLIB)
      target_include_directories(${tool} PRIVATE ${GEOGRAPHICLIB_INCLUDE_DIR})
      target_link_libraries(${tool} ${GEOGRAPHICLIB_LIBRARY})
    endforeach()
  endif()
endif()

if(ament_cmake_FOUND)
  install(DIRECTORY include/ DESTINATION include)
  install(TARGETS ${PROJECT_NAME}
    EXPORT ${PROJECT_NAME}Targets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
  if(AMCL3D_BUILD_TOOLS)
    install(TARGETS autoware_mapping autoware_map_optimization autoware_map_database kitti_mapping
      map_quality newer_college_mapping DESTINATION lib/${PROJECT_NAME})
    install(PROGRAMS tools/autoware_dense_scans.py tools/extract_newer_college.py
      tools/newer_college_errors.py DESTINATION lib/${PROJECT_NAME})
  endif()
  ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
  ament_export_dependencies(Eigen3 amcl_3d_core)

  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    # the database tests add drives of synthetic scans: about 50 s here, 2-3 times that on CI
    ament_add_gtest(test_${PROJECT_NAME} test/test_mapping.cpp TIMEOUT 300)
    target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME})
    if(AMCL3D_USE_CUDA)
      target_compile_definitions(test_${PROJECT_NAME} PRIVATE AMCL3D_TEST_WITH_CUDA)
    endif()
  endif()
  ament_package()
else()
  # Standalone build (no ROS): the library, its tools and its tests.
  option(BUILD_TESTING "Build tests" ON)
  if(BUILD_TESTING)
    find_package(GTest REQUIRED)
    enable_testing()
    add_executable(test_${PROJECT_NAME} test/test_mapping.cpp)
    target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME} GTest::gtest_main)
    if(AMCL3D_USE_CUDA)
      target_compile_definitions(test_${PROJECT_NAME} PRIVATE AMCL3D_TEST_WITH_CUDA)
    endif()
    add_test(NAME test_${PROJECT_NAME} COMMAND test_${PROJECT_NAME})
  endif()
endif()
