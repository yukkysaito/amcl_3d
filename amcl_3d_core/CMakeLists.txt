cmake_minimum_required(VERSION 3.14)
project(amcl_3d_core VERSION 0.1.0 LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common kdtree)
find_package(OpenMP)

# Optional CUDA backend of the likelihood (CudaDistanceFieldMap). Without it, a stub reports the
# missing backend at run time, so users need no #ifdef.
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

# The library itself is plain C++ (Eigen + PCL); ROS is not required.
add_library(${PROJECT_NAME} SHARED
  src/pose_sampler/gaussian_pose_sampler.cpp
  src/pose_sampler/ground_pose_sampler.cpp
  src/pose_sampler/mixture_pose_sampler.cpp
  src/global_search/branch_and_bound_search.cpp
  src/global_search/gravity_attitude.cpp
  src/global_search/multi_resolution_voxel_map.cpp
  src/global_search/search_relocalization.cpp
  src/localizer.cpp
  src/map/cuda_distance_field_map.cpp
  src/map/distance_field_map.cpp
  src/map/gaussian_voxel_map.cpp
  src/map/kdtree_map.cpp
  src/map/map_factory.cpp
  src/map/point_cloud_map.cpp
  src/math.cpp
  src/measurement_model/point_cloud_measurement_model.cpp
  src/measurement_model/pose_measurement_model.cpp
  src/motion_model/motion_model_factory.cpp
  src/motion_model/twist_motion_model.cpp
  src/motion_model/vehicle_motion_model.cpp
  src/particle_clustering.cpp
  src/particle_filter.cpp
  src/particle_set.cpp
  src/pcd_io.cpp
  src/point_cloud_likelihood/likelihood_field.cpp
  src/point_cloud_likelihood/ndt_likelihood.cpp
  src/point_cloud_likelihood/ndt_lookup.cpp
  src/point_cloud_likelihood/point_cloud_likelihood.cpp
  src/point_cloud_likelihood/point_cloud_likelihood_factory.cpp
  src/random.cpp
  src/resampler/kld_resampler.cpp
  src/resampler/systematic_resampler.cpp
  src/scan_deskew.cpp
  src/scan_constraints.cpp
  src/scan_filter.cpp
  src/transition_prior.cpp
  src/velocity_estimator.cpp
  src/update/measurement_update.cpp
  src/update/move_kernel.cpp
  src/update/tempered_smc_update.cpp
  src/update/update_factory.cpp
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_options(${PROJECT_NAME} PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-Wall -Wextra -Wpedantic>)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)
target_include_directories(${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
if(AMCL3D_USE_CUDA)
  target_sources(${PROJECT_NAME} PRIVATE
    src/map/cuda/device_distance_field.cu src/map/cuda/device_ndt.cu)
  target_compile_options(${PROJECT_NAME} PRIVATE
    $<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=-Wall,-Wextra>)
  target_link_libraries(${PROJECT_NAME} PRIVATE CUDA::cudart)
else()
  target_sources(${PROJECT_NAME} PRIVATE
    src/map/cuda/device_distance_field_stub.cpp src/map/cuda/device_ndt_stub.cpp)
endif()
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen ${PCL_LIBRARIES})
if(OpenMP_CXX_FOUND)
  target_link_libraries(${PROJECT_NAME} PRIVATE OpenMP::OpenMP_CXX)
else()
  target_compile_options(${PROJECT_NAME} PRIVATE -Wno-unknown-pragmas)
endif()

# Evaluation on public datasets (no extra dependency)
option(AMCL3D_BUILD_TOOLS "Build evaluation tools" ON)
if(AMCL3D_BUILD_TOOLS)
  # The readers of the datasets (KITTI, and Autoware bags as extract_autoware_dataset.py writes
  # them), also for amcl_3d_mapping's tools.
  add_library(amcl_3d_datasets STATIC tools/autoware_dataset.cpp tools/kitti_dataset.cpp)
  add_library(${PROJECT_NAME}::amcl_3d_datasets ALIAS amcl_3d_datasets)
  set_target_properties(amcl_3d_datasets PROPERTIES POSITION_INDEPENDENT_CODE ON)
  target_include_directories(amcl_3d_datasets PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/tools>
    $<INSTALL_INTERFACE:include/amcl_3d_datasets>
  )
  target_link_libraries(amcl_3d_datasets PUBLIC ${PROJECT_NAME})
  add_executable(kitti_evaluation tools/kitti_evaluation.cpp)
  add_executable(autoware_evaluation tools/autoware_evaluation.cpp)
  add_executable(likelihood_benchmark tools/likelihood_benchmark.cpp)
  add_executable(global_search_evaluation tools/global_search_evaluation.cpp)
  foreach(tool kitti_evaluation autoware_evaluation global_search_evaluation)
    target_link_libraries(${tool} amcl_3d_datasets)
  endforeach()
  target_link_libraries(likelihood_benchmark ${PROJECT_NAME})
endif()

set(TEST_SOURCES
  test/test_global_search.cpp
  test/test_map.cpp
  test/test_math.cpp
  test/test_measurement_model.cpp
  test/test_particle_clustering.cpp
  test/test_particle_filter.cpp
  test/test_motion_model.cpp
  test/test_resampler.cpp
  test/test_scan_deskew.cpp
  test/test_scan_constraints.cpp
  test/test_scan_filter.cpp
  test/test_tempered_smc.cpp
  test/test_twist_history.cpp
  test/test_velocity_estimator.cpp
  test/test_asynchronous_localizer.cpp
  test/test_localizer.cpp
  test/test_cuda_distance_field_map.cpp
  test/test_cuda_ndt_likelihood.cpp
)

find_package(ament_cmake QUIET)
if(ament_cmake_FOUND)
  install(DIRECTORY include/ DESTINATION include)
  install(TARGETS ${PROJECT_NAME}
    EXPORT ${PROJECT_NAME}Targets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
  if(AMCL3D_BUILD_TOOLS)
    install(TARGETS amcl_3d_datasets EXPORT ${PROJECT_NAME}Targets ARCHIVE DESTINATION lib)
    install(FILES tools/autoware_dataset.hpp tools/kitti_dataset.hpp
      DESTINATION include/amcl_3d_datasets)
    install(TARGETS kitti_evaluation likelihood_benchmark DESTINATION lib/${PROJECT_NAME})
    install(PROGRAMS tools/extract_autoware_dataset.py DESTINATION lib/${PROJECT_NAME})
  endif()
  ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
  ament_export_dependencies(Eigen3 PCL)

  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_${PROJECT_NAME} ${TEST_SOURCES} TIMEOUT 120)
    target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME})
    if(AMCL3D_USE_CUDA)
      target_compile_definitions(test_${PROJECT_NAME} PRIVATE AMCL3D_TEST_WITH_CUDA)
    endif()
  endif()
  ament_package()
else()
  # Standalone build (no ROS): only the library and its tests.
  option(BUILD_TESTING "Build tests" ON)
  if(BUILD_TESTING)
    find_package(GTest REQUIRED)
    enable_testing()
    add_executable(test_${PROJECT_NAME} ${TEST_SOURCES})
    target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME} GTest::gtest_main)
    if(AMCL3D_USE_CUDA)
      target_compile_definitions(test_${PROJECT_NAME} PRIVATE AMCL3D_TEST_WITH_CUDA)
    endif()
    add_test(NAME test_${PROJECT_NAME} COMMAND test_${PROJECT_NAME})
  endif()
endif()
