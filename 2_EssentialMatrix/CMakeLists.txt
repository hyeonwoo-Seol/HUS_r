cmake_minimum_required(VERSION 3.20)
project(essential_matrix_vo LANGUAGES CXX)

# Allow a plain CMake invocation from this directory to use the workspace's
# Pixi environment, while keeping explicitly configured prefixes ahead of it.
set(_workspace_pixi_prefix "${CMAKE_CURRENT_SOURCE_DIR}/../.pixi/envs/default")
if(EXISTS "${_workspace_pixi_prefix}")
  list(APPEND CMAKE_PREFIX_PATH "${_workspace_pixi_prefix}")
endif()

find_package(rerun_sdk CONFIG REQUIRED)
find_package(Eigen3 CONFIG REQUIRED)
find_package(OpenCV CONFIG REQUIRED COMPONENTS core imgcodecs imgproc features geometry dnn)
add_executable(visual_odometry code/visual_odometry_main.cpp code/dataset_loader.cpp code/feature_matching.cpp code/essential_estimator.cpp code/pose_recovery.cpp code/ground_truth.cpp code/pose_accumulator.cpp code/rerun_vo_visualizer.cpp)
target_compile_features(visual_odometry PRIVATE cxx_std_17)
target_link_libraries(visual_odometry PRIVATE rerun_sdk Eigen3::Eigen ${OpenCV_LIBS})
target_include_directories(visual_odometry PRIVATE ${OpenCV_INCLUDE_DIRS})

add_executable(opencv_api_probe code/opencv_api_probe.cpp)
target_compile_features(opencv_api_probe PRIVATE cxx_std_17)
target_link_libraries(opencv_api_probe PRIVATE ${OpenCV_LIBS})
target_include_directories(opencv_api_probe PRIVATE ${OpenCV_INCLUDE_DIRS})

target_compile_definitions(visual_odometry PRIVATE VO_MODELS_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/models")

enable_testing()
add_executable(essential_test tests/essential_test.cpp code/essential_estimator.cpp code/pose_recovery.cpp code/ground_truth.cpp)
target_compile_features(essential_test PRIVATE cxx_std_17)
target_include_directories(essential_test PRIVATE code ${OpenCV_INCLUDE_DIRS})
target_link_libraries(essential_test PRIVATE Eigen3::Eigen ${OpenCV_LIBS})
add_test(NAME essential_test COMMAND essential_test)
add_executable(ground_truth_test tests/ground_truth_test.cpp code/ground_truth.cpp)
target_compile_features(ground_truth_test PRIVATE cxx_std_17)
target_include_directories(ground_truth_test PRIVATE code ${OpenCV_INCLUDE_DIRS})
target_link_libraries(ground_truth_test PRIVATE Eigen3::Eigen ${OpenCV_LIBS})
add_test(NAME ground_truth_test COMMAND ground_truth_test)
add_executable(pose_accumulator_test tests/pose_accumulator_test.cpp code/pose_accumulator.cpp)
target_compile_features(pose_accumulator_test PRIVATE cxx_std_17)
target_include_directories(pose_accumulator_test PRIVATE code ${OpenCV_INCLUDE_DIRS})
target_link_libraries(pose_accumulator_test PRIVATE Eigen3::Eigen ${OpenCV_LIBS})
add_test(NAME pose_accumulator_test COMMAND pose_accumulator_test)

target_compile_definitions(visual_odometry PRIVATE VO_BLUEPRINT="${CMAKE_CURRENT_SOURCE_DIR}/code/vo_views.rbl")
