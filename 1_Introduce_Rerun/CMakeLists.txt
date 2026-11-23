cmake_minimum_required(VERSION 3.20)
project(kapture_visualizer LANGUAGES CXX)

# Also find dependencies from a local Pixi install when CMake is run directly.
set(pixi_prefix "${CMAKE_CURRENT_SOURCE_DIR}/.pixi/envs/default")
if(IS_DIRECTORY "${pixi_prefix}")
    list(APPEND CMAKE_PREFIX_PATH "${pixi_prefix}")
endif()

find_package(rerun_sdk CONFIG REQUIRED)
find_package(Eigen3 CONFIG REQUIRED)
find_package(OpenCV CONFIG REQUIRED COMPONENTS core imgcodecs imgproc)

add_executable(visualize_kapture_poses code/visualize_kapture_poses.cpp)
target_compile_features(visualize_kapture_poses PRIVATE cxx_std_17)
target_link_libraries(visualize_kapture_poses PRIVATE rerun_sdk Eigen3::Eigen ${OpenCV_LIBS})
target_compile_definitions(visualize_kapture_poses PRIVATE
    KAPTURE_DATASET="${PROJECT_SOURCE_DIR}/../dataset"
    KAPTURE_BLUEPRINT="${PROJECT_SOURCE_DIR}/code/kapture_views.rbl"
)
