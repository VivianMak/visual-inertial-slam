
cmake_minimum_required(VERSION 3.20)
project(visual_inertial_slam CXX)

set(CMAKE_CXX_STANDARD 23)

# Relavant packages
find_package(Eigen3 REQUIRED)
find_package(depthai CONFIG REQUIRED)
find_package(OpenCV REQUIRED)

# Header Only: CloudPeek, NanoFlann
# For CloudPeek
find_package(OpenGL REQUIRED)
find_package(GLEW REQUIRED)
find_package(glfw3 REQUIRED)
find_package(Threads REQUIRED)
find_package(TBB REQUIRED)      # std::execution::par in CloudPeek needs TBB on Linux


# TYPES (shared structs)
add_library(types INTERFACE)
target_include_directories(types INTERFACE include)
target_link_libraries(types INTERFACE Eigen3::Eigen)


# # Shared headers + third-party deps. Link this instead of repeating the list.
# add_library(slam_common INTERFACE)
# target_include_directories(slam_common INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
# target_link_libraries(slam_common INTERFACE Eigen3::Eigen depthai::core)

# UTILS ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~`

# Testing connection to cameara
add_executable(camera utils/camera.cpp)
target_link_libraries(camera PRIVATE depthai::core ${OpenCV_LIBS})

add_executable(camera_raw utils/camera_raw.cpp)
target_link_libraries(camera_raw PRIVATE depthai::core ${OpenCV_LIBS})

# Record and Replaying
add_executable(record utils/record/record.cpp)
target_link_libraries(record PRIVATE depthai::core ${OpenCV_LIBS})
target_compile_definitions(record PRIVATE PROJECT_ROOT="${CMAKE_SOURCE_DIR}")

add_executable(replay utils/record/replay.cpp)
target_link_libraries(replay PRIVATE depthai::core ${OpenCV_LIBS})

# Plotting (matplotlib-cpp, header-only, embeds Python)
find_package(Python3 COMPONENTS Interpreter Development REQUIRED)
add_executable(plot utils/plot.cpp)
target_link_libraries(plot PRIVATE types Python3::Python)


# SRC CODE ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

# # ORB NODE (Feature Matching)
# add_executable(orb_video src/features/orb_video.cpp)
# target_compile_features(orb_video PRIVATE cxx_std_17)
# target_include_directories(orb_video PRIVATE ${OpenCV_INCLUDE_DIRS})
# target_link_libraries(orb_video PRIVATE ${OpenCV_LIBS})

# IMU NODE
add_library(imu_lib src/imu/imu.cpp)
target_include_directories(imu_lib PUBLIC include)
target_link_libraries(imu_lib PUBLIC 
    types
    depthai::core 
    Eigen3::Eigen
)

# SLAM NODE
add_library(slam_lib
    src/slam/slam.cpp
    src/slam/visualizations.cpp
)
target_include_directories(slam_lib PUBLIC include)
target_link_libraries(slam_lib
    PUBLIC
    types
    imu_lib 
    depthai::core 
    Eigen3::Eigen
    PRIVATE 
    ${OpenCV_LIBS}
    Python3::Python     # plot/plot.hpp (matplotlib-cpp)
)

# LOOP CLOSURE NODE
add_library(closure_lib src/loop_closure/closure.cpp)
target_include_directories(closure_lib PUBLIC include)
target_link_libraries(closure_lib PUBLIC
    types
    Eigen3::Eigen
    ${OpenCV_LIBS}
)

target_link_libraries(slam_lib PRIVATE
    OpenGL::GL
    GLEW::GLEW
    glfw
    Threads::Threads
    TBB::tbb
)

# MAIN EXECUTABLE (Run with ./slam)
add_executable(slam src/main.cpp)
target_link_libraries(slam PRIVATE 
    slam_lib 
    imu_lib
)


# TESTS ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
enable_testing()
add_subdirectory(tests)

# Focused regression checks; build explicitly with --target test_tracking_pipeline.
add_executable(test_tracking_pipeline EXCLUDE_FROM_ALL tests/test_tracking_pipeline.cpp)
target_include_directories(test_tracking_pipeline PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(test_tracking_pipeline PRIVATE slam_lib imu_lib types ${OpenCV_LIBS} Threads::Threads)

# Hardware-independent point-cloud fusion regression tests.
add_executable(test_pointcloud_fusion tests/test_pointcloud_fusion.cpp)
target_link_libraries(test_pointcloud_fusion PRIVATE types)
add_test(NAME pointcloud_fusion COMMAND test_pointcloud_fusion)
