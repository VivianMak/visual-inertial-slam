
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

# LOOP CLOSURE NODE
add_library(closure_lib src/loop_closure/closure.cpp)
target_include_directories(closure_lib PUBLIC include)
target_link_libraries(closure_lib PUBLIC
    types
    Eigen3::Eigen
    ${OpenCV_LIBS}
)

# SLAM NODE
add_library(slam_lib
    src/slam/slam.cpp
    src/slam/visualizations.cpp
)
target_include_directories(slam_lib PUBLIC include)
target_compile_definitions(slam_lib PRIVATE PROJECT_ROOT="${CMAKE_SOURCE_DIR}")  # SAVE_PCD output in data/maps
target_link_libraries(slam_lib
    PUBLIC
    types
    imu_lib
    closure_lib
    depthai::core
    Eigen3::Eigen

    PRIVATE
    ${OpenCV_LIBS}
    OpenGL::GL          # CloudPeek
    GLEW::GLEW
    glfw
    Threads::Threads
    TBB::tbb
)

# UTILS ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~`

# Testing connection to cameara
add_executable(camera utils/device/camera.cpp)
target_link_libraries(camera PRIVATE depthai::core ${OpenCV_LIBS})

add_executable(camera_raw utils/device/camera_raw.cpp)
target_link_libraries(camera_raw PRIVATE depthai::core ${OpenCV_LIBS})

# Record and Replaying
add_executable(record utils/record/record.cpp)
target_link_libraries(record PRIVATE depthai::core ${OpenCV_LIBS})
target_compile_definitions(record PRIVATE PROJECT_ROOT="${CMAKE_SOURCE_DIR}")

add_executable(replay utils/record/replay.cpp)
target_link_libraries(replay PRIVATE depthai::core ${OpenCV_LIBS})

# Plotting (matplotlib-cpp, header-only, embeds Python)
find_package(Python3 COMPONENTS Interpreter Development REQUIRED)
add_executable(plot_demo utils/plot_demo.cpp)
target_link_libraries(plot_demo PRIVATE types Python3::Python)

# View saved Map
add_executable(view_map utils/view_map.cpp)
target_link_libraries(view_map PRIVATE
    types
    ${OpenCV_LIBS}      # slam/visualizations.hpp
    OpenGL::GL          # CloudPeek
    GLEW::GLEW
    glfw
    Threads::Threads
    TBB::tbb
)
target_compile_definitions(view_map PRIVATE PROJECT_ROOT="${CMAKE_SOURCE_DIR}")

# Replay a saved run (data/poses/*.csv) into loop closure and plot it
add_executable(replay_closure utils/replay_closure.cpp)
target_link_libraries(replay_closure PRIVATE closure_lib Python3::Python)
target_compile_definitions(replay_closure PRIVATE PROJECT_ROOT="${CMAKE_SOURCE_DIR}")

# MAIN EXECUTABLE (Run with ./slam)
add_executable(slam src/main.cpp)
target_link_libraries(slam PRIVATE 
    slam_lib 
)


# TESTS ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
enable_testing()
add_subdirectory(tests)


