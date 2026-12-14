include(FetchContent)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.15.2
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

include(GoogleTest)


# TEST IMU ------------------------------
add_executable(test_imu test_imu.cpp)
target_link_libraries(test_imu PRIVATE
    GTest::gtest_main
    imu_lib
    slam_lib
)
gtest_discover_tests(test_imu)


# TEST TYPES ------------------------------
add_executable(test_types test_types.cpp)
target_link_libraries(test_types PRIVATE
    GTest::gtest_main
    types
)
gtest_discover_tests(test_types)


# TEST LOOP CLOSURE ------------------------------
add_executable(test_closure test_closure.cpp)
target_link_libraries(test_closure PRIVATE
    GTest::gtest_main
    closure_lib
    Python3::Python
)
gtest_discover_tests(test_closure)


# TEST PCD SAVING ------------------------------
add_executable(test_pcd test_pcd.cpp)
target_link_libraries(test_pcd PRIVATE
    GTest::gtest_main
    types
    OpenGL::GL          # CloudPeek's readPCD lives in its viewer header
    GLEW::GLEW
    glfw
    Threads::Threads
    TBB::tbb
)
gtest_discover_tests(test_pcd)


# Focused regression checks; build explicitly with --target test_tracking_pipeline.
add_executable(test_tracking_pipeline EXCLUDE_FROM_ALL test_tracking_pipeline.cpp)
target_include_directories(test_tracking_pipeline PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(test_tracking_pipeline PRIVATE slam_lib imu_lib types ${OpenCV_LIBS} Threads::Threads)

# Hardware-independent point-cloud fusion regression tests.
add_executable(test_pointcloud_fusion test_pointcloud_fusion.cpp)
target_link_libraries(test_pointcloud_fusion PRIVATE types)
add_test(NAME pointcloud_fusion COMMAND test_pointcloud_fusion)