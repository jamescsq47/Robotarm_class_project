cmake_minimum_required(VERSION 3.22)
project(car_arm_host_tests LANGUAGES C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED YES)
enable_testing()

function(add_robot_test name)
    add_executable(${name} ${ARGN})
    target_include_directories(${name} PRIVATE stubs ../App/Inc ../Core/Inc)
    if(MSVC)
        target_compile_options(${name} PRIVATE /W4)
        target_compile_definitions(${name} PRIVATE _CRT_SECURE_NO_WARNINGS)
    else()
        target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME ${name} COMMAND ${name})
endfunction()

add_robot_test(test_robot
    test_robot.c ../App/Src/robot_app.c ../App/Src/serial_link.c ../App/Src/arm.c ../App/Src/avoid.c
    ../App/Src/command.c ../App/Src/mx1919.c ../Core/Src/servo_motion.c
    ../App/Src/lidar_link.c ../App/Src/rplidar_protocol.c ../App/Src/mpu6050.c ../App/Src/bmm150.c
    ../App/Src/imu_pose.c)
if(NOT MSVC)
    target_link_libraries(test_robot PRIVATE m)
endif()
add_robot_test(test_lidar_protocol test_lidar_protocol.c ../App/Src/rplidar_protocol.c)
add_robot_test(test_arm_pwm test_arm_pwm.c)
add_robot_test(test_avoid test_avoid.c ../App/Src/avoid.c ../App/Src/imu_pose.c)
add_robot_test(test_imu_pose test_imu_pose.c ../App/Src/imu_pose.c)
if(NOT MSVC)
    target_link_libraries(test_avoid PRIVATE m)
    target_link_libraries(test_imu_pose PRIVATE m)
endif()
