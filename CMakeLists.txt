cmake_minimum_required(VERSION 3.22)

if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/cmake/gcc-arm-none-eabi.cmake")
endif()
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug)
endif()

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
project(car_and_arm LANGUAGES C ASM)

add_executable(${PROJECT_NAME})
set_target_properties(${PROJECT_NAME} PROPERTIES SUFFIX ".elf")
add_subdirectory(cmake/stm32cubemx)
target_link_libraries(${PROJECT_NAME} PRIVATE stm32cubemx m)
target_include_directories(${PROJECT_NAME} PRIVATE App/Inc)
target_sources(${PROJECT_NAME} PRIVATE
    App/Src/arm.c
    App/Src/arm_pwm.c
    App/Src/avoid.c
    App/Src/bmm150.c
    App/Src/command.c
    App/Src/imu_pose.c
    App/Src/lidar_link.c
    App/Src/mpu6050.c
    App/Src/mx1919.c
    App/Src/robot_app.c
    App/Src/rplidar_protocol.c
    App/Src/serial_link.c
    App/Src/vision_pick.c
    App/Src/mission.c
    Core/Src/servo_motion.c
)

set(linker_script "${CMAKE_CURRENT_SOURCE_DIR}/STM32F407ZGTx_FLASH.ld")
set_property(TARGET ${PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS "${linker_script}")
target_link_options(${PROJECT_NAME} PRIVATE
    "-T${linker_script}"
    "-Wl,-Map=${PROJECT_NAME}.map,--gc-sections,--print-memory-usage"
)

add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND "${CMAKE_COMMAND}" "-DREADELF=${CMAKE_READELF}" "-DELF=$<TARGET_FILE:${PROJECT_NAME}>" -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/check-thumb.cmake"
    COMMAND "${CMAKE_OBJCOPY}" -O ihex "$<TARGET_FILE:${PROJECT_NAME}>" "${PROJECT_NAME}.hex"
    COMMAND "${CMAKE_OBJCOPY}" -O binary "$<TARGET_FILE:${PROJECT_NAME}>" "${PROJECT_NAME}.bin"
    VERBATIM
)
