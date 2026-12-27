
cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME BNGU_Control_System)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        Self_core/Drv/Drv_motor/drv_motor_dm_reg.h
        Self_core/App/Armored/chassis/app_Armored_mecanum.c
        Self_core/App/Armored/chassis/app_Armored_mecanum.h
        Self_core/Config/armored/armored_cfg.h
        Self_core/App/Armored/chassis/app_Armored_joint.c
        Self_core/App/Armored/chassis/app_Armored_joint.h
        Self_core/App/Armored/chassis/app_Armored_ctrl.c
        Self_core/App/Armored/chassis/app_Armored_ctrl.h
        Self_core/App/Navigation/chassis.c
        Self_core/App/Navigation/chassis.h
        Self_core/Config/navigation/navigation_cfg.h
        Self_core/App/Navigation/navigation_ctrl.c
        Self_core/App/Navigation/navigation_ctrl.h
        Self_core/Drv/Drv_game_controller/drv_game_controller.h
        Self_core/Drv/Drv_game_controller/drv_game_controller.c
        Self_core/Drv/Drv_game_controller/drv_game_controller_port.c
        Self_core/App/Armored/chassis/app_Armored_super_cap.c
        Self_core/App/Armored/chassis/app_Armored_super_cap.h
        Self_core/Drv/Drv_referee/drv_video_link.c
        Self_core/Drv/Drv_referee/drv_video_link.h
        Self_core/Drv/Drv_referee/drv_video_link_port.c
        Self_core/App/Armored/gimbal/app_Armored_gimbal.c
        Self_core/App/Armored/gimbal/app_Armored_extension_ctrl.c
        Self_core/App/Armored/gimbal/app_Armored_extension_ctrl.h
        Self_core/App/Armored/chassis/app_Armored_keymap.c
        Self_core/App/Armored/chassis/app_Armored_keymap.h
        Self_core/App/common/input/app_input.c
        Self_core/App/common/input/app_input.h
        Self_core/Config/remote_cfg.h
        Self_core/App/Armored/chassis/app_Armored_cmd.h)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here

    # ─── BSP ────────────────────────────────────────
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Bsp/bsp_adc.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Bsp/bsp_can.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Bsp/bsp_flash.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Bsp/bsp_gpio.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Bsp/bsp_i2c.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Bsp/bsp_spi.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Bsp/bsp_tim.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Bsp/bsp_uart.c

    # ─── DRV ────────────────────────────────────────
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_buzzer/drv_buzzer.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_buzzer/drv_buzzer_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_servo/drv_servo_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_dbus/drv_dbus.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_dbus/drv_dbus_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_imu/drv_imu.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_imu/drv_imu_ekf.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_imu/drv_imu_vqf.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_imu/drv_imu_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_led/drv_led.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_led/drv_led_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_mag/drv_mag.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_mag/drv_mag_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_melody/drv_melody.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_motor/drv_motor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_motor/drv_motor_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_power_measure/drv_power_measure.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_power_measure/drv_power_measure_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_super_cap/drv_super_cap.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_super_cap/drv_super_cap_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_referee/drv_referee.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_referee/drv_referee_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_vofa/drv_vofa.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_vofa/drv_vofa_port.c

    # ─── LIB ────────────────────────────────────────
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Lib/Lib_filter/lib_filter.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Lib/Lib_math/lib_math.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Lib/Lib_pid/lib_pid.c

    # ─── APP ────────────────────────────────────────
    # 自定义 UI 源文件与生成代码。
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/Armored/chassis/app_Armored_ui.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/Armored/chassis/ui_generated/ui.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/Armored/chassis/ui_generated/ui_g.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/Armored/chassis/ui_generated/ui_interface.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/common/communication/app_chassis_comm.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/common/communication/app_gimbal_comm.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/common/diagnostic/app_diagnostic.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/common/system/app_control.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/common/system/app_init.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/sentry/chassis/app_sentry_chassis.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/sentry/gimbal/app_sentry_gimbal.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/sentry/gimbal/identification/app_sentry_yaw_uart.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/sentry/gimbal/identification/app_sentry_yaw_experiment.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/sentry/gimbal/identification/app_sentry_yaw_id.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/sentry/gimbal/app_sentry_yaw_eso.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths

    # ─── BSP ────────────────────────────────────────
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Bsp

    # ─── DRV ────────────────────────────────────────
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_buzzer
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_dbus
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_imu
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_led
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_mag
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_melody
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_motor
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_power_measure
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_super_cap
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_referee
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Drv/Drv_vofa

    # ─── LIB ────────────────────────────────────────
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Lib/Lib_Typedef
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Lib/Lib_filter
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Lib/Lib_math
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Lib/Lib_pid

    # ─── APP ────────────────────────────────────────
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/Armored/chassis/ui_generated
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/common/communication
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/common/diagnostic
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/common/system
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/sentry
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/sentry/chassis
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core/App/sentry/gimbal

    # ─── 项目根配置 ───────────────────────────────
    ${CMAKE_CURRENT_SOURCE_DIR}/Self_core
)

# 按车型和板型显式选择构建目标。ARMORED_Gimbal 当前仅有 CMake 预设。
set(BNGU_TARGET "" CACHE STRING "车型和板型")
set_property(CACHE BNGU_TARGET PROPERTY STRINGS SENTRY_Chassis SENTRY_Gimbal ARMORED_Chassis ARMORED_Gimbal NAVIGATION_Chassis)
if(BNGU_TARGET STREQUAL "SENTRY_Chassis")
    set(board 0)
    set(robot 2)
elseif(BNGU_TARGET STREQUAL "SENTRY_Gimbal")
    set(board 1)
    set(robot 2)
elseif(BNGU_TARGET STREQUAL "ARMORED_Chassis")
    set(board 0)
    set(robot 0)
elseif(BNGU_TARGET STREQUAL "ARMORED_Gimbal")
    set(board 1)
    set(robot 0)
elseif(BNGU_TARGET STREQUAL "NAVIGATION_Chassis")
    set(board 0)
    set(robot 3)
else()
    message(FATAL_ERROR "Missing or invalid BNGU_TARGET '${BNGU_TARGET}'. See cmake --list-presets.")
endif()
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE CURRENT_BOARD=${board} CURRENT_ROBOT=${robot})
message(STATUS "BNGU target: ${BNGU_TARGET} (CURRENT_BOARD=${board}, CURRENT_ROBOT=${robot})")

# 备用遥控器可使用独立的构建目录和配置文件，不改默认车型映射。
set(BNGU_REMOTE_PROFILE "" CACHE STRING "相对 Self_core/Config 的可选遥控映射头文件")
if("${BNGU_REMOTE_PROFILE}" STREQUAL "")
    message(STATUS "BNGU remote profile: default (remote_cfg.h)")
else()
    if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Config/${BNGU_REMOTE_PROFILE}" OR
       IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/Self_core/Config/${BNGU_REMOTE_PROFILE}")
        message(FATAL_ERROR "Remote profile not found: ${BNGU_REMOTE_PROFILE}")
    endif()
    set_source_files_properties(Self_core/App/common/input/app_input.c PROPERTIES
        COMPILE_DEFINITIONS "BNGU_REMOTE_PROFILE_HEADER=\"${BNGU_REMOTE_PROFILE}\"")
    message(STATUS "BNGU remote profile: ${BNGU_REMOTE_PROFILE}")
endif()

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _scanf_float)

target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
