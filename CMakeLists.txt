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
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

include("cmake/cmake_func.cmake") # 工具函数

set(CMAKE_PROJECT_NAME bc_hw)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C CXX ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)
# CubeF1 LL headers still use register. Keep C++17 diagnostics on project code.
target_include_directories(stm32cubemx SYSTEM INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F1xx_HAL_Driver/Inc")
# Fit UART and SystemView in 64 KiB while keeping application debug settings.
target_compile_options(STM32_Drivers PRIVATE "$<$<CONFIG:Debug>:-Oz>")

list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# 使用 enable_map_output 指定 bc_hw.map 的输出位置。
string(REPLACE "-Wl,-Map=${CMAKE_PROJECT_NAME}.map" "" CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS}")
file(GLOB_RECURSE components CONFIGURE_DEPENDS
    Bsp/*.c Bsp/*.cpp Module/*.c Module/*.cpp)
add_library(components OBJECT ${components})
target_include_directories(components PUBLIC Bsp Module Algorithm)
target_link_libraries(components PUBLIC stm32cubemx)

add_subdirectory(third_party)
file(GLOB_RECURSE vehicle_sources CONFIGURE_DEPENDS
    App/Vehicle/*.c App/Vehicle/*.cpp Algorithm/*.c Algorithm/*.cpp)
target_sources(bc_hw PRIVATE ${vehicle_sources})
# Keep SWD watch types in the optimized ELF for wheel and IMU comparisons.
set_property(SOURCE App/Vehicle/WheelPerformance.cpp App/Vehicle/motor_app.cpp
    App/Vehicle/imu_app.cpp App/Vehicle/main_loop.cpp APPEND PROPERTY COMPILE_OPTIONS
    "$<$<CONFIG:Release>:-g;-gdwarf-4>")
target_include_directories(bc_hw PRIVATE App/Vehicle Algorithm)
target_link_libraries(bc_hw components xio_fusion)
option(BC_HW_IRQ_TIMING "Measure nested ISR interference with DWT" OFF)
# Track the firmware switch so an incremental build also changes the source list.
set(profile_config "${CMAKE_CURRENT_SOURCE_DIR}/App/Vehicle/ProfileConfig.h")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${profile_config}")
file(STRINGS "${profile_config}" profile_switch REGEX "^#define[ \t]+BC_HW_SYSTEMVIEW[ \t]+")
if(NOT profile_switch MATCHES "^#define[ \t]+BC_HW_SYSTEMVIEW[ \t]+([01])[ \t]*$")
    message(FATAL_ERROR "Set BC_HW_SYSTEMVIEW to 0 or 1 in App/Vehicle/ProfileConfig.h")
endif()
set(systemview_enabled "${CMAKE_MATCH_1}")
target_compile_definitions(components PUBLIC BC_HW_SYSTEMVIEW=${systemview_enabled})
if(systemview_enabled)
    add_subdirectory(third_party/SystemView)
    target_link_libraries(components PUBLIC segger_systemview)
endif()
if(BC_HW_IRQ_TIMING OR systemview_enabled)
    target_compile_definitions(components PUBLIC BC_HW_IRQ_TIMING)
    set_property(SOURCE Bsp/InterruptTiming.cpp APPEND PROPERTY COMPILE_OPTIONS
        "$<$<CONFIG:Release>:-g;-gdwarf-4>")
endif()
enable_map_output(bc_hw)
add_custom_command(TARGET bc_hw POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex "$<TARGET_FILE:bc_hw>" "bc_hw.hex"
    BYPRODUCTS "bc_hw.hex" VERBATIM)
