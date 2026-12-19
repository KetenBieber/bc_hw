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

list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# 使用 enable_map_output 指定 bc_hw.map 的输出位置。
string(REPLACE "-Wl,-Map=${CMAKE_PROJECT_NAME}.map" "" CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS}")
file(GLOB_RECURSE components CONFIGURE_DEPENDS
    Bsp/*.c Bsp/*.cpp Module/*.c Module/*.cpp)
add_library(components OBJECT ${components})
target_include_directories(components PUBLIC Bsp Module)
target_link_libraries(components PUBLIC stm32cubemx)

add_subdirectory(third_party)
file(GLOB_RECURSE vehicle_sources CONFIGURE_DEPENDS
    App/Vehicle/*.c App/Vehicle/*.cpp Algorithm/*.c Algorithm/*.cpp)
target_sources(bc_hw PRIVATE ${vehicle_sources})
target_include_directories(bc_hw PRIVATE App/Vehicle Algorithm)
target_link_libraries(bc_hw components xio_fusion daqp_core)
enable_map_output(bc_hw)
add_custom_command(TARGET bc_hw POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex "$<TARGET_FILE:bc_hw>" "bc_hw.hex"
    BYPRODUCTS "bc_hw.hex" VERBATIM)
