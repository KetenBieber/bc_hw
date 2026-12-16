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

# 每个示例目录自行提供入口和全部应用源。只复制一个 Demo 时也能直接构建。
file(GLOB demo_entries CONFIGURE_DEPENDS RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}"
     "App/Demo/*/main_loop.cpp")
function(demo_name entry output)
    get_filename_component(folder "${entry}" DIRECTORY)
    get_filename_component(name "${folder}" NAME)
    string(REGEX REPLACE "([a-z0-9])([A-Z])" "\\1_\\2" name "${name}")
    string(TOLOWER "demo_${name}" name)
    set(${output} "${name}" PARENT_SCOPE)
endfunction()

# CubeMX 将平台源注册到同名工程目标。没有 Vehicle 时使用首个示例作为默认目标。
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/App/Vehicle/main_loop.cpp")
    set(CMAKE_PROJECT_NAME bc_hw)
elseif(demo_entries)
    list(GET demo_entries 0 first_entry)
    demo_name("${first_entry}" CMAKE_PROJECT_NAME)
else()
    message(FATAL_ERROR "No application entry under App/Vehicle or App/Demo")
endif()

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

# CubeMX 已向默认目标 注册启动文件、平台源和链接依赖。其余应用复用同一配置。
get_target_property(platform_sources ${CMAKE_PROJECT_NAME} SOURCES)
get_target_property(platform_libs ${CMAKE_PROJECT_NAME} LINK_LIBRARIES)
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# 保留工具链其余链接选项。每个目标单独输出 map，防止并行链接互相覆盖。
string(REPLACE "-Wl,-Map=${CMAKE_PROJECT_NAME}.map" "" CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS}")
file(GLOB_RECURSE components CONFIGURE_DEPENDS
    Bsp/*.c Bsp/*.cpp Module/*.c Module/*.cpp)
add_library(components OBJECT ${components})
target_include_directories(components PUBLIC Bsp Module)
target_link_libraries(components PUBLIC stm32cubemx)

function(add_firmware_target name folder)
    if(NOT TARGET ${name})
        add_executable(${name} EXCLUDE_FROM_ALL ${platform_sources})
        target_link_libraries(${name} ${platform_libs})
    endif()
    file(GLOB_RECURSE sources CONFIGURE_DEPENDS "${folder}/*.cpp" "${folder}/*.c")
    target_sources(${name} PRIVATE ${sources})
    target_include_directories(${name} PRIVATE "${folder}")
    target_link_libraries(${name} components)
    enable_map_output(${name})
    add_custom_command(TARGET ${name} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex "$<TARGET_FILE:${name}>" "${name}.hex"
        BYPRODUCTS "${name}.hex" VERBATIM)
endfunction()

if(CMAKE_PROJECT_NAME STREQUAL "bc_hw")
    add_firmware_target(bc_hw App/Vehicle)
    file(GLOB_RECURSE algorithms CONFIGURE_DEPENDS Algorithm/*.c Algorithm/*.cpp)
    target_sources(bc_hw PRIVATE ${algorithms})
    target_include_directories(bc_hw PRIVATE Algorithm)
endif()

add_custom_target(demos)
foreach(entry IN LISTS demo_entries)
    demo_name("${entry}" name)
    get_filename_component(folder "${entry}" DIRECTORY)
    add_firmware_target(${name} "${folder}")
    add_dependencies(demos ${name})
endforeach()
