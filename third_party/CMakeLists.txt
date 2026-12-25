add_library(xio_fusion STATIC Fusion/Fusion/FusionAhrs.c Fusion/Fusion/FusionBias.c)
target_include_directories(xio_fusion SYSTEM PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/Fusion/Fusion)
target_compile_features(xio_fusion PRIVATE c_std_99)

if(NOT BC_HW_BUILD_DAQP)
  return()
endif()

# Only the fixed-workspace least-distance solver. The full API allocates memory.
add_library(daqp_core STATIC
    daqp/src/daqp.c
    daqp/src/auxiliary.c
    daqp/src/factorization.c)
target_compile_features(daqp_core PRIVATE c_std_99)
target_include_directories(daqp_core SYSTEM PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/daqp/include)
target_compile_definitions(daqp_core PUBLIC DAQP_SINGLE_PRECISION DAQP_NO_SOFT_WEIGHTS)
# With -Og the eight-variable link check leaves only 616 bytes of Flash.
if(CMAKE_CROSSCOMPILING AND CMAKE_C_COMPILER_ID STREQUAL "Clang")
  target_compile_options(daqp_core PRIVATE $<$<CONFIG:Debug>:-Oz>)
endif()
