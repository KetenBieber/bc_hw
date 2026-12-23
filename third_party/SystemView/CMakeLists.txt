# SEGGER SystemView 3.56a target sources with the portable RTT implementation.
add_library(segger_systemview STATIC SEGGER/SEGGER_RTT.c SEGGER/SEGGER_SYSVIEW.c)
target_include_directories(segger_systemview SYSTEM PUBLIC Config SEGGER)
target_compile_definitions(segger_systemview PUBLIC RTT_USE_ASM=0)
