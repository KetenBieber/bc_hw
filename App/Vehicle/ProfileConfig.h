#pragma once

// 改为 1 同时启用 SystemView 和 DWT 计时，改回 0 关闭 SystemView。
// CMake 跟踪这行宏，直接重新构建原目标即可。
#define BC_HW_SYSTEMVIEW 1
