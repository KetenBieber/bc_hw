# Encoder

TIM2 和 TIM4 配置为 16 位正交编码器，开启更新中断与 HAL 回调路由。隔离动力电源，手转两轮，检查 count_left 和 count_right 增量。

## 移植到已有 STM32F103 工程

1. 整个目录一起复制。接收工程提供相同的 Bsp、Module、兼容的 CubeMX/HAL 初始化、1 ms HAL tick 及 C++17 启动支持。核对 BoardConfig.hpp 和对应 MX 初始化。
2. 本仓库直接放到 App/Demo/Encoder，执行 `cmake --preset Debug` 和 `cmake --build --preset Debug --target demo_encoder`。加载 build/Debug/demo_encoder.elf。
3. 如使用其他构建系统，将本目录加入头文件搜索路径，编译其中全部 .cpp，排除其他应用入口。main.c 包含本地 main_loop.h，外设初始化后调用一次 appInit()，随后在主循环持续调用 appLoop()。不要在中断内调用。

面向车前，左轮 TIM2 逆时针、右轮 TIM4 顺时针都使对应计数增加。霍尔款输出轴每圈 1560 计数。查看 left_wheel、right_wheel 的 encoder_count（原始累计）、position_turns（正向圈数）、speed_valid 和 speed_rpm。
