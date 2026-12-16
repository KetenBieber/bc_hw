# Motor

隔离动力电源。右轮 J8 使用 TIM1 CH1 零占空 PWM，方向脚 PB14、PB15，TIM4 编码器启用更新中断和 HAL 回调路由。检查 app_init_status、PWM 和手转 count_right。零命令不代表断电。

## 移植到已有 STM32F103 工程

1. 整个目录一起复制。接收工程提供相同的 Bsp、Module、兼容的 CubeMX/HAL 初始化、1 ms HAL tick 及 C++17 启动支持。核对 BoardConfig.hpp 和对应 MX 初始化。
2. 本仓库直接放到 App/Demo/Motor，执行 `cmake --preset Debug` 和 `cmake --build --preset Debug --target demo_motor`。加载 build/Debug/demo_motor.elf。
3. 如使用其他构建系统，将本目录加入头文件搜索路径，编译其中全部 .cpp，排除其他应用入口。main.c 包含本地 main_loop.h，外设初始化后调用一次 appInit()，随后在主循环持续调用 appLoop()。不要在中断内调用。

count_right 按右轮前进为正，顺时针时 TIM4 原始计数减少，count_right 增加。
