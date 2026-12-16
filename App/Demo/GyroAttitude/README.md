# GyroAttitude

I²C1 硬件重映射 PB8/PB9，100 kHz，默认地址 0x68。静置约 1.5 秒，检查 gyro.attitude.phase 和 pitch_deg。角度相对启动姿态，会漂移。目录内自带 GyroDemo 命名空间下的算法副本，无需外部 Algorithm。

## 移植到已有 STM32F103 工程

1. 整个目录一起复制。接收工程提供相同的 Bsp、Module、兼容的 CubeMX/HAL 初始化、1 ms HAL tick 及 C++17 启动支持。核对 BoardConfig.hpp 和对应 MX 初始化。
2. 本仓库直接放到 App/Demo/GyroAttitude，执行 `cmake --preset Debug` 和 `cmake --build --preset Debug --target demo_gyro_attitude`。加载 build/Debug/demo_gyro_attitude.elf。
3. 如使用其他构建系统，将本目录加入头文件搜索路径，编译其中全部 .cpp，排除其他应用入口。main.c 包含本地 main_loop.h，外设初始化后调用一次 appInit()，随后在主循环持续调用 appLoop()。不要在中断内调用。
