# 固件入口和构建

在仓库根目录配置一次。默认只构建正式应用。可单选目标，或用 demos 构建全部示例。

```powershell
cmake --preset Debug
cmake --build --preset Debug
cmake --build --preset Debug --target demo_mpu6050
cmake --build --preset Debug --target demos
```

Release 使用同名目标，将上述 Debug 换成 Release。输出位于 build/Debug 或 build/Release，每个目标生成同名 .elf、.hex、.map。Ozone 选择与实际烧录固件匹配的 ELF。

| 目标 | 入口 | 观察和验收 |
|---|---|---|
| bc_hw | [正式应用](Vehicle/main_loop.cpp) | TIM3 每 5 ms 通知，每两次采样一次。查看 count_left、count_right、imu_data 和 gyro.attitude。左轮 left_driver（TIM1 CH4）配 left_encoder（TIM2），右轮 right_driver（TIM1 CH1）配 right_encoder（TIM4）；PWM 初值为 0，主循环不发驱动命令。left_wheel、right_wheel 提供圈数和 rpm，前进为正。驱动极性、STBY 待实板核验，未接入闭环 |
| demo_mpu6050 | [原始采集](Demo/MPU6050/main_loop.cpp) | 观察 imu_data.configured、samples、raw、errors，不运行姿态算法 |
| demo_gyro_attitude | [纯陀螺姿态](Demo/GyroAttitude/main_loop.cpp) | 保持静止约 1.5 秒，检查 gyro.attitude.phase、bias_dps 和 pitch_deg，不读取编码器 |
| demo_encoder | [双轮编码器](Demo/Encoder/main_loop.cpp) | 断开动力电源，分别手转两轮，前进一圈 count_left、count_right 各增加约 1560 |
| demo_motor | [右轮驱动和反馈](Demo/Motor/main_loop.cpp) | 隔离动力电源。启动 TIM1 CH1 零占空，检查 app_init_status、PWM 和手转 count_right（右轮前进为正）。零命令不代表断电，示例不发非零命令 |

每个示例在前台按 HAL 毫秒时基轮询，周期 10 ms。使用无符号差值处理回绕，超期仅执行一次，不补采。循环间隔须小于一次 32 位毫秒回绕。实际时序和最坏耗时待实板验证。正式应用保留 TIM3 调度，Debug 空闲轮询，Release 空闲等待事件。

## 只移交一个示例

复制 App/Demo 下的一个完整目录即可，包含本地 main_loop.h、硬件映射、实现和说明。接收方提供兼容的 CubeMX/HAL、Bsp、Module 与工具链。各示例不含跨目录的应用依赖，GyroAttitude 自带独立命名空间的算法副本。

本工程按 App/Demo/*/main_loop.cpp 自动发现示例，目录名 GyroAttitude 对应 demo_gyro_attitude。重新配置后即可构建，无须修改目标清单。缺少 Vehicle 时按目录名排序选择第一个示例为默认目标。其他构建系统将示例目录加入头文件路径，编译其中全部 .cpp，保证固件只有一组 appInit/appLoop。

新增示例时，将板级映射、入口、依赖和说明一起放在新目录。验证时只保留这一份应用和平台、Bsp、Module，从空目录构建。独立入口的主机验证见 [测试说明](../tests/README.md)。

旧版 mpu_demo.raw 现为 imu_data.raw，mpu_demo.attitude 现为 gyro.attitude。旧版 mpu6050-demo.hex 包含组合应用，已停用。

Vehicle 的 MPU6050 上电识别和配置保持同步。TIM3 每 10 ms 通知前台从 INT_STATUS 启动 15 字节 DMA 读。DMA 回调唤醒主循环，前台检查完成状态和 DATA_READY 后才提交样本。5 ms 超时由前台检查，HAL 地址前缀仍可能阻塞。独立 MPU6050 和 GyroAttitude 示例保留同步读取。
