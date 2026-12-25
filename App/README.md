# 固件入口和构建

仓库仅构建 Vehicle 固件 `bc_hw`。首次构建只需初始化 Fusion。当前轮速闭环仍使用 PID，默认不编译 [DAQP](../third_party/README.md)。

Vehicle 默认启动 [Type-C 串口 USART1](../.agent/UartPort.md)，PA9 发、PA10 收，2000000、8N1。前台按收到的字节原样回显，不附加换行，不解释指令。

```powershell
git submodule update --init third_party/Fusion
cmake --preset Debug
cmake --build --preset Debug
```

Release 使用同名目标，将上述 Debug 换成 Release。输出位于 build/Debug 或 build/Release，每个目标生成同名 .elf、.hex、.map。Ozone 选择与实际烧录固件匹配的 ELF。

| 目标 | 入口 | 观察和验收 |
|---|---|---|
| bc_hw | [正式应用](Vehicle/main_loop.cpp) | 双轮 DMA 每 5 ms 配对一次，由 PendSV 更新轮速。姿态由 PA12 独立触发。查看 Hardware::left_motor、Hardware::right_motor、imu_data 和 gyro.latest_。左轮 left_driver（TIM1 CH4）配 left_encoder（TIM2），右轮 right_driver（TIM1 CH1）配 right_encoder（TIM4）；PWM 初值为 0，轮速目标由 MotorApp::SetTargets 成对提交（rpm，前进为正），目标为零时仍执行 PID。两桥原始负命令均对应前进，策略网络未接入 |

Debug 和 Release 的前台均持续轮询 IMU。验证方式见[主机回归](../tests/README.md)。

## Vehicle 在启动控制节拍前建立反馈并将输出清零

[平台入口](../Core/Src/main.c) 完成 GPIO、DMA、TIM1 至 TIM4、I²C1、USART1 和 ADC1 的 CubeMX 初始化后，调用一次 [appInit](Vehicle/main_loop.cpp)。启动顺序由应用入口决定，每组硬件的操作在 [Hardware.cpp](Vehicle/Hardware.cpp) 中实现。

| 调试器中的 `app_init_stage` | 该阶段执行的操作 |
|---|---|
| `Platform` | 启动电池 ADC，核对 TIM3 更新频率，初始化 DWT 和 I²C 总线 |
| `InterruptTiming`（启用时）、`Uart`、`UartRx` | 启动中断计时，初始化串口并开启 DMA 空闲接收 |
| `MotorPins`、`Encoders`、`ControlTimer` | 初始化 PWM、方向引脚、编码器和定时器路由，暂不启动控制节拍 |
| `MotorZero`、`StartEncoders`、`StartMotors` | 预置两路零占空比，启动编码器，再启动两路 PWM，依次初始化 TB6612 和 MG513Motor |
| `ImuInterrupt`、`WheelCapture`、`StartControlTimer` | 注册 PA12 数据就绪回调，启用双轮 DMA，启动 TIM3 |
| `Ready` | 已记录 IMU 上电等待起点。前台随后异步配置 MPU6050，设备是否配置成功看 `imu_data.configured` |

任一步返回错误，程序保留该阶段和首个错误码 `app_init_status`，停止后续步骤并进入 `Error_Handler`。例如 TIM3 频率错误会停在 `Platform`，此时编码器和 PWM 尚未启动。失败不会自动撤销已完成的操作，排查后应复位重启。零占空比不能替代断开动力电源。

## Vehicle 六轴姿态

上游 [x-io Fusion](../third_party/Fusion) 按子模块提交固定版本，仅链接 AHRS 和 Bias。

- MPU6050 同步初始化，±2 g、±250 °/s、DLPF_CFG=2、SMPLRT_DIV=1。PA12 上升沿记录序号和毫秒时间戳。前台在 400 kHz I²C1 上发起读取，中断发送 INT_STATUS 寄存器地址，重复 START 后由 DMA 接收 15 字节。前台持续调用 Service，由 BSP 检查完成事件及共用的 5 ms 时限。总线释放且 DATA_RDY 有效后才使用新帧。启动前的总线检查和异常恢复可能阻塞前台。积压时取最新事件，未启用 FIFO。
- 配置后保持静止约 4.2 s，含 200 ms 等待、500 帧静置零偏初值和 Fusion 启动收敛。静置窗口检测到运动会重计。在线零偏由 FusionBias 更新。六轴采用 NWU，航向相对启动方向，存在漂移。
- 前台调用 `auto s = gyro.Latest();`，先检查 `s.attitude.valid`。超过 6 ms 失效，长间断重新收敛。四元数为 w,x,y,z，欧拉角单位 °，`s.attitude.rate_dps` 为去偏后的车体实测角速度，单位 °/s。车前、左、上暂按传感器 −Y、+X、+Z 映射。核对直立、前倾和左转方向后才可将 Board::kImuMountConfirmed 改为 true。
- 控制任务在前台调用 `GyroEstimator::Snapshot s{}; if (gyro.ReadForControl(s)) { /* 消费本帧 */ }`。安装未确认或姿态无效时返回 false，禁止沿用上次输出。ISR 不直接读取此对象。当前未接入平衡策略。
- 调试时查看 imu_data.samples、coalesced、busy、errors、max_read_us 和 gyro.updates、gaps、max_attitude_us。gyro.latest_ 是发布时的快照，读取时的过期检查由 Latest() 执行。观察 attitude.acceleration_ignored、acceleration_recovery、overrange_recovery 和 bias_dps 判断融合状态。

## PendSV 执行速度环，前台管理其他任务

[入口](Vehicle/main_loop.cpp)将 DMA1 通道 1、3 的中断交给同一双轮采集器。每路每 100 点完成一块，后到的一路匹配同序号块后挂起 PendSV。[电机任务](Vehicle/motor_app.cpp)在 PendSV 内完成测速、PID 和输出。模式选择与计时见[双轮采样](../.agent/resources/MG513DmaSpeed.md)。

前台每轮依次调用 [ImuApp::Service](Vehicle/imu_app.cpp) 和 [UartApp::Echo](Vehicle/uart_app.cpp)。TIM3 每 5 ms 通知前台。收到新通知时依次执行 `Hardware::uart.Service()`、 [BatteryApp::Sample](Vehicle/battery_app.hpp) 和 [ImuApp::Configure](Vehicle/imu_app.cpp)，积压时只执行一次。TIM3 在直接 CNT 模式下还负责请求 PendSV，在 DMA 模式下只监测采集进度。日后改变 TIM3 周期前，需迁移直接 CNT 时基、采集失联检查和前台通知。

前台用 `MotorApp::SetTargets(left_rpm, right_rpm)` 提交目标。短临界区保护两个值并恢复原中断屏蔽状态。PendSV 读取最近一对已提交目标，独占 PID 和电机输出。禁止在中断中等待前台。

## Vehicle 轮速控制

[EncoderSpeed](Vehicle/EncoderSpeed.cpp) 换算计数方向和转速，[MG513Motor](../Module/MG513Motor.hpp) 通过 Count()、PositionTurns()、SpeedRpm() 提供计数、圈数和当拍反馈转速。启动或停轮复位后首个有效块仅观测，第二个有效块开始直接用 feedback_rpm 运行 PID。正式配置优先使用 M/T，保留无新边沿时的短时保持和 M 法回退。积压时跳过旧拍，不补跑 PID。传输错误、过捕获或采集失联时停轮并锁存故障。

保留调试变量 `target_left_rpm` / `target_right_rpm`（rpm，前进为正），仅供观察。SWD 分两次写入会绕过成对提交保护。[轮速 PID](Vehicle/WheelSpeedController.hpp) 拒绝超过 ±280 rpm 的目标，输出限制为 ±1000‰。零目标仍保留积分。

[双轮位置观测](../.agent/InterpolatedSpeedEstimator.md) 每 5 ms 更新一次。用匹配固件的 ELF 查看 left_speed_sample 和 right_speed_sample 中的原始、插值和两路 PLL 位置。固件仅发布最新快照，不保存逐点绘图轨迹。

MG513Motor 对两桥取反（原始负命令对应前进）。目标越界或 PID 更新失败时，两轮输出清零并复位控制器。尚未带载验收。ADC1_IN6 连续转换，Vehicle 收到前台节拍时读取最新值 battery_code，采样逻辑见 [battery_app.hpp](Vehicle/battery_app.hpp)。
