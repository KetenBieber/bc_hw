# 固件入口和构建

仓库仅构建 Vehicle 固件 `bc_hw`。首次构建先初始化 Fusion 和 [DAQP](../third_party/README.md) 子模块。当前轮速闭环仍使用 PID。

```powershell
git submodule update --init third_party/Fusion third_party/daqp
cmake --preset Debug
cmake --build --preset Debug
```

Release 使用同名目标，将上述 Debug 换成 Release。输出位于 build/Debug 或 build/Release，每个目标生成同名 .elf、.hex、.map。Ozone 选择与实际烧录固件匹配的 ELF。

| 目标 | 入口 | 观察和验收 |
|---|---|---|
| bc_hw | [正式应用](Vehicle/main_loop.cpp) | 双轮 DMA 每 5 ms 配对一次，由 PendSV 更新轮速。姿态由 PA12 独立触发。查看 Hardware::left_motor、Hardware::right_motor、imu_data 和 gyro.latest_。左轮 left_driver（TIM1 CH4）配 left_encoder（TIM2），右轮 right_driver（TIM1 CH1）配 right_encoder（TIM4）；PWM 初值为 0，轮速目标由全局 target_left_rpm / target_right_rpm 设定（rpm，前进为正），目标为零时仍执行 PID。两桥原始负命令均对应前进，策略网络未接入 |

Debug 和 Release 的前台均持续轮询 IMU。验证方式见[主机回归](../tests/README.md)。

## Vehicle 在启动控制节拍前建立反馈并将输出清零

[平台入口](../Core/Src/main.c) 完成 GPIO、DMA、TIM1 至 TIM4、I²C1 和 ADC1 的 CubeMX 初始化后，调用一次 [appInit](Vehicle/main_loop.cpp)。启动顺序由应用入口决定，每组硬件的操作在 [Hardware.cpp](Vehicle/Hardware.cpp) 中实现。

| 调试器中的 `app_init_stage` | 该阶段执行的操作 |
|---|---|
| `Platform` | 启动电池 ADC，核对 TIM3 更新频率，初始化 DWT 和 I²C 总线 |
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

### 手动运动记录

使用与板上 Release 固件匹配的 build/Release/bc_hw.map，在仓库根目录运行 `python App/Vehicle/record_motion.py 602712882 100 build/motion2.csv`。参数为探针序号、秒数和新文件路径。需要 Windows x64 Python 和 PATH 内的 JLink.exe。固定使用当前 STM32F103C8 和 GyroEstimator 内存布局，结构调整后须核对偏移。保持动力隔离，手扶车体，缓慢倾斜、停稳、回正、转向并回转。首次连接前确认运行的是零输出测试固件。

脚本只读取两次一致的快照。ms 为板上事件时间，wx/wy/wz 为去偏角速度（°/s），roll/pitch/yaw 为角度（°）。用 updates 增量和 ms 差求板上频率，gaps 为累计间断次数。CSV 为抽样，valid 为发布时标记，不能代替实时过期判断。比较相对变化，后倾时 pitch、wy 应减小或为负，右转时 yaw 减小、wz 为负。手持无角度基准时仅验证方向和跟踪。

## 单轮开环辨识与手动选段

[系统辨识说明](Vehicle/Identification/README.md)列出了 J-Scope 观测变量、CSV 曲线与手动选段方法，以及两组惯量阶跃的拟合过程。辨识源码仅保留归档，固件和主机回归均不再编译该目录。

## PendSV 执行速度环，前台管理其他任务

[入口](Vehicle/main_loop.cpp)将 DMA1 通道 1、5 的中断交给同一双轮采集器。每路每 100 点完成一块，后到的一路匹配同序号块后挂起 PendSV。[电机任务](Vehicle/motor_app.cpp)在 PendSV 内完成测速、PID 和输出。前台不要再调用旧的 `MotorApp::Control(tick)`。模式选择与计时见[双轮采样](../.agent/resources/MG513DmaSpeed.md)。

前台每轮调用 [ImuApp::Service](Vehicle/imu_app.cpp)。TIM3 暂时维持 5 ms 通知，前台有新通知时依次执行 [BatteryApp::Sample](Vehicle/battery_app.cpp) 和 [ImuApp::Configure](Vehicle/imu_app.cpp)，积压时只执行一次。TIM3 在直接 CNT 模式下还负责请求 PendSV，在 DMA 模式下只监测采集进度。日后改变 TIM3 周期前，需迁移直接 CNT 时基、采集失联检查和前台通知。

前台用 `MotorApp::SetTargets(left_rpm, right_rpm)` 提交目标。短临界区保护两个值并恢复原中断屏蔽状态。PendSV 读取最近一对已提交目标，独占 PID 和电机输出。禁止在中断中等待前台。

## Vehicle 轮速控制

[EncoderSpeed](Vehicle/EncoderSpeed.cpp) 换算计数方向和转速，[MG513Motor](../Module/MG513Motor.hpp) 通过 Count()、PositionTurns()、SpeedRpm() 提供计数、圈数和当拍反馈转速。启动或停轮复位后首个有效块仅观测，第二个有效块开始直接用 feedback_rpm 运行 PID。正式配置优先使用 M/T，保留无新边沿时的短时保持和 M 法回退。积压时跳过旧拍，不补跑 PID。传输错误、过捕获或采集失联时停轮并锁存故障。

保留调试变量 `target_left_rpm` / `target_right_rpm`（rpm，前进为正），仅供观察。SWD 分两次写入会绕过成对提交保护。[轮速 PID](Vehicle/WheelSpeedController.hpp) 拒绝超过 ±280 rpm 的目标，输出限制为 ±1000‰。零目标仍保留积分。

**手动选择轮速实验**。需要实验时，在 appLoop 的 TIM3 通知分支取消注释 [`ep_set_target();`](Vehicle/motor_app.cpp)。声明见 [motor_app.hpp](Vehicle/motor_app.hpp)。未调用时实验不会运行，链接器可能移除未引用的符号。启用后每拍覆盖双轮目标，调试器通过 SWD 写 32 位无符号变量 `ep_select`，SWO 用于观测。不要再直接写两轮目标。

| ep_select | 两轮同向指令 | 计划时长 |
|---|---|---|
| 0 或未知编号 | 持续给零目标 | 直到重新选择 |
| 1 | ep01 多幅值，维持时间交替为 1 s、2 s | 22 s |
| 2 | ep02 低速，每段 1 s | 13 s |
| 3 | ep03 非零阶跃，每段 1 s | 11 s |
| 4 | ep04 正反转，每段 1 s，保留连续零段 | 15 s |
| 5 | ep05 幅值 30 rpm，0.5、1、2、3、5 Hz 各 5 周期 | 约 20.167 s |

每拍读取一次选择值。切组立即从首段开始，组末保持零目标。重跑同组先写 0，至少等一次实际调用再写回原编号。只改变目标，不清除 PID 历史。零目标不等于断开驱动。

使用 DWT 64 位微秒时间线，72 MHz 下底层计数器约 59.65 s 回绕，须在此之前持续读取以维护时间线。以首次观察到新编号的时刻为起点，漏拍后跳过已结束的段，不补发旧命令。频点从零相位起算。每拍最多检查本组的段数，含正弦计算的 5 ms 预算待实测。

MG513Motor 对两桥取反（原始负命令对应前进）。测速或控制失败时撤销输出并重置两路状态。尚未带载验收。ADC1_IN6 连续转换，Vehicle 每个轮速周期读取最新值 battery_code，采样逻辑见 [battery_app.cpp](Vehicle/battery_app.cpp)。
