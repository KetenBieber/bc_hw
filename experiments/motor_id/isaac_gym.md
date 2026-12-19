# MG513P30 / TB6612 与 Isaac Gym

[原始标定与 SI 值](mg513.json)来自用户提供的 12 V 参数。传动比按项目 30∶1。左右轮正向均为车体前进，当前 B570 驱动两路 SetDrive 负号对应前进。balancecar_ref.urdf 两轮关节轴均为 +Y。用户确认历次电机实测均装胶轮、车体固定架空。下文“输出空载”指厂家标定条件，实测含胶轮惯量，尚未施加地面负载。

## 参数分层

| 原始数据 | SI 或推导 | 在模型中使用 |
|---|---|---|
| 裸电机 L = 4.45 mH | 0.00445 H | 电流动态，Gym 内置速度驱动无对应字段 |
| 裸电机 R = 2.3 ± 0.5 Ω | 1.8～2.8 Ω，L/R 标称 1.93 ms | 电流、铜耗与电压限制，不填 friction |
| 裸电机 Ke = 0.00103 V/rpm | 0.00983578 V·s/rad | 反电动势，使用电机轴转速。折到输出轴约 0.29507 V·s/rad |
| 裸电机 Kt = 0.00984 NMVA | 原单位照录。候选 0.00984 N·m/A，未核实 | 与 SI 制 Ke 数值相符。待确认后用于电流转力矩，不直接填 damping |
| 输出空载 366 ± 26 rpm | 38.33 ± 2.72 rad/s | velocity 名义参考。空载点不等同于硬限速，不能保证带载达到 |
| 输出额定 293 ± 21 rpm | 30.68 ± 2.20 rad/s | 额定负载校核点。可作为策略目标裁剪的初始参考，第七轮装轮架空闭环已测到 280 rpm |
| 输出额定 1 kg·cm | 按 kgf·cm 为 0.09807 N·m | 连续工作参考，可作为保守仿真试验的 effort 候选，非已辨识极限 |
| 输出堵转 4.5 kg·cm | 0.44130 N·m | 零速短时标定点。禁止作为全速持续力矩。未实测堵转 |
| 约 4 W | 额定点乘积 0.0980665 × 30.6829 ≈ 3.01 W | 原功率定义待核对，不直接作为机械功率上限 |

输出轴数据已包含减速箱，不再乘 30。速度—力矩直线由堵转和空载两端构造时，其斜率约 0.01151 N·m·s/rad，仅是全压近似包络斜率，不能替代速度环增益。12 V / 2.3 Ω 的理想电阻限流估计为 5.22 A，未含桥压降及电流限制。台架电源限流值不等于电枢瞬时电流，不做实物堵转试验。

## 当前 Gym 设计与验收（DR-0051）

**策略看到的是带速度闭环的车轮。** 相同初态、负载和目标序列下，仿真轮速随时间的变化应接近实车。控制目标是复现从轮速指令到实际轮速的响应，不能直接把仿真轮速写成目标值。接触、惯量和外力仍通过物理求解影响轮速和车体。

- 实车链路为左右轮角速度目标 → 200 Hz 前馈与 PI → PWM、TB6612、电机和胶轮 → 编码器。实车以 20 ms 滑窗测速，每 5 ms 更新一次。
- Gym 链路为策略共同项和差动项 → 左减右加得到两轮目标 → 执行器模型 → 关节力矩 → PhysX → 关节位置与角速度。控制和策略观测目前直接读 dof_vel。回放评分用 20 ms 位置差分对齐编码器口径，训练观测的延迟和量化尚未对齐。不能把已拟合的等效延迟再无条件叠加到测速路径。
- 工程位于 E:/balancecar_gym。legged_gym/envs/base/legged_robot.py 的 step 在外层调用一次 render，然后四次计算并写入力矩、simulate、刷新 DOF 状态。base_task.py 的 render 仅在存在 viewer 时处理显示。balancecar/balancecar_env.py 的 _compute_torques 使用显式速度 P，两任务均为 DOF_MODE_EFFORT，原生 drive 刚度和阻尼清零。

|对象|当前仿真时间|作用|
|---|---|---|
|策略与外层环境步|decimation × dt = 20 ms|50 Hz 更新一次动作，四拍保持相同动作|
|外部速度控制|dt = 5 ms|200 Hz 按当前速度重新计算力矩，写入 set_dof_actuation_force_tensor|
|PhysX 内部积分|dt / substeps = 5 ms|当前 substeps=1。改为 2 后每次 simulate 内推进两次 2.5 ms，不额外调用 Python 控制器|
|Viewer|每个外层步至多一次常规绘制|可关闭。实际画面帧率和运行耗时不能用作仿真时钟|
|执行器响应|随输入、状态与负载变化|拟合延迟左 15 ms、右 20 ms，另有限斜率和惯性。响应时间不能用 dt 代替|

仿真时间 0、5、10、15 ms 四次更新力矩，20 ms 接收下一动作。若从全零历史开始，目标由零变为恒定正值，左轮参考在 15 ms 首次变化，右轮在 20 ms 首次变化。对应物理步结束后才能读到这次力矩产生的速度变化。若只需提高积分精度，可先扫描 substeps。若改外部 dt，必须同时复核策略抽取、速度环调用间隔、历史队列和每拍参考增量。bench_reference.py 当前明确要求 5 ms。

### 方案选择与对照

保留 balancecar，另由 envs/__init__.py 注册 balancecar_bench07。新增 balancecar/bench_config.py、bench_reference.py，balancecar_env.py 按开关调用并在单环境复位时清除其历史。URDF 未改。原任务速度 P 同为 0.0115，动作共同项满量程 38.327 rad/s。新任务采用分轮延迟、参考限斜率、分轮速度 P、±280 rpm 指令上限，关闭额外随机动作延迟和 DOF 摩擦，保留地面接触摩擦与 0.441 N·m 力矩上限。参数、对比和拟合依据见[第七轮](bench_07/README.md)。选择显式控制便于分轮模拟历史和限斜率。下节的内置速度驱动仅作备选。

对照复现时在第七轮 replay.py 临时副本中只改 params.substeps 为 2，跳过保存 gym_forward.csv，保持 5 ms 外部步长和相同目标。固定基座、无画面、PhysX CPU，正向保留阶跃 ff_6_1 的仿真对实测 MAE 如下。

|substeps|原模型左/右 rpm|新模型左/右 rpm|
|---|---:|---:|
|1|27.47 / 28.04|2.85 / 2.67|
|2|19.84 / 20.50|2.67 / 2.53|

此对照说明数值积分设置会影响误差，增加子步未消除原模型逐拍振荡。两种设置均未渲染。先用相同指令核对启动、上升、超调、稳态、相位和逐拍速度，再比较受载扰动后的恢复。改变步长后需重新验证，不能据此认定数值收敛或落地等效。

### 尚未对齐的换向与负载

固件 [WheelSpeedController](../../Algorithm/WheelSpeedController.hpp) 遇到反向目标先撤销输出、清积分，连续 40 ms 编码器无变化才解除方向锁，下一拍再判断能否反向。第六轮 [40 rpm 停机记录](bench_06/trials.csv) lf_6_1、rf_6_1 在撤销后约 355 / 270 ms 最后一次计数变化，试验插入了 1 s 零目标，未测直接反转。新模型允许有符号力矩过零，未复现方向锁。主动制动与受限换向仍是候选，未修改实板保护。下阶段应先实测过零、低速往复与已知负载扰动，核对力矩能力、延迟和反馈口径，随后重评模型。架空结果不能证明平衡性能。

接口依据见 Isaac Gym [时间步与子步](https://docs.robotsfan.com/isaacgym/programming/tuning.html)、[力矩张量](https://docs.robotsfan.com/isaacgym/programming/tensors.html)和[图形更新](https://docs.robotsfan.com/isaacgym/programming/graphics.html)。

## 早期 Gym 接入备选

策略跟踪车体线速度和偏航角速度，下发左右轮 rad/s。[gym_wheels.py](gym_wheels.py)只写两个 actor 局部轮关节，调用时显式传入左右 damping 和 effort_nm，未辨识字段在 JSON 中为 null。全局速度目标张量使用仿真域索引，并同步转换反馈符号。当前 balancecar 任务未调用此示例。

- 内置模式设 driveMode=DOF_MODE_VEL，stiffness=0。damping 为速度误差到力矩的增益，单位 N·m·s/rad，必须在确定轮组惯量、摩擦、仿真步长和实车闭环之后回放拟合。effort 是常数力矩限幅，单独不能再现高速扭矩下降。velocity 设定后应通过 get_actor_dof_properties 回读并检查实际速度。
- armature 在已知裸转子惯量时可从 30²·Jm 加上传动件折算惯量估算，避免与 URDF 重复。friction 为关节摩擦系数，不能直接填死区占空比。两项本轮不改。车轮连续转动，不因额定转速设置位置上下限。
- 若需仿真电流和换向过程，可沿用当前 DOF_MODE_EFFORT，内置 stiffness、damping 均置零，显式更新实车 PI 和执行器。电动状态近似 L·di/dt = Varm − R·i − Ke·30·ωwheel，τwheel ≈ η·30·Kt·i。Varm 需考虑实际 PWM、驱动压降与续流。效率、制动路径、电流上限、负载惯量均待辨识。电流时间常数短，优先解析离散或子步积分。策略动作仍为轮速。
- 参考 [Isaac Gym 驱动接口](https://lequn-f.github.io/isaacgym/programming/physics.html)、[NVIDIA DOF 属性说明](https://forums.developer.nvidia.com/t/carb-gymdofproperties-documentation/196552) 和 [TB6612FNG 功能表第 4 页](https://toshiba-semicon-storage.com/info/datasheet_en_20141001.pdf?did=10660&prodName=TB6612FNG#page=4)。

## 第三轮架空实验

[原始记录](bench_03/trials.csv)和[汇总](bench_03/summary.csv)由同目录 summarize.py 复算。trial 格式为轮向、占空千分比、轮次。0 表示降档。VM 列为 12 V 设定值。沿用 1560 计数/圈。每方向两次从 10% 保持 400 ms 后降至 5%，每 450 ms 减少一个百分点，过去 100 ms 净计数绝对值小于 2 则提前撤销。最低完成档以完整 450 ms 计，速度取末 200 ms。左轮 3%、右轮 4% 均重复通过，下一档均提前退出。更慢的爬行可能被保护条件截断，不宣称物理极限。

每方向另测 10%、15%、20% 各 1 次，保持 1 s 后调用旧版 SetDrive(0)，当时 IN1、IN2 和 PWM 都为低；芯片表未明确列出该组合。当前 SetDrive(0) 只将 PWM 置低并保留方向脚，历史记录不能说明当前零命令对应的输出状态或制动响应。撤销后记录 1 s，以最后一次计数变化估计停转，采样 5 ms，不能判定亚计数运动。20% 余转为左前 378、左后 416、右前 295、右后 231 计数。两侧撤销时初速不同，需等初速测试后才能分离摩擦和惯量影响。不能将该时长直接用作闭环时间常数。
