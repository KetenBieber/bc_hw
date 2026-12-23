# 学会使用systemview调试



## 移植部分

最小业务代码插入：



### 原生中断插入检测点

SystemView会在 SEGGER_SYSVIEW.c，内部会调用：

```
v = SEGGER_SYSVIEW_GET_INTERRUPT_ID();
```

在当前 Cortex-M3 配置下，这个宏通过读取内核 ICSR 寄存器中的活动异常编号来获取当前 ISR。

等效理解为：

```
uint32_t interrupt_id = SCB->ICSR & 0x1FF;
```

当 CPU 进入不同中断时，硬件自动更新当前活动异常编号。

```
进入 main         → 0
进入 PendSV       → 14
进入 SysTick      → 15
进入 TIM3         → 45
进入 EXTI15_10    → 56
```

原始CubeMX生成代码：

```c
void TIM3_IRQHandler(void)
{
    /* USER CODE BEGIN TIM3_IRQn 0 */
    /* USER CODE END TIM3_IRQn 0 */

    HAL_TIM_IRQHandler(&htim3);

    /* USER CODE BEGIN TIM3_IRQn 1 */
    /* USER CODE END TIM3_IRQn 1 */
}
```

封装完SystemView之后，只需要如此修改：

```c
void TIM3_IRQHandler(void)
{
    /* USER CODE BEGIN TIM3_IRQn 0 */
    IRQ_TIMING_BEGIN();

    /* USER CODE END TIM3_IRQn 0 */

    HAL_TIM_IRQHandler(&htim3);

    /* USER CODE BEGIN TIM3_IRQn 1 */
    IRQ_TIMING_END();

    /* USER CODE END TIM3_IRQn 1 */
}
```

在irq_timing.h中可以查到：

```c
#define IRQ_TIMING_BEGIN() \
    const IrqStamp irq_stamp = IrqTimingEnter()

#define IRQ_TIMING_END() \
    IrqTimingExit(irq_stamp)
```

展开之后，实际相当于：

```c
void TIM3_IRQHandler(void)
{
    const IrqStamp irq_stamp = IrqTimingEnter();

    HAL_TIM_IRQHandler(&htim3);

    IrqTimingExit(irq_stamp);
}
```

继续进入 InterruptTiming.cpp。

进入中断：

```c++
extern "C" IrqStamp IrqTimingEnter(void) {
    Guard lock;

    if (!clock_hz)
        return {};

    const auto stamp = Snapshot();

#if BC_HW_SYSTEMVIEW
    SEGGER_SYSVIEW_RecordEnterISR();
#endif

    return stamp;
}
```

退出中断：

```c++
extern "C" void IrqTimingExit(IrqStamp stamp) {
    Guard lock;

    if (!clock_hz)
        return;

#if BC_HW_SYSTEMVIEW
    SEGGER_SYSVIEW_RecordExitISR();
#endif

    completed = stamp.completed
              + (DWT->CYCCNT - stamp.start);
}
```

你可以看到，这两段代码同时完成了两套工作。

| 操作     | 自研 DWT         | SystemView     |
| -------- | ---------------- | -------------- |
| 中断进入 | 保存时间快照     | RecordEnterISR |
| 中断退出 | 更新累计抢占时间 | RecordExitISR  |



### 普通函数插入检测点

普通函数没有硬件提供的异常编号，所以需要我们自己指定 Marker ID。

拿姿态解算为例：

打开 GyroEstimator.cpp。

```
void GyroEstimator::Update(
    const ImuData &imu,
    std::uint32_t sequence,
    std::uint32_t timestamp_ms,
    DWTInterface &clock) noexcept {

    if (timestamp_ms - imu.configured_ms < 200)
        return;

#ifdef BC_HW_IRQ_TIMING
    InterruptTiming scope(
        timing,
        Board::kImuAttitudeMarker);
#endif

    // 坐标转换
    // 零偏更新
    // 姿态融合
    // 发布姿态
}
```

我们只创建了一个局部对象：

```
InterruptTiming scope(timing, 1);
```

其中：

| 参数     | 含义                              |
| -------- | --------------------------------- |
| `timing` | 本地 DWT 性能统计结果的存储位置   |
| `1`      | SystemView 中的 IMU_Attitude 编号 |

这里采用了 C++ RAII 机制 —— 构造函数负责记录开始，析构函数负责记录结束。



### 内存开销方面

当前 SystemView 默认上行缓冲区为 1024 B。



### 实践

#### 场景一：新增一个普通任务

假设未来我们加入运动规划算法。

第一步，定义编号

在 `BoardConfig.hpp` 中：

```c
inline constexpr unsigned kMotionMarker = 3;
```

第二步，注册名称

在 `DescribeVehicle()` 中：

```c
SEGGER_SYSVIEW_NameMarker(
    Board::kMotionMarker,
    "Motion_Planning");
```

第三步，创建统计对象并插入测量点

```c++
#include "InterruptTiming.hpp"
#include "BoardConfig.hpp"

#ifdef BC_HW_IRQ_TIMING
TaskTiming motion_perf{};
#endif

void MotionPlanning() {
#ifdef BC_HW_IRQ_TIMING
    InterruptTiming scope(
        motion_perf,
        Board::kMotionMarker);
#endif

    // 原有运动规划代码
}
```

完成之后，就可以同时获得：

- Watch 中的 `motion_perf` 性能统计。
- SystemView 中的 `Motion_Planning` 测量事件。

#### 场景二：只测量函数内部的一段代码

利用 C++ 局部作用域即可。

```c++
void Update() {
    ReadSensor();

    {
#ifdef BC_HW_IRQ_TIMING
        InterruptTiming scope(fusion_perf, 3);
#endif

        CalculateFusion();
    }

    Publish();
}
```

此时测量范围严格限制在这对大括号内部。

#### 场景三：新增一个硬件中断

假设以后加入 USART1。

```c
void USART1_IRQHandler(void)
{
    /* USER CODE BEGIN USART1_IRQn 0 */
    IRQ_TIMING_BEGIN();
    /* USER CODE END USART1_IRQn 0 */

    HAL_UART_IRQHandler(&huart1);

    /* USER CODE BEGIN USART1_IRQn 1 */
    IRQ_TIMING_END();
    /* USER CODE END USART1_IRQn 1 */
}
```

然后在系统描述中注册名称：

```c
SEGGER_SYSVIEW_SendSysDesc("I#53=USART1");
```

STM32F103 的 USART1_IRQn 为 37，加上 16 即为异常编号 53。

中断入口内部不需要再手动传入编号。





## 软件使用

针对页面进行学习：

![SystemView](systemview.assets/SystemView.png)  





认识Timeline 中的每一个ISR：

ISR 47

ISR 15

ISR 33 ...

结合 STM32F103 的中断向量表和当前工程配置，可以得到：

| SystemView | 实际中断      | 在我们工程中的职责     |
| ---------- | ------------- | ---------------------- |
| 🔵 ISR 47   | I2C1_EV       | IMU 硬件 I²C 事件处理  |
| ISR 15     | SysTick       | HAL 系统时基           |
| ISR 33     | DMA1 Channel7 | I²C 接收 DMA           |
| 🟢 ISR 56   | EXTI15_10     | MPU6050 数据就绪通知   |
| ISR 27     | DMA1 Channel1 | 轮速采集 DMA           |
| ISR 31     | DMA1 Channel5 | 轮速采集 DMA           |
| 🟠 ISR 14   | PendSV        | 电机速度估计与闭环控制 |
| 🔴 ISR 45   | TIM3          | 5 ms 控制节拍通知      |

这里的编号是 Cortex-M 异常编号

普通外设中断满足：

SystemView ISR ID=IRQn+16

例如：

```
TIM3_IRQn = 29;
```

所以：

29+16=45

截图中的 ISR 45 就是 TIM3。



![image-20261223150540186](systemview.assets/image-20261223150540186.png)  

具体看到这里，31.6 ms     Marker Center

意味着当前整个横向视野覆盖31.6ms。



![image-20261223150932220](systemview.assets/image-20261223150932220.png)  

通过ISR14 定位到 PendSV，并且可以很清楚看到，速度环确实是以5ms （200hz）在稳定运行。



可以直接暂停record，然后拉时间片检查

发现你在缩放中间Timeline时，下面CPU Load 的形状也会变化，可以这么看：

关系是比如你上面设置了31.6 ms 的横向视野，下面CPU Load就是对应将31.6ms 的时间窗口划分成了100个小区间。
$$
\frac{31.6ms}{100} = 316us
$$
也即每一根柱子都代表一个316us的时间区间

假设某段时间内执行了：

| 执行内容    |   耗时 |
| ----------- | -----: |
| PendSV      | 200 μs |
| SysTick     |   5 μs |
| DMA         |  10 μs |
| Idle 上下文 | 101 μs |

那么柱子的对应颜色高度会反映这一时间区间内各执行上下文的占比。





当然前面发现如果都只看ISR 编号对应找很麻烦，那其实很容易，可以在程序里加标志

代码添加示例：

```c++
void DescribeVehicle() noexcept {
    SEGGER_SYSVIEW_SendSysDesc(
        "N=bc_hw,D=STM32F103,"
        "I#14=PendSV_Motor,I#15=SysTick");

    SEGGER_SYSVIEW_SendSysDesc(
        "I#27=DMA1_L_Wheel,I#31=DMA1_R_Wheel,"
        "I#32=DMA1_IMU_TX,I#33=DMA1_IMU_RX");

    SEGGER_SYSVIEW_SendSysDesc(
        "I#44=TIM2_L_Encoder,"
        "I#45=TIM3_Tick,"
        "I#46=TIM4_R_Encoder,"
        "I#47=I2C1_Event,"
        "I#48=I2C1_Error,"
        "I#56=EXTI_IMU_DRDY");

    SEGGER_SYSVIEW_NameMarker(
        Board::kImuAttitudeMarker,
        "IMU_Attitude");

    SEGGER_SYSVIEW_NameMarker(
        Board::kMotorControlMarker,
        "Motor_Control");
}

int main(int argc, char** argv){
    ...
        
    // 通过回调形式注入SEGGER 初始化源码
    SEGGER_SYSVIEW_Init(hz, hz, nullptr, DescribeVehicle);
    ...
}

```

> 两种不同的名称注册机制：
>
> 1. 中断名称：
>
> ```c++
> SEGGER_SYSVIEW_SendSysDesc("I#14=PendSV_Motor");
> ```
>
> 这是 SystemView 定义的描述格式。
>
> 2. 普通代码段名称
>
> ```c++
> inline constexpr unsigned kImuAttitudeMarker = 1;
> inline constexpr unsigned kMotorControlMarker = 2;
> 
> SEGGER_SYSVIEW_NameMarker(1, "IMU_Attitude");
> SEGGER_SYSVIEW_NameMarker(2, "Motor_Control");
> ```
>
> 建立映射



![image-20261223153829348](systemview.assets/image-20261223153829348.png)  





这里下面是一个分析场景：姿态更新环被其他环节直接相互打断时：（由于姿态环放在了主程序，所以优先级是最低的）

![image-20261223154054444](systemview.assets/image-20261223154054444.png)  

我们通过Systemview可以很直观地观察到：

```
IMU_Attitude:

被SysTick打断

继续解算

被DMA1_L_Wheel打断

继续解算

被DMA1_R_Wheel打断

继续解算

被PendSV_Motor打断（速度环）

-- 发生控制Policy 打断（TIM3_Tick）

继续解算

结束
```

我们就可以分析，抢占它的中断有

| 中断         |           耗时 | 占总经过时间 |
| ------------ | -------------: | -----------: |
| SysTick      |       5.472 μs |        0.61% |
| DMA1_L_Wheel |       6.583 μs |        0.73% |
| DMA1_R_Wheel |       7.694 μs |        0.86% |
| PendSV_Motor |     247.736 μs |       27.66% |
| **合计**     | **267.485 μs** |   **29.86%** |

继续展开 PendSV。

```
PendSV_Motor                     247.736 μs
├── 进入 Motor_Control 前          7.278 μs
├── Motor_Control               234.597 μs
│   ├── 自身执行                 225.403 μs
│   └── TIM3_Tick                 9.194 μs
└── Motor_Control 结束后           5.861 μs
```

因此，实际电机控制测量区域扣除已记录抢占后的执行时间为：
$$
234.597-9.194 =  225.403 μ s
$$
整个 PendSV 扣除 TIM3 后为：
$$
247.736-9.194 =238.542 μ s
$$
这约 13.139 μs 的差值包含电机测量窗口之外的调度逻辑及探针开销。

现在，我们已经可以明确区分三个时间了。

| 研究对象      | Elapsed |     IRQ |   Execution |
| ------------- | ------: | ------: | ----------: |
| IMU_Attitude  | 895.750 | 267.485 | **628.265** |
| PendSV_Motor  | 247.736 |   9.194 | **238.542** |
| Motor_Control | 234.597 |   9.194 | **225.403** |

单位均为 μs。Execution 仍然包含软件探针未覆盖的异常进出开销及总线等待