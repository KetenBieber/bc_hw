# 单轮开环辨识与手动选段

每次采一只轮，J-Scope 导出完整 CSV。先看图，确定文件名与起止秒数，再用指定区间拟合。原始文件保留完整，后续可以重新选段。当前没有接入 main_loop，固件不会自动驱动电机做实验。

## J-Scope 只需观察五个变量

接入实验任务后，从当前 ELF 选择 [VehicleBench.cpp](VehicleBench.cpp) 中 `MotorId::Scope` 下的变量。重新编译后重新核对符号地址。未接入时链接器可能移除未引用符号。

| 变量 | 含义 |
|---|---|
| elapsed_us | 固件本次试验相对时间，μs |
| encoder_count | 输出轴相对起点的累计计数，前进为正 |
| supply_voltage | 供电电压，V，按 ADC × 3.3 × 11 / 4095 换算 |
| duty_permille | 下发到驱动的有符号千分比，前进为正 |
| speed_rpm | 上一拍到当前拍的未滤波转速，首拍记零 |

先开始观察，再启动试验。Done 后停止观察，导出 CSV，记下轮侧、工况和附加惯量。一次文件只保留一次试验。异常结束的记录仅供排查。

调试器与固件异步采样。连续相同时间只保留最后一行，时间回退时需要分开导出。五个字段无法保证同时读到，尤其要核对阶跃附近的时间间隔和命令。若漏掉了电压切换，重新采集该段。原始 CSV 不会被改写。

## 三组实验的曲线与选段依据

1. **多档恒压**。基础惯量下逐档改变电压。每档选等效输入平稳、转速围绕固定均值波动且累计计数近似直线的一段。避免包含起转和调速过程。至少选三个不同转速的工作点，便于检查残差。
2. **基础惯量阶跃**。保留施加电压前的零命令静止段、起转延迟、升降速过程和新稳态。模型从静止积分，不能从已经转动的中段开始。
3. **附加惯量阶跃**。装上已知的输出轴附加惯量，重复相同激励和采样周期。应看到加速变慢，稳态速度大致相同。若稳态明显偏移，先检查供电和附加摩擦。

[模拟数据交互图](../../../build/scope-sim/review.html)中可切换文件并拖选时间。比如 `steady.csv 0.8–1.3 s`。图中供电、等效输入、计数、转速共用同一时间轴。无需手工裁剪 CSV。

[records.py](records.py) 按列名读数，支持逗号、分号和制表符，允许有额外的调试器时间列。未导出 speed_rpm 时按计数差和时间差计算。每圈计数默认取 [BoardConfig.hpp](../BoardConfig.hpp) 的 1560。下列可选命令仅在第一个 CSV 旁生成同名 HTML，不执行拟合。

```powershell
python -B App/Vehicle/Identification/records.py steady.csv base.csv loaded.csv
```

## 采集任务每拍先读反馈再下发电压

[Trial](Trial.hpp) 按 Segment 的持续拍数和偏置电压生成恒压与阶跃。可选的幅值和起止频率用于扫频。首尾为零命令，首拍建立时间与计数原点。末段结束后再采一次终点。Done 表示已撤销命令，轮子仍可能在转动。

[VehicleBench](VehicleBench.hpp) 读取 ADC、DWT 时间和编码器，用 Trial 计算占空比，驱动写入成功后发布本拍变量。第 k 拍的命令对应从 k 到 k+1 的区间。桥接线需要的符号转换仅在驱动侧处理。J-Scope 负责保存历史，固件只保留当前拍。

```cpp
#include "Identification/VehicleBench.hpp"

MotorId::VehicleBench bench;

bool StartTrial(MotorId::Wheel side, MotorId::Settings settings,
                const MotorId::Segment *plan, std::size_t length) {
  return bench.Begin(side, settings, plan, length);
}

bool SampleOnce() {
  return bench.Tick();
}

bool CancelTrial() {
  return bench.Cancel();
}
```

- 硬件由 [Hardware.cpp](../Hardware.cpp) 初始化。调用者先停止常规轮速控制和其他 ADC 消费者，取得两桥的独占使用权，再调用 StartTrial。计划数组在运行期间必须保持有效且不可修改。每次只对指定的一只轮施加激励。
- 按指定周期在前台调用一次 SampleOnce。Tick 返回 true 后还需看 `bench.Run().Status()`。Running 表示继续，Done 表示终点已发布且撤销命令成功。此后不再调用 Tick。取消时必须检查 CancelTrial 的结果。
- Begin 或 Tick 失败时查看 `bench.Run().Failure()`。Plan 表示配置或准备条件错误。Timing、Adc、Supply、Moving 和 Range 分别表示间隔、ADC、供电范围、初始运动和数值范围异常。Drive 表示写入失败，Stop 表示撤销失败并已尝试停 PWM。Aborted 表示主动取消。出现故障先排查，再决定是否重新开始。直接使用纯计算 Trial 时，Abort 只改变状态，撤销驱动是调用者的责任。
- `period_us` 和 `tolerance_us` 定义允许的相邻时差，时间戳按无符号微秒差处理回绕。检查在下一次 Tick 才能执行，任务停转时不能自行断电。当前没有硬件过流检测、独立失联停机或堵转保护。实板运行前需要独立限流、断电手段、可靠固定、检查输出方向并实测任务最坏耗时。反向、扫频只在模拟中验证。
- `min_vm_v`、`max_vm_v` 和 `max_permille` 必须来自实际台架。ValidPlan 按最低 VM 检查峰值请求。运行时拒绝电源越界和超限命令，避免把饱和输入误当作计划电压。

## 只有明确提供的区间参与拟合

[identify.py](identify.py) 用累计计数换算输出轴角度，单位 rad。稳态速度取角位移除以实际时间，单位 rad/s。等效输入取供电电压乘有符号千分比再除以 1000，按时间加权。此估计未计入驱动压降和 PWM 定时器取整。

稳态工作点拟合 $U=k_S\operatorname{sgn}(\omega)+k_V\omega$。两组阶跃分别按实际时差积分，以角位移残差估计 $k_{A0}$ 和 $k_{A1}$ 及共同的整拍延迟。用已知附加惯量恢复力矩尺度。

$$
A=\frac{J_{add}}{k_{A1}-k_{A0}},\qquad J_0=A k_{A0},\qquad B=A k_V,\qquad C=A k_S.
$$

若差值很小，测量误差会被放大。差值非正时拒绝恢复参数。Model.torque 返回轴侧力矩，Model.feedforward 返回给定目标角速度和角加速度的参考电压。两者均未接入控制循环。

以下为分析侧调用示例，仅使用模拟数据。window 接收固件时间轴上的秒数，包含两端范围内的样本。最后一个样本用于闭合位移区间。附加惯量单位 kg·m²，延迟搜索上限按拍给出。可选 checks 传入独立的基础惯量验证记录。

```python
from records import load_csv
from identify import identify

s = load_csv("steady.csv")
points = [s.window(0.8, 1.3), s.window(2.0, 2.5), s.window(3.2, 3.7)]
base = load_csv("base.csv").window(0.05, 2.1)
loaded = load_csv("loaded.csv").window(0.05, 2.1)
identify(points, base, loaded, added_kg_m2=0.0012, max_delay_ticks=3, output="result")
```

[主机模拟](../../../tests/test_identification.py)使用 NumPy、SciPy 和已编译的主机测试程序。下面的命令生成模拟 CSV、检查页、model.json 和独立验证误差 validation.csv。它仅用于回归测试。

```powershell
python -B tests/test_identification.py build/host-regression/identification.exe build/scope-sim
```
