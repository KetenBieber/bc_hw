# MG513P30 / TB6612 轮端辨识

[电机规格与仿真接口](isaac_gym.md)保留用户提供的参数。当前固件的采集流程与安全条件见 [Identification](../../App/Vehicle/Identification/README.md)。以下是独立的单次阶跃拟合工具，合成测试仅验证算法。

## 单次阶跃数据约定

每个 CSV 只含一轮、一个方向、一次从静止到恒定占空再回零的完整记录。列名如下。

```
time_us,wheel,applied_permille,forward_count,vm_v
```

时间为单调递增的板端微秒。wheel 取 left 或 right。每行先锁存有符号扩展累计计数，再写入本行命令。applied_permille 是成功执行的有符号千分比，以车体前进为正。vm_v 是驱动供电实测伏数，只有表计时可重复填写该次观测值，另记测量条件，无法据此排除瞬时压降。异常中止的试验单独保留，不用于标定。

至少 5 帧静止、30 帧恒定命令和 1 帧归零。保留停止后的减速数据，当前仅拟合通电段。模型为一阶加延迟，直接拟合位移。令 z=max(t−L, 0)，预测累计计数增量为 v∞·[z−τ(1−exp(−z/τ))]。v∞ 单位为计数/s，L 包含起动摩擦等影响。τ 无法分辨、阶跃过短或残差过大时拒绝拟合。阈值为试验起点，需结合实测残差审查。

使用 Python 3、NumPy 和 SciPy，在仓库根目录运行：

```sh
python -B experiments/motor_id/test_fit_step.py
python -B experiments/motor_id/fit_step.py build/left_step.csv
```
