# MG513P30 / TB6612 与 Isaac Gym

[原始标定与 SI 值](mg513.json)来自用户提供的 12 V 参数。传动比按项目 30∶1。左右轮正向均为车体前进，当前 B570 驱动两路 SetDrive 负号对应前进。balancecar_ref.urdf 两轮关节轴均为 +Y。

## 参数分层

| 原始数据 | SI 或推导 | 在模型中使用 |
|---|---|---|
| 裸电机 L = 4.45 mH | 0.00445 H | 电流动态，Gym 内置速度驱动无对应字段 |
| 裸电机 R = 2.3 ± 0.5 Ω | 1.8～2.8 Ω，L/R 标称 1.93 ms | 电流、铜耗与电压限制，不填 friction |
| 裸电机 Ke = 0.00103 V/rpm | 0.00983578 V·s/rad | 反电动势，使用电机轴转速。折到输出轴约 0.29507 V·s/rad |
| 裸电机 Kt = 0.00984 NMVA | 原单位照录。候选 0.00984 N·m/A，未核实 | 与 SI 制 Ke 数值相符。待确认后用于电流转力矩，不直接填 damping |
| 输出空载 366 ± 26 rpm | 38.33 ± 2.72 rad/s | velocity 名义参考。空载点不等同于硬限速，不能保证带载达到 |
| 输出额定 293 ± 21 rpm | 30.68 ± 2.20 rad/s | 额定负载校核点。 |
| 输出额定 1 kg·cm | 按 kgf·cm 为 0.09807 N·m | 连续工作参考，可作为保守仿真试验的 effort 候选，非已辨识极限 |
| 输出堵转 4.5 kg·cm | 0.44130 N·m | 零速短时标定点。禁止作为全速持续力矩。未实测堵转 |
| 约 4 W | 额定点乘积 0.0980665 × 30.6829 ≈ 3.01 W | 原功率定义待核对，不直接作为机械功率上限 |

输出轴数据已包含减速箱，不再乘 30。速度—力矩直线由堵转和空载两端构造时，其斜率约 0.01151 N·m·s/rad，仅是全压近似包络斜率，不能替代速度环增益。12 V / 2.3 Ω 的理想电阻限流估计为 5.22 A，未含桥压降及电流限制。台架电源限流值不等于电枢瞬时电流，不做实物堵转试验。

## Gym 接口示例

策略跟踪车体线速度和偏航角速度，下发左右轮 rad/s。[gym_wheels.py](gym_wheels.py)只写两个 actor 局部轮关节，调用时显式传入左右 damping 和 effort_nm，未辨识字段在 JSON 中为 null。全局速度目标张量使用仿真域索引，并同步转换反馈符号。当前 balancecar 任务未调用此示例。

- 内置模式设 driveMode=DOF_MODE_VEL，stiffness=0。damping 为速度误差到力矩的增益，单位 N·m·s/rad，必须在确定轮组惯量、摩擦、仿真步长和实车闭环之后回放拟合。effort 是常数力矩限幅，单独不能再现高速扭矩下降。velocity 设定后应通过 get_actor_dof_properties 回读并检查实际速度。
- armature 在已知裸转子惯量时可从 30²·Jm 加上传动件折算惯量估算，避免与 URDF 重复。friction 为关节摩擦系数，不能直接填死区占空比。两项本轮不改。车轮连续转动，不因额定转速设置位置上下限。
- 若需仿真电流和换向过程，可沿用当前 DOF_MODE_EFFORT，内置 stiffness、damping 均置零，显式更新实车 PI 和执行器。电动状态近似 L·di/dt = Varm − R·i − Ke·30·ωwheel，τwheel ≈ η·30·Kt·i。Varm 需考虑实际 PWM、驱动压降与续流。效率、制动路径、电流上限、负载惯量均待辨识。电流时间常数短，优先解析离散或子步积分。策略动作仍为轮速。
- 参考 [Isaac Gym 驱动接口](https://lequn-f.github.io/isaacgym/programming/physics.html)、[NVIDIA DOF 属性说明](https://forums.developer.nvidia.com/t/carb-gymdofproperties-documentation/196552) 和 [TB6612FNG 功能表第 4 页](https://toshiba-semicon-storage.com/info/datasheet_en_20141001.pdf?did=10660&prodName=TB6612FNG#page=4)。
