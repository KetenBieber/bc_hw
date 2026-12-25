# 从电脑端预计算到 STM32 每拍求解 MPC

**电脑提前算出两张表，STM32 每拍根据实测状态重新决定控制量。** 第一张表 $K$ 把当前状态变成未来几拍的候选指令。第二张表 $W$ 描述各拍指令在代价函数中的耦合，供 [`BoxQp<N>`](BoxQp.hpp) 在输入越界时修正整串指令。两张表随固件一起烧录，运行时不需要连接电脑。

这份指南适用于固定采样周期、固定线性模型和二次代价，每个控制量只能单独设置上下界。当前 Vehicle 仍运行轮速 PID。下面的算例可以在电脑上独立跑通，不会写电机。

| 阶段 | 谁负责 | 输入与结果 |
|---|---|---|
| 模型准备 | 电脑 | 用离散模型 $A,B$、权重 $Q,R$ 和预测步数 $h$ 生成 $K,W$ |
| 启动 | 前台初始化 | `Init(W)` 检查并归一化因子，工作区保留一份副本 |
| 每个有效控制拍 | 控制任务 | 在同一时间基准上组成状态 $x$，计算 `free_plan = K x`，提供各拍上下界 |
| 检查和求解 | `Solve` | 全序列在界内直接返回。越界时调用 DAQP，只有 `Ok` 才写出 `plan` |
| 执行 | 控制任务 | 再检查时效，只采用第一拍的输入。下一拍使用新状态重新规划 |

要直接查接口，可看 [API 和失败处理](../third_party/README.md#api-和失败处理)。要跟着复算，下面的 Python 和 C++ 使用同一个两步模型。

## 两个控制拍说明为什么不能只截断输出

取无量纲模型 $x_{k+1}=x_k+u_k$，目标是把 $x$ 拉回零。每次预测两步，每拍允许的输入为 $[-0.4,0.4]$。代价同时惩罚剩余误差和控制力度。

$$
J=\tfrac12(x_1^2+x_2^2+u_0^2+u_1^2)
$$

当 $x_0=1$，忽略限幅得到 $[-0.6,-0.2]$。第一拍最多只能给 $-0.4$，于是 $x_1=0.6$。这时还与第二拍有关的代价只剩 $\tfrac12((0.6+u_1)^2+u_1^2)$，最小值出现在 $u_1=-0.3$。直接截断会让第二拍停留在 $-0.2$。

| 当前拍 | 当前状态 | 无约束计划 | 通过检查的计划 | 本拍执行 |
|---|---:|---|---|---:|
| 0 | 1.00 | [−0.60, −0.20] | [−0.40, −0.30] | −0.40 |
| 1 | 0.60 | [−0.36, −0.12] | [−0.36, −0.12] | −0.36 |

第二拍实际执行的是 **−0.36**。上一拍计划里的 −0.30 帮助决定当时的最优动作。收到新状态后，预测窗口向前移动一拍，控制器又能看到未来两步。这就是滚动优化。

## 固定模型把多步预测化成两张表

设状态维数为 $n_x$，每拍有 $n_u$ 个输入，预测 $h$ 拍。$x_0$ 是本拍最新的状态误差。把 $x_1$ 到 $x_h$ 按时间堆叠为 $X$，把 $u_0$ 到 $u_{h-1}$ 堆叠为 $U$。**模板参数 `N` 是整串输入的元素数 $h n_u$**。预测 8 步时，单输入用 `BoxQp<8>`，左右轮各一个独立输入用 `BoxQp<16>`。

先选定采样周期 `dt_s`（秒），再将模型离散化。$A$ 表示没有控制输入时状态经过一拍的变化，$B$ 表示本拍输入对下一拍状态的影响。从 $x_{k+1}=Ax_k+Bu_k$ 展开三步，可以看出哪些量只依赖模型。

$$
\begin{bmatrix}x_1\\x_2\\x_3\end{bmatrix}
=
\underbrace{\begin{bmatrix}A\\A^2\\A^3\end{bmatrix}}_{F}x_0
+
\underbrace{\begin{bmatrix}B&0&0\\AB&B&0\\A^2B&AB&B\end{bmatrix}}_{G}
\begin{bmatrix}u_0\\u_1\\u_2\end{bmatrix}
$$

每拍状态权重 $Q$ 对称半正定，输入权重 $R$ 对称正定。将它们各重复 $h$ 次组成块对角矩阵 $\bar Q,\bar R$。这里末拍也用 $Q$，参考为零。将 $X=Fx_0+GU$ 代入代价，得到只对 $U$ 进行优化的二次规划。

$$
\begin{aligned}
J&=\tfrac12 X^\top\bar Q X+\tfrac12 U^\top\bar R U\\
 &=\tfrac12 U^\top H U+U^\top P x_0+\tfrac12 x_0^\top F^\top\bar Q F x_0\\
H&=G^\top\bar QG+\bar R,\qquad P=G^\top\bar QF
\end{aligned}
$$

**第一张表决定无约束计划。** 展开式的最后一项与 $U$ 无关。令梯度 $HU+Px_0=0$，在电脑上解矩阵方程 $HK=-P$。每拍只需计算 $U_{\rm free}=Kx_0$。这个反馈增益已经含负号。前 $n_u$ 行给出第一拍的无约束反馈，后面的行用于检查未来指令是否越界。只检查第一拍会漏掉将来饱和对当前动作的影响。

**第二张表决定越界后如何修正。** 将目标配方得到 $\tfrac12(U-U_{\rm free})^\top H(U-U_{\rm free})$ 加常数。因为 $H$ 正定，可以做 Cholesky 分解 $H=T^\top T$，其中 $T$ 为上三角矩阵。取 $W=T^{-1}$，代入 $U=U_{\rm free}+Wz$，板上求解的问题变为

$$
\min_z\ \tfrac12\|z\|_2^2,\qquad
L-U_{\rm free}\ \le Wz\le\ D-U_{\rm free}.
$$

$L,D$ 分别是 `lower`、`upper`。`BoxQp` 在内部平移上下界并按行缩放。调用方传入原始输入界限即可。若输入以平衡点为零，先把物理界限减去平衡输入，求解成功后再加回平衡输入。

| 表 | 存储顺序 | 四状态、单输入、八步时的 float 数量 |
|---|---|---:|
| `kGain` | $N\times n_x$，逐行保存，每行对应一个计划元素 | 32 |
| `kInverseFactor` | $W$ 的上三角逐行紧凑保存，第 0 行全部、第 1 行从列 1 起，依此类推 | 36 |

两张常量表合计 272 B。它们与求解器实例、调用栈和指令缓冲分别计量。`Init` 接收 $T^{-1}$，传入 $H^{-1}$ 或直接使用 NumPy 返回的下三角因子都会改变结果。即使维度相符，`Init` 也无法识别两张表是否属于同一模型。

## 电脑生成头文件，主机复现两拍结果

在仓库根目录用 PowerShell 创建 `build/mpc-doc`，将下面两段分别保存为该目录下的 `prepare.py` 和 `check.cpp`。需要 Python 3、NumPy、CMake、Ninja 和支持 C++17 的 GCC。脚本会在同目录生成或覆盖示例头文件 `MpcParameters.hpp`。

```powershell
New-Item -ItemType Directory -Force build/mpc-doc | Out-Null
git submodule update --init third_party/Fusion third_party/daqp
```

### Python 把矩阵按接口顺序导出

`prepare` 接收已离散化的矩阵。$A,B,Q,R$ 的形状依次为 $(n_x,n_x)$、$(n_x,n_u)$、$(n_x,n_x)$、$(n_u,n_u)$。离线计算用双精度，导出时才转为单精度。下方的标量积分器只用来核对推导与存储顺序。

```python
from pathlib import Path
import numpy as np

def prepare(A, B, Q, R, h):
    A, B, Q, R = (np.asarray(m, dtype=np.float64) for m in (A, B, Q, R))
    nx, nu = B.shape
    F = np.vstack([np.linalg.matrix_power(A, i + 1) for i in range(h)])
    G = np.zeros((h * nx, h * nu))
    for i in range(h):
        for j in range(i + 1):
            G[i*nx:(i+1)*nx, j*nu:(j+1)*nu] = np.linalg.matrix_power(A, i-j) @ B
    Qb = np.kron(np.eye(h), Q)
    H = G.T @ Qb @ G + np.kron(np.eye(h), R)
    K = np.linalg.solve(H, -G.T @ Qb @ F)
    T = np.linalg.cholesky(H).T
    W = np.linalg.solve(T, np.eye(h * nu))
    return K.astype(np.float32), W[np.triu_indices(h * nu)].astype(np.float32)

def literals(values):
    if not np.isfinite(values).all():
        raise ValueError("non-finite float32 parameter")
    return ", ".join(f"{v:.8e}f" for v in values.flat)

one = np.ones((1, 1))
K, packed = prepare(one, one, one, one, 2)
np.testing.assert_allclose(K[:, 0], [-0.6, -0.2], atol=1e-7)
np.testing.assert_allclose(packed, [0.577350269, -0.258198890, 0.774596669], atol=1e-7)
n, nx = K.shape
header = f"""#pragma once
#include "BoxQp.hpp"
namespace MpcExample {{
inline constexpr int kStates = {nx};
inline constexpr int kVariables = {n};
using Solver = BoxQp<kVariables>;
inline constexpr float kGain[kVariables * kStates] = {{{literals(K)}}};
inline constexpr Solver::InverseFactor kInverseFactor = {{{literals(packed)}}};
}}
"""
Path(__file__).with_name("MpcParameters.hpp").write_text(header, encoding="utf-8")
```

### C++ 只在初始化时加载因子

`Predict` 是本例的调用模板。它组装 `free_plan`，把上下界和迭代上限交给求解器。下面的 `main` 只在主机上模拟状态更新。实际控制任务每拍要读新测量值，不能把模拟更新当成车辆反馈。

```cpp
#include "MpcParameters.hpp"
#include <array>
#include <cmath>
#include <cstdio>

namespace MpcExample {
static Solver solver;

[[nodiscard]] Solver::Status Predict(const std::array<float, kStates> &state,
                                     const Solver::Plan &lower, const Solver::Plan &upper,
                                     int max_iterations, Solver::Plan &plan) noexcept {
  Solver::Plan free_plan{};
  for (int i = 0; i < kVariables; ++i)
    for (int j = 0; j < kStates; ++j)
      free_plan[i] += kGain[i * kStates + j] * state[j];
  return solver.Solve(free_plan, lower, upper, max_iterations, plan);
}
} // namespace MpcExample

int main() {
  using namespace MpcExample;
  if (solver.Init(kInverseFactor) != Solver::Status::Ok) return 1;
  const Solver::Plan lower{-0.4f, -0.4f}, upper{0.4f, 0.4f};
  const float expected[2][2] = {{-0.4f, -0.3f}, {-0.36f, -0.12f}};
  float x = 1.f;
  for (int step = 0; step < 2; ++step) {
    Solver::Plan plan{};
    if (Predict({x}, lower, upper, 4, plan) != Solver::Status::Ok) return 2;
    std::printf("x=%.2f  plan=[%.2f, %.2f]\n", x, plan[0], plan[1]);
    for (int j = 0; j < 2; ++j)
      if (std::abs(plan[j] - expected[step][j]) > 1e-6f) return 3;
    x += plan[0];
  }
  return 0;
}
```

### 主机核对生成结果和失败路径

以下命令使用仓库的 [主机构建配置](../tests/CMakeLists.txt)。单独编译 `check.cpp` 时显式传入与 `daqp_core` 一致的宏。项目内的 CMake 目标直接链接 `daqp_core` 即可继承宏和第三方头文件路径。

```powershell
python build/mpc-doc/prepare.py
cmake -S tests -B build/mpc-doc/host -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DBC_HW_BUILD_DAQP=ON
cmake --build build/mpc-doc/host --target box_qp
ctest --test-dir build/mpc-doc/host -R "^box_qp$" --output-on-failure
g++ -std=c++17 -IAlgorithm -isystem third_party/daqp/include -DDAQP_SINGLE_PRECISION -DDAQP_NO_SOFT_WEIGHTS build/mpc-doc/check.cpp build/mpc-doc/host/fusion/libdaqp_core.a -o build/mpc-doc/check.exe
& ./build/mpc-doc/check.exe
```

程序应返回 0 并输出下列两行。返回 1、2、3 分别表示初始化失败、求解失败、数值不符。[独立回归](../tests/box_qp.cpp) 还覆盖了非法输入、重复初始化、超出迭代上限、失败后重试和八变量耦合。

```text
x=1.00  plan=[-0.40, -0.30]
x=0.60  plan=[-0.36, -0.12]
```

## 模型变化与每拍变化分开处理

| 变化 | 处理方式 |
|---|---|
| 新的状态测量 | 更新 $x_0$，重算 `free_plan`。无需重新 `Init` |
| 仅输入界限变化 | 只更新 `lower` 和 `upper`。同一位置的界限与指令保持相同单位和方向 |
| 控制周期、模型、权重、时域、坐标顺序或单位变化 | 按新约定生成整套参数，复核维度和顺序，重新编译并初始化。固定周期已包含在 $A,B$ 中 |
| 围绕另一恒定平衡点控制 | 先验证新平衡点和线性模型。模型不变时可以改用状态和输入偏差 |
| 参考轨迹随时间变化 | 需要把参考序列引入代价的一次项。当前模板只处理零参考误差模型 |
| 要限制预测俯仰角、轮速或相邻指令变化率 | 这些条件通常耦合多个决策变量，现有 `BoxQp` 接口只支持逐元素上下界，需重新评估问题形式 |

## 接入平衡车前先确定控制量和采样时刻

**明确谁驱动电机。** 建议先保留已有轮速 PID，仅在前台计算并记录候选值。若未来 MPC 给出轮速目标，辨识模型要包含内环响应，[`MotorApp::SetTargets`](../App/Vehicle/motor_app.hpp) 的单位是输出轴 rpm，前进为正。若模型输入是电压，必须先建立电压到驱动量的映射，并明确原轮速闭环如何处理。电压值不能直接传给轮速目标接口。

**同一拍只采一次。** 例如采用纵向四状态 $[s,v,\theta,\omega_y]^\top$，位移和速度以前进为正，单位 m、m/s。车体坐标前、左、上为正轴，绕左轴按右手规则为正。俯仰角和体轴角速度若用 rad、rad/s，需将 `pitch_deg` 和 `rate_dps.y` 分别乘 $\pi/180$。体轴角速度只在近似平面运动下可直接当作俯仰角变化率。实际安装方向仍需验证。

控制用姿态应检查 [`gyro.ReadForControl(snapshot)`](../App/Vehicle/GyroEstimator.hpp) 的返回值。当前 [安装确认标志](../App/Vehicle/BoardConfig.hpp) 为 `false`，调试中能看到角度也不能直接用于闭环。轮速采样和滤波在 [`MotorApp::Control`](../App/Vehicle/motor_app.cpp) 内完成，函数入口已读入目标。若外环依赖本拍轮速，需要先明确采样、计算和消费目标的先后顺序，避免重复更新编码器或把上一拍的值当成本拍。

**按真实时间验收。** [前台调度](../App/Vehicle/main_loop.cpp) 会合并积压的 TIM3 通知。5 ms 是整拍周期，`Solve` 没有计时器。采样无效、漏拍或求解超期时，由 App 拒绝该结果并执行已验证的故障策略。`Solve` 失败保留原输出，不能继续把旧计划当作本拍成功结果。

先在断开动力的条件下记录候选值和耗时。分别统计无约束、连续饱和、反向、耗尽迭代及 IMU 并发时的求解耗时和整拍耗时，检查最大值、丢帧和栈水位。再结合[链接容量和时钟说明](../third_party/README.md#f103-链接结果和接车前验证)确定模型规模。示例中的四次迭代和输入界限仅供复算，尚无实车稳定性或实时性结论。
