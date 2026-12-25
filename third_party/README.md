# DAQP 在平衡车上求解输入受限的线性 MPC

[`BoxQp<N>`](../Algorithm/BoxQp.hpp) 处理固定模型、固定权重的短时域预测控制。电脑预先算出模型对应的矩阵。单片机根据最新状态算出一串无约束指令，若有指令越界，再用 DAQP 联合调整整串指令。控制任务只取第一拍，下次采样后重新计算。

当前交付到算法层。Vehicle 仍跑轮速 PID，未接管电机、定时器或传感器。实车模型、安装方向和可用时间预算仍需确认。

第一次使用请从[电脑端预计算与板端调用](../Algorithm/BoxQp.md)开始。文档提供从离散模型生成 C++ 头文件、读取参数和核对两拍结果的完整示例。本页保留依赖配置、最小调用、[API 契约](#api-和失败处理)和链接开销。

## 构建与版本

```sh
git submodule update --init third_party/Fusion third_party/daqp
cmake -S tests -B build/mpc-host -G Ninja -DBC_HW_BUILD_DAQP=ON -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++
cmake --build build/mpc-host --target box_qp
```

[DAQP](https://github.com/darnstrom/daqp/tree/8275e85fe257256ff4d9af48ce2ab76f2389c8a2) 由 Git 子模块锁定，分发时保留 [MIT 许可和版权声明](daqp/LICENSE)。[构建清单](CMakeLists.txt) 只编译 daqp.c、auxiliary.c 和 factorization.c。其他目标使用时链接 `daqp_core`，同时加入 Algorithm 头文件目录。C 和 C++ 调用方须共享目标传播的单精度配置。

DAQP 的通用 API 在初始化时分配内存。这里直接使用 [daqp_ldp](daqp/src/daqp.c)，自己提供固定工作区，仅启用硬输入上下界。每拍冷启动，无历史解依赖。升级时复核 [工作区布局](daqp/include/types.h)、[数组容量](daqp/src/api.c)、迭代循环、归一化和退出码，再重跑数值与链接测试。

Vehicle 和默认主机回归均不编译 DAQP。上面的命令单独启用求解器测试。下文链接容量数据来自接入 USART3 之前的构建。

### TinyMPC 适合需要显式状态约束的模型

[TinyMPC](https://tinympc.org/) 直接接收离散动力学、状态和控制代价，支持状态约束。若需要限制预测俯仰角、轮速或处理更长时域，值得重新评估。当前方案只能限制决策变量各自的上下界，给输入设限不能保证车身不倒，也不能直接约束相邻输入的差值。

检查 TinyMPC 主仓库 `7adecb8` 时，[矩阵类型](https://github.com/TinyMPC/TinyMPC/blob/7adecb8b184b71a1eb293c5ad1320249fa527782/src/tinympc/types.hpp#L15-L17) 默认用 double 和动态尺寸 Eigen，[生成器](https://github.com/TinyMPC/TinyMPC/blob/7adecb8b184b71a1eb293c5ad1320249fa527782/src/tinympc/codegen.cpp#L163-L181) 仍创建 tinyMatrix，[求解循环](https://github.com/TinyMPC/TinyMPC/blob/7adecb8b184b71a1eb293c5ad1320249fa527782/src/tinympc/admm.cpp#L380-L382) 按值复制两份动态矩阵。采用这一路径前要验证固定尺寸移植、临时对象分配、链接体积和周期耗时。这里没有两者在 F103 上的速度对比。

Wikner 等人在 [STM32F405 对比试验第 4 节](https://arxiv.org/pdf/2603.09342#page=5)中，用同一组仅带输入约束的无人机模型比较两种求解器。冷启动采样中 DAQP 逐例更快。原始调参下，实飞时 TinyMPC 使用热启动，两者均满足 500 Hz。该测试使用 Crazyflie 固件，不能用其耗时或加速比推算本车的周期余量。

## 最小调用使用两步积分器

用无量纲积分器 `x[k+1] = x[k] + u[k]`，代价为 `(x1² + x2² + u0² + u1²)/2`。每拍输入范围为 [−0.4, 0.4]。展开后 H 的两行为 [3, 1] 和 [1, 2]，无约束解为 [−0.6x, −0.2x]。当 x = 1，第一拍只能到 −0.4，第二拍的最优值随之变成 −0.3。直接逐项截断会得到 −0.2，丢失两拍之间的耦合。

```cpp
#include "BoxQp.hpp"

using Solver = BoxQp<2>;
static Solver solver;

[[nodiscard]] Solver::Status Prepare() noexcept {
  return solver.Init({0.577350269f, -0.258198890f, 0.774596669f});
}

[[nodiscard]] Solver::Status Predict(float x, float &first) noexcept {
  const Solver::Plan free_plan{-0.6f * x, -0.2f * x};
  Solver::Plan plan{};
  const auto status = solver.Solve(free_plan, {-0.4f, -0.4f}, {0.4f, 0.4f}, 4, plan);
  if (status == Solver::Status::Ok) first = plan[0];
  return status;
}
```

先检查一次 Prepare 的结果，每拍再检查 Predict。4 是该算例的迭代上限。实车不能沿用示例模型、限幅或预算。可运行的闭环算例和最优性检查见 [主机测试](../tests/box_qp.cpp)。

## API 和失败处理

每个实例归一个前台调用者所有。建议静态存储，禁止并发或在 ISR 求解。工作区内有指向自身数组的指针，禁止复制。无需 HAL 初始化。使用条件良好且已归一化的模型，所有输入均须为有限 float。

设消去预测状态后总代价对输入序列的 Hessian 为 H，上三角因子 T 满足 H = TᵀT。`InverseFactor` 为 T⁻¹ 的上三角，按行紧凑排列。`Plan` 是按时间排列的输入序列。以左右轮为例，顺序为 [左₀, 右₀, 左₁, 右₁, …]，第一拍要取前两个元素。模型、上下界和输出解码须使用相同顺序。

| 操作 | 契约 |
|---|---|
| `BoxQp<N>` | N 为正的编译期变量数。存储量随 N 平方增长。构造后尚未配置。 |
| `Init(inverse)` | 读取 N(N+1)/2 个元素，要求对角线为正，行平方和有限且为正，归一化后的对角线仍为正。成功返回 Ok，保存归一化副本与行缩放系数。重复调用会先撤销旧配置，失败返回 InvalidFactor，修正后可重试。无法检查因子与模型是否匹配。 |
| `Reset()` | 可重复调用，撤销配置，直到下次 Init 成功。 |
| `Solve(free_plan, lower, upper, max_iterations, plan)` | 四个 Plan 均为 N 元素数组，同一索引必须同单位、同方向。上下界可相等。迭代次数为 1 至 INT_MAX−1。仅 Ok 写入整串可行解。失败保留输出原值，禁止当作新指令。 |
| `NotInitialized / InvalidInput / InvalidBounds / InvalidIterationLimit` | 分别表示未配置、非有限输入、下界大于上界、迭代上限非法。修正后可重试。 |
| `IterationLimit / Infeasible / Cycling / NumericalFailure` | 依次为耗尽迭代、上游报告不可行、循环、数值或其他求解失败。合法盒约束总有可行点，出现 Infeasible 时先查尺度和精度。下一拍从头求解。 |

若无约束解已在界内，直接返回。受约束时只接收 DAQP 的最优退出码，复查有限性与上下界。在上游默认绝对容差 1e−6 内把越界舍入误差收回边界，超过容差拒绝输出。迭代上限只限制循环次数，没有墙钟超时功能。一次 Solve 失败不会撤销已成功加载的配置，可用下一拍新数据重试，无需每拍 Reset 或 Init。

## F103 链接结果和接车前验证

STARM Clang 19.1.6，Cortex-M3，Flash 65,536 B，RAM 20,480 B。下表为链接器报告，单位 B。正常构建未调用求解器，链接器会移除无引用代码。[独立构建](../tests/README.md)强制保留一个静态 BoxQp<8>、Init 和 Solve，外部传入矩阵及计划数组。

| 配置 | Vehicle Flash | 强制链接 Flash | Vehicle RAM | 强制链接 RAM |
|---|---:|---:|---:|---:|
| Debug | 47,760 | 62,544 | 3,832 | 4,784 |
| Release | 41,656 | 56,184 | 3,872 | 4,832 |

实例在 MAP 中占 956 B，RAM 差值还受对齐影响。未计入未来控制任务的模型表、采样缓冲和实际栈峰值。Debug 仅对 DAQP C 核心使用 -Oz，减少 Flash 占用，单步调试可能跳行。单精度存储仍有少量双精度软件运算，库的未定义符号未见堆分配调用。

1. 先确定输出是轮速目标还是直接驱动量。若沿用轮速 PID，模型应包含闭环轮速响应，目标用 rpm、前进为正。若以俯仰角和角速度建模，核对安装方向，按建模单位将 ° 和 °/s 换为 rad 和 rad/s。保持唯一输出写入者。
2. 断开动力，先做只记录结果的前台试算。TIM3 的 5 ms 是整拍时间，积压通知会合并，固定模型不能假定漏拍后仍满足原步长。App 检查帧有效性、时间和求解状态，失效或超期时丢弃结果并按已验证的故障策略处理。
3. 用现有 DWT 微秒时基分别测求解和整拍，覆盖无约束、全部饱和、换向、耗尽迭代及 IMU 并发。72 MHz 下原始 32 位计数约 59.65 s 回绕，须在回绕前维护时间线。检查栈水位、最长耗时、丢帧和约束误差，再决定时域和迭代上限。尚未测量实板时间或验证平衡稳定性。
