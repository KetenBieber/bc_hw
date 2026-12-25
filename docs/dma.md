# DMA（Direct Memory Access）



## 总体简介





### DMA 架构演进



Channel-based DMA







Stream-based DMA



DMA + DMAMUX



Stream-based DMA 主要改善传输引擎及请求选择能力；DMAMUX 则主要改善请求路由和触发控制能力。





**Timer** **Trigger** **Output** **Event** TRGO









## STM32F1系列DMA架构(Channel-based DMA)

先整体看：

![image-20261225122604667](dma.assets/image-20261225122604667.png)  

在这个结构中，最重要的概念是 **Bus Master（总线主设备）**。CPU 是总线主设备，它可以主动发起读取和写入操作。DMA 同样是总线主设备，也可以主动发起读取和写入操作。

![image-20261225123521820](dma.assets/image-20261225123521820.png)  

| 概念               | 中文含义   | 实际职责                     |
| ------------------ | ---------- | ---------------------------- |
| **DMA Controller** | DMA 控制器 | 管理所有通道及总线访问       |
| **DMA Channel**    | DMA 通道   | 保存并管理一个独立的传输任务 |
| **DMA Request**    | DMA 请求   | 通知 DMA 执行一次数据传输    |
| **DMA Arbiter**    | DMA 仲裁器 | 决定优先处理哪个通道         |
| **AHB Interface**  | 总线接口   | 实际发起数据读写             |

设计多个Channel的目的，假设 MCU 中同时存在以下任务：

| 任务         | 源地址     | 目标地址     |
| ------------ | ---------- | ------------ |
| ADC 电压采集 | ADC1_DR    | 电压缓冲区   |
| 编码器采样   | TIM4_CCR3  | 编码器缓冲区 |
| IMU 数据接收 | I2C1_DR    | IMU 缓冲区   |
| 串口发送     | 日志缓冲区 | USART1_DR    |

这些任务的触发条件、传输长度、地址、数据宽度都不一样，因此，如果DMA 只有一套配置寄存器，那么每次切换任务，都需要 CPU 重新配置 DMA。因此，硬件提供了多个 Channel，每个 Channel 都拥有独立的配置和传输状态。

**可以把一个 DMA Channel 理解为一个能够自主维护传输进度的硬件任务上下文。**

但是，7个Channel 并不意味着 存在7 套完全独立的总线搬运引擎，共享DMA控制器的总线访问资源，由仲裁器决定服务顺序。

我们可以再看DMA Channel 的具体内部结构：

![image-20261225124348722](dma.assets/image-20261225124348722.png)  

每个 DMA Channel 最核心的是四个寄存器。

| 寄存器 | 全称                           | 职责               |
| ------ | ------------------------------ | ------------------ |
| CPAR   | Peripheral Address Register    | 外设侧基地址       |
| CMAR   | Memory Address Register        | 内存侧基地址       |
| CNDTR  | Number of Data Register        | 剩余传输项数       |
| CCR    | Channel Configuration Register | 控制整个通道的行为 |

DMA 就是数据搬运工具，只理解地址：

```
DMA1_Channel5->CPAR = (uint32_t)&TIM4->CCR3;
DMA1_Channel5->CMAR = (uint32_t)&encoder_buffer[0];
```

这实际上是在告诉 DMA 两个可以通过总线访问的地址。至于哪个地址是源、哪个地址是目标，由传输方向决定：

---

**DIR：传输方向。**

- Peripheral to Memory
- Memory to Peripheral
- Memory to Memory

---

**PSIZE 和 MSIZE ：数据宽度**

| 配置      | 数据宽度 | 对应 C/C++ 类型 |
| --------- | -------- | --------------- |
| Byte      | 8 bit    | `uint8_t`       |
| Half Word | 16 bit   | `uint16_t`      |
| Word      | 32 bit   | `uint32_t`      |

但两边数据宽度不一致时，DMA会按照硬件规定进行截断或零扩展，而不是数值类型转换。

---

**PINC 与 MINC ：地址生成逻辑**

假设要连续读取 TIM4_CCR3。每次读取的外设地址都相同，但是写入的内存地址需要不断变化。

---

**CNDTR：传输进度管理**

CNDTR 记录的是剩余传输项数，而不是剩余字节数。

例如：

```
uint16_t buffer[100];
```

配置：

```
CNDTR = 100;
PSIZE = 16bit;
MSIZE = 16bit;
```

那么总共需要传输 100 项，即 200 Bytes。

---

**DMA Request**：**外设如何驱动DMA**

DMA 配置好地址、数据长度、传输方向之后，并不意味着它立即开始搬运全部数据。在普通外设请求模式下，它需要等待外设发送 DMA Request。

不同外设的Request 产生机制：

| 外设        | 请求产生条件举例   | DMA 行为         |
| ----------- | ------------------ | ---------------- |
| ADC         | 转换结果准备完成   | 读取 DR          |
| USART RX    | 接收数据寄存器非空 | 读取 DR          |
| USART TX    | 发送数据寄存器空   | 写入 DR          |
| I2C RX      | 接收到数据         | 读取 DR          |
| I2C TX      | 发送寄存器空       | 写入 DR          |
| TIM Update  | 更新事件           | 执行配置好的传输 |
| TIM Capture | 捕获事件           | 通常读取 CCR     |

---

**DMA Request Mapping:** 将请求映射到具体的上下文

对于stm32f103 系列来说，Channel是硬件固定映射的，例如：

![image-20261225211206102](dma.assets/image-20261225211206102.png)  

意思就是DMA1 Channel5 只能接收 USART1_RX , TIM1_UP, SPI2_TX, TIM2_CH1, TIM4_CH3, I2C2_RX 的DMA Request。

---

**DMA Arbiter：DMA Channel 的总线仲裁器**

假设我们已经配置了三个 DMA 通道。

- Channel1：ADC 采样。
- Channel5：编码器采样。
- Channel7：I2C 接收。

它们都可以处于 Enable 状态，并独立等待请求。但是当三个通道同时收到 Request 时，DMA 需要决定先执行哪个传输。

和NVIC 一样，通过优先级进行仲裁：

| PL   | 优先级    |
| ---- | --------- |
| 00   | Low       |
| 01   | Medium    |
| 10   | High      |
| 11   | Very High |

---

**DMA 传输模式：Normal Mode 和 Circular Mode**

Normal Mode 可以理解为一次有限长度的硬件搬运任务。完成后，DMA 不再继续搬运，需要软件重新准备下一次传输。

循环模式下，CNDTR 归零之后，DMA 自动恢复初始传输数量和内部地址指针，然后等待后续请求继续传输。



---

**DMA 事件与中断机制**

| 事件                          | 状态标志 | 中断使能 |
| ----------------------------- | -------- | -------- |
| Half Transfer（半传输）       | HTIF     | HTIE     |
| Transfer Complete（传输完成） | TCIF     | TCIE     |
| Transfer Error（传输错误）    | TEIF     | TEIE     |



传统 STM32F1 DMA 主要存在四个限制：

| 硬件限制             | 带来的问题                    |
| -------------------- | ----------------------------- |
| 固定 Request Mapping | 不同外设容易发生 DMA 通道冲突 |
| 缺少独立 FIFO        | 源端读取与目标端写入耦合较紧  |
| 缺少 Burst Transfer  | 难以充分利用连续总线访问能力  |
| 缺少硬件双缓冲地址   | 复杂的缓冲区切换需要软件参与  |



## Stream-based DMA

![image-20261225214530166](dma.assets/image-20261225214530166.png)  

最大的区别：外设不再固定映射到一个Channel，而是具有多个可选的Steam/Channel 组合。

（其实还是没有解决固定映射问题，只是Request可以选择分配的灵活性更高了）



**性能提升之 —— FIFO **

传统DMA操作：一次数据传输包含两个基本动作：
$$
\mathrm{Read}(A_{\mathrm{src}})
$$

$$
\mathrm{Write}(A_{\mathrm{dst}})
$$

如果目标端暂时无法接受数据，当前传输的完成就会受到影响。

因此增加一个硬件FIFO，就可以使二者在一定程度上独立运行。

FIFO 引入后，DMA 内部就形成了一个生产者—消费者结构。

对于 Peripheral-to-Memory：

- Peripheral Port 从外设读取数据，写入 FIFO。
- Memory Port 从 FIFO 取出数据，写入 RAM。
- FIFO 吸收两个端口之间的短期速率差异。

因此，当 Memory Port 暂时无法获得总线访问权时，Peripheral Port 仍有机会继续接收数据，直到 FIFO 空间不足。

FIFO Threshold：



---

**性能提升之 —— 双端口架构**

Dual-Port DMA

比如STM32F4 系列的DMA Controller 提供两个AHB Master Port：

| 端口            | 主要职责       |
| --------------- | -------------- |
| Peripheral Port | 访问外设侧地址 |
| Memory Port     | 访问内存侧地址 |

![image-20261225215438504](dma.assets/image-20261225215438504.png)  



---

**性能提升之 —— Burst Transfer 突发传输机制**

传统单次传输可以理解为一次总线事务搬运一个数据项。Burst 则允许将多个数据项组织成一组连续的总线传输。

![image-20261225215849846](dma.assets/image-20261225215849846.png)  

![image-20261225215856129](dma.assets/image-20261225215856129.png)  

Burst 的价值主要在于：

- 降低重复仲裁带来的开销。
- 提高连续地址访问的效率。
- 更好地利用总线流水线。
- 提高批量数据搬运的吞吐量。

---

**FIFO 和 Burst 的配合：**

假设 ADC 每次转换产生一个 16-bit 数据。

DMA 可以逐个读取 ADC 数据，将其积累在 FIFO 中，然后使用更适合内存总线的访问方式写入 RAM。

![image-20261225220019989](dma.assets/image-20261225220019989.png)  

这里还引入了 FIFO 的另一个功能：**Data Packing / Unpacking（数据打包与解包）**。

例如将两个 16-bit 数据打包为一个 32-bit 数据进行内存侧传输。

这样，外设侧可以保持原本的访问粒度，而内存侧使用更适合自身总线的访问粒度。

这是 F4 FIFO 模式与 F1 简单宽度截断、扩展机制之间的重要区别。



---

**性能提升之 —— 硬件Double buffer Mode双缓冲**

Stream-based DMA 直接提供两个内存地址寄存器：

| 寄存器 | 作用                     |
| ------ | ------------------------ |
| M0AR   | Memory 0 基地址          |
| M1AR   | Memory 1 基地址          |
| CT     | 当前正在使用哪个内存目标 |
| DBM    | Double Buffer Mode 使能  |



---



## DMA + DMAMUX 

DMAMUX（DMA Request Multiplexer）则将请求路由独立为一个硬件模块。

![image-20261225220506345](dma.assets/image-20261225220506345.png)  

DMAMUX 只负责处理Request 信号，因此整个 DMA 系统可以划分为两个平面：

| 平面                   | 硬件           | 职责                         |
| ---------------------- | -------------- | ---------------------------- |
| Control Plane 控制平面 | DMAMUX         | 请求选择、同步、门控、生成   |
| Data Plane 数据平面    | DMA Controller | 地址生成、数据读写、传输计数 |

基于DMAMUX的DMA架构有以下新概念：

| 名称                  | 职责                   |
| --------------------- | ---------------------- |
| Peripheral Request ID | 标识请求来源           |
| DMAMUX Channel        | 配置请求路由及同步机制 |
| DMA Channel / Stream  | 执行实际数据搬运       |



DMAMUX Channel

![image-20261225221418636](dma.assets/image-20261225221418636.png)  

如同图中，左右两边都是可以自由选择配置的。

---

**进阶功能之 —— Synchronization**

可以对 DMA Request 进行同步控制。

比如：请求同步与门控

假设 ADC 不断产生 DMA Request，但你希望只在某个 TIM 事件到来之后，允许一定数量的 ADC 数据进入 DMA。

DMAMUX 可以配置：

- Synchronization Input：同步信号来源。
- Synchronization Polarity：同步边沿。
- Number of Requests：一次同步允许通过的请求数量。
- Synchronization Enable：使能同步控制。



---

**进阶功能之 —— DMAMUX Request Generator 硬件请求生成器**

怎么理解这个功能，我们之前谈到硬件外设如何触发DMA —— 通过DMA Request。这个功能意味着：不要求目标外设本身具备对应的 DMA 请求生成功能。

不过，Request Generator 也不是一个可编程 CPU，它只能按照预先配置的规则产生请求，不能进行条件分支、数值计算或者复杂协议处理。

例如，在芯片支持相应触发源的前提下，可以利用外部事件触发 Request Generator，让 DMA 自动搬运某个可访问寄存器的数据。

