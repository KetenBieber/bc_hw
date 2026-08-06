# STM32F103C8T6 + DAPLink + OpenOCD + Ozone

## 需要准备

1. STM32F103C8T6 目标板，并确保目标板供电正常。
2. 支持 CMSIS-DAP 的 DAPLink 调试器及数据 USB 线（不是仅充电线）。
3. OpenOCD Windows 版本。安装后应能在终端执行 `openocd.exe --version`，且安装目录内存在：
   - `scripts/interface/cmsis-dap.cfg`
   - `scripts/target/stm32f1x.cfg`
4. SEGGER Ozone 的较新版本，需包含 **GDB Server** 连接方式。第三方探针商业使用时确认 Ozone 许可证。
5. 带调试信息的固件 ELF 文件（建议 GCC 使用 `-g3`，调试构建用 `-Og`）。Ozone 要做源码级调试应选择 ELF/AXF，而不是 BIN。
6. 可选：Arm GNU Toolchain 的 `arm-none-eabi-gdb.exe`，用于命令行排错；Ozone 正常连接不要求你手动运行它。

## 接线

| DAPLink | STM32F103C8T6 | 说明 |
|---|---|---|
| VTref / 3.3V sense | 3.3V | 电平参考；不要把 5V 接到 MCU 3.3V |
| GND | GND | 必须共地 |
| SWDIO | PA13 / SWDIO | SWD 数据 |
| SWCLK | PA14 / SWCLK | SWD 时钟 |
| nRESET / NRST | NRST | 强烈建议连接，普通情况可暂不接 |

DAPLink 的 3.3V 引脚是否能给目标板供电取决于具体硬件；不确定时让目标板独立供电，只连接 VTref。避免两个电源互相反灌。

## 使用

在工程根目录打开 CMD 或 PowerShell：

```bat
tools\openocd\openocd-server.cmd path\to\firmware.elf
```

该命令先下载、校验、复位并停住 CPU，然后保持 GDB Server 运行。只启动服务器、不预下载：

```bat
tools\openocd\openocd-server.cmd
```

只下载并在完成后退出 OpenOCD：

```bat
tools\openocd\flash.cmd path\to\firmware.elf
```

若 `openocd.exe` 不在 PATH，可在当前终端指定完整路径：

```bat
set "OPENOCD_EXE=C:\Tools\OpenOCD\bin\openocd.exe"
tools\openocd\openocd-server.cmd path\to\firmware.elf
```

PowerShell 对应写法为：

```powershell
$env:OPENOCD_EXE = 'C:\Tools\OpenOCD\bin\openocd.exe'
.\tools\openocd\openocd-server.cmd .\build\firmware.elf
```

若 OpenOCD 找不到自己的 `scripts`，另设环境变量（OpenOCD 原生支持）：

```bat
set "OPENOCD_SCRIPTS=C:\Tools\OpenOCD\share\openocd\scripts"
```

## Ozone 配置

1. 先运行 `openocd-server.cmd`，保持窗口不要关闭，并确认出现 `Listening on port 3333 for gdb connections`。
2. Ozone 新建工程，选择应用的 ELF/AXF 文件和对应源代码。
3. 调试探针/Target Connection 选择 **GDB Server**，不要选 J-Link。
4. Host 填 `localhost`（或 `127.0.0.1`），Port 填 `3333`。
5. 如果版本提供 Server Type，选择 **OpenOCD**；否则选 Generic/Custom GDB Server。
6. 关闭 Ozone 自动启动 GDB Server，因为本脚本已启动 OpenOCD。
7. 若脚本已经下载固件，首次连接可禁止 Ozone 再次下载；若希望由 Ozone 下载，则只运行无参数的服务器脚本，并在 Ozone 中启用 Download。OpenOCD 已启用 GDB flash programming。

不要让两个程序同时占用同一个 DAPLink。下载和调试期间关闭 Keil、STM32CubeProgrammer、pyOCD 等可能连接探针的软件。

## 常见故障

- `openocd.exe is not recognized`：将 OpenOCD `bin` 加入 PATH，或设置 `OPENOCD_EXE`。
- 找不到 `cmsis-dap.cfg`：设置正确的 `OPENOCD_SCRIPTS`，并检查 OpenOCD 安装是否完整。
- 找不到 CMSIS-DAP 设备：换数据线/USB 口，检查设备管理器，更新 DAPLink 固件；老式 CMSIS-DAP v1 在 Windows 上可能需要 WinUSB/libusb 驱动，新版 HID 或 CMSIS-DAP v2 通常可直接使用。
- `unable to find a matching CMSIS-DAP device`：拔掉其他 CMSIS-DAP，关闭占用探针的软件；多个探针时需在 cfg 中用 `adapter serial <序列号>` 固定设备。
- `target not examined` / `cannot read IDR`：检查供电、共地、SWDIO/SWCLK 是否接反，把 `adapter speed 1000` 改成 `100`。
- 固件关闭 SWD 或 MCU 一启动就进低功耗/看门狗复位：连接 NRST，把 cfg 中 `reset_config none` 改成 `reset_config srst_only srst_nogate connect_assert_srst`，再上电连接。
- STM32F1 克隆芯片出现 IDCODE 不匹配：先确认芯片真伪及实际 ID；不要在不了解芯片的情况下粗暴忽略 IDCODE。
- 端口 3333 被占用：结束旧 OpenOCD，或同步修改 cfg 的 `gdb_port` 和 Ozone 端口。
- Ozone 有符号但找不到源码：使用带 DWARF 调试信息的 ELF，并检查编译时记录的源码路径。

## 命令行连通性测试（可选）

服务器运行后：

```text
arm-none-eabi-gdb path/to/firmware.elf
(gdb) target extended-remote localhost:3333
(gdb) monitor reset halt
(gdb) load
(gdb) monitor reset halt
(gdb) break main
(gdb) continue
```

`load` 会通过 OpenOCD 的 GDB flash programming 将 ELF 写入 Flash。
