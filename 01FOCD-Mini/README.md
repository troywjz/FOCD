# 01 · FOCD-Mini

**Stage 1 — A small but complete drive system. 小型完整系统。**

The Mini board combines the MCU, power supply and motor driver. The current firmware initializes peripherals and holds the driver off.

Mini 将供电、主控和驱动集成在同一块板上。当前固件仅做外设初始化，保持驱动关断。

## Status / 状态

🚧 默认镜像保持 M1 关断。无电机首板已完成下载、校验、看门狗复位、静默 CAN 回环和合成反馈计算。已复现 DRV_OFF 高时三相 ADC 满量程、低且六输入全低时回到中点附近。编码器磁场弱，外部复位待排查。禁止带机出力。详见[首板记录](#首板记录)。

## Contents / 目录

| Path | Description |
|------|-------------|
| `hardware/` | Schematic, PCB, BOM, fabrication outputs（原理图 / PCB / BOM / 生产文件） |
| [`hardware/SCH_Schematic1_1-P1.png`](hardware/SCH_Schematic1_1-P1.png) | Board schematic, page 1（原理图第 1 页） |
| [`firmware/focd_mini/focd_mini.ioc`](firmware/focd_mini/focd_mini.ioc) | STM32CubeMX 工程，含 HAL、启动文件及 CMake 预设 |
| [`focd_mini.code-workspace`](firmware/focd_mini/focd_mini.code-workspace) | VS Code 离线构建与手动附加 ST-LINK GDB Server |
| [`docs/software-plan.md`](docs/software-plan.md) | Draft software plan for the Mini board（Mini 板软件规划稿） |

## STM32CubeMX 工程

使用 STM32CubeMX 6.18.0 和 STM32Cube FW_F1 V1.8.7 打开上方工程。目标为 STM32F103TBU6（VFQFPN36）。X1 的 8 MHz 有源时钟输入 PD0，CubeMX 在 HSE Bypass 下同时保留 PD1，板上 PD1 悬空。PLL ×9，APB1 为 36 MHz，APB2 为 72 MHz，ADC 为 12 MHz。

- HAL 初始化后、等待 HSE 前将 PA5 DRV_OFF 置高。复位初期依赖板上 R2 上拉。GPIO 初始化后两路片选为高，低边为低，三路 PWM 比较值为零。PA6 下降沿 EXTI 优先级 0，ADC1_2 优先级 1。当前无使能路径，未启动 PWM、采样、CAN 或驱动器配置。
- TIM1 CH1–3 中心对齐，PSC=0、ARR=1800，目标 20 kHz。RCR=1 使稳态计数更新每两个半周期发生一次。CH4 仅作内部比较，保留 PA11 给 CAN_RX。CCR4 暂取 1650，ADC1 注入组按 U/V/W 顺序采样，每通道 7.5 周期，规则组测 VBAT，采样 71.5 周期。更新事件与 CC4 触发分开验收，首次更新相位、采样次数和窗口待实测。
- SPI1 重映射至 PB3–5，默认 DRV8316CR 模式 1、16 bit、4.5 MHz。MT6701 在本板使用模式 1、三个连续 8 bit 字节，模式 2 仅供对照。USART1 使用 PB6/7，115200 8N1。保留 SWD。CAN 按 36 MHz ÷ 6 ÷ (1+8+3) 配置为 500 kbit/s，CubeMX 显示值因取整为 499999 bit/s。

## M1 看门狗与关断检查

本阶段只监督关断状态。启动时先保存 `RCC->CSR` 再清复位标志。假定选项字节为软件看门狗，IWDG 在外设初始化完成后启动，之前的初始化卡死不在覆盖范围内。Debug 与 Release 使用相同策略，固件不设置调试冻结。CubeMX 再生成后应复核 `MX_IWDG_Init` 仍是最后一项，且用户代码保留。

| 检查 | 处理 |
|---|---|
| 启动时 PA6 已低、运行时下降沿或轮询发现低电平 | 请求关断并锁存 `bench_status.driver_fault` 到复位。即使引脚回高也不使能。主循环正常且关断检查通过时继续喂狗，避免外部故障引发重启循环。 |
| 主循环超期、PA5 或低边引脚读回异常、相关时钟关闭、TIM1 计数或输出开启、IWDG 参数异常或刷新失败 | 请求关断，锁定停喂原因，等待 IWDG 复位。持续的关断异常可能导致反复复位，现场应断开功率供电并排障。 |
| HAL 初始化错误、NMI 或 CPU 故障 | 尽力拉高 DRV_OFF、拉低低边、关闭 TIM1 主输出与各相通道，清零三路比较值，停在故障处理器。仅已启动且正常计数的 IWDG 能超时复位。 |

主循环每次核对输出，距上次刷新满 50 ms 才可喂狗，达到 200 ms 禁止补喂。喂狗前检查 PVU/RVU 均为零，PR/RLR 与配置一致。SysTick 停滞时不再周期刷新。IWDG 使用 LSI、64 分频、重载 624，周期估算为 `64 × (624 + 1) / fLSI`。按 [DS5319 表 25](https://www.st.com/resource/en/datasheet/stm32f103vb.pdf#page=55) 的 30–60 kHz 特性值，约 0.67–1.33 s，典型 1 s。200 ms 是软件停喂阈值，实际复位时间由 IWDG 决定。详见 [RM0008 第 19 章](https://www.st.com/resource/en/reference_manual/rm0008-stm32f101xx-stm32f102xx-stm32f103xx-advanced-arm-based-32-bit-mcus-stmicroelectronics.pdf#page=494)。

每次完成初始化后，USART1 以 115200 8N1 发送一行 `RCC_CSR=0xXXXXXXXX`，超时 10 ms，不重试。用 3.3 V 串口接收端接 SH2-6（PB6）并共地，不接串口供电脚。按位解析，bit 29 表示 IWDG，其他复位标志可同时出现。RAM 中的 `bench_status` 记录本次启动快照、串口错误、nFAULT 锁存、监督状态和主循环刷新次数；复位会丢失上次运行的 RAM 诊断。该检查不覆盖外部功率管实际状态，未来引入控制任务时需增加各任务进度与截止期检查。

## M2-A 共享 SPI 只读诊断

[接口](firmware/focd_mini/Core/Inc/mini_spi.h) · [总线实现](firmware/focd_mini/Core/Src/mini_spi.c) · [帧解析](firmware/focd_mini/Core/Src/mini_frames.c)

默认 M1 镜像只初始化 SPI1，不调用诊断。两个 API 仅供后续获批的无电机台架使用。假定裸机主循环独占 SPI1、SysTick 正常、PCLK2 为 72 MHz、器件已稳定唤醒。M1 至少成功刷新一次看门狗、未超期、输出关断检查通过后才允许进入。诊断可在 nFAULT 已锁存时读取状态，不清除故障。中断调用、重入和中断被屏蔽时均拒绝访问，总线操作不屏蔽 nFAULT、不代喂看门狗。

| 接口 | 事务与返回值 |
|---|---|
| `MiniSpi_ReadDriver` | PA15 低有效。3 次独立的 16 位读，依次发送 `8100 8200 8400`（十六进制），读取 IC_STATUS、STAT1、STAT2。命令含偶校验，返回的每个高字节原样保留，低字节是寄存器值。三帧跨时刻采集。IC_STATUS 除 NPOR 位为 1 外还有其他置位、NPOR 为 0 或任一 STAT 非零时，返回 `MINI_SPI_DRV_ALERT` 并保留数据。 |
| `MiniSpi_ReadEncoder` | PA4 同时控制编码器和 U5 输出使能。一次片选内读 3 个字节，校验 18 位载荷的 CRC6。磁场过强、过弱、保留码或失跟时仅返回 Mg，按压位单独置位时允许读角度。角度范围 0–16383，调用方只在 `MINI_SPI_OK` 时使用。 |

片选切换前检查双高，切换模式时检查 SCK 空闲电平；片选建立、保持及间隔预留至少 72 个 NOP。每次 HAL 传输超时参数 2 ms，实际耗时受时基及中断影响。成功读取编码器后先恢复驱动器模式再解析。事务中配置、片选、传输或恢复失败时请求释放两片选，丢弃残帧并锁定总线到下次初始化上电，无自动重试。外部短路可能使引脚仍保持低电平，需断电排查。CRC/磁场告警属于数据问题，不触发总线重试。

**判读边界**。三帧 DRV 全零或全一、编码器全零或全一均报 `MINI_SPI_AMBIGUOUS`。编码器在零角度且 Mg=0 时也可生成全零合法帧，需转轴交叉验证。SDO 上字节保留供人工比对，未假定地址回显或响应偶校验。`OK` 只表示本次数据通过已实现的检查，禁止用它直接授权出力。

## M2-B 与 M3-A 电流环仿真

目标是用电机本体发声。默认固件不调用以下控制计算模块。仿真与影子测试共用 [合成参数](firmware/focd_mini/tests/host/model_config.h)，2804 的实物参数另行测量。

```mermaid
flowchart LR
  M0[本地 MIDI 或 CSV] --> T[四声部时序与包络]
  T -->|Id 参考| P[d/q PI 与抗饱和]
  T -->|可选 R/L 前馈| V
  P --> V[矢量限幅与反 Park]
  V --> S[中心对齐 SVPWM]
  S -->|延迟一周期| M[锁轴 RL 模型]
  M --> A[三相 ADC 量化与换算]
  A --> F[Clarke / Park]
  E[MT6701 模拟帧与电角度] --> F
  E --> V
  F --> P
```

- [mini_adc](firmware/focd_mini/Core/Src/mini_adc.c) 按 U/V/W/VBAT 接收 12 位计数，电流通道各自扣零，显式指定极性、VDDA 和增益。13 倍分压只用于 VBAT。零偏标定要求已确认零电流，16–4096 组三相样本，调用方给定峰峰值容限，均值范围 1024–3072 为软件合理性检查。校准失败清空偏置。反馈触及 0 或 4095 时拒绝使用。真实 SOx 可能先于 ADC 削顶，需按实测线性范围设置电流限值。
- [mini_foc](firmware/focd_mini/Core/Inc/mini_foc.h) 以 20 kHz 运行一步定点计算。使用 14 位机械计数、极对数、方向和零位形成电角度，Q15 正弦插值，PI 增益采用 Q12，Ki 已含采样周期。调用方负责校验采样新鲜度与编码器状态，逐周期更新序号。反馈无效、跳号、角度突变、电流超限、相电流残差、母线越界等会清空输出并锁存错误，需显式重新初始化。返回 OK 且三路 CCR 均为 900 表示零线电压矢量，仍有开关动作的可能，硬件关断须独立执行。
- [mini_tone](firmware/focd_mini/Core/Src/mini_tone.c) 输入毫赫兹、时长和峰值毫安，以 32 位相位累加产生单音，首尾各最多 5 ms 平滑过渡。当前试验设置 Iq 参考为 0，角度偏移仍可能产生转矩。
- [test_motor_loop](firmware/focd_mini/tests/host/test_motor_loop.c) 使用 12 V、0.8 Ω、0.4 mH 合成三相星接绕组，含 12 位量化与一周期延迟。每次独立扫描 110、220、440、880、1760、3520 Hz，取中间 0.9 s 测基波。模型固定转角，不含反电势、开关纹波、死区、轴系运动和声学响应。主机浮点模型与固件定点算法分离。

**采样窗假设**。假设 TIM1 仅在下数到 1650 时触发，三通道转换用时约 360 个计数，测试另留 90 个计数。因此 CCR 限制在 600–1200，电压矢量按可用区间与母线动态限幅。若 CC4 每周期触发两次，或实际转换与电流稳定时序不同，需要先改触发策略和限幅。当前未接入 ADC 中断。

## M3-B 本地曲谱回放

在 `firmware/focd_mini` 下运行，依赖本机 Python 3.10+、原生 GCC、Arm GNU 工具链、CMake 与 Ninja。Windows 会读取 VS Code 工作区已有的 STM32Cube bundles 路径。若原生 gcc 未在 PATH 中，首次运行给 `verify_offline.py` 增加 `--host-gcc <gcc.exe 的完整路径>`。脚本只启动本地编译器和主机测试，不连接探针。

```powershell
python -B tools/verify_offline.py
python -B tools/replay.py --input "input.mid" --compare --fit --report build/my_report.html
```

第一条独立完成主机回归、默认及影子 Debug/Release 构建、符号检查和合成信号回放，结果存入新的 `build/offline_*/`。也可给第一条加 `--input` 替换主机演示输入。第二条复用已编译的主机程序，报告文件须为新文件。HTML 仅展示电流响应，不生成音频。

| 环节 | 输入与约束 |
|---|---|
| [MIDI 转换](firmware/focd_mini/tools/midi_events.py) | 本地 SMF 0/1、PPQN，8 MiB 以内。按全局速度事件换算绝对时间，支持 running status、力度、同轨同通道 CC64 延音，跳过 GM 鼓通道。忽略音色、弯音及其他表情控制。未配对音符、超短事件或冲突速度会报错。单独导出用 `python -B tools/midi_events.py input.mid build/events.csv`。 |
| [四声部调度](firmware/focd_mini/Core/Src/mini_score.c) | CSV 列为 `start_tick,duration_ticks,freq_mhz,velocity`。每 tick 为 50 µs，频率单位毫赫兹，力度 1–127，休止用间隔表示。最多 8192 条、10 分钟，按最大并发力度和统一归一化。默认拒绝第五声部，显式 `--reduce` 才省略多出的新起音，保留已有长音，同刻优先力度大者。报告列出省略数。 |
| [反馈与保护](firmware/focd_mini/Core/Src/mini_playback.c) | 每拍核对驱动状态、ADC 与 SSI 序号、母线数据时效、角度和 CRC。对偏离起始角、q 轴电流、连续限幅及每相电流平方指数平均设限。故障清空比较值与积分，保留故障码，不自动恢复。末音后零参考维持 10 ms，再确认电流已下降。约 205 ms 的均方估计只作仿真限值，不能替代绕组测温。 |
| 前馈与降幅 | `--compare` 用同一组 R/L 对照纯 PI 和电压前馈。假定一周期延迟，用第 n+1 和 n+2 拍参考的均值及差分估算 R·i + L·di/dt。无旋转反电势。纯 PI 为独立回放默认值。`--fit` 只在仿真出现限幅时按 90% 递减峰值预算，至多 12 次，故障立即停止。报告在相同最终预算下比较。 |

电机模型参数用 `--r-mohm`、`--l-uh`、`--bus-mv`、`--peak-ma` 指定，默认 800、400、12000、300。模型匹配时的前馈改善取决于假定的一拍延迟、R/L、固定转角与理想化功率级。高频电压饱和、角度误差、绕组温升及实际声压需分开验收。

### 长曲队列

完整事件表保留在主机。主机预先检查最大重叠、总时长和力度预算，按事件序号填充 `MiniEventQueue`。每次缓存 16 条，剩余 8 条时补给。消费者需要下一事件却缺数据时立即锁存 `SCORE_STARVED`，不延长前一个音，补发也不会自动恢复。已用 8192 条合成事件逐拍比对整表与分块输出。当前是串行内存生产者，尚未接入实物通信与中断并发同步。

## 影子测试构建

默认 `FOCD_SHADOW=OFF`。单独开启后生成 `focd_mini_shadow.elf`，仅使用固定合成事件，不把输入 MIDI 编入镜像。主机从绕组模型生成 900 帧反馈及一帧结束检查。目标端 [Shadow_Poll](firmware/focd_mini/tests/shadow/shadow.c) 仅在 M1 监督正常、nFAULT 未锁存时逐帧比较三路 CCR，结果写入 RAM 的 `shadow_report`。运行中失去许可则停止。参考值和被测代码共享算法，主要检查跨平台一致性。

验收目标为 `state=SHADOW_MATCH`、`checked=901`。按 72 MHz 读取 SysTick 倒计数，计入可判定的一次回绕。`max_cycles` 和 `over_budget` 包含音乐预计算，`control_max` 和 `control_over` 单独衡量消费预计算结果的反馈控制段。时序包含偶发抢占，不含真实传感器传输、ADC 中断入口及硬件更新。影子比较不写 TIM1 输出指令。主机和目标均可调用 `MiniPlayback_Prepare` 提前准备一拍，连续调用不会多消耗事件。

## 首板记录

2026-12-26，2S 电池、未接电机、ST-LINK 电源线断开。板上最终为独立诊断构建 `FOCD_BOARD_CHECK=ON`、`FOCD_POR_CHECK=OFF`。先完成主机构建生成影子向量，再在固件目录运行下列命令，仅生成文件。

```powershell
cmake --preset Release -B build/board_check -DFOCD_BOARD_CHECK=ON -DFOCD_POR_CHECK=OFF
cmake --build build/board_check
```

该构建一次性采集 [board_check](firmware/focd_mini/tests/board/board_check.h)，执行 SPI 状态读取、两种 SSI 时序对照、软件触发 ADC 和 CAN 静默回环。在硬件保持关断、监督通过时，独立计算合成向量；不消费故障中的实物反馈，不清软件故障锁存。普通影子构建仍受 nFAULT 锁存限制。特殊 POR 实验构建仅用于台架单次清除驱动器锁存，默认关闭，最终在线镜像不含该入口。

| 检查 | 实板记录 |
|---|---|
| STM32 Flash | 官方解除读保护并确认全片空白。OBR 从 `03FFFFFE` 变为 `03FFFFFC`，WRPR 仍为 `FFFFFFFF`。容量地址 `0x1FFFF7E0` 返回 `FFFF0080`，低半字为 128 KiB。 |
| 复位 | 软件复位正常。暂停喂狗约 1.03 s 后观察到复位，启动 CSR 为 `24000000`。硬复位命令和 80 ms 探针拉低 NRST 命令 均未使计数重启，需查线。尚未独立验证断电重上电。 |
| 功率级 | 快照显示 PA5 高、PA6 低、TIM1 CEN/MOE、CCER、CCR1–3 均为 0。未观测瞬态波形。 |
| DRV8316CR | 解锁后清上电锁存、重新锁定，IC_STATUS 从 `01` 变为 `09`，STAT1/2 均 0。CTRL1=06、CTRL2=60。NPOR 已恢复，FAULT 仍置位。按 [TI §8.4.2](https://www.ti.com/lit/ds/symlink/drv8316c.pdf#page=53)，DRVOFF 高可触发 nFAULT。本板对照试验中 PA6 跟随 PA5 反向变化，仍需保留对其他真实故障的保护。 |
| ADC | DRV_OFF 高时三相均为 4095，禁止当成零偏。VBAT 约 739、VREFINT 约 1512，按 1.20 V 典型值与分压比 13 估算 VDDA 3.25 V、母线 7.62 V，待仪表核实。 |
| MT6701 | 最终镜像连续 3 次软件启动。模式 1 的 48 帧 CRC 全通过，48 帧均报告弱磁，33 帧同时失跟。模式 2 的 48 帧 CRC 全失败。角度未放行。 |
| CAN | 3 次静默回环均收到 `0x5A1`、8 字节 `46 4F 43 44 A5 5A 00 FF`，随后停止。外部收发器和终接未测。 |
| 影子计算 | 3 次均匹配 901 帧。控制段峰值 1764 周期，含调度峰值 2533 周期；全路径每次 355 帧超过 1800 周期，0 帧超过 3600 周期。未通过真实 ISR 截止期验收。 |

### DRV_OFF 与三相 ADC 实板对照

2026-12-26，无电机、2S 供电、CTRL2=0x60（6× 模式），TIM1 未启动。独立临时固件将六路 INHx/INLx 都固定为推挽低并读回，满足 [TI 表 8-3](https://www.ti.com/lit/ds/symlink/drv8316c.pdf#page=20) 的高阻条件。每轮软件复位后触发一次，PA5 高 → 低 → 高，各阶段采用同一 ADC1 软件单次规则转换、239.5 周期采样，每通道丢首样后取 16 次。低电平窗口约 2.42 ms，独立 TIM2 超时关断未触发，未发 PWM。试验后已刷回原诊断镜像。

| PA5 | PA6 nFAULT | U / V / W 均值（每相跨 3 轮共 48 个计数样本） |
|---|---|---|
| 高，切换前 | 低 | 4095 / 4095 / 4095 |
| 低，六输入全低 | 高 | 2073.29 / 2069.94 / 2074.25 |
| 高，恢复后 | 低 | 4095 / 4095 / 4095 |

本板当前配置下，三相满量程由 DRV_OFF 高电平状态触发。VBAT 和 VREFINT 均值保持约 738 和 1512。只在已验证的无出力、零电流条件下采集零偏；不能将这组临时结果直接写为其他模式、增益或温度的校准值。尚未验证有载增益、方向和 PWM 同步采样。

### DRV 初始化与 TIM1 同步校零

首板另测 [同步校零固件](firmware/focd_mini/Core/Src/current_sync.c)。在 `firmware/focd_mini` 下以独立目录构建：

```powershell
cmake --preset Release -B build/sync_release -DFOCD_SYNC_CHECK=ON
cmake --build build/sync_release
```

该配置与影子、板级自检和清锁存实验镜像互斥。上电或软件复位后保持关断，仅在无电机、2S 台架、M1 监督正常且收到一次明确的调试请求时自动运行一次。测试结束或失败后回到关断，结果留在 RAM，不写零偏到 Flash。引脚和地址按当次 ELF 核对，不能跨版本复用固定地址。

1. 关闭 TIM1 三相输出，六路 IN 全部设为推挽低。检查 VBAT、VREFINT 和 DRV 状态。通过 SPI 解锁、设置 3× 模式和 300 mV/A、重新锁定并读回。已匹配时跳过写入。首板实测 CTRL1/2/5 分别为 `06/64/01`。仅在单独上电复位签名且无其他故障时才允许清 NPOR。保留软件故障锁存。
2. 对照 [TI 表 8-4](https://www.ti.com/lit/ds/symlink/drv8316c.pdf#page=22)，3× 模式 INL 全低使输出保持高阻。短时释放 DRV_OFF，等待 500 µs 并核实 PA6 已高。异常、超时或结束立即恢复 DRV_OFF 高。TIM2 为 1 MHz 时间戳及 30 ms 保护定时器，主循环另有 28 ms 软超时。
3. 本板在 CCER 和 MOE 全关时，直接 TIM1_CC4 有 CC4IF、无 JEOC。测试镜像在运行窗口内将 CH4 内部 OC4REF 上升沿经 TRGO 送入 ADC1 注入组，仍保留 PA11 的 CAN_RX。TIM1 中心对齐，ARR=1800，CCR4=1650，ADC 时钟 12 MHz。窗口后恢复基础触发配置。未启动三相 PWM。
4. 每次取 400 组 U/V/W，丢弃 16 组、256 组校零、128 组独立验证。[验收代码](firmware/focd_mini/Core/Src/current_stats.c) 检查下降计数方向、周期、触轨、峰峰值和均值漂移。仅在 `sync_report.state == SYNC_PASS` 时使用本次 `stats.zero`。三轮读回零点分别为 2073/2071/2074、2073/2071/2074、2073/2072/2074。

实板三轮每轮 399 个 JEOC 间隔均为 50 µs，全部在下数阶段，进入中断时 CNT 为 1223–1227。该测量包含转换和中断入口延迟，TIM1、TIM2 同源。实测是 20 kHz 的三通道顺序采样，未验证有载开关噪声、绝对时钟误差、电流符号和实际增益。DRV_OFF 高时测得的 4095 禁止用于校零。

### 复位接线

U1 的 NRST（第 4 脚）接 SH2-4，C23 为 100 nF 对地。芯片内部常接上拉典型 40 kΩ，复位由外部拉低后释放；板载按钮与外加上拉并非调试器复位的必要条件。核对探针端 RESET 输出和共地，断电测 SH2-4 到 C23 信号端、U1 第 4 脚的通断。示波器观察复位时低于 0.8 V 并维持至少 300 ns，释放后回到高电平。参考 [ST DS5319 §5.3.14](https://www.st.com/resource/en/datasheet/stm32f103vb.pdf#page=66)。

下一步断电核对 SH2-4 到 MCU 第 4 脚和探针 NRST 的连通性；限流台架下核对 PA5、PA6、DRV_AVDD、VREF、SOA/B/C 与 PA0–2。用独立磁铁检查方向、气隙和完整转角，不接电机绕组。保留故障记录，禁止用满量程电流或异常磁场进入闭环。

## 主机回归

在 `firmware/focd_mini` 下使用本机 GCC、CMake、Ninja。主机测试将寄存器替换为 RAM，编译工程中的 STM32F1 HAL IWDG 驱动，模拟 GPIO、UART 和时基。刷新失败分支通过测试替身注入，实际 HAL 刷新函数只写重载键并返回 HAL_OK。测试不模拟振荡器和芯片复位。

```powershell
cmake -S tests/host -B build/play_host -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_BUILD_TYPE=Release
cmake --build build/play_host
ctest --test-dir build/play_host --output-on-failure
./build/play_host/test_motor_loop.exe build/play_host/trace.csv
```

12 组回归覆盖 M1 看门狗、SSI/DRV 帧、总线、ADC、单音、FOC 数学、闭环、RL 模型、调度与保护、影子计算、MIDI 解析及端到端回放。帧测试遍历 262144 种 SSI 载荷，FOC 测试遍历全部 65536 个正弦相位和双向机械角。最后一条命令导出 q 轴阶跃和 440 Hz 波形，时间为 tick / 20000 秒。

## VS Code 与 ST-LINK

- **离线构建**。用 VS Code 打开上方工作区，按 Ctrl+Shift+B。任务使用 Windows 上 STM32Cube bundles 中的 GCC 14.3.1、CMake 4.3.1、Ninja 1.13.2，输出 `build/bench/focd_mini.elf`，不调用探针。其他环境可将 Arm GNU Toolchain、CMake 和 Ninja 加入 PATH，在 `firmware/focd_mini` 下执行 `cmake --preset Debug -B build/bench`、`cmake --build build/bench`。
- **调试需另行批准暂停目标**。确认已烧录与 ELF 完全一致的镜像后，才可用 Cortex-Debug 附加。工作区只连接 `127.0.0.1:61234`，需在探针所在机器打开工程并手动启动 [ST-LINK GDB Server](https://www.st.com/resource/en/user_manual/dm00613038-stm32cubeide-st-link-gdb-server-stmicroelectronics.pdf)。参数为 `--swd --attach --frequency 100 -p 61234 -cp <CubeProgrammer 的 bin 目录>`。仅使用受控的本机服务，不开放远程端口。工作区没有下载任务，已清空附加、重启及复位的默认命令。GDB 接入、断点及退出仍可能改变目标执行状态，查询保护时不要按 F5。

## 无电机台架验收顺序

1. **断电核线**。断开电机和 CAN。SH2 的 1–5 脚依次为 3V3、SWDIO、SWCLK、RESET、GND。核对探针针脚定义，目标独立限流供电，专用 VTref 输入可接板端 3V3，禁止并接探针电源输出。若需复位下恢复，先核实 NRST 连通。测量板端 VDD、VDDA、DRV_OFF 和 nFAULT，探针电压显示不能替代板端测量。
2. **只读基线**。CubeProgrammer 选择 SWD、Hot Plug、100 kHz，仅显示选项字节。保存型号标识、RDP、USER、DATA、WRP；容量标注 default 时保留为待测。若连接要求复位、解锁或升级，立即停止。
3. **保护与写入分别审批**。RDP 开启时停止。按 [PM0075 §2.4.1](https://www.st.com/resource/en/programming_manual/pm0075-stm32f10xxx-flash-memory-programming-stmicroelectronics.pdf#page=18) 解除保护会擦除主 Flash，并涉及选项字节及重新上电。若获批，先复核所有配置、容量和空白状态，再另行审批烧录。异常时保持稳定供电，保存日志，不重复写入。
4. **仅在获批烧录并校验后**，用示波器观察复位、启动和稳定运行时的 PA5 与六路驱动输入。验证 DRV_OFF 持续为高、低边为低、无 PWM 脉冲；获批调试后核对 TIM1 的 CEN、MOE、CC1E–CC3E 均为 0。高边复用脚的静态电平需实测。若驱动意外使能，立即断开功率供电。无电机测试通过后仍不进入 RUN。
5. **另行批准故障注入与复位后**，分别验证启动前 nFAULT 为低和运行时下降沿，观察锁存、关断和无反复复位。核实调试器未冻结 IWDG，再在驱动已关断时做一次受控停喂，记录最后一次刷新至 NRST 的间隔、PA5 波形和下一次启动的 CSR bit 29。恢复正常主循环后验证无意外复位。断点可能触发看门狗复位，优先使用串口和示波器。

6. **M2-A 需另行批准接入测试入口**。M1 实板验收后，确认 U2 为 CR、U4 MODE 电平支持 SSI、上电稳定且 DRV_OFF 持续高。逻辑分析仪同步采 PA15、PA4、PB3–5，确认双片选无重叠、切模式时两者均高、DRV 每帧 16 个时钟、片选高间隔至少 400 ns、SSI 每帧 24 个时钟。检查首末边沿、U5 释放和 MISO 电平。手转磁铁捕获零位附近、跨圈及异常磁场样本，核对 CRC、Mg 和三次 DRV 原始响应。读数可疑、片选冲突或功率级意外动作时停止；不解锁、不清故障、不使能驱动。

7. **后续 ADC 与控制验收**。在单独授权后先保持关断，实测 VDDA、零位、VBAT 与电流采样极性，验证每周期触发次数、采样窗以及中断最坏执行周期。先让计算结果仅写 RAM 与主机回放比对。需另行批准锁轴限流试验并具备急停、温度与电流监测，才评估实际电流跟踪、转矩扰动和声压。不从仿真参数直接进入出力状态。

## Specifications / 主要规格

_TBD — board revision, input voltage, continuous / peak current, supported motor, MCU family, control loops provided._

## Notes / 说明

- Complete system: supply, control and power stage on one board — no external driver required. / 完整系统：供电、控制与功率级同板，无需外接驱动器。
- First power-up: use a current-limited supply. / 首次上电请使用限流电源。
- Tuning notes are published with the firmware release. / 调参说明随固件发布。
