# 历史首板与台架推进记录

本页按原试验阶段保留数值，不作为当前操作入口。当前版本见[固定基线](#historical-local-evidence)。

## 历史：电压起转与短时停止

2026-12-28由唯一主会话接管后，完成250 mV、正负1电Hz、3秒转动：MT6701真实CRC角度分别记录+93.36°、-130.80°；3秒命令约1.45秒提前STOP通过，净+58.27°。随后连续演示正转约136°、停2秒、反转约31°并提前停止，无故障。每次结束MOE/CCER/CCR1–3=0，最后软件复位默认关断。机械运动包含起始对齐和齿槽停顿；速度/位置闭环、平顺性和负载性能留待后续验收。

本轮有效修复：电压模式使用固定低幅对齐，保留频率加减速；电压平方校验采用有界等价32位计算；TIM2溢出处理去掉当前ISR中的重复跨上下文时间读取。连续400帧trace捕获到孤立ADC残差尖峰。经用户明确批准，仅已起动Mode10首个残差坏样本提交中性PWM，第二连续异常锁错，逻辑时间、租约和STOP继续推进。其余模式、校准/probe及每相150 mA/母线/nFAULT/动态截止/3300周期限制保持。正常帧后恢复，累计事件只统计。

100 mV轴基本静止，150–200 mV出现小范围摆动；250 mV实现正反向明显转动。300 mV对齐触发单相151 mA立即关断，保留失败记录，交付脚本限至250 mV。正反转body最大3190/3222，实测各1/2个中性事件；probe峰值与旋转峰值分别处理，本轮未新增旋转峰值数值采集。

用户现场确认已转动，并报告明显卡顿及停止后的回动。补测250 mV/2电Hz出现失步，交付脚本保留正负1电Hz范围。用户另明确批准一次200 mA边界测试：300 mV/0.5电Hz/3秒实测编码器2313→5443，净+68.77°，body3206周期、残差中性事件0、无故障。试验结束由包装脚本恢复原150 mA镜像；恢复后的完整Flash、11552字节SRAM、默认关断与喂狗545→550已由21号只读校验通过。新增构建参数`FOCD_MOTION_PHASE_LIMIT_MA`默认150，仅允许150/200两个显式候选。平顺性仍为未完成项，当前不扩展音乐或位置功能。

当前板上镜像`build/rotation_control_20261228/voltage400_kit/focd_mini_motion.bin`，49448字节，SHA256 `faf965421ee6a025bba56289cecec225f18b0d9460136db4057f0b2933e86915`，Flash及11552字节SRAM代码读回一致；最终默认待机喂狗计数1047→1051。RAM20088/20480字节，含原heap/stack。最终75/75主机回归通过，既有RWX段链接提示保留。

原始命令与输出在固件目录`build/rotation_control_20261228/`：13正转、14反转、15提前STOP、16默认待机/Flash/SRAM校验、17连续演示；`rotation_summary.json`及各`.encoder.csv`给出实际角度。可复用包`rotation_control_kit.zip`，使用其中`run_rotation.ps1 -Drive -Ehz 1`或`-Ehz -1`；默认不带Drive只离线检查。其他会话保持只读，根AGENTS.md规定唯一硬件/构建所有者。


## 当前状态：2S 实测、PWM 工作零偏与剩余 ADC 突变

2026-12-28 用户接回电池，并明确回复已拔掉 ST-LINK 3.3 V 线。本轮探针参考电压 3.22 V，ADC 估算母线约 8.027 V。下面的电流和时间均来自实板；轴转动和声音验收仍未完成。

- 新模式10首次100 mV/0.5电Hz/1秒测试，在2596 tick（129.8 ms，对齐阶段）因三相和 -42 mA 停止，raw=2068/2063/2031；body最长3042周期。时序门限3300、相电流150 mA、残差30 mA保持。
- 为核查状态零偏，新增显式 `MOL2` 中性PWM诊断：先400帧高阻，随后400帧等占空比50%的采集；旧高阻零点和原150/30门限全程冻结。两轮工作候选为2069/2068/2069及2070/2067/2069；各自独立128帧检查的残差范围为 -9..+6、-13..+7 mA。两轮均正常关断，候选未应用。旧高阻零点下残差均值约 -13.2/-14.1 mA，确认存在可重复的状态基线差异。
- 新增显式 `MOL3`/`prepare-operating --drive`：沿用两轮采集，候选需通过每相48码、总绝对位移30 mA的精确整数预算，以及独立128帧逐帧150/30校验。ADC停下后一次发布两套缓存；下一帧按已验证的物理PWM状态选择零点。普通MOL1高阻准备、MOL2诊断的合同保持。
- 实际MOL3通过：高阻2075/2074/2077，工作2070/2067/2069。六方向150 mV探测1440 tick通过，相序U/V/W、极性+1、主响应42..43 mA、probe峰值56 mA。
- 应用工作零偏后，同一100 mV/0.5电Hz/1秒命令仍在2716 tick（135.8 ms，尚在对齐）触发ADC残差：raw=2075/2131/2061，电流+3/+42/-5 mA，和+40 mA。body最长3076周期，PWM callback/sample故障字均0。零偏改善与这次单帧异常分别保留；该次工作区域仍需查清采样突变。输出已关断，随后软件复位回默认待机；未自动重试或提高幅度。

本次已烧录并校验镜像为 `build/neutral_cal_20261228/operating_final_kit/focd_mini_motion.bin`，49360字节，SHA256 `1ee019b2d2a0fb0b5b86c4c0f5a23faccf36a2b228e73917eb9fc7aa0b7bf68c`；Release RAM19992/20480字节，包含原heap512/stack1024预留。最终读回MOE/CCER/CCR1–3=0，DRV_OFF高。没有修改OB/RDP。

原始命令和结果位于固件目录 `build/neutral_cal_20261228/01_capture_*`、`02_repeat_*`、`03_operating_trial_*`；首次电压试验位于 `build/powered_acceptance_20261228/02_*`。新组合经[独立实现审核](#historical-local-evidence)，未发现P0/P1软件阻断。75/75回归及26个Debug/Release离线构建通过；最终候选私有化微调后重跑Board回归和Release链接通过。构建和主机替身结果单列，未用来代替机械验收。

下一项诊断只增加故障前连续ADC记录，保留现有门限和受限电压。优先判别连续趋势、单相异常、状态切换和采样周期的关系，再决定修复。原理图采样前端为1 kΩ/30 pF；[TI §8.3.11 p.38–39、§9.2.1.1.6 p.73](https://www.ti.com/lit/ds/symlink/drv8316c.pdf#page=38)给出低侧测量及输出滤波要求；[ST ES096 §2.5.1 p.14](https://www.st.com/resource/en/errata_sheet/es096-stm32f101x8b-stm32f102x8b-and-stm32f103x8b-mediumdensity-device-limitations-stmicroelectronics.pdf#page=14)所述PA0毛刺在单ADC配置下不影响注入转换结果，当前V相异常暂缺对应的已证实硅勘误原因。

## 历史：独立审核后的精简与逻辑供电验证

2026-12-28 用户已取下电池，恢复 ST-LINK 3.3 V 逻辑供电。独立 session 已完成 [首轮结论](#historical-local-evidence) 和 [完整审核](#historical-local-evidence)。审核只读，未操作硬件；本节板测由主会话执行。

新版另经[补丁独立复核](#historical-local-evidence)，未发现P0/P1阻断级软件问题；这项结论不含带电时序或机械通过。按复核补齐了Mode10无心跳租约停止回归，并更新了许可/静态检查职责注释。`peak_ma`继续明确标为probe峰值，旋转峰值另行记录。main的1 ms是检查资格间隔，实际间隔包含抢占与主循环抖动。

- **已确认的 ADC 根因**：无 PWM 时实际 raw=2064/2069/2075、zero=2074/2072/2074，300 mV/A 换算为 -26/-8/+3 mA，三相和 -31 mA 触发 30 mA 门限。原始码存在零点波动，较低增益放大了折算后的 mA 波动；换算算术与故障分支复现一致。更细的模拟噪声来源（参考、CSA 输出、ADC）留待仪器区分。
- **已验证的修复**：DRV8316C CSA_GAIN=3，1200 mV/A，SPI 偶校验及读回同步更新，30/150 mA 门限保留。两次400帧样本的三相和标准差约 6.024→1.775 mA；1200 增益的一轮高阻运行约40.9秒/81.8万帧无故障，另一轮 MOL1 待机约116秒无 ADC 故障。
- **已通过的带电基础**：六方向150 mV探测1440 tick完整结束，顺序 U/V/W、极性+1，主响应约40–42 mA、峰值56–58 mA。此项覆盖受限脉冲和相电流响应。
- **此前旋转未完成**：旧 `rotate_fast` 镜像的20 mA/1秒命令在 counter=4 时因 body=3396 超过3300停止，尚在250 ms对齐斜坡起始，未完成有效转动。这里的 body 计时未覆盖全部 IRQ wrapper/尾部；完整 IRQ 时长仍待补齐，预装截止与3300检查均保留。

本次按审核精简：PWM 的静态 TIM/GPIO 全量核验移到 main 每1 ms监督，arm前保留完整核验；IRQ 保留动态电平、nFAULT/BIF、采样时相、compare范围、截止与更新检查。新增明确单位的 `MOT_VOLTAGE_OPENLOOP=10`：100–200 mV、±0.001–2电Hz、500–3000 ms，沿用同一对齐/加减速/自动停机轮廓，要求先完成相映射。旧 `MOT_OPENLOOP=6` 的 mA 语义保持。新路径使用 SVPWM 电压参考，保留独立电流截止；电流 PI、编码器闭环和音乐继续分阶段验收。本轮参考 SimpleFOC 的开环控制思路，沿用现有 HAL 工程，未移植完整 Arduino/SimpleFOC 库。

**当前板上镜像**：`build/simplify_20261228/voltage_kit/focd_mini_motion.bin`，46896字节，SHA256 `86eb666d142569cc067f4d57176226a8ab0cf2c15c6fe4d5ec0cc852ca70081f`。Flash 与11952字节 SRAM代码逐字节匹配。默认安装记录全零、能力位0、DRV_OFF高、TIM1 CEN/MOE/CCER/CCR1–3=0。

**本次逻辑供电实测**：探针约3.177 V，ADC估计 VDDA=3.187 V、VM=2.560 V；VM低于6.9 V，MOL1准备被 fault4拒绝，驱动初始化报告全零、采样帧0，未执行驱动 SPI 配置或 PWM。随后软件复位恢复默认待机，2秒IWDG喂狗计数207→247。VM的2.56 V最可能来自逻辑供电回灌，具体路径与电流未测。本次没有电池，未执行新的电压旋转或机械验收。

本轮命令、原始输出、构建及测试在固件目录 `build/simplify_20261228/`；之前带电证据在 `build/adc_noise_20261228/01_*`–`14_*`。Release RAM用量20360/20480字节，包含原有512字节heap、1024字节stack预留，预留未缩减；新增静态段余量较小，扩功能前需核对map/栈使用。既有 SRAM 可执行段 RWX 链接警告保留。

**离线收尾**：75/75 CTest通过；`tools/verify_offline.py --host-gcc <toolchain>` 完整运行通过，覆盖26个Debug/Release镜像、符号隔离、Release SRAM连续加载/布局和主机模型。报告在 `build/offline_fqcd2osu/report.html`。新增/修订覆盖显式mV编码、资格/幅值/频率/时长边界、正反DDS逐tick一致、斜坡、STOP/欠压/过流、静态监督、真实端点与RAM寄存器PWM模型的初始化/中性使能/故障锁存。上述模型不作为机械转动或带电时序通过记录。

**电池恢复后的首个验收**：使用同一套 BIN/manifest/工具，MOL1高阻准备→150 mV相映射探测→新命令100 mV、0.5电Hz、1秒→自动高阻与现场机械观察。若无故障但幅度不足，再分别审查150/200 mV单次测试；故障时停止并保留输入和时间记录。预备脚本 `voltage_trial_once.py` 默认只离线检查，显式 `--drive` 才连接并执行一次。四声部、完整音乐流、速度位置外环不作为首次起转前置条件。

参考：[SimpleFOC 开环速度控制](https://docs.simplefoc.com/velocity_openloop)；[TI DRV8316C SLVSH07 p.54/66/73](https://www.ti.com/lit/ds/symlink/drv8316c.pdf)；[ST RM0008 §11.3.9 p.221](https://www.st.com/resource/en/reference_manual/rm0008-stm32f101xx-stm32f102xx-stm32f103xx-stm32f105xx-and-stm32f107xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=221)。官方通用 DRV8316 驱动的增益枚举与 C 型存在区别，移植时按 C 型数据手册适配。

## 之前的2S记录（历史）

2026-12-27 22:30（本机时间）用户已接 2S 电池并断开 ST-LINK 3.3 V 线。本次先读回确认仍是 `dma11` 诊断镜像，随后恢复并完整核对普通运动镜像 `a2b60669...`（44752 字节），软件复位后默认关断。全局目标模式保持暂停，本轮执行用户明确要求的单次带电检查。

实际 `MOC1` 高阻准备完成：母线约 8.06 V、VREFINT 估计 VDDA 3.250 V、探针约 3.213 V；驱动配置校验 `spi_result=0`。400 帧校零通过，实际使用零点 U/V/W=2074/2071/2075，独立检查均值 2073.992/2071.586/2074.906；编码器当前角度 10406、Mg=0、解码状态 0。TIM1 只产生内部 ADC 触发，端点 `writes=0`，未发送运动或音乐命令。

实际运行在 `last_frame_us=1048526` 后触发 board fault 11，已自动关闭采样与功率输出；最后 `max_cycles=2798`、周期范围 3594–3606 HCLK，PWM 回调及采样故障字均为 0。下一预期帧 1048576 µs 恰逢 TIM2 第 16 次溢出，现有数据支持优先检查入口时序与时间戳，具体首因待补充现场记录。保持 20 kHz、3300 周期截止及全部电流/母线限制原值。末次读回 DRV_OFF 高、MOE/CCER/CCR1–3=0、TIM1 CEN=0。

随后增加独立 64 字节 `motion_board_first_fault`，保留首次故障的状态、入口时间/相位与计时器/ADC 寄存器；原 64 字节 board ABI 不变。主机回归 `motion_board/motion_cadence/motion_pwm` 三组通过，覆盖首因不覆盖、72 MHz 周期错误与独立 1 MHz 时间戳错误；Debug/Release 构建通过。Release 普通镜像的符号隔离、SRAM 连续拷贝和布局检查通过，未接入 DMA 诊断原型。已烧录并读回新镜像：46264 字节，SHA256 `90c2123e297e107553169e5fe2f2b6e02b2d864ed6dbbe62085e1b68e9cd1491`；10792 字节 SRAM 代码与 Flash 加载段一致。链接器仍报告已有 SRAM 可执行段的 RWX 警告。

新镜像再次通过 400 帧校零，零点为 2074/2072/2074；停止 SWD 读取 3 秒后，实际采样继续推进，约 7.9 万帧时仍无故障，max body=2870。原 fault 11 暂未复现，保留为未定位问题。此后在无 PWM 状态下约 5.34 秒触发 `RUN_ADC=4`，board fault 13；端点累计 `writes=0`。用户已补充确认电机三相接回、固定且无负载；准备的 150 mV 六方向探测在前置检查中被上述故障拦截，实际未发送探测/运动命令。

关断后保留的 JDR1–3 为 2068/2066/2074，按当前零点及增益换算约 -16/-16/0 mA，三相和 -32 mA 超过现有 30 mA 门限；ADC 转换子错误为 0，母线约 8.04 V，单相保留值低于 150 mA。**最可能触发项是三相和的瞬间偏差**。读取 JDR 发生在故障停采后；当前首错记录缺少当帧原始三相值及具体 ADC 判据，精确归因留待对齐锁存。先补齐这一证据并核查噪声/参考电压，再评估处理策略，保留现有门限。首错 code 13 的 point=generic 来自关断后嵌套 nFAULT，runtime 首因仍保留为 ADC，后续观测需覆盖这一条路径。

最终板上为上述普通观测镜像，故障保持、核心运行；DRV_OFF 高、TIM1 CEN/MOE/CCER/CCR1–3=0。本轮未改 OB/RDP，未输出 PWM，未执行连续旋转或演奏。命令、原始输出及 400 帧原始数据位于固件目录 `build/battery_bringup_20261228/01_*` 至 `08_*`。上述是本次带电实测；下方为此前逻辑供电诊断历史。用户接受单声部逐轨录制后混音，四声部同时计算移出首次实板验收的关键路径。电机转动、相映射、方向、电角度零点及实际发声仍待验收。

## 此前逻辑供电记录

2026-12-27 继续按最近的明确约束：电池断开、ST-LINK 3.3 V 逻辑供电，功率级关闭。**真实 SSI DMA 与 ADC 已完成重叠采样实测**，基线及静止计算阶段各完成 2400 帧。探针约 3.18 V；DRV_OFF 高、六个控制输入低、TIM1 CEN/MOE/CCER/CCR1–3=0。Runtime 仍使用合成数值输入，计算输出丢弃。

最新 `dma7` 的 DMA 基线 **2400/2400 帧 CRC/Mg 正常**，最后原始帧 `0x964418`、角度 9617、Mg=0。SPI 比较事件提前 128 HCLK，ADC 仍在原 TIM2 更新边沿触发；最后阶段记录的 SPI 实际启动偏移为 ADC 后 **51–55 HCLK**，最晚门槛仍是 ADC 后 +128。电流组合第 20 帧的 IRQ body 为 **3438 cycles**，按原 3300 限制停止；DMA first fault=0、入口就绪与交付计数均为 20，采集流程无传输错误。探测／保持／轮转／音乐的 DMA IRQ 组合尚未执行。

已恢复普通待机固件并完整读回 Flash、10792 字节 SRAM 代码、零安装记录和关断寄存器。两秒喂狗计数 822→863，核心运行、无复位；SPI CR1=0x0b1d、CR2=0、SR=0x02，DMA ch2/3 原寄存器均为零、DMA 时钟关闭。全程无 PWM、无功率命令、无 OB 操作；OBR=0x03fffffc、WRPR=0xffffffff。逻辑供电下 BenchStatus.driver_fault=1 保留，DRV 功率运行健康待 VM 供电验收。

| 对象 | 版本／状态 |
|---|---|
| 当前板上普通待机镜像 | `build/logic_timing/standby_ssi_verified/focd_mini_motion.bin`，44752 字节，SHA256 `a2b60669c0953a7db63b93e9f6272526f30f43c18e99d678dc473dc5b4b8ee93`；已烧录并读回匹配 |
| 最新已测 DMA 诊断 | `build/logic_timing/logic_dma7.zip`，BIN 41640 字节，SHA256 `3c325d813fcac6a7720a6d2a091dfe46f98597b170c1751542b37e08e053b4b3`；电流组合预算停止，之后已恢复待机 |
| 较早串行 SSI 诊断 | `logic_ssi4.zip`，SHA256 `e7564ccacd2f24d10c3af3d60cd8626ab329f1d8a0a1e51ccdf3151153d8e48b`；电流／探测各 2400 帧通过，保持 3377 cycles 停止 |
| 较早无 SSI 线传输的诊断 | `logic_resume3.zip`，SHA256 `987e5f5fa9351a5b165d083ca6c6bd9d2b5a4ef5d474b6fcdfbd10f9dd8e3e98`；三次通过，属于上轮范围 |
| 结束寄存器 | DRV_OFF 高，六个控制输入低，TIM1 CEN/MOE/CCER/CCR1–3=0；ADC_CR2=0xe1000，TIM2/DMA1_CH1 停止；DWT CYCCNTENA=0、DEMCR=0 |

## 本轮 DMA 重叠原型

新增默认 OFF 的 `FOCD_CPU_BENCH_SSI_DMA`，依赖 SSI/CPU 诊断。普通固件仍为同一 `a2b606...` BIN，未接入此生产采样架构。DMA1 ch2 接收、ch3 发送，ch1 保留 ADC 所有权；SPI 帧为原 9 MHz、24 bit。TIM2 CC1 只用于无引脚输出的比较中断：CCR1=3472、CC1IE=1、CC1E=0；ADC TRGO 仍是 ARR3599 的更新事件，采样相位未延后，TIM1 保持停止。

准备阶段在 Begin／上一帧 Collect 完整核对静态配置、DMA 端点／计数、资源冲突和寄存器读回，最后原子发布下一序号启动令牌；Abort／首错发布撤销令牌。启动点验证令牌与动态 SR／实际 CS/MISO，单次 CR2 写启动；ADC 入口冻结当时的 TC、计数、SR、epoch，之后的完成不能补过该入口。交付前完整复核配置，禁止旧帧回退。合同限定 Begin/End 内唯一配置写者，外部 SWD／其他外设不得修改租约对象；生产 nFAULT 高优先级跨 Launch 取消仍需另行设计，不能直接移植本原型。

| 候选 | 启动与清理的实际结果 |
|---|---|
| dma1 | 仅本地构建；独立审查发现 Collect/Abort、End busy、首错竞争，修复并加入注入测试后才开始上板 |
| dma2 | 更新 IRQ 启动过迟，starts=0、fault=LAUNCH_LATE，未交付帧；早检查的偏移未记录；launch_body=258 包含拒绝清理，非成功时间 |
| dma3 | 预装后启动 391 cycles，仍触发 +128；部分帧 Abort 留 RXNE/OVR，恢复如实停在 BUSY，之后恢复普通待机并读回 |
| dma4 | 启动 257；DR→SR 已清残留，但 SR 清位读取返回旧标志，误判未恢复；直接寄存器后读 SR=0x02 提供修复证据 |
| dma5 | 权威令牌启动 167；增加第二次 SR 核验后，DMA/SPI/时钟恢复成功，首因保留 |
| dma6 | 强制内联启动 169，无收益；撤回该编译改动 |
| dma7 | SPI 比较 IRQ 提前 128、ADC 原边沿保留；基线／idle 各 2400 帧完成，电流第 20 帧 body3438 触发原预算 |

`dma7` 三阶段 body 最大值为 1968、2815、3438，周期约 3594–3606 HCLK。最后阶段 DMA launch 最大 171、Collect 最大 **876 HCLK**；`transfer_observed_upper_max=442` 是入口观察上界，非精确线时间。入口就绪及交付均 20；starts=21，预算停止时额外已启动的一帧被 Abort 丢弃。基础阶段实际 2400 帧 CRC 有效、Mg 正常；该静止窗口不含整圈或运动验收。

恢复路径先停止请求/通道、抬 ENC_CS，按 [ST RM0008 Rev21 §25.3.10 p.721](https://www.st.com/resource/en/reference_manual/rm0008-stm32f101xx-stm32f102xx-stm32f103xx-stm32f105xx-and-stm32f107xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=721) 对本会话故障残留执行一次 DR→SR，随后独立再读 SR 验证；不重传、不等待，不处理未知 MODF/忙状态。错误与恢复结果分别保留。End 未确认安全时，wrapper 不进入 SPI/HAL 重配。

新增／完善回归覆盖抢占下 Collect 不复活、原子首因、PRIMASK 恢复、End busy 先 Abort、读清返回旧标志、跨更新边沿序号、-128/+128/+129 启动界限、Begin 先于 Timer 配置、原始 shutdown/TimerIRQ 的待处理事件。最终 **73 组回归、26 个 Debug/Release 镜像、符号隔离和 SRAM 布局通过**，证据 `build/offline_pkopkbn7`；全部改动未提交／推送。

原始命令／输出位于 `build/logic_timing/dma_commands/`、`dma_results_part*.json`，各冻结包保存 `report_schema.json`；逐候选汇总见 `dma_measurements.json`。恢复使用已缓存且核对 SHA 的普通待机镜像，随后完整读回 Flash/SRAM 并单独读回 SPI/DMA 状态。

下一步直接压缩接收后验证／预装开销：先量化入口 Capture、Collect 的重复静态扫描与报告写入，保留独占合同、动态错误／新鲜度和首错守卫；再测真实端点／提交计算，保持原 3300 收尾及相位相关、上限 3100 的预装载截止。当前原型没有执行器绑定，完整生产 IRQ、实际校准／运动与声音仍待验收。

## 前轮串行 SSI 与数学优化

新增 `FOCD_CPU_BENCH_SSI`，默认 OFF，依赖 CPU_BENCH 与 MOTION。普通固件符号检查排除 SSI 诊断 API／报告。Main 独占调用 StreamBegin/End，IRQ 使用生产 `MiniSpi_StreamRead`；仅第 0 阶段额外分类真实 CRC/Mg，其余阶段标记 classified=0，保持 Runtime 的合成数值夹具。新 SSI 模块不改变功率引脚；原有 ADC 诊断安全清理继续执行关断写入。

| 镜像变化 | 本次实测结果 |
|---|---|
| ssi1：真实线传输 + 精确包络表／checked position | SSI 最大 632 cycles；电流组合第 582 帧 3311 超限 |
| ssi2：StreamRead 移入 SRAM，保护检查与 9 MHz 协议保留 | SSI 最大 609；电流完成 2400 帧、3285；探测第 1461 帧 3376 超限 |
| ssi3：完整周期正弦表、保留旧镜像取整 | 电流 3247；探测仍于 1461 帧 3376 超限；Main 四声部计算峰值 2507 |
| ssi4：矩阵判定精确 32 位路径 | SSI 最大 608；ADC+SSI 1264、idle 2088、电流 3250、探测 3246 均完成 2400 帧；保持第 1620 帧 3377 超限；Main 四声部计算峰值 2516 |

每个候选首次超限即停止，不重跑未修改的失败候选。SPI 每阶段成功结束后，原／后 CR1 均为 `0x0b1d`、CR2 均为 0，恢复报告 OK；最后 SR=TXE、BSY=0。读取及清理失败分开记录，成功清理保留先发传输故障。ADC/DMA/TIM2 与 DWT/trace 的结束读回维持待机值。

数学更改保持原数值与故障顺序：100 tick 包络使用 200 字节精确 Q15 表，短包络保留旧公式；正弦表由 65 点扩为 257 点，全部 65536 相位与旧算法逐点相等；位置求和用 checked-add 保留 int32 溢出拒绝；probe_sum/20 的严格界限允许矩阵差、残差与倍数比较使用 32 位，SIGN 乘积检查保留 64 位。参考测试覆盖完整状态、整数极值及随机矩阵。

最终 70 组回归与普通 Debug/Release 构建通过，符号隔离和 SRAM 加载布局通过。`build/offline_25jt3ts0` 完成 26 镜像检查；最后矩阵改动后重跑 70 项、重建并复核普通 Debug/Release。现有用户曲谱的慢 SWD／RL 模型仍消费 2441/2441 事件，结束 idle/DONE、输出关闭；模型使用假设 R/L 和电流反馈，实物演奏继续列为后续验收。

命令／原始输出：`build/logic_timing/ssi_commands/`、`ssi_results_part*.json`；逐阶段解码见 `ssi_summary.json`。普通待机包 `standby_ssi_verified` 的清单保持 commissioned=false，板端安装记录 120 字节全零。未提交或推送。

## 重叠原型设计依据

串行轮询 SSI 曾占约 608 HCLK；上方已给出独立 DMA 原型的实现和实测。其进展不能替代完整生产 CC4、真实端点／PWM 提交与功率验收。

官方依据为 [ST RM0008 Rev 21](https://www.st.com/resource/en/reference_manual/rm0008-stm32f101xx-stm32f102xx-stm32f103xx-stm32f105xx-and-stm32f107xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)：§13.3.7、表 78，p.281–282 给出 ADC1 ch1、SPI1_RX ch2、SPI1_TX ch3；§25.3.9，p.719–720 给出 SPI DMA 流程；§25.3.8，p.718 要求结束时核对 TXE／BSY。CMS=01 的 CC 标志限定在下数方向，见 §14.4.1，p.338。DMA TC 与完整线传输结束分别检查。已下载官方原文并保存到本地 `build/reference/rm0008.pdf`，页文本供复核。

可编辑设计见 `motion_control.drawio` 的 `SSI inhibited timing` 与 `SPI overlap proposal` 页；后一页区分已实现的关断原型与待生产集成部分。硬件转动、方向／零位、电流相映射与实际声音继续列为供电验收项。

## 上轮四声部修复与复测

先完整读回原 `final7` Flash，确认其第 141 帧的 3305-cycle 故障记录。随后逐个构建／烧录不同候选，保留失败证据：

| 候选 | 四声部帧数 | IRQ body 最大 cycles | 结果 |
|---|---:|---:|---|
| final9 / resume0：此前待测的有界 32 位滤波等优化 | 141 | 3309 | 超限停止并清理 |
| resume1：复用单次规范化角度、去掉重复 min/max 统计 | 143 | 3313 | 越过原故障帧，随后超限停止 |
| resume2：合成包改由主循环发布 | 2000 | 3215 | 七阶段完成，无故障 |
| resume3：扩展至结束／尾音并检查终态 | 2400 × 3 次 | 3221 / 3221 / 3221 | 三次七阶段完成，无故障 |

`resume1` 的最后帧为 frame_index=142，该帧原先在 IRQ 内复制 104 字节合成包。夹具现按已完成帧数在主循环交付包：先写 payload、DMB、最后写 commit；只发布一次，允许主循环被抢占后的延迟。真实主机通过 SWD 写包，目标 IRQ 无需承担这份合成复制。该变化明确调整夹具开销；生产音乐解码／校验已由先前的主循环生产者处理，真实控制计算、物理前后关断检查、DMA／ADC 检查及周期统计保留。

`resume3` 七阶段 IRQ body 最大值依次为 497、1392、2598、2673、2741、2737、3221 cycles；周期 3594–3606 cycles，每阶段处理 119 次 DMA 完成，最后一次请求在清理中丢弃，无 stale。CPU 内核四声部 IRQ 内嵌套计时最大值 2612 cycles。结束时已读回 DWT／trace、ADC_CR1/CR2、DMA1_CH1_CCR/CNDTR 与 TIM2_CR1/DIER 等寄存器，值与待机设置一致。

验收范围是此逻辑诊断组合：实际 ADC 中断加合成 Runtime 计算。生产 IRQ 的真实 SSI 线传输、端点、PWM 提交和其更早的预装载截止仍待组合测量；保持／轮转场景覆盖前 120 ms，250 ms 对齐后的轮转路径仍待扩展。当前三次通过覆盖了 7200 帧四声部夹具，未进行实物发声。

命令与原始输出位于固件目录 `build/logic_timing/resume_commands/`、`resume_results*.json`、`resume_repeats_raw.json`；解码汇总见 `resume_summary.json`。烧录统一使用现有 CubeProgrammer 2.23：`-c port=SWD mode=NORMAL reset=SWrst freq=100 -w <hash-checked image> 0x08000000 -v -rst`；有限复测用同一连接参数加 `-rst`。读取使用现有 pyOCD 的 STLink 低层接口：100 kHz SWD、read_mem32，不请求暂停。SSH 最初因 sshd Stopped 且无 22 端口监听而受阻；用户在远端管理员终端启动已有服务后恢复访问。未改服务启动类型、网络／安全配置或凭据。

本次最终 69 组主机回归通过；普通固件 Debug/Release 构建及符号隔离通过，Release SRAM 加载布局检查通过。补充的回归覆盖角度正反向／跨零／128 边界与 129 故障、无跟踪零状态、延迟／重复包发布、12 条事件全部入队／消费、结束状态损坏与物理关断守卫。

## 首发故障记录

修复范围包括 PWM 回调、采样准入、无效截止安装、运行内核／端点故障和直接板级故障：

1. PWM 回调原因及 elapsed 在改变 DRV_OFF 前发布，短临界区保存并恢复原 PRIMASK；后续回调保留首个回调记录。
2. 板级 fault code 与 FAULT 状态原子发布；后来的 nFAULT 中断保留先前板级首因。
3. 端点先发布 FAULT 再执行 off，覆盖软件内核先失败、关断随后产生 nFAULT 的路径。
4. EXTI 分类查看已发布的 PWM／端点故障：软件先发记录 code 13；真实 nFAULT 先发仍记录 code 14。已有更早板级原因如 cadence=11 保留原值。
5. `MotionBoardReport` 64 字节 ABI 保持。原始 PWM callback/sample 细节与 runtime_fault 分别记录，便于继续定位。

主机回归注入了关断引发的嵌套 EXTI、细节发布到总锁存之间的中断、硬件先发、重复故障及 PRIMASK 原先已关闭的情况。该部分是源码及寄存器替身回归；真实 NVIC 注入验证仍可在逻辑供电下继续。

## 已实测的时序问题与修复

周期使用 DWT 测量，微秒按工程 72 MHz 配置换算。诊断用 TIM2 内部 TRGO 触发 ADC，TIM1 始终停止。注入组使用 PA0/1/2、每通道 7.5 周期；规则组使用内部 VREFINT、239.5 周期、DMA1 通道 1 word 传输。未供电 SO 原始码只记录，未换算成实测电流或用于校准。

| 发现 | 证据与处理 |
|---|---|
| 诊断 SRAM 启动复制错位 | 一个早期诊断构建的 VMA/LMA 间隔相差 4 字节，引发复位及 SWD 比对异常。先恢复已验证待机，再统一 `.data/.RamFunc/.tdata` 8 字节对齐；加入链接 ASSERT。真实 ARM 链接的正例通过、重建 4 字节错位的反例被 ASSERT 拒绝。 |
| 四声部与包处理叠加超时 | 生产计算内核在该诊断夹具中测得 4003 cycles（约 55.6 µs）。CRC 单独外移后，包消费仍偏重。最终把完整事件生产者移到主循环，IRQ 只消费已发布批次和执行控制计算。 |
| 主循环／IRQ 队列竞争 | 空闲槽先写、DMB 后一次发布 loaded；消费者发布 consumed 前做 DMB。生命周期 epoch 与短元数据临界区防止 STOP 后旧 INIT/append 重新发布。独立复核发现的“STOP 后旧错误覆盖 STOPPED”竞态已修复为 epoch 条件故障发布。 |
| 起音和外环开销 | 事件入队时缓存 DDS 相位步长；音符首尾零样本跳过无效波形计算；乐谱初始化、中性预装载和首音计算分帧；轮转初始化放到预装载帧；外环使用状态等价的无输出结构更新路径。 |
| 诊断附加开销／清理 | 合成包注入改为显式 word 复制；ADC 边界统一负责前后关断检查；精简 IRQ 统计但保留 min/max/frames。故障终态改为外设恢复后发布，避免主循环在清理之前结束诊断。 |
| 速度滤波与夹具 | max_delta<=128 使用有边界证明的精确 32 位滤波，通用大范围配置保留 64 位；两条路径均与 64 位参考对照。1 ms 边界的一计数编码器抖动已包含在本次通过的诊断中。 |

没有放宽 3300-cycle 诊断收尾限制，也没有修改正常 PWM 预装载截止、电流限制或验收通过位。

## 较早 final7 诊断记录

以下是 `logic_timing_final7` 的实际 ADC IRQ 结果；每个成功阶段 2000 帧、99 次已处理 DMA 完成，结束时最后一次请求在清理中丢弃。周期范围 3594–3606 cycles。原始数据与解码表见 `build/logic_timing`。

| 阶段 | 帧数 | IRQ body 最大 cycles | 结果 |
|---|---:|---:|---|
| 仅 ADC/DMA | 2000 | 515 | 通过该诊断阶段 |
| 加合成静止反馈计算 | 2000 | 1535 | 通过 |
| 加普通电流计算 | 2000 | 2694 | 通过 |
| 加合成六方向响应计算 | 2000 | 2771 | 通过；实际电机相映射仍待 VM 供电验收 |
| 加保持命令初始斜坡 | 2000 | 2826 | 通过前 100 ms 窗口 |
| 加轮转命令初始化／对齐 | 2000 | 2821 | 通过前 100 ms；尚未跨越 250 ms 对齐阶段 |
| 加四声部音乐 | 141 | 3305 | 超过 3300，诊断已停止并恢复外设；未通过 |

该历史表由上方 resume3 复测更新。真实 SPI 传输、功率级工作状态、真实电流闭环和 PWM 提交路径继续列为后续验收项。

## 离线验证

- 前一轮全变体验证：`build/offline_o4nza96h`，69 组 CTest、26 个 Debug/Release 镜像及隔离／加载布局检查通过。本次变更后的验证为 `build/logic_timing/resume_final_host_test.log` 的 69 组回归、`resume_motion_build.log` 的普通 Debug/Release 构建及边界检查；诊断构建记录位于各 `kit_resume*/build.log`。
- `test_motor_motion` 用公开 Step 与无输出 Update 对照状态更新；`test_sensored_tracking` 对小范围 32 位和通用 64 位速度滤波与 64 位参考逐步对照。
- `test_music_main_race` 覆盖快照后 STOP、INIT 与批量 append 发布前 STOP、故障锁存前 STOP、消费者在批次写入与发布之间前进。
- `test_mini_tone` 对照数学 DDS 步长及缓存／直接起音样本；静音端点优化保持相位、样本计数和输出值。
- Flower Dance 最新整曲联合模型仍消费 2441/2441 保留事件，最终 idle/DONE、无故障、模型输出关闭。实物转动与声音继续等待后续供电与校准验收。

可编辑架构图已增加 `Music main and IRQ` 页，见 `motion_control.drawio`。

## 后续不接电池的工作

1. 电池继续断开。普通待机已恢复，后续测试先核对镜像与关断寄存器。
2. 延长保持／轮转夹具至后续阶段与结束，加入真实 SSI 传输的单独及组合压力测试；保持功率级关断。
3. 用不连接功率输出的后端替身覆盖真实端点／截止安装及提交计算，保留与实际 PWM 通道输出的区别。
4. 可用软件注入 NVIC 验证真实中断优先级下的首发故障顺序，明确标注注入事件。

仍有上述不依赖电池的工作，当前没有声称软件工作已穷尽。正常功率级电流、真实相序／零位、转动和音乐需要恢复 VM 供电后的实板验收。



## 首板供电、ADC与复位接线补充

### DRV_OFF 与三相 ADC 实板对照

2026-12-26，无电机、2S 供电、CTRL2=0x60（6× 模式），TIM1 未启动。独立临时固件将六路 INHx/INLx 都固定为推挽低并读回，满足 [TI 表 8-3](https://www.ti.com/lit/ds/symlink/drv8316c.pdf#page=20) 的高阻条件。每轮软件复位后触发一次，PA5 高 → 低 → 高，各阶段采用同一 ADC1 软件单次规则转换、239.5 周期采样，每通道丢首样后取 16 次。低电平窗口约 2.42 ms，独立 TIM2 超时关断未触发，未发 PWM。试验后已刷回原诊断镜像。

| PA5 | PA6 nFAULT | U / V / W 均值（每相跨 3 轮共 48 个计数样本） |
|---|---|---|
| 高，切换前 | 低 | 4095 / 4095 / 4095 |
| 低，六输入全低 | 高 | 2073.29 / 2069.94 / 2074.25 |
| 高，恢复后 | 低 | 4095 / 4095 / 4095 |

本板当前配置下，三相满量程由 DRV_OFF 高电平状态触发。VBAT 和 VREFINT 均值保持约 738 和 1512。只在已验证的无出力、零电流条件下采集零偏；不能将这组临时结果直接写为其他模式、增益或温度的校准值。尚未验证有载增益、方向和 PWM 同步采样。

### DRV 初始化与 TIM1 同步校零

首板另测 [同步校零固件](#historical-local-evidence)。在 `firmware/focd_mini` 下以独立目录构建：

```powershell
cmake --preset Release -B build/sync_release -DFOCD_SYNC_CHECK=ON
cmake --build build/sync_release
```

该配置与影子、板级自检和清锁存实验镜像互斥。上电或软件复位后保持关断，仅在无电机、2S 台架、M1 监督正常且收到一次明确的调试请求时自动运行一次。测试结束或失败后回到关断，结果留在 RAM，不写零偏到 Flash。引脚和地址按当次 ELF 核对，不能跨版本复用固定地址。

1. 关闭 TIM1 三相输出，六路 IN 全部设为推挽低。检查 VBAT、VREFINT 和 DRV 状态。通过 SPI 解锁、设置 3× 模式和 300 mV/A、重新锁定并读回。已匹配时跳过写入。首板实测 CTRL1/2/5 分别为 `06/64/01`。仅在单独上电复位签名且无其他故障时才允许清 NPOR。保留软件故障锁存。
2. 对照 [TI 表 8-4](https://www.ti.com/lit/ds/symlink/drv8316c.pdf#page=22)，3× 模式 INL 全低使输出保持高阻。短时释放 DRV_OFF，等待 500 µs 并核实 PA6 已高。异常、超时或结束立即恢复 DRV_OFF 高。TIM2 为 1 MHz 时间戳及 30 ms 保护定时器，主循环另有 28 ms 软超时。
3. 本板在 CCER 和 MOE 全关时，直接 TIM1_CC4 有 CC4IF、无 JEOC。测试镜像在运行窗口内将 CH4 内部 OC4REF 上升沿经 TRGO 送入 ADC1 注入组，仍保留 PA11 的 CAN_RX。TIM1 中心对齐，ARR=1800，CCR4=1650，ADC 时钟 12 MHz。窗口后恢复基础触发配置。未启动三相 PWM。
4. 每次取 400 组 U/V/W，丢弃 16 组、256 组校零、128 组独立验证。[验收代码](#historical-local-evidence) 检查下降计数方向、周期、触轨、峰峰值和均值漂移。仅在 `sync_report.state == SYNC_PASS` 时使用本次 `stats.zero`。三轮读回零点分别为 2073/2071/2074、2073/2071/2074、2073/2072/2074。

实板三轮每轮 399 个 JEOC 间隔均为 50 µs，全部在下数阶段，进入中断时 CNT 为 1223–1227。该测量包含转换和中断入口延迟，TIM1、TIM2 同源。实测是 20 kHz 的三通道顺序采样，未验证有载开关噪声、绝对时钟误差、电流符号和实际增益。DRV_OFF 高时测得的 4095 禁止用于校零。

### 复位接线

U1 的 NRST（第 4 脚）接 SH2-4，C23 为 100 nF 对地。芯片内部常接上拉典型 40 kΩ，复位由外部拉低后释放；板载按钮与外加上拉并非调试器复位的必要条件。核对探针端 RESET 输出和共地，断电测 SH2-4 到 C23 信号端、U1 第 4 脚的通断。示波器观察复位时低于 0.8 V 并维持至少 300 ns，释放后回到高电平。参考 [ST DS5319 §5.3.14](https://www.st.com/resource/en/datasheet/stm32f103vb.pdf#page=66)。

下一步断电核对 SH2-4 到 MCU 第 4 脚和探针 NRST 的连通性；限流台架下核对 PA5、PA6、DRV_AVDD、VREF、SOA/B/C 与 PA0–2。用独立磁铁检查方向、气隙和完整转角，不接电机绕组。保留故障记录，禁止用满量程电流或异常磁场进入闭环。



## 历史审核

逻辑供电阶段的独立审核已结束，原任务与结论保留于[既有提交](https://github.com/troywjz/FOCD/blob/a0559164b3c42bd541ad3efeebcbe219dd0c0fde/01FOCD-Mini/docs/pre_battery_review.md)。


<a id="historical-local-evidence"></a>
本机试验文件已压缩归档；公开基线数值与原始轨迹见[固定基线](../../release/continuous_rotation_20261228/README.md)。
