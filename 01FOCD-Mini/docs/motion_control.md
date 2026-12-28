# 常规 BLDC 运动控制

> 当前状态更新：本轮已完成首发故障、主循环音乐生产者和逻辑供电时序诊断开发，详见 [逻辑供电推进记录](logic_power_progress.md)。远端电脑于本轮后段离线，板上最后确认的镜像为保持关断的 `logic_timing_final7`，最新正常待机候选尚未恢复。下面的 `logic_dma_v11` 记录属于较早停止点。四声部完整 IRQ 时序仍有待复测项，后续逻辑测试无需接电池，先恢复远端在线即可继续。


## 当前实板停止点与候选修复

用户已通知离场并将供电切为电池断开、ST-LINK 3.3 V 供逻辑。先完成离线修复，随后核对参考电压 3.188 V、MCU 运行及默认关断，再烧录 DMA 修正版 `logic_dma_v11`；写入与整段 Flash 读回通过。旋转、电角零点和声音验收等待恢复电池供电。早期 `sensor_v10`（SHA256 `e5e20087a39a36332b46bb097784de8adc0995d6d014c6fd41d6b9f4f78c1911`）的母线旧数据故障记录保留如下。

- 本轮连接实测探针参考电压约 3.215 V，IDCODE=20036410，Flash 容量字低半字=0080，OBR=03FFFFFC、WRPR=FFFFFFFF。读取时 CPU 运行；这些值与用户提供的 STM32F103TBU6 丝印记录分别保留。
- 六方向探测曾在第 21 个快环样本处触发预装载截止保护，最长已记录 ISR 为 3156 个时钟，回调拒绝点约 3102 个时钟，预算约 3027 个时钟。该次峰值相电流 40 mA；完整响应矩阵未形成，相映射未准入。随后改变 SRAM 布局的版本仍待完整出力复测。
- 带 SSI 的高阻准备收到角度 9634，约 20 个运行帧后因母线读数 15600 mV 触发 board fault 18；报告中的 ADC 原始值为 1512。停止后直接读取 ADC_DR=781，按当时 VDDA=3250 mV 和 13:1 分压折算为约 8058 mV。ADC1 常规序列仍为通道 3；这组证据与共享 EOC 标志引入旧 DR 数据的代码路径一致。
- 最新烧录后的读回仍为 DRV_OFF 高、低边输入低、TIM1 CEN/MOE/CCER 关闭、CCR1–3 为零；选项字节保持原值。7160 字节 SRAM 控制代码与镜像逐字节一致，SHA256 为 `c86bf22efa1623b979621e3b16db9aed7c9421f4e5feb1a50f1e39411e002c65`。间隔 2 秒的快照代数 2→4、DHCSR=01010000，未观察到复位或暂停；安装记录全零、能力位 0、驱动准备及出力命令数量均为零。供电来源沿用用户说明，本次探针参考电压约 3.183 V，未重新采样 VBAT。

ST [RM0008 §11.12.1，第 237 页](https://www.st.com/resource/en/reference_manual/rm0008-stm32f101xx-stm32f102xx-stm32f103xx-advanced-arm-based-32-bit-mcus-stmicroelectronics.pdf#page=237) 定义 EOC 为常规或注入组转换结束；它缺少单独的母线完成语义。[§11.8，第 227 页](https://www.st.com/resource/en/reference_manual/rm0008-stm32f103xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=227) 规定 ADC DMA 请求来自常规转换，DMA1 通道映射见 [图 50／表 78，第 281–282 页](https://www.st.com/resource/en/reference_manual/rm0008-stm32f103xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=281)。候选修复使用通道 1 的单次传输完成状态作为新母线数据的来源；保留母线范围与 2 ms 新鲜度检查。SPI 使用通道 2/3。

后续实板顺序为：恢复供电并读回默认关断 → MOC1 高阻校零和持续 SSI/母线检查 → 单次六方向响应与原始矩阵 → 小电流固定 d 轴保持、正反扫描及极对数/零位拟合 → 常规运动 → 短音与用户提供的完整曲谱。任一故障都先保留原始报告并关断，按故障原因修复后重新准备。

离线标定工具排除启动、空闲和电流收尾阶段；正反扫描用展开后的相位判断方向，默认斜率容差为 5%，覆盖用户标称 7 极对与相邻 6/8 极对的区分测试。SRAM 代码和分支布局的优化保留每帧完整 GPIO/TIM 配置核对、电流限制与既定截止；离线审查同时核对 SRAM 加载地址、启动复制范围、关键函数位置及栈/堆预留。

最新完整 Flower Dance 联合模型仍消费 2441/2441 个保留事件，四声部编配省略 48 个起音，模拟 5626260 个控制帧后回到 idle／DONE、故障为零、模型输出关闭。使用按字节增加延迟的 SWD 传输模型；实际转动、音色、音量、温升和 20 kHz 执行时间继续实板验收。原台架工作树的 `build/board_validation_uszajwwr` 保存原始命令、结果和 `logic_dma_v11_flash_and_idle.json`，独立工作树的 `build/resume_candidate/evidence` 保存本轮副本与模型摘要。

DMA 修复候选已在独立工作树完成 67 组回归、26 个 Debug/Release 镜像构建、默认隔离及 SRAM 复制布局检查。Release BIN 为 42264 字节，SHA256 `2442636f8f8e91c72bba2af9fd1117bf6f3ed961756aced83cdf5f84cc3c9c87`；仍保留 `commissioned=false`，已烧录并完成上述待机检查，2S 运行待验收。构建证据目录为独立工作树的 `build/offline_9vf0m1kt`。原工作区发生并发分支切换后，完整改动从保存的 WIP 快照恢复到该独立工作树，原目录分支保持原样。

### 带编码器采集入口

`encoderless_control.py` 新增 `prepare-sensor`、`sensor-status` 和 `calibrate`。前两项分别请求 MOC1 高阻校零、读取同一代快照中的 SSI 观测值。标定要求实时能力位为 12、无故障、已有六方向相映射通过，再按相同 session 和递增 seq 执行 2 秒相位零保持、正 2 Hz 电角扫描 3 秒、负 2 Hz 电角扫描 3 秒。默认参考电流为 20 mA，通过 `--cal-ma` 指定；固定时限和扫描频率集中在工具模块常量中。每段结束及异常路径均执行 STOP，读回空闲状态和故障字段。

以下命令在候选包目录中仅作本地校验，保留 `--check-files` 时不会打开探针或创建采集文件：

```powershell
python -B encoderless_control.py manifest.json prepare-sensor --check-files
python -B encoderless_control.py manifest.json sensor-status --check-files
python -B encoderless_control.py manifest.json probe --drive --voltage-mv 150 --check-files
python -B encoderless_control.py manifest.json calibrate --drive --cal-ma 20 --poles 7 --output calibration_run.jsonl --check-files
```

实际采集须在电池供电和前述板级条件恢复后进行；按准备、状态检查、单次 probe、calibrate 的顺序调用对应操作。`calibrate` 使用已有相映射，三段命令各有 MCU 时限；发生故障时保留数据并结束该次采集。输出 JSONL 使用独占创建，连接前先写镜像 SHA256 与参数；随后逐条刷新原始样本、相映射矩阵、异常和停止读回。

记录可用 `python -B sensored_calibration.py calibration_run.jsonl --direction 1 --poles 7` 离线重算，也保留旧 JSON 样本数组输入。工具自动尝试两种方向时要求恰有一个方向通过。保持角的抖动按极对数换算成电角度，默认范围为 2048/65536 圈，即 11.25° 电角度；扫描与保持零点的平均圆周偏差上限为 4096，即 22.5° 电角度。相差约 180° 的零点即使斜率正确也会拒绝。输出始终带 `provisional=true`、`installed=false`，安装记录及验收位保持原值。两组标定/CLI 回归共 40 项用例及全套 69 组回归通过，采集命令尚未上板执行。

## 已有集成与历史记录

已将运动、流式 FOC 音乐、ADC/SSI ISR、STM32 PWM 回调、独立截止计时器和看门狗接入同一 `FOCD_MOTION` 候选镜像。60 组主机回归及 26 个 Debug/Release 镜像构建通过。2026-12-27 已实板烧录并读回校验；默认关断、快照和主循环进度已检查。最新安装状态下，编码器手转整圈检查及无电机高阻校零通过；此候选的实际运动与音乐未测试。启动后 DRV_OFF 高、安装记录全零，须显式准备。旧演奏便携包保留独立的固定轴脉冲实现。[可编辑生命周期图](motion_control.drawio)。

2026-12-27 追加实测：当前安装状态下手转约一圈的 329 帧 SSI 全部 CRC 正确，弱磁/强磁/失跟均为零。随后在电机三相断开、2S 供电条件下，临时使用专用 `FOCD_SYNC_CHECK` 镜像完成一次 400 帧高阻校零；TIM1 仅产生内部 ADC 触发，CCER=0、MOE=0，六路驱动输入保持低。采样间隔实测均为 50 µs，U/V/W 零点为 2075/2072/2074，复核段误差和为 −23/−42/+41（各除以 128 得 ADC 码），校零结果为 `SYNC_PASS`。这组数据用于本次台架诊断；方向、电角零点、电流绝对增益和实际三相出力仍待验收，不填写未完成的安装验收位。当前空闲运动固件的监督器要求 DRV_OFF 高，高阻窗口须由固件接管，主机直接拉低会触发关断与看门狗复位。诊断脚本和原始数据保存在本地忽略目录 `build/board_validation_uszajwwr`；本轮同步校零 Debug/Release 构建和 61 组主机回归通过。

`motion_commission.c` 将显式安装记录转换为运行配置。记录必须完整覆盖传感器、相映射、极性、绝对增益、电角零位、采样窗及关断验收。方向编码为 1（正）或 2（反），未完成记录不会以默认角度或仿真增益代替。当前范围限定这块 2S、7 极对台架，保留 120 mA 相电流和 300 mV 指令电压的初始上限。记录中的验收位由板级验收流程填写，本身不是实测证据，也不是授权机制。

`motion_cadence.c` 使用独立 72 MHz TIM3 的 16 位计数检查每帧周期、ADC 完成标志、下数相位和更新事件。当前 CCR4=1790，入口范围为 CNT=1050–1430，周期为 3600±120 个计数。预装载截止取入口到下一 crest 的剩余时间减去 100 个计数，并且不超过 3100 个计数。PWM 后端在三次比较值写入前再次检查 TIM3 截止和 UIF。校零使用严格结束检查；运行期须提供本帧已按时提交的预装载证据或实际高阻状态，余下收尾最多到 3300 个计数，提交后正常发生的 crest 可接受。晚到帧、重复进入、ADC 再次到来及超时均锁存。

`motion_board.c` 在显式准备请求之后执行供电检查、DRV8316CR 配置和高阻校零。先采集 16 帧丢弃、256 帧零点和 128 帧独立复核，停止旧触发并关断后由主循环处理统计，再进行第二阶段高阻采样准备。电流采样时间使用 HAL 的 `ADC_SAMPLETIME_7CYCLES_5`，母线使用异步规则组转换，每 1 ms 请求一次，2 ms 未更新即停止。连续帧同时检查真实 TIM2 间隔 48–52 µs；内核使用通过这些检查后的逻辑 50 µs 时间。

每次准备都在已验证的关断条件下复位 TIM1 外设，再完整设置计数和重复更新相位。校零结束时为下数方向，中心对齐下的 DIR 具有只读语义；ST [UM1850，TIM 初始化说明，第 475 页](https://www.st.com/resource/en/user_manual/um1850-description-of-stm32f1-hal-and-lowlayer-drivers-stmicroelectronics.pdf#page=475) 提示复位定时器以避免方向异常。回归检查校零前与第二阶段各复位一次、运行前从上数开始。实际触发相位仍待实板测量。

TIM2 以 1 MHz 扩展为 32 位时间，每个完成的采样帧将比较截止移到约 200 µs 后，已到期的比较标志禁止重新装载。主循环进度由 TIM2 溢出检查，超过 200 ms 在下一次溢出时关断，最迟约 265.6 ms。`motion_guard.c` 同时检查主循环双时钟、控制帧进度、输出状态及 IWDG 配置，50 ms 可喂狗，达到 200 ms 停喂。调度或监督异常停止喂狗，随后 IWDG 复位回到默认关断；已关断且监督仍健康的驱动器故障保留诊断并继续喂狗。实际关断延迟、IWDG 周期及 ISR 最坏耗时待测量。

`tools/motion_console.py` 实现可注入读写传输的 `MotionClient`，支持转矩电流、速度、位置、相对点动、读状态和停止。上传后先核对回读，再提交；心跳每 20 ms 更新，序号、会话、能力和故障状态都要满足要求。只有初始化方提供的已标定条件及板端真实输出能力同时有效，才接受真实出力命令。客户端没有探针自动发现和任意地址写入入口。

真实 SWD 使用 `motion_snapshot`（request/ack 各 32 位）请求锁存遥测。端点复制运动和音乐报告后以 release 屏障发布 ack，两个报告的 generation 相同；下一次请求前保留这份快照，20 kHz 控制继续运行。读取状态会更新这个 RAM 请求字。直接连续读取旧 seqlock 的兼容路径只用于没有 snapshot 字段的旧接口和主机替身。`test_motion_snapshot_native.py` 在每次模拟调试传输期间推进真实 C 控制代码，覆盖固定 2 ms 及按字节数增加时延的两种模型。

开发机可运行 `python -B tools/motion_console.py --demo relative -100 --duration-ms 500` 检查交互协议。这是内存演示，不连接设备，也不模拟机械运动。`test_motion_client_native.py` 则把同一客户端接到实际 C 服务和电气负载模型，验证四种命令、确认、停止、拒绝与会话约束。

`tools/motion_stlink.py` 支持 status、stop 以及四种运动目标。当前板上演奏镜像没有运动接口，工具会在连接前拒绝该镜像清单。它先核对芯片、选项字节、运行状态、Flash 内容与协议快照，再开放已核实 RAM 区域。普通运动写入限定为完整输入包、提交、心跳和停止；另允许完整 120 字节安装记录及单个准备请求。没有任意外设寄存器写入口。本轮传输测试均使用模拟探针。

`tools/motion_manifest.py` 从真实链接符号导出运动邮箱/报告（32/64 字节）、安装记录/板级报告（120/64 字节）、快照握手（8 字节）及音乐邮箱/报告（104/64 字节），检查范围与互不重叠，再生成镜像哈希清单。默认 `commissioned=false`。验证脚本为 Debug/Release 候选分别生成 binary、符号、清单及未填写的安装记录模板。

`MotionEndpoint_Init` 绑定 arm、ready、apply、off 和 quiesce 回调并先调用关断。50 µs 控制上下文校验反馈与目标输出后才调用 apply，apply 只更新预装载。故障从任一回调打断执行时撤销标志优先。`MotionEndpoint_Stop` 立即 off，停止采样后的完整遥测由主循环串行发布，避免中断嵌套写快照。

该边界已用替代回调验证未标定拒绝、初始化关断、正常提交、快环停止、arm/ready/apply 失败，以及在三个回调内触发异步停止。

`motion_pwm.c` 已实现 STM32 回调。入口核对 GPIO、TIM1 中心对齐、预装载、OC4REF 触发、低有效 BKIN 和禁止自动恢复等配置。每个合法采样入口只许可一次 600–1200 范围的比较值提交，apply 只更新预装载。故障回调将 DRV_OFF 拉高、低边清零、关闭 MOE 和相通道并清除比较值，板级故障处理再停止 TIM1。寄存器替身测试覆盖正常更新、重复提交、越界、错相位、禁止更新、输入捕获误配、BKIN 极性错误及撤销标定。替身采用实际 CMSIS 寄存器类型，GPIO 写入和状态位清除由主机模拟，尚未测量真实引脚波形或中断时序。

正常停止或动作到时调用 quiesce，三相 INL 拉低、MOE/CCER/比较值清零，保留 DRV_OFF 低和连续采样。因此位置、多圈计数和会话在连续命令间保持。TI [SLVSH07 §8.3.2.2 表 8-4，第 22 页](https://www.ti.com/lit/ds/symlink/drv8316c.pdf#page=22) 给出 3x 模式 INL=0 的高阻条件。历史台架记录中 DRV_OFF 高会拉低 nFAULT 并使 ADC 饱和，故故障路径才执行 DRV_OFF 硬关断，并且没有自动重启。高阻允许机械惯性滑行。

`test_motion_board.c` 将生产板级代码、真实端点与 PWM 后端一起接到 CMSIS 寄存器替身，覆盖启动无请求、缺失安装记录、nFAULT 未释放、400 帧校零及二阶段准备、连续两个命令、正常停止、母线陈旧、编码器通信失败、跳帧、独立采样截止、主循环停顿和 32 位计时回绕。GPIO、电源、ADC 完成、SPI、计时和中断均为主机模拟，实物时序及波形验收仍待完成。

候选镜像经独立烧录及现场准入之后使用以下流程。此处记录后续操作，本轮没有执行连接。所有路径在固件目录下，`candidate` 指向验证脚本生成的 `motion_release` 目录。安装记录模板的 `verified=0`，其余测量留空，缺失记录会直接拒绝。

```powershell
python -B tools/motion_stlink.py candidate/manifest.json status --check-files
python -B tools/motion_prepare.py candidate/manifest.json measured_installation.json --output candidate/prepared.json --check-files
# 只有填写并验收安装记录、烧录和硬件准备完成后，才执行后续连接操作。
python -B tools/motion_prepare.py candidate/manifest.json measured_installation.json --output candidate/prepared.json --prepare
python -B tools/motion_panel.py candidate/prepared.json
python -B tools/motion_stlink.py candidate/prepared.json velocity 1000 --duration-ms 500 --drive
python -B tools/motion_stlink.py candidate/prepared.json stop
```

stop 表示停止电气输出，不承诺机械轴立即停止。读取完整镜像和 SWD 传输需要时间，物理断电仍是现场的独立停机手段。每次命令异常后不自动重发。

`motion_profile.py` 校验 JSON 并编码 120 字节 ABI，Python 生成的字节还经过实际 C 校验器交叉检查。`motion_prepare.py` 在上传记录并读回后最后提交 MOT1，限时读取校零与实时反馈状态，成功后独占创建带记录哈希的 `prepared.json`。安装记录中的现场验收字段由测量流程负责，软件检查其完整性和数值范围。一次准备失败需保留故障并排查；改变安装、接线或重新上电后须重新准备，禁止复用旧 RAM 状态。

桌面面板采用 Tk 标准库，启动不枚举探针。一个工作线程独占连接，显示位置、速度、q 轴电流参考及位置曲线；运行中的停止与关闭窗口通知同一线程取消，等待目标待命。music 模式使用本地文件，时长来自曲谱，四声部编配选项显示省略数量。空闲停止建立一次已验证连接后发送 stop。隐藏窗口与布局检查通过，真实 ST-LINK 交互及可见界面验收待做。

Windows 入口 `start_motion_panel.cmd` 与 `check_motion_offline.cmd` 共用 `run_motion_python.cmd`。依次选择显式 `FOCD_PYTHON`、已有 uv/pyocd 工具环境、可用的 `py -3`，检查 Python 3.10+，避开 WindowsApps 的 python 别名。入口不安装依赖；上位机应在实际连接探针的电脑运行。`FOCD_NO_PAUSE=1` 供自动文件校验使用。

MUSIC 模式编号为 5，target 是正的 d 轴峰值 mA，仍受安装记录的电流上限约束；q 轴参考为零。播放起点速度上限 128 counts/s，播放期间相对锚点偏移上限 64 counts，实测 q 轴电流超过 30 mA、持续饱和、传感器或采样异常均停止。200 tick 零参考尾段结束后检查电流回落并进入高阻待命。普通模式和音乐切换须先停止。音乐单次时长上限 600000 ms，普通运动保留安装记录中的较短上限。

`motion_music.c` 复用 `MiniScore`、`MiniTone` 和 16 槽队列。104 字节邮箱一次最多提交四个音符，先写 commit=0、上传读回、最后写 MUC1；INIT 定义总数、结束 tick 和统一力度预算，APPEND 严格按 session/seq/loaded 追加。1 kHz 上下文验证整包，20 kHz 产生带符号 d 轴参考并交给既有电流环。缺少 lookahead、损坏数据及次序错误锁存关断。电脑在每个较长 RAM 传输前后，通过同一个 client 刷新心跳。

用户提供的 MusicXML 共有 2489 个发音事件。四声部编配保留 2441 个，省略 48 个超出限制的起音，音符时间线为 280.667 秒。已通过实际 Python 客户端、104 字节协议、C 端点、FOC/SVPWM 和 7.6 V、2.5 Ω、280 µH 锁轴 RL 模型完整流送；全部事件消费完毕，最终模式为 0、音乐 DONE、故障为 0、模拟输出关闭。包含按传输字节数增加时延的整曲复测。它验证控制及通信逻辑，音量、音色、实际转矩、温升与 ISR 周期仍需实物测量。

```powershell
# 离线转换用户本地文件，--reduce 显式允许四声部缩编。
python -B tools/motion_music.py path/to/user_score.musicxml --reduce --output build/score.json --check-score
# 后续实板准备完成后，桌面选择该 JSON，或显式使用此命令。
python -B tools/motion_music.py build/score.json --manifest candidate/prepared.json --play --peak-ma 30
```

整链机械模型额外运行了有效 CRC 编码器反馈和量化 ADC。两秒内正反速度指令各得到约 +988.6 / −988.5 计数净位移，绝对目标误差 −8 计数，相对目标误差 +4 计数，模拟相电流峰值 53 mA。假设惯量 1×10⁻⁴ kg·m²、粘性摩擦 2×10⁻³ N·m·s/rad，测试增益仅属于模型。停止输出后 20 ms 仍有约 6.52 计数滑行。主机失联在该模型的 101 ms 锁存停机。以上结果不用于代替实物整定。

`motion_service.c` 区分真实输出和只计算能力，二者互斥。第一帧合法反馈之前不报告能力。计算模式返回 `valid=false`；板端仅在真实输出能力及 `valid=true` 时提交比较值。实时故障撤销能力并清除积分。能力取决于安装记录及板端准备结果，普通运动命令无法设置能力位。该准入流程仍需配合实际相映射、增益、电角零位与关断波形验收。

运动遥测固定为 64 字节，依次为 magic、abi、generation、mode、motion_fault、runtime_fault、position、speed、iq、target、session、seq、accepted、rejected、elapsed_ms、capabilities。所有字段为小端 32 位，position、speed、iq、target 有符号。读取 generation、读全结构、再读 generation，只有两次相同且为偶数时接受该快照。magic 为 0x314E544D，ABI 为 1，能力位 0 表示真实输出、位 1 表示纯计算。

候选镜像显式选择独立构建，禁止与其他诊断或演奏模式混合。默认 M1 与既有演奏镜像的链接边界保持独立：

```powershell
cmake --preset Release -B build/motion_release -DFOCD_MOTION=ON
cmake --build build/motion_release
```

`motion_runtime.c` 已把邮箱、1 kHz 外环、三相 ADC 换算、SSI CRC 和现有 FOC/SVPWM 接成逐帧计算链。每个输入必须是新的 50 µs 数据，序号和时钟均连续。机械角逐圈展开，速度由每 20 帧角度增量低通估计。滤波器使用 Q8 保留低速余量，跨零与时间回绕均按固定宽度整数处理。

快环发现停止请求时立即清除电流积分和运行目标。信号丢失、跳帧、磁场异常、过流、母线越界或外环故障锁存。`RuntimeOutput.valid` 是交给硬件层的许可。运行内核只计算，`motion_pwm.c` 在获准调用时写功率寄存器，两者已链接进独立候选运动镜像。

外环机械坐标已按标定方向归一化，正 q 轴转矩与正位置方向一致。原始 SSI 角度直接交给电流环，由电流环应用一次方向变换，避免重复反转。模型测试分别使用正装和反装编码器，覆盖正反速度、绝对位置、相对位移，两种安装方向获得相同的运动结果。坐标原点沿用方向归一化后的一圈编码器位置，尚无机械回零或掉电多圈保持。

主机集成测试通过实际邮箱包请求 50 mA，使用量化后的 RL 模型 ADC 数据闭合到 FOC，再把三相比较值送回负载模型。已检查启动等待、到时停止、快环停止、帧失效、CRC 损坏、触轨、驱动器故障以及时钟回绕。另用同一 C 校验函数验收 Python 编码的四种命令及逐字段损坏包。位置与速度的人工机械模型测试与此电气模型分开，真实电机转矩常数、角度零位及机械性能仍待标定。

```mermaid
flowchart LR
  PC[ST-LINK 上位机] --> MB[提交与序号检查]
  MB --> POS[位置或相对点动]
  POS --> SPEED[速度目标与斜率限制]
  MB --> SPEED
  SPEED --> PI[速度 PI]
  PI --> IQ[q 轴电流目标]
  MB --> IQ
  IQ --> CURRENT[20 kHz FOC 电流环]
  SENSOR[校准后的编码器] --> POS
  SENSOR --> PI
  LIMIT[反馈失效 / 超时 / 越界] --> STOP[清零并锁存]
```

`motor_motion.c` 外环调用周期为 1 ms。机械位置单位是 16384 counts/turn，速度为 counts/s。转矩模式的输入是 q 轴 mA，尚无实物转矩常数校准，不能直接输入 N·m。位置为带符号多圈坐标，相对命令在接收时以实测位置为起点。速度积分含饱和回退，速度和电流目标分别限制斜率。位置、速度、总时长、跟踪误差和主机租约均由初始化配置约束。

`MotionOutput.valid=false` 要求集成方执行硬件关断。普通停止立即清零，不执行主动制动。故障锁存只能由重新初始化解除，实际设备的重新初始化还须由上层状态机确认关断和故障原因消除。模块不执行寄存器写入。

`motion_mailbox.c` 提供 32 字节输入结构，依次是 commit、session、seq、mode、target、duration_ms、heartbeat、check。全部为小端 32 位，target 为带符号。上位机先保持 commit=0，上传其余字段并读回核对，最后提交 0x314F544D。目标消费后清 commit。心跳只更改 heartbeat，不能延长单次动作总时长。停止写 commit=0x504F5453，不依赖正在进行的命令序号。错误包、旧序号和跨会话命令都会停止并锁存。

`tools/motion_command.py` 只生成本地未提交的数据包。例如在固件目录运行：

```powershell
python -B tools/motion_command.py velocity 1000 --duration-ms 1000 --session 1 --seq 1 --output build/velocity_packet.bin
```

校验值使用 FNV-1a 发现误写，覆盖 session 到 duration 的五个字段。它不提供认证。此工具不会访问探针，也不应对现有演奏镜像写入这些数据。

已验证正反向速度、绝对和相对位置、模式切换、转矩电流斜率、时间回绕、单次到时退出、命令重放、反馈失效和失联锁存。仿真采用人工一阶速度响应，用于验证控制逻辑，不推定电机惯量、摩擦或实际性能。

下一步完成编码器气隙施工、相映射与 WU 换相故障复核，实测电流增益、电角零位、采样窗和关断波形，再进行小电流运动和音乐上板验收。后续参数通过安装记录配置，候选时序预算由板级遥测和仪器测量复核。

连续零角通过 `Mt6701_DecodeContinuous` 处理。首次原始全零仍拒绝；已有有效历史、上一角度接近零或跨圈边界，且本帧片选释放时的 MISO 高电平通过检查，才接纳合法全零帧。正反编码器安装和正反转四种组合分别在闭环机械模型中运行 40 秒并超过两整圈。选中传感器持续输出有效零角时，与合法静止零角具有相同帧数据；现场反馈与总线验收仍需覆盖这一限制。

## 完成审查与实物准入

完整目标包含实物持续运动和可辨识的音乐，当前为候选软件已验证、实物验收待完成。

| 目标要求 | 当前证据 | 达成情况与缺口 |
|---|---|---|
| 同一固件提供 SVPWM/FOC 与常规运动 | 链接符号、Debug/Release 构建、C 内核与 RL/机械模型 | 软件已集成；实际相电流、方向及持续转动待测 |
| 电脑经 ST-LINK 发指令并按需停止 | C/Python 联合测试，慢速传输、快照、连续命令、取消与失联回归 | 程序已验证；真实探针吞吐与关断延迟待测 |
| 完整播放用户提供的 Flower Dance | 四声部 2441 事件通过整曲联合模型，DONE、无故障、模拟输出关闭 | 模型已完成；实物声音、音量、音色与温升待测 |
| 默认关断与失效安全 | 默认镜像隔离、实际回调寄存器替身、故障与截止回归 | 软件约束已实现；BKIN、GPIO、IWDG 物理波形待验收 |
| 通过参数完成现场整定 | 安装记录、JSON/C 交叉校验、动态准备工具 | 参数接口已提供；模板 verified=0，现场测量记录尚缺 |

本次用户恢复了电池与 ST-LINK，已完成连接、供电估算、固件写入与关断状态检查。磁铁气隙改装、三相方向/增益及电角零位仍需要实物处理和测量。后续先完成可靠反馈，再进行低电流运动与音乐，保存原始遥测和现场观察。

## 2026-12-27 实板停止点

修正版为 34808 字节，SHA256 `15b970156911c554c5f01c54c4d657d848df8b99230fe8a6b36610d47e9ab7ef`。写入 0x08000000 并校验通过，软件复位启动；未修改选项字节。当前读得 OBR=03FFFFFC、WRPR=FFFFFFFF，容量寄存器低半字为 0080。旧 Flash 全 128 KiB 备份已保存。

16 次 VBAT/VREFINT 采样按标称 VREFINT 估算 VDDA=3249.9 mV、VBAT=7806.8 mV。编码器 16 帧 CRC 全部正确，Mg 为 0xA（13 帧）或 0x2（3 帧），即 16 帧弱磁、13 帧失跟。原始角度跨度 95 计数。实际反馈未准入，安装记录未伪造通过，未启 PWM。

临时 ADC 控制寄存器、SPI 配置、DMA1 通道 2/3、DMA 时钟及 SRAM 暂存区均保存并核对恢复。最终 MCU 运行，DRV_OFF 高、INL 低，TIM1 CEN/MOE/CCER 与 CCR1–3 均关闭/清零。原始命令、结果、脚本及固件备份保存在本地 `build/board_validation_uszajwwr`，报告为 `REPORT.md`。下一步先断电处理气隙，厂家参考范围与接线见 [编码器改装方案](encoder_rework.md)。
