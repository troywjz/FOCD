# 运动控制与固定台架基线

## 已验收版本

[continuous_rotation_20261228](../release/continuous_rotation_20261228/README.md)固定49,856字节BIN，SHA256 `831a78b1aa169c6773d36d0bbfe6df58aaf38aaddd148ba738c84be203d597c7`。

实测参数为150 mA电流矢量、±2电Hz。最新四段各10秒全部完成，9次孤立残差进入中性输出，零故障，body最大3208/3300周期；用户确认连续且平顺程度可接受。每次结束高阻，最终软件复位默认off。台架每相即时截止显式为200 mA，常规构建仍默认150 mA。

[原始轨迹与标定](logic_power_progress.md)按镜像记录。外部STOP专项来自前一镜像`79defb7e…`，15秒计划约4.05秒提前结束；4.05秒为运行时长。最新镜像的正常停止、中性事件和最终关断另有完整轨迹。

## 2S/3S 自动识别与锁存

准备阶段根据实测母线选择保护档位并锁存，驱动配置在供电准入之后执行。运行中持续检查已锁存的上下限，越界立即关断并锁错；复位后才能重新识别。位置、速度、电流沿用同一套控制链，SVPWM按实时母线电压换算占空比，无需切换控制算法或增益。

| 档位 | 准备准入及运行保护窗口 |
|---|---|
| 2S | 6900–8500 mV，含端点 |
| 3S | 10350–12800 mV，含端点 |
| 无电池、窗口间隙及其余电压 | 拒绝准备，保持关断 |

参数集中在`Core/Inc/motion_supply_config.h`；安装配置还能收窄窗口。3S运行中跌到2S区间会关断，档位保持3S。自动识别依据正常电压区间；深度亏电3S与正常2S存在电压重叠，电池BMS负责单节保护。软件总包络为13000 mV，实际运行仍受锁存窗口限制。

### 3S平顺旋转实测

[3S运行包](../release/rotation_3s_20261229/)对应50,208字节BIN，SHA256 `0330becdd6e67339c3c375a11ddbb17be2517aadde1d1804e73854664499364e`。复现此镜像请使用[实测源码 e0810d7](https://github.com/troywjz/FOCD/tree/e0810d78376fad003d7fdb155b789bb748d62126)，在该版本的 `01FOCD-Mini/firmware/focd_mini` 依次执行 `cmake --preset MotionAdaptive` 和 `cmake --build --preset MotionAdaptive`。后续共享源码已变化，复现实板演示请直接使用验收包。台架每相截止200 mA，电压矢量上限400 mV，三相电流之和限值30 mA。常规构建默认每相截止150 mA。

3S下电流旋转频率高于0.5电Hz时，频率爬升由250 ms延长到750 ms。起始相位仍由编码器确定。MOL3首通道采样延长0.5 µs，使三个采样时刻等量后移。速度估算使用同一个角度样本，提前到SSI帧计算。相序探测确认正向UVW时省去重复映射。动态PWM写入截止、3300周期整帧截止与电流保护保持。

[验收记录](../release/rotation_3s_20261229/acceptance.json)及[实测轨迹](../release/rotation_3s_20261229/trace.csv)覆盖两个起点。母线约12.17 V，200 mV探测，150 mA、±2电Hz，两组正反各10秒。每段约2.64圈，稳态转速绝对值17.04–17.16 rpm，用户确认平顺性与2S相当。第二组先低速移动约14°。两轮分别记录25和24次孤立残差中性处理，峰值3100/3300周期，零故障。诊断脚本还检查了采样电角误差，四段峰值均低于75°。固件使用旋转电流矢量，机械位置和速度闭环另行验收。

独立进程在正反转运行约3秒时写STOP文件，10秒命令分别于3.17和3.12秒读回空闲。发起文件写入到读回约152和101 ms，包含主机调度与SWD通信。正式脚本还在校零、相序探测、对齐和换向间检查STOP，实板对齐取消在约233 ms结束，未启动旋转。每次均确认输出高阻，最终复位后读回默认关断。参见[启动与停止命令](../README.md)。

### 此前试验与适用范围

早期镜像`7c7305a2…`的[无电池检查](evidence/multivoltage_logic_20261228.json)和[3S低速记录](evidence/multivoltage_3s_motion_20261229.json)按原镜像保留。该镜像出现过±2电Hz摆动及连续残差关断。开发中三通道同时延长采样的中间版本触发PWM截止，已淘汰。主机模型覆盖7.4、8.4、11.1、12.6 V，当前3S镜像的2S带电复测待执行。

[可编辑图](motion_control.drawio)新增“Supply latch”页。旧旋转BIN、配置和恢复入口保持在固定release目录。

## 模块与实时流程

| 模块 | 职责 |
|---|---|
| `motion_board` | 供电/驱动准备、两状态零点、ADC入口、总线快照和监督时钟 |
| `motion_runtime` | 每50微秒的采样、电流、角度、租约、时长及STOP处理 |
| `encoderless` | Mode6电流旋转参考、相位与幅值渐变，保留已对齐起始相位 |
| `mini_foc` / `mini_adc` | 定点换算、电流PI、圆形电压限幅、SVPWM数值 |
| `motion_pwm` / `motion_endpoint` | 显式准入、实时引脚/时限检查、PWM写入及高阻停止 |
| `motion_console` / `continuous_trial` | 单一ST-LINK工作进程、快照、心跳与运行中STOP请求 |

ADC与电流/STOP保护为20 kHz，SSI和电流FOC交错为10 kHz。编码器用于当前路径的起始相位设置和机械观测；7极对、方向+1、零位398来自往返13点实测。当前基线由受控旋转磁场驱动。

MOL3先完成高阻和中性PWM两轮采集，各有独立检查，再发布工作零点。六方向probe确定UVW相序和正极性。旋转前按当前角度设置起步相位，随后执行电流、频率渐变和定时运动。生命周期与数据流见[可编辑图](motion_control.drawio)。

## 停止与保护

- 默认boot不自动起转，实际出力要求显式`--drive`及固件准备准入。
- STOP在每个50微秒控制帧检查；失联100 ms租约、命令时长和错误锁存继续生效。
- 每相过流、母线范围、nFAULT/硬件break及截止保护保持。孤立残差首帧中性、连续超限关断；中性输出使用固定字段赋值。
- 主循环核对母线DMA完成来源，先发布32位raw/mV快照，再发布转换起始时间；快环检查DMA错误、2 ms新鲜度和范围。
- 活跃采样入口扩展TIM2溢出；独立CC1为200微秒截止。停采样恢复溢出IRQ，保持关断状态时的监督时钟。
- PWM保留动态预装载时限及3300周期整帧截止。正常停止进入高阻，故障保持关断；恢复由新的显式准备流程开始。

## MotionServo 机械闭环

本轮使用独立候选固件，保留 2S、3S 和演奏入口。见[可编辑图的 MotionServo 页](motion_control.drawio)和[3S 空载数据](evidence/servo_3s_20261230.json)。本轮结束时已恢复录像版并确认高阻。

编码器每 100 µs 采集一次，速度估计安排在 1 kHz 外环更新前 200 µs。位置 P 输出限速目标，速度 PI 输出 q 轴电流，d/q 电流 PI 在 10 kHz 运行。超过目标速度时加速释放同向积分。独立 STOP、三相电流及母线检查每 50 µs 执行。实测安装限制为每相 150 mA、残差 30 mA、矢量 400 mV、心跳 100 ms。

| 模式 | 实板结果与范围 |
|---|---|
| 电流 | +20 mA、−40 mA 短测完成。另一次 +40 mA 在不同起点触发超速，已关断。空载恒电流会持续施加转矩。 |
| 速度 | 同一组参数下 ±1,500 计数/秒各完成 3 秒。目标 ±5.49 rpm，剔除首 400 ms 后位置拟合为 +4.61、−4.59 rpm，速度仍有波动。 |
| 位置 | 绝对 9,800、相对 −360 计数，保持末段误差分别为 −7、−13 计数。解除驱动后可回弹。 |
| 力反馈 | 独立模式 12，默认关闭，命令参数为 0。启动时捕获展开位置作为中心，速度阻尼与回中弹簧共同生成 q 轴指令。实板完成零位保持和提前 STOP，外力偏转后的回中仅完成仿真。 |

力反馈参数在 [servo_config.h](../firmware/focd_mini/Core/Inc/servo_config.h) 中。死区 8 计数，弹簧每 32 计数产生 1 mA，阻尼每 128 计数/秒产生 1 mA 反向电流。指令上限 50 mA，变化率上限 5,000 mA/s，超出中心 ±90° 锁错，安装限制更低时取更低值。此模式未测量外部力或标定实际转矩。

### 3S 速度补偿与停滞保护

通用 `MotionServo` 关闭补偿。实验预设 `MotionServoRipple` 只对本台架已标定的 3S 速度指令生效。控制器检查方向、极对数、电角零点和弱磁选项。更换电机或磁铁后应关闭补偿并重新标定。位置、电流、力反馈及演示固件不使用该表。

参考 [ODrive 位置前馈](https://docs.odriverobotics.com/v/latest/guides/anticogging.html)与 [moteus 的非线性分析](https://blog.mjbots.com/2025/02/06/nonlinear-encoder-compensation-with-no-reference/)。用 2,054 个开发阶段的实测快照估计随角度重复的 q 轴电流，去掉直流和方向偏置，离线拟合 12、14、24、28、36、48、82、84、168 阶分量。拟合系数和制表公式见[回归测试](../firmware/focd_mini/tests/host/test_servo_resources.py)。该表包含机械和控制误差，没有独立转矩标定。

[实测预设](../firmware/focd_mini/CMakePresets.json)使用 1,024 字节 Flash 全圈表，时隙 16 按机械角插值。构建选项 `FOCD_SERVO_RIPPLE_MA` 为 0 时整组补偿关闭，非零时为基础表的截断值，范围 1～96 mA，实测取 96。该值不限制局部修正。四个方向相关窗口在接近阻力峰时短暂调整前馈和速度 PI，正向中心 10,461，反向中心 824、7,625、15,827 计数。原始测量与指令仍用于超速和跟踪保护。最终 q 轴指令受安装上限 125 mA 和斜率限制，局部修正不绕过 STOP、心跳和停滞检测。

电流环根据限幅后的 q 轴指令加入电压前馈，估计电阻压降和过零切换损失。125 mA 时贡献 233 mV，叠加 PI 后仍受 400 mV 矢量限制。参数见 [servo_config.h](../firmware/focd_mini/Core/Inc/servo_config.h)。

两种伺服预设都在时隙 8 每毫秒检查停滞。当目标和斜坡后速度均达到 1,000 计数/秒，且同向 q 轴指令达到安装上限的 90%，持续 250 ms 的位置极差仍 ≤8 计数时，锁存 `MOT_STALLED`（8）并关断。丢失条件、方向变化或位置越界会重新计时。故障后先检查负载和传感器，复位前禁止重启。

在固件目录运行以下离线检查。日志需与指定固件匹配。工具从第一条运动样本起略过 400 ms，用展开角度对板端时间拟合转速。±5% 为本轮工作目标，区间波动按相邻主机快照计算。资源和速度检查分别返回结果。

```powershell
cmake --preset MotionServoRipple
cmake --build --preset MotionServoRipple
$image = 'build/motion_servo_ripple/focd_mini_motion'
python -B tools/analyze_velocity.py --image "$image.bin" --full-turn trial.log
python -B tools/verify_resources.py --elf "$image.elf" --require-timing --timing-log trial.log
```

[早期跨零记录](evidence/velocity_3s_20261231.json)显示反向曾在 15,827 计数处停滞。[全圈实板记录](evidence/full_turn_3s_20261231.json)与[编码器及电流快照](evidence/full_turn_3s_20261231.csv)包含本轮四次 14 秒试验和提前 STOP。使用同一固件和安装参数，速度目标 ±1,500 计数/秒，速度 Kp/Ki 为 40/4，电流 Kp/Ki 为 6,000/1,400（Q12，分频补偿前），速度斜率 120,000 计数/秒²，电流斜率 42,000 mA/s。仅限本机 3S 空载验证。长于 5 秒的速度试验需安装记录允许相应时长，主机另限 15 秒、指令行程 24,000 计数。主机 `--full-turn` 核对至少一圈、相邻快照严格同向以及编码器跨零一致性。短时速度仍有波动，快照间的运动需要更高频测量或现场观察。

### 3S 空载候选复测（2026-12-31）

[冻结基线](../release/servo_3s_20261231/README.md)保留六段完整运动和独立 STOP。以下为[后续候选实测](evidence/bench_checks_20261231.json)，不替换基线。文件按镜像区分 A、B、C，含完整日志摘要、20 个时隙峰值和关断结果。日志原件与匹配的镜像单独留存。

- **电流短测 #38**。A 的 +20 mA 长脉冲末 10 ms 平均反馈 +20.1 mA，速度仍达到 8,353 计数/秒并触发 8,000 上限。空载电流跟随良好也可能超速。新版 `servo_trial.py` 只允许最多 ±20 mA、10～20 ms，板端每毫秒检查相对起点的位移和速度，超过 32 计数或 3,000 计数/秒即关断。连续改指令不重置起点。B、C 合计六次 20 ms 脉冲完成，最大位移 21 计数，峰值速度 2,562 计数/秒。主动 STOP 在主机外设仿真中覆盖，未量出 20 ms 内的现场 SWD 停止延迟。
- **校零 #39**。`continuous_trial.py --zero-only` 默认离线，加 `--drive` 会执行高阻与中性 PWM 校零，不探相、不下发旋转。B 的 8 次复位中有 1 次在中性第 147 帧记录到 −8、−14、−11 mA，残差 −33 mA，故障 17，已关断。C 仅在 3S MOL3 将 V/W 采样时间从 7.5 延长至 13.5 个 ADC 周期，7 次复位均通过。独立复核和 30 mA 残差门限不变。样本仅覆盖约 12.1 V，未覆盖冷启动和不同电量，旧故障缺原始值。
- **电角跟随 #40**。MotionServo 的 `continuous_trial.py` 仅用于诊断，限 125 mA。七极对电机在 ±2 电 Hz、3 秒指令下，扣除对齐、线性加速及末段停相，预计行程为 ±0.65 机械圈。主机对相邻快照的磁场增量进行累加，与编码器展开位置对照。快照间隔超过 200 ms 或累计偏差超过 90 电角度时请求 STOP，结束时检查行程误差 ≤5%。这项主机检查受 SWD 延迟影响，板上逐帧保护独立工作。C 正反分别走了 +0.659、−0.649 圈，峰值 2,846 周期。120 mA 正转偏差超限后停止。B 还记录过 125 mA 反向先行丢步。日常正反转继续用原验收入口。
- **机械回归**。B 完成正反各 14 秒，峰值分别为 2,750、2,812 周期。C 从 7,086 计数起步，在 7,600 附近发生往复，速度跟踪误差 7,122 计数/秒，超过 6,000 限制，反转取消。随后高阻复核时传感器报弱磁，尚无证据把前一次跟踪异常归因于弱磁。恢复正常磁场状态后需从该区间复测整圈和 STOP。新脚本对弱磁、截短历史及提前停止的额外检查只做了离线验证。

### 台架复核

在匹配固件的测试包目录放置 BIN、`manifest.json`、`symbols.txt` 和已核实的本机安装记录。安装记录需有传感器方向、电角零点、相序、极性、增益、工作零点、采样窗口和关断依据。原演示的 `sensor_profile.json` 缺少这些字段。使用仓库 tools 目录中的脚本和依赖，以下示例默认离线。

```powershell
$tools = Join-Path (git rev-parse --show-toplevel) '01FOCD-Mini/firmware/focd_mini/tools'
python -B "$tools/servo_trial.py" installation.json velocity 1500 --duration-ms 3000
python -B "$tools/servo_trial.py" installation.json haptic 0 --duration-ms 2000
```

实板需使用对应的 MotionServo 镜像、复位后高阻起步、固定空载、断开 ST-LINK 3.3 V 线，明确授权后加 `--drive`。每次只运行一条命令，另一个终端在同一目录写入 `Set-Content stop.request STOP` 可中止，已有停止文件会阻止启动。结束核对 `HIGHZ=true` 后由台架包装脚本复位。切勿用手接触带电转轴。实板未经加载和外力验收。

## 核对与操作

在`firmware/focd_mini`运行：

```powershell
python -B tools/verify_motion_baseline.py
python -B tools/verify_motion_baseline.py --build
```

默认命令从固定Git提交核对188个基线源码文件、运行配置和冻结BIN；`--build`导出固定提交并重建，检查相同SHA256与SRAM布局。候选源码独立演进，`--working-tree`可额外要求当前工作区与旧源码逐字匹配。实板命令入口和原始数值见[基线README](../release/continuous_rotation_20261228/README.md)。主会话统一管理构建、烧录、测试与Git操作。

常规电流/速度/位置接口及音乐模块保留在源码与各自回归中；[软件计划](software-plan.md)管理其后续验收。[诊断历史图](archive/motion_diagnostics.drawio)和[历史日志](archive/bringup_log_20261228.md)提供此前问题的来源。
