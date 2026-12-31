# FOCD-Mini 软件计划

## 当前完成

连续正反转的实测基线固定为[continuous_rotation_20261228](../release/continuous_rotation_20261228/README.md)。150 mA参考、±2电Hz，两组正反各10秒完成，用户接受平顺性；9次孤立残差中性处理、零故障、body峰值3208/3300。默认启动和最终复位均关断。

3S新镜像在150 mA、±2电Hz下完成两组正反各10秒、双向STOP与对齐取消，用户确认与2S相当，峰值3100/3300周期。详见[3S验收记录](../release/rotation_3s_20261229/acceptance.json)。主机81项检查和ARM矩阵26个镜像通过。新镜像的2S带电复测与机械闭环待验收。

[60 rpm 演奏固件](../firmware/motor_recital/)使用固定 α 轴注入和 10 kHz 四声部合成。两轮实板各完成 280.67 秒和 2,441 个事件，巡航 59.998 / 60.002 rpm，现场确认旋律清楚、转动平顺。另一次用 `play.ps1 -Stop` 在播放 5.13 秒时中止并确认关断。主机回归83项、ARM构建26项通过。[原慢转版](../release/recital_3s_20261229/)保留整曲与外部STOP验收记录。操作见[演奏说明](../firmware/motor_recital/README.md)。

## MotionServo 资源预算

单独的 Release 预设供后续伺服开发使用。与同配置 MotionAdaptive 对比，两者均为 150 mA 每相截止、弱磁放行关闭、20 kHz 采样和保护、10 kHz 编码器和电流控制。保留逐帧 STOP、供电档位锁存和原保护截止时间。2S、3S 正反转与 60 rpm 演奏继续使用已验收固件。

| 项目 | 同配置参考 | MotionServo | 构建限制 |
|---|---:|---:|---:|
| SRAM 含堆栈预留 | 19,464 B | 16,224 B | ≤16,384 B |
| 校零工作区 | 4,000 B | 496 B | ≤512 B |
| 栈预留 | 1,024 B | 1,536 B | ≥1,536 B |
| Flash | 50,056 B | 45,624 B | ≤65,536 B |

校零保留 16 帧丢弃、256 帧拟合与 128 帧独立复核，采集时累积统计量。伺服版移除演奏队列，复用演奏版的 SPI 流水读取和定时器进位错峰。加入高阻 SSI 原始帧诊断后，MotionServo 剩余 4,256 B，扣除预留的 4,096 B 后预算余量 160 B。MotionServoRipple 候选 E 使用 Flash 47,320 B、SRAM 16,096 B，预算余量 288 B。见[本次台架记录](evidence/encoder_idle_20261231.json)。

[预算配置](../firmware/focd_mini/config/servo_resources.json)由每次 MotionServo 构建自动检查。GCC 文件给出单函数栈帧。[3S 空载记录](evidence/servo_3s_20261230.json)中，所选完整机械闭环测试的栈水位最高 1,132 B，最少余 404 B。水位从 main 开始统计，未覆盖所有负载。在 `firmware/focd_mini` 可追加两类检查。

- 安装 Unicorn 2.1.4 与 pyelftools 后执行 `python -B tools/verify_offline.py --host-gcc gcc --servo-instructions`。模拟寄存器下，584 帧 PWM、使能和端点状态逐帧一致。运行中断峰值由 1,357 降至 1,303 条 Thumb 指令，启动高阻校零由 468 增至 515 条。两段分别限制为 1,330 和 550 条。模拟不计实际 SPI 等待。
- 实板回归使用同一 BIN 的新版 `servo_trial.py` 或 `continuous_trial.py` 完整日志。离线执行 `python -B tools/verify_resources.py --require-timing --timing-log trial.log`，核对镜像、完整指令段、故障、节拍、20 个时隙、栈余量和最终高阻。帧主体目标 ≤2,880 周期，超标或缺失证据时失败。默认报告中的 `unmeasured` 表示未实测。时序通过后仍需检查实际速度与位移。提前 STOP 单列，不计作完整指令。

### 低速伺服进展

[冻结的 3S 全圈基线](../release/servo_3s_20261231/README.md)使用 Flash 45,960 B，SRAM 15,784 B。目标 ±5.49 rpm，六段实测误差 2.09%～3.20%，均完成整圈且高阻关断。最后一次反转峰值 2,884 周期，比目标高 4 周期。#35、#36、#37 按这套空载条件验收。

[后续候选和异常记录](evidence/bench_checks_20261231.json)单独保留。伺服版预计算整数斜率和 256 项 ADC 幅值表，其他量程、极性及越界输入继续走通用换算。候选 C 的 MotionServoRipple 使用 Flash 46,656 B、SRAM 16,024 B。B 的整圈时序和 C 的电角时序分别达标。C 仍需复测机械跟踪、不同起点和主动 STOP，详见[候选复测](motion_control.md#3s-空载候选复测2026-12-31)。

[断电重接后的 E 版复测](evidence/servo_recheck_20261231.json)完成机械全圈正反转和主动 STOP。两次完整机械试验最高 2,808 周期，栈余量 396 B。两组完整电角试验最高 2,844 周期，另三组因跟随偏差超限停止。电角测试仅用于诊断，继续保留已验证的机械速度和演奏基线。

独立试验预设 `MotionServoField` 的 [K 版实板结果](motion_control.md#40-断电重接后对照与多起点验证)覆盖 3S 空载、±2 电 Hz、双向起动和 STOP。Flash 48,344 B，SRAM 16,208 B，栈余量实测 560 B。五组完整正反转帧峰值最高 2,850 周期，提前 STOP 另测最高 2,874 周期。保留一次电流残差关断记录，后续需验证重复性。原旋转及演奏基线不变。

## 本轮范围与约束

1. 固定实测BIN与构建预设，保留可回退标签和原始数值证据。
2. 3S演奏复用供电锁存、校零、相序探测和电流控制，使用固定轴音频与可选每秒一圈旋转。个人乐谱只保存在私有运行包。
3. 保留原旋转release、STOP及各保护门。主Agent串行执行构建、Git和硬件操作。带电时ST-LINK的3.3 V供电线断开，结束后检查高阻并复位。

## 后续目标

- [机械伺服和力反馈](motion_control.md#motionservo-机械闭环)已做 3S 空载测试。优先改善低速波动和速度偏差，复测不同起点、负载和 2S。
- 用带限位的外力夹具验证回中、阻尼与释放，记录位移和电流。完成伺服验收后再接入 CAN。
- 使用现场录音量化演奏音量、音高和失真。
- Stage 2外置编码器、Stage 3大功率驱动、Stage 4关节模组。

上述项目保留规划，本轮不扩展实现。[历史设计方案](archive/software_design_20261228.md)保存原接口、引脚表和架构设想；[当前运动说明](motion_control.md)与[实板证据](logic_power_progress.md)为现状入口。
