# FOCD-Mini 软件计划

## 当前完成

当前 3S 同步正反转基线为 [K 版](../release/servo_field_3s_20261231/README.md)。2S、原 3S 电角演示、机械速度控制和 60 rpm 演奏分别使用[已验收版本](logic_power_progress.md)。[原慢转演奏版](../release/recital_3s_20261229/)保留历史数据。启动与停止见 [Mini 操作说明](../README.md)。

## MotionServo 资源预算

单独的 Release 预设供后续伺服开发使用。与同配置 MotionAdaptive 对比，两者均为 150 mA 每相截止、弱磁放行关闭、20 kHz 采样和保护、10 kHz 编码器和电流控制。保留逐帧 STOP、供电档位锁存和原保护截止时间。2S、3S 正反转与 60 rpm 演奏继续使用已验收固件。

| 项目 | 同配置参考 | MotionServo | 构建限制 |
|---|---:|---:|---:|
| SRAM 含堆栈预留 | 19,464 B | 16,216 B | ≤16,384 B |
| 校零工作区 | 4,000 B | 496 B | ≤512 B |
| 栈预留 | 1,024 B | 1,536 B | ≥1,536 B |
| Flash | 50,056 B | 45,432 B | ≤65,536 B |

校零保留 16 帧丢弃、256 帧拟合与 128 帧独立复核，采集时累积统计量。伺服版移除演奏队列，复用演奏版的 SPI 流水读取和定时器进位错峰。当前 MotionServo 剩余 4,264 B，扣除 4,096 B 预留后预算余量 168 B。MotionServoRipple 使用 Flash 47,136 B、SRAM 16,096 B，预算余量 288 B。K 版预算见下方。

[预算配置](../firmware/focd_mini/config/servo_resources.json)由每次 MotionServo 构建自动检查。GCC 文件给出单函数栈帧。[3S 空载记录](evidence/servo_3s_20261230.json)中，所选完整机械闭环测试的栈水位最高 1,132 B，最少余 404 B。水位从 main 开始统计，未覆盖所有负载。在 `firmware/focd_mini` 可追加两类检查。

- 安装 Unicorn 2.1.4 与 pyelftools 后执行 `python -B tools/verify_offline.py --host-gcc gcc --servo-instructions`。模拟寄存器下，584 帧 PWM、使能和端点状态逐帧一致。运行中断峰值由 1,357 降至 1,303 条 Thumb 指令，启动高阻校零由 468 增至 515 条。两段分别限制为 1,330 和 550 条。模拟不计实际 SPI 等待。
- 实板回归使用同一 BIN 的新版 `servo_trial.py` 或 `continuous_trial.py` 完整日志。离线执行 `python -B tools/verify_resources.py --require-timing --timing-log trial.log`，核对镜像、完整指令段、故障、节拍、20 个时隙、栈余量和最终高阻。帧主体目标 ≤2,880 周期，超标或缺失证据时失败。默认报告中的 `unmeasured` 表示未实测。时序通过后仍需检查实际速度与位移。提前 STOP 单列，不计作完整指令。

### 低速伺服进展

[冻结的 3S 全圈基线](../release/servo_3s_20261231/README.md)使用 Flash 45,960 B，SRAM 15,784 B。目标 ±5.49 rpm，六段实测误差 2.09%～3.20%，均完成整圈且高阻关断。最后一次反转峰值 2,884 周期，比目标高 4 周期。#35、#36、#37 按这套空载条件验收。

伺服版预计算整数斜率和 256 项 ADC 幅值表，其他量程、极性及越界输入走通用换算。[早期异常记录](evidence/bench_checks_20261231.json)和[断电重接后的复测](evidence/servo_recheck_20261231.json)保留各自的固件与使用范围。

[同步电角 K 版](motion_control.md#40-断电重接后对照与多起点验证)使用 `MotionServoField`，Flash 48,344 B、SRAM 16,208 B，栈余量实测 560 B。完整正反转帧峰值最高 2,850 周期，提前 STOP 试验最高 2,874 周期。现场已确认平顺度，首次长测电流残差关断仍需排查。

## 本轮范围与约束

1. 固定实测BIN与构建预设，保留可回退标签和原始数值证据。
2. 3S演奏复用供电锁存、校零、相序探测和电流控制，使用固定轴音频与可选每秒一圈旋转。个人乐谱只保存在私有运行包。
3. 保留原旋转release、STOP及各保护门。主Agent串行执行构建、Git和硬件操作。带电时ST-LINK的3.3 V供电线断开，结束后检查高阻并复位。

## 后续目标

- 优先复核 [#39 校零故障](https://github.com/troywjz/FOCD/issues/39)、[#50 编码器弱磁](https://github.com/troywjz/FOCD/issues/50)和 [#51 旋转期间的电流残差](https://github.com/troywjz/FOCD/issues/51)。[重装后对照](motion_control.md#重装后的可靠性复核)已捕获连续异常帧，完成弱磁回放和一组冷启动校零。先排查约 334° 的反向失跟，再补不同电量校零和双 ADC 长测。真实持续弱磁的恢复仍需自然复发证据。
- 扩大 [#52 时序余量](https://github.com/troywjz/FOCD/issues/52)和 [#53 SRAM 预算余量](https://github.com/troywjz/FOCD/issues/53)，复测 [#42 2S 伺服](https://github.com/troywjz/FOCD/issues/42)。
- 完成 [#43 带载三环及回弹](https://github.com/troywjz/FOCD/issues/43)、[#41 限位夹具下的力反馈](https://github.com/troywjz/FOCD/issues/41)。伺服验收后再接入 CAN。
- [#54 齿槽补偿自动标定](https://github.com/troywjz/FOCD/issues/54)用于其他装配，保留当前台架的固定标定。
- 使用现场录音量化演奏音量、音高和失真。
- Stage 2外置编码器、Stage 3大功率驱动、Stage 4关节模组。

上述项目保留规划，本轮不扩展实现。[历史设计方案](archive/software_design_20261228.md)保存原接口、引脚表和架构设想；[当前运动说明](motion_control.md)与[实板证据](logic_power_progress.md)为现状入口。
