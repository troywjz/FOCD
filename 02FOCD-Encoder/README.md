# 02 · FOCD-Encoder

**Stage 2 — Add feedback, close the loops. 加入编码器反馈，闭合速度环与位置环。**

Stage 1 proves the drive can spin a motor. This stage adds a magnetic encoder and moves from open-loop / current-loop control to closed-loop speed and position control — the drive starts holding a commanded value instead of just producing torque.

第一阶段解决的是"能转"，这一阶段解决的是"转得准"。板上增加磁编码器接口，固件从开环 / 电流环升级到速度环与位置环，驱动开始能够守住给定值。

## Status / 状态

🚧 Work in progress — source files not yet published. / 开发中，源码尚未发布。

## Contents / 目录

| Path | Description |
|------|-------------|
| `hardware/` | Schematic, PCB, BOM, fabrication outputs（原理图 / PCB / BOM / 生产文件） |
| `firmware/` | MCU source, build config, flashing notes（固件源码 / 编译配置 / 烧录说明） |

## Specifications / 主要规格

_TBD — encoder type and resolution, board revision, control loops implemented, interfaces._

## Notes / 说明

- Encoder alignment / offset calibration procedure is documented with the firmware. / 编码器零位标定流程随固件说明给出。
- Speed and position loop gains are motor-dependent — see the tuning section. / 速度环与位置环参数与电机相关，见调参章节。
