# 04 · FOCD-Joint

**Stage 4 — Driver, reduction and encoder in one joint module. 一体化关节模组。**

The end goal of the series: fold the drive, a reduction stage and the encoder into a single mechanical unit, so what comes out is not a board but an actuator you can bolt onto a robot arm or a legged robot.

系列的最后一步：把驱动器、减速机构、编码器装进同一个机械单元。产出的不再是一块板，而是一个可以直接装到机械臂或足式机器人上的关节执行器。

## Status / 状态

🚧 Work in progress — source files not yet published. / 开发中，源码尚未发布。

## Contents / 目录

| Path | Description |
|------|-------------|
| `hardware/` | Schematic, PCB, BOM, fabrication outputs, mechanical / 3D files（电路 + BOM + 生产文件 + 结构件） |
| `firmware/` | MCU source, build config, flashing notes（固件源码 / 编译配置 / 烧录说明） |

## Specifications / 主要规格

_TBD — reduction ratio, rated / peak torque, output speed, outer diameter and mounting pattern, encoder arrangement, board revision._

## Notes / 说明

- Mechanical drawings and mounting pattern are released together with the board. / 结构图与安装孔位随电路一并发布。
- Joint-level calibration (encoder zero, torque constant) is required before closed-loop operation. / 闭环运行前需完成关节级标定（编码器零位、转矩常数）。
