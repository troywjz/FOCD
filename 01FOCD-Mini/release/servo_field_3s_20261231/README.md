# FOCD-Mini · 3S 同步电角实测基线 K

本台架使用 2804 电机、7 极对、正向 MT6701，零位 398 计数。3S 固定空载，±2 电 Hz 对应机械巡航约 ±17.14 rpm。操作者现场确认旋转非常平顺。此包独立于[机械速度基线](../servo_3s_20261231/README.md)、[原 3S 演示](../rotation_3s_20261229/)和[演奏固件](../../firmware/motor_recital/README.md)。

| 固定项 | 值 |
|---|---|
| 发布标签 | `mini_servo_field_k_20261231` |
| 固件源码 | [0c18c4f](https://github.com/troywjz/FOCD/tree/0c18c4f66e20314429381f9951f1f417d4552b85/01FOCD-Mini/firmware/focd_mini) |
| 构建 | Arm GNU 14.3.1+st.2，Release，`MotionServoField` |
| BIN | [focd_mini_motion.bin](focd_mini_motion.bin)，48,344 B |
| SHA-256 | `ac9a98f5bae9039654951b57177f517d56e3bdfd22f712667fac43c523f8ddb2` |

## 使用

请保留整个仓库和本目录内匹配的清单、符号表及编码器参数。更换电机、磁铁或安装方式后需重新标定。公开清单保持 `commissioned=false`，不包含机械速度模式的本机安装记录。

在本目录打开 PowerShell，以下命令只核对文件。使用含固定提交的完整 Git 检出，并将 Arm GNU、Ninja 和 CMake 加入 PATH 后，可在第一条命令后追加 `--build`，在临时目录重建并逐字节比对固件。

```powershell
$tools = "../../firmware/focd_mini/tools"
python -B "$tools/verify_servo_baseline.py" --field
python -B "$tools/continuous_trial.py" --ma 125 --probe-mv 200 --ehz 2 -2 --duration-ms 10000 --stop-file stop.request
```

实板启动、反向先行与中途 STOP 见 [Mini 操作说明](../../README.md#正转反转与停止)。仅在固定、空载、3S 且 ST-LINK 3.3 V 供电线已断开的对应台架使用。出现异常时检查首故障，保持关断。实测完成后已恢复录像版，使用 K 前须先核对并烧录此包。

## 实测范围

- 120 mA 正反各 3 秒，两个顺序均完成。125 mA 正反各 5 秒一组、各 10 秒两组，均完成。五组的 800 个巡航快照中，段内相邻位置均同向推进，行程误差最高 0.344%。主机快照不能分辨采样间隔内的瞬时运动。
- 完整组帧主体最高 2,850 周期，栈最少余 560 B。正反向主动 STOP 均确认高阻，正向 STOP 最高 2,874 周期，距 2,880 周期目标仅 6 周期。
- 首次长测在反转约 5.94 秒时因电流和 +32 mA 触发保护，已排除出完整组统计。异常原因尚未确定。单相 150 mA、残差 30 mA、矢量 400 mV 及跟随误差 90° 门限保持。尚未验收任意起点、长期运行、带载或 2S。

[验收摘要](acceptance.json) · [逐次结果与原始日志摘要值](../../docs/evidence/field_cold_20261231.json) · [K 版快照](../../docs/evidence/field_cold_20261231.csv) · [实测曲线](../../docs/evidence/field_cold_20261231.svg) · [控制策略与回归命令](../../docs/motion_control.md#40-断电重接后对照与多起点验证)
