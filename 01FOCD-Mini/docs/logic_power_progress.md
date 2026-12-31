# 实板证据索引

## 按用途选择实测基线

| 版本 | 使用范围和实测记录 |
|---|---|
| [3S 同步电角 K 版](../release/servo_field_3s_20261231/README.md) | ±2 电 Hz，现场确认平顺。[双向、STOP 与失败记录](evidence/field_cold_20261231.json)和[曲线](evidence/field_cold_20261231.svg) |
| [3S 机械速度](../release/servo_3s_20261231/README.md) | ±1,500 计数/秒，[六段全圈验收](../release/servo_3s_20261231/acceptance.json) |
| [3S 原电角演示](../release/rotation_3s_20261229/) | 150 mA，±2 电 Hz，[验收与停止记录](../release/rotation_3s_20261229/acceptance.json) |
| [3S 演奏](../firmware/motor_recital/README.md) | 60 rpm，[整曲和外部 STOP](../firmware/motor_recital/validation.json) |
| [2S 连续正反转](../release/continuous_rotation_20261228/README.md) | 150 mA，±2 电 Hz，见下表 |

## 2S 早期验收记录

| 记录 | 对应版本与结果 |
|---|---|
| [连续旋转原始轨迹](../release/continuous_rotation_20261228/rotation_trace.txt) | `831a78b1…597c7`，四段各10秒，9次中性事件，零故障，3208/3300周期 |
| [汇总](../release/continuous_rotation_20261228/acceptance_summary.json) | 四段实际位移与结束状态 |
| [往返标定](../release/continuous_rotation_20261228/calibration.json) | 13点，方向+1、7极对、零位398 |
| [此前外部STOP](../release/continuous_rotation_20261228/stop_previous_image_trace.txt) | `79defb7e…`镜像，15秒计划约4.05秒提前关断 |

[历史首板与台架日志](archive/bringup_log_20261228.md)保留此前供电、时序、ADC及电压起转记录。当前操作、保护与验证入口统一见[运动控制](motion_control.md)。
