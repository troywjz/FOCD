# 实板证据索引

当前唯一实测基线为[continuous_rotation_20261228](../release/continuous_rotation_20261228/README.md)。

| 记录 | 对应版本与结果 |
|---|---|
| [连续旋转原始轨迹](../release/continuous_rotation_20261228/rotation_trace.txt) | `831a78b1…597c7`，四段各10秒，9次中性事件，零故障，3208/3300周期 |
| [汇总](../release/continuous_rotation_20261228/acceptance_summary.json) | 四段实际位移与结束状态 |
| [往返标定](../release/continuous_rotation_20261228/calibration.json) | 13点，方向+1、7极对、零位398 |
| [此前外部STOP](../release/continuous_rotation_20261228/stop_previous_image_trace.txt) | `79defb7e…`镜像，15秒计划约4.05秒提前关断 |

[历史首板与台架日志](archive/bringup_log_20261228.md)保留此前供电、时序、ADC及电压起转记录。当前操作、保护与验证入口统一见[运动控制](motion_control.md)。
