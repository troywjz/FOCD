# FOCD project coordination

- 主Agent统一操作共享源码、构建、Git与硬件。子Agent按明确任务工作并回报。实板出力前由主Agent报北京时间。
- 3S 演奏使用 `01FOCD-Mini/firmware/motor_recital/` 中的 MotionRecital、匹配清单及启动脚本。60 rpm 整曲两轮及外部 STOP 已通过。用户曲谱及含谱运行包只存本地。
- 3S 正反转使用 `01FOCD-Mini/release/rotation_3s_20261229/`。启动自动识别并锁存 2S/3S 保护档位，运行中不降档。2S 冻结基线如下。
- 固定BIN SHA256：`831a78b1aa169c6773d36d0bbfe6df58aaf38aaddd148ba738c84be203d597c7`，49,856字节；正式入口为`01FOCD-Mini/release/continuous_rotation_20261228/`。
- 验收参数：150 mA参考、显式200 mA台架每相截止、±2电Hz；两组正反各10秒、9次中性事件、零故障、3208/3300周期。常规构建默认150 mA截止。
- 实测基线保持在原Git标签及release目录。不同用途使用对应构建预设与独立验收记录；基线校验默认检查冻结提交，`--build`也只重建冻结源码。`--working-tree` 仅用于原冻结源码检出。
- 设备保持默认off。实际起停、烧录和复位由主Agent串行执行，并依据用户当前授权。
- 保护未提交和无关改动；清理前保存并核对恢复快照。包含未提交内容的其他工作树保留。
- 新目录使用英文，优先lowercase_snake_case。公共上传前检查新增内容、提交元数据和将上传历史的隐私。
- 当前入口：Mini README、`docs/motion_control.md`、`docs/software-plan.md`、实板证据索引及可编辑图；历史资料放在`docs/archive/`。
