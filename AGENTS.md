# FOCD project coordination

- 当前任务：固定已验收连续正反转与STOP基线，清理冗余内容，按模块提交PR、合并和清理分支。
- 当前用户已授权本任务的提交、推送、PR与合并。主Agent统一操作共享源码、构建、Git与硬件；子Agent按明确任务工作并回报。
- 固定BIN SHA256：`831a78b1aa169c6773d36d0bbfe6df58aaf38aaddd148ba738c84be203d597c7`，49,856字节；正式入口为`01FOCD-Mini/release/continuous_rotation_20261228/`。
- 验收参数：150 mA参考、显式200 mA台架每相截止、±2电Hz；两组正反各10秒、9次中性事件、零故障、3208/3300周期。常规构建默认150 mA截止。
- 本轮保留控制行为与保护门。每次整理执行`tools/verify_motion_baseline.py`；涉及构建的变更再以`--build`确认字节一致。控制行为或参数变更建立独立任务和验收记录。
- 设备保持默认off。实际起停、烧录和复位由主Agent串行执行，并依据用户当前授权。
- 保护未提交和无关改动；清理前保存并核对恢复快照。包含未提交内容的其他工作树保留。
- 新目录使用英文，优先lowercase_snake_case。公共上传前检查新增内容、提交元数据和将上传历史的隐私。
- 当前入口：Mini README、`docs/motion_control.md`、`docs/software-plan.md`、实板证据索引及可编辑图；历史资料放在`docs/archive/`。
