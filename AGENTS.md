# FOCD project coordination

- 当前任务：在独立feature/mini_multivoltage分支实现统一2S/3S位置、速度、电流管理；用户确认启动自动识别并锁存保护档位，运行中不降档。3S实板已通过150 mA、±2电Hz、200 mV探测、两组正反各10秒和双向STOP，用户确认与2S相当。3S运行包为01FOCD-Mini/release/rotation_3s_20261229/，下列旧基线信息适用于2S。ST-LINK的3.3 V供电线已断开，测试结束复位并读回默认关断。
- 当前用户已授权本任务的提交、推送、PR与合并。主Agent统一操作共享源码、构建、Git与硬件；子Agent按明确任务工作并回报。
- 固定BIN SHA256：`831a78b1aa169c6773d36d0bbfe6df58aaf38aaddd148ba738c84be203d597c7`，49,856字节；正式入口为`01FOCD-Mini/release/continuous_rotation_20261228/`。
- 验收参数：150 mA参考、显式200 mA台架每相截止、±2电Hz；两组正反各10秒、9次中性事件、零故障、3208/3300周期。常规构建默认150 mA截止。
- 实测基线保持在原Git标签及release目录。新功能使用MotionAdaptive预设与独立验收记录；基线校验默认检查冻结提交，`--build`也只重建冻结源码；纯整理时可加`--working-tree`检查当前源码仍与基线一致。
- 设备保持默认off。实际起停、烧录和复位由主Agent串行执行，并依据用户当前授权。
- 保护未提交和无关改动；清理前保存并核对恢复快照。包含未提交内容的其他工作树保留。
- 新目录使用英文，优先lowercase_snake_case。公共上传前检查新增内容、提交元数据和将上传历史的隐私。
- 当前入口：Mini README、`docs/motion_control.md`、`docs/software-plan.md`、实板证据索引及可编辑图；历史资料放在`docs/archive/`。
