# Go2 Validation Runtime

该 ROS 2 包把候选地图运行结果记录成 `go2_mapping_pipeline` 的严格 trace。它不是评分器：是否通过仍由离线 evaluator 独立计算。

三个输出文件必须和被回放的 bag 放在同一个 replay dataset 目录中：

- `localization_trace.json`：高频定位可用性时间线与稀疏外部精度样本分开保存；
- `route_trace.json`：测绘或动捕参考位姿沿路线的检查点；
- `safety_trace.json`：最终 `/cmd_vel`、故障门状态、绕障余量及进程资源采样。

`reference_kind` 只允许 `surveyed` 或 `motion_capture`。起点平移/朝向覆盖由第一条外部参考位姿相对 release 路线起点自动计算；trace 中没有“人工填写起点偏差”的入口。evaluator 还会使用 release 内路线重新计算并核对一次。

场景控制使用 `/validation/scenario_control` 的 JSON 消息，schema 为 `go2.validation_scenario_control.v1`。`validation_suite_runner` 按严格计划依次启动至少六个不同摆放的定位场景、一个强制丢失后重定位场景、一次全路线场景和八个安全场景。每个定位场景都先调用 `/localization/reset`；路线和完整安全场景只在候选地图定位重新进入 `TRACKING` 后启动 Nav2。全部完成后发送 `suite=all,event=finalize`，输出文件采用原子写入且拒绝覆盖。

安全证据不允许由场景脚本直接拼成最终结果。狗端 `/go2/safety/status` 只报告真实定位门、当前地图、授权、点云新鲜度和停车原因；外部 `/validation/safety_truth` 只报告测绘/动捕得到的障碍距离、间隙、碰撞和路线重入。`validation_safety_adapter` 将两者合并为 recorder 唯一接受的 `/validation/safety_state`。绕障的 `completed` 与 `routeRejoined` 只能从这些外部样本推导，控制消息中同名布尔值会被忽略。

`validation_plan.json` 必须使用 `go2.validation_suite_plan.v3`，并和所有 bag、候选 PCD、路线 JSON 和运行配置放在同一数据集根目录。定位数据必须包含至少六个不同人工摆放的 `purpose=placement` bag，以及至少一个在已经 `TRACKING` 后真正进入 `LOST`、再重新回到 `TRACKING` 的 `purpose=loss_recovery` bag。计划中的每个场景都必须有独立 `bagSha256`；哈希覆盖该 bag 目录内的 `metadata.yaml` 和全部存储文件。预检同时核对三个候选文件，拒绝符号链接、路径逃逸和包含 `/cmd_vel`、`/tf`、定位结果等自证输出的 bag。

先准备不带哈希的 `validation_plan.draft.json`，再生成一个新文件；封存命令拒绝覆盖已有计划，并自动填入候选文件哈希和每个 bag 的内容哈希：

```bash
ros2 run go2_validation_runtime validate_validation_suite \
  /data/go2/validation/run-001/validation_plan.draft.json \
  --seal-output /data/go2/validation/run-001/validation_plan.json
```

回放器在每个场景开始和结束时都会重新计算 bag 哈希。三份 trace 完成后，`trace_manifest.json` 逐文件绑定其大小和 SHA-256，同时绑定可跨目录移动保持不变的 `planHash` 和 `sealedInputHash`。发布服务会再次校验计划、bag、trace manifest 和候选文件，并从 trace 独立重算四道门；直接提交几个声称 `passed=true` 的 JSON 不能发布地图。

回放运行时启动未激活的 `candidate` 运行时，强制 `use_sim_time=true` 且 `hardware_output_enabled=false`，不会连接 Unitree SDK 或向真狗发送速度。

```bash
ros2 run go2_validation_runtime validate_validation_suite \
  /data/go2/validation/run-001/validation_plan.json

ros2 launch go2_validation_runtime validation_suite.launch.py \
  plan_path:=/data/go2/validation/run-001/validation_plan.json \
  site_id:=site-001
```

## 真机静态观测

`static_runtime_commissioning` 用于 release 激活后、任何运动测试前的独立门禁。它只创建 ROS 订阅，不创建 publisher/client，不调用 `startPatrol`、定位 reset 或姿态接口。它从 active map store 重新验证 release 哈希，收集两轮小型观测，并要求：

- 运行时实例不变、状态序号增长、地图版本/manifest 精确；
- 定位、安全、最终授权、机身点云、里程计和物理状态话题类型精确且在流动；
- `/navigation/cloud_body` 是 `base_link`，`/Odometry` 是 `odom -> base_link`；
- 狗无物理错误并停稳，运动授权始终为假，`/cmd_vel` 始终为零；
- 安全节点看到的是同一地图且点云新鲜。

定位仍处于 `SEARCHING` 时静态链可以通过，但回执会区分 `localizationTracking=false`。只有六组独立摆放、至少一次 `LOST→TRACKING` 恢复和外部真值能证明自动定位与恢复能力。

在正式发布链中，轨迹目录随后通过 `submit-validation-run` 排入 release worker。worker 只接受数据集根目录下固定名称的三份 trace；它会重算计划和输入哈希、复核 trace manifest，并由 evaluator 独立重算所有门限。地图 release 的验证报告最终同时记录 replay dataset、plan、sealed input 和 trace manifest 四层哈希。
