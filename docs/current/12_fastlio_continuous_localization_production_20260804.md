# FAST-LIO 与持续地图定位生产候选运行手册

> 2026-08-04。这是明日现场直接使用的单版本清单，不是真机精度验收结论。

## 生产链路

```text
MID-360 PointCloud2 + IMU
        -> FAST-LIO: /Odometry (odom -> base_link)
        -> 标定点云: /navigation/cloud_body (base_link)
        -> continuous_map_localizer: map -> odom + /localization/status
        -> patrol_runtime_manager: 定位/FAST-LIO/地图版本门
        -> Nav2 FollowPath + MPPI 局部绕障
        -> velocity_smoother -> collision_monitor -> unitree_safe_cmd_node
        -> /cmd_vel -> SDK2 UDP receiver -> Go2
```

运行时只认不可变地图包中的 `qualityProfileId=go2-vgicp-orin-v1`。这个 ID
现在真正解析成完整 ROS 参数并传入 C++ 定位节点；未知 ID、地图版本不一致、
坐标帧不一致或点云时间不对齐都会禁止运动，不用候选默认值继续跑。

定位地图在进程启动时降采样并建立 KD-tree，配准只看当前预测位姿周围 45 m；
移动达到 5 m 才刷新局部目标图。这个范围覆盖 35 m 扫描、6 m 起步/恢复区域和
3 m 粗匹配门，不需要运行中对整张地图重复预处理。

## 上 Orin 后一次做完

1. 在 Ubuntu 22.04 / ROS 2 Humble / aarch64 的目标工作区拉取审核后的分支，执行：

   ```bash
   cd /home/unitree/go2_fastlio_ws
   tools/build_humble_workspace.sh /opt/go2/src/unitree_ros2 /opt/go2/deps
   ```

   必须看到 `go2_map_manager`、`go2_nav2_runtime`、`go2_site_ops`、
   `go2_validation_runtime` 编译成功且 `colcon test-result` 无失败。

2. 安装并启用单套常驻服务：

   ```bash
   deploy/robot_humble/install_runtime.sh \
     --env /home/unitree/.config/go2_runtime.env --enable --start
   systemctl --user status go2-fastlio-base.service go2-active-map-runtime.service
   ```

3. 狗保持站立静止，用同一个 active map 做静态检查：

   ```bash
   source /home/unitree/go2_fastlio_ws/scripts/env_common.sh
   ros2 run go2_validation_runtime static_runtime_commissioning --operator '现场验收员'
   ros2 topic echo --once /localization/status
   ros2 topic echo --once /go2/runtime/trace_status
   ```

   在开始走之前，`mapVersion`和 `qualityProfileId` 必须与 active release 一致；
   `localMapTrackingPoints >= 500`、`localMapCoarsePoints >= 100`；记录器 `writable=true`。

4. 有真实扫描 PCD 时，用同一份输入留下 NDT/GICP/VGICP 的 Orin 结果：

   ```bash
   ros2 run go2_map_manager localization_registration_benchmark \
     /data/go2/maps/MAP_VERSION/artifacts/localization/map.pcd \
     /data/go2/benchmark/current_scan.pcd X Y Z YAW_DEG 4 5 \
     >> /data/go2/runtime_logs/registration-ab.jsonl
   ```

   工具每轮输出三条 JSONL，包含收敛、耗时、残差、内点率和结果位姿。
   该结果用于调参，不会自动改变明日生产使用的 VGICP。

## 现场之后怎么分析

默认目录是 `/data/go2/runtime_logs`，包含：

- `runtime-*.jsonl`：地图/路线/参数档绑定、定位状态和质量数据、FAST-LIO 位姿、点云元数据、
  Nav2 原始速度、平滑速度、碰撞监视后速度与最终速度；
- `performance.jsonl*`：系统和关键进程 CPU/RSS、温度、磁盘、监控唤醒延迟；
- `sdk-events.jsonl*`：SDK 启动归零、看门狗刹车、异常包和退出刹车回执；
- `registration-ab.jsonl`：三种配准在相同输入上的离线对比。

巡检后生成一份不覆盖旧文件的诊断报告：

```bash
source /home/unitree/go2_fastlio_ws/scripts/env_common.sh
ros2 run go2_nav2_runtime runtime_diagnostics \
  --log-dir /data/go2/runtime_logs \
  --output /data/go2/runtime_logs/diagnostic-$(date +%Y%m%d-%H%M%S).json
```

报告会直接列出定位原因分布、恢复次数、配准 deadline miss、局部图最少点数、
定位/控制速度链断在哪一层、CPU/温度峰值，并为所有输入日志记录 SHA-256。

## 仍然必须如实记录的边界

本提交可以在 Mac 上完成 Python/契约回归，但不能代替 aarch64/Humble 的 C++ 编译、
MID-360 真数据配准和真机路线精度。如果现场只有时间做一件事，先确认运行日志
正在持久化再开始走；否则出问题后无法区分是 FAST-LIO、地图配准、局部绕障、
最终安全门还是 SDK 边界。
