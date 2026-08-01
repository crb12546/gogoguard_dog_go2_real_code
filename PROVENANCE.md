# 来源与构建方式

## 这份代码是什么

Go2 EDU 巡检狗背板(`/home/unitree/go2_fastlio_ws`)的**源码基线**。

**来源**:`go2_dog_snapshots/2026-07-27_2130_go2_u2_live/`
—— 2026-07-27 21:41 从 Go2 U2(192.168.123.18)整机抓取的只读快照,
88,334 个文件经 SHA-256 全量复验,0 失败。

## 与首版(commit fe80e13)的区别

首版基于不完整的理解整理,**缺失了运行必需的内容**:
- 缺 `scripts/` 中 91 个文件,其中含 `wait_valid_time.sh`
  —— 它是 `go2-saas-command.service` 的 `ExecStartPre`,开机第一环
- 缺 `bin/go2_builtin_camera_capture` —— 内置相机取流二进制
- 缺 `systemd/` 单元文件

本次为**全量重建**。

## 包含什么 / 不包含什么

**包含**(源码与配置):
```
scripts/    126 个脚本,含 saas 主控 3630 行
src/        7 个 ROS 包 + FAST_LIO + Livox-SDK2 的源码部分
config/     camera.env 等
cpp_tools/  相机取流与 iox 桩库源码
bin/        go2_builtin_camera_capture(aarch64 二进制,不可在 x86/arm-mac 重编)
systemd/    4 个 enable 的单元文件
deploy/
laser_mapping.yaml · livox_lidar_publisher.yaml · go2_start_level_scan.sh
```

**不包含**(及理由):

| 排除项 | 原大小 | 理由 |
|---|---:|---|
| `build/` `install/` | 339 + 89 MB | `colcon build` 生成。含 463 个 `.cmake`、411 个 `.make`、242 个 `.o` |
| `patrol_logs/` | 7.8 GB | 运行日志/rosbag/视频。systemd 会自动 `mkdir -p` |
| `maps/` | 1.7 GB | 7324 个 PCD 产物。基准地图 `console/xbf.pcd` 需另行分发 |
| `bags/` | 2.0 GB | 6 个离线数据集 |
| `log/` | 98 MB | colcon 构建日志 |
| `backups/` | 24 MB | 历史备份 |
| `src/FAST_LIO/{.git,doc,Log}` | 355 MB | **嵌套的 git 历史**(127+91 MB)、论文 PDF 与演示 GIF(97 MB)、调试矩阵(22 MB)。真代码仅 748 KB |
| `src/Livox-SDK2/build` | 109 MB | 编译产物。真代码仅 2.2 MB |
| `src/build/` `src/install/` | 12.5 MB | **有人在源码目录内跑过 colcon 的残留**,带 `COLCON_IGNORE` |
| 104 个 `.bak*` | 3.6 MB | 历史备份。**注意其中 25 个在 `install/` 内,会污染运行目录** |
| 13 个 0 字节的怪文件 | — | `--yaw_deg` `--voxel` `--ros-args` `-p` 等,是**命令行参数被当成文件名创建**的产物(某次脚本引号写错) |

## 部署到狗上的必要条件

1. **必须 `colcon build`**,本仓库不含编译产物
   - `go2_cmd_vel_bridge` 依赖 `third_party/unitree_sdk2_install/lib/libunitree_sdk2.a`(不在本仓库)
   - 编译后须存在:`build/go2_cmd_vel_bridge/go2_sdk2_udp_receiver`(saas 直接执行它)
     `build/fast_lio/fastlio_mapping`、`build/livox_ros_driver2/livox_ros_driver2_node`
2. **云端凭证** `~/.config/go2_saas.env` —— 不在本仓库,systemd 单元会 source 它
3. **基准地图** `maps/console/xbf.pcd`(26 MB)—— 需另行放置
4. systemd 单元装到 `/etc/systemd/system/` 并 enable 4 个

## 完整性验证(重建时执行)

| 验证 | 结果 |
|---|---|
| 巡检 `system_start.json` 记录的代码文件 | ✅ 27/27 全在 |
| saas 引用的 scripts | ✅ 15/15 全在 |
| systemd 引用的脚本 | ✅ 4/4 全在 |
