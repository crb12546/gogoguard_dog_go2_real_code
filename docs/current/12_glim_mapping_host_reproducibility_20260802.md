# GLIM 建图主机可复现性合同（2026-08-02）

## 结论

建图 pipeline 中的 GLIM 和 glim_ros2 提交号原本已经固定，但部署端只假设 `/opt/go2/glim_ws` 和 `/opt/go2/glim/config` 由人工准备好。这不是可复现部署，也无法证明实际运行的二进制就是 pipeline 声明的版本。

现场采集主机以 `dependencies/glim.lock.json` 为安装合同；独立的阿里云离线 worker 使用
`dependencies/glim_jazzy.lock.json`。两者不能混装：

- GTSAM 4.3a0、Iridescence 1.0.3、gtsam_points 1.2.2、GLIM 1.2.2 和 glim_ros2 1.2.2 的完整 commit；
- 现场为 Ubuntu 22.04 / ROS 2 Humble；云端为 Ubuntu 24.04 / ROS 2 Jazzy x86_64；
- `BUILD_WITH_MARCH_NATIVE=OFF`、viewer 开启、OpenCV/相机路径关闭、OpenMP 开启、TBB 关闭；
- `cpu` 和 `gpu` 两个明确 profile，现场默认 `cpu`。

## 安装与启动门禁

`tools/install_glim_workspace.sh` 只接受安全的绝对路径。如果目标目录已有内容但没有一致的封存回执，它拒绝覆盖。新安装会：

1. 从 lock 读取上游仓库和 commit，以 detached HEAD 签出并复核；
2. 先安装 GTSAM、Iridescence 和 gtsam_points 到独立 dependency prefix；
3. 在最终 workspace 路径编译 GLIM 与 glim_ros2，避免搬移 colcon install tree；
4. 复制锁定的 GLIM 原始配置并设为只读；
5. 封存 lock 哈希、上游 commit、Iridescence 子模块状态、profile、根路径、必需二进制和配置哈希；
6. 通过 ROS package prefix、executable 列表和 `ldd` 完成运行时复核。

`deploy/mapping_host/run_acquisition_worker.sh` 在每次启动服务时执行同一验证器。验证失败时服务以配置错误退出，不会开始 rosbag 或伪造制图进度。

## profile 一致性

以前 acquisition worker 调用 `prepare_session()` 时没有传 profile，因此总会使用库函数的 `gpu` 默认值。这会让 CPU 建图主机在开始制图后才失败。现在 `GO2_GLIM_PROFILE` 同时驱动：

- 安装回执的 profile 复核；
- worker 生成每个 session GLIM config 的 `cpu` / `gpu` 选择。

二者不一致时，服务在任何建图任务之前就拒绝启动。

## 未宣称完成的部分

现场采集主机仍需在最终 Ubuntu 22.04 x86_64 电脑完成锁定安装、动态库验真和联机录包验收，
不能拿 macOS 或狗背板冒充。与它分开的云端 Ubuntu 24.04/Jazzy worker 已在 2026-08-03 用历史
真 bag 和原生新格式真机 bag 完成端到端回放；证据见
`docs/current/evidence/native_pointcloud2_cloud_mapping_smoke_20260803.json`。云端通过不替代现场主机验收。
