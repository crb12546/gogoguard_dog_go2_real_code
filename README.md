# Go2 巡检狗 · 背板代码基线

Unitree Go2 EDU 四足巡检狗背板的源码基线。历史真机是 Jetson Orin NX / Ubuntu 20.04 / ROS 2 Foxy；
本轮目标运行环境是备用 NVMe 上的 Ubuntu 22.04 / ROS 2 Humble，在真机验收通过前不覆盖旧系统。
Livox MID-360 + FAST-LIO 提供局部里程计，GLIM 负责离线建图，固定地图定位 + Nav2 负责巡检；系统接 llyj SaaS 云端。

**代码已在真机上验证**：历史 Foxy 生产基线于 2026-08-01 编译 **9/9 包通过、0 错误**；
目标 Jammy/Humble 用户态于 2026-08-02 在同一 Orin 的隔离 arm64 容器编译 **13/13 包通过**，
持久 ROS 测试 **52 项、0 错误、0 失败**；Humble 建图 PointCloud2 真机源、字段和逐点时间也已
只读验收通过。这仍不是生产部署、完整定位或运动验收。

---

# 当前开发入口

本轮中期重构已经重新核对当前代码、狗端部署和原始巡检 trace。后续开发以下列当前文档为准：

1. [`docs/current/00_system_model.md`](docs/current/00_system_model.md)：机器狗现在到底在做什么。
2. [`docs/current/02_live_dog_audit_20260801.md`](docs/current/02_live_dog_audit_20260801.md)：GitHub、狗端和历史数据的实机核对结果。
3. [`docs/current/01_refactor_strategy.md`](docs/current/01_refactor_strategy.md)：本次重构的边界、顺序和真机切换门禁。
4. [`docs/current/03_navigation_rebuild_decision_20260802.md`](docs/current/03_navigation_rebuild_decision_20260802.md)：GLIM、持续定位、路线和避障的目标技术架构。
5. [`docs/current/05_site_console_interaction_spec_20260802.md`](docs/current/05_site_console_interaction_spec_20260802.md)：现场采集、建图模式安全切换和地图审查台的完整交互契约。
6. [`docs/current/06_continuous_localization_contract_20260802.md`](docs/current/06_continuous_localization_contract_20260802.md)：初始搜索、持续 `map -> odom` 定位和质量门。
7. [`docs/current/07_historical_dataset_audit_20260802.md`](docs/current/07_historical_dataset_audit_20260802.md)：真机备份里的历史 bag 能验证什么、不能证明什么。
8. [`docs/current/09_commissioning_acceptance_matrix_20260802.md`](docs/current/09_commissioning_acceptance_matrix_20260802.md)：离线、静态真机和运动真机分别要什么证据，以及当前是否真正验收。
9. [`docs/current/13_mapping_host_dependency_contract_20260802.md`](docs/current/13_mapping_host_dependency_contract_20260802.md)：建图电脑上 GLIM、Open3D、PDAL/GDAL、Potree 和审查台前端如何锁定、安装和启动验真。

当前仓库按运行边界分为：

```text
src/                              狗上 ROS 2 实时程序
services/go2_mapping_pipeline/   建图主机上的 GLIM 制图流水线
apps/go2_site_console/           现场人员使用的建图交付台
docs/current/                    当前系统事实和已确认决策
```

这不是把三个系统重新揉成一个程序。它们只是在同一仓库共同版本化：现场交付台只能调用版本化 API，
建图主机只生产不可变审阅版和精简真机 release，狗端只接收通过哈希、机器人 ID、雷达 ID 和验收证据核验的
release。三者分别部署、分别启动、分别失败，不共享临时目录。

`docs/baseline/` 保留旧阶段的完整分析和推理过程，但其中的重构结论、文件行号和部分运行口径不是本轮执行依据。

---

# 📖 旧基线资料

### 1️⃣ [`docs/baseline/16_current_problems_and_plan.md`](docs/baseline/16_current_problems_and_plan.md)

**现状 · 问题 · 改法。** 先总后细:

- **第一部分「总的」**(5 分钟)—— 系统在干什么、整体什么状态、四条总问题、打算怎么改
- **第二部分「细的」**—— 13 个子系统,每段一个完整故事:
  **有什么 → 怎么起作用 → 为什么需要 → 现在怎么做 → 问题在哪 → 改成什么**

每段的问题分两类,**别混**:
- 🔧 **结构问题** = 代码位置不对 → **本轮改造解决**
- 🎯 **设计问题** = 逻辑本身有缺陷 → **本轮不碰,属于下一步的新功能**

### 2️⃣ [`docs/baseline/12_one_line_walkthrough.md`](docs/baseline/12_one_line_walkthrough.md)

**一条线走完整个系统**,细到 file:line。**不需要会读代码** ——
每段代码前先白话讲清楚,后面逐行解释,再说这个数字为什么是这个数。

```
⓪ 四条常驻循环 → ① 录制 → ② 定位 → ③ 扶正(两个IMU) → ④ 路线对齐
   → ⑤ 算法(331行) → ⑥ 外壳(1259行) → ⑦ 安全 → ⑧ 搬运+刹车
   → ⑨ 编排(57步) → ⑩ 云端 → ⑪ 观测 → ⑫ 监督 → ⑬ 证据
```

外加五条分支(录制链 / 相机链 / 上传链 / 救援链 / 离线建图)。

### 3️⃣ [`docs/baseline/14_dog_verification.md`](docs/baseline/14_dog_verification.md)

**真机核验记录(2026-08-01)** —— 哪些结论被真狗推翻。

---

## 完整索引

| 文件 | 内容 | 什么时候读 |
|---|---|---|
| **`16_current_problems_and_plan.md`** ★★★ | **现状·问题·改法** | **入口,先读** |
| **`12_one_line_walkthrough.md`** ★★ | 一条线走完整个系统 | 想搞懂怎么流转 |
| **`14_dog_verification.md`** ★★ | 真机核验记录 | 想知道哪些结论被推翻 |
| **`13_file_accounting.md`** ★★ | 213 文件全量归位 | 想查某个文件在哪 |
| **`15_refactor_plan.md`** ★★ | 改造执行细节 + 6 个自我证伪反例 | 开工前读 |
| `01_terms.md` | 术语表 | 按需 |
| `02_flow_timeline.md` | 端到端时序(57 步启动链) | 按需 |
| `03_dataflow.md` | 数据流:一帧点云 → 一个 UDP 包 | 按需 |
| `04_state_and_gates.md` | 状态与门控(7 个共享状态文件) | 按需 |
| `05_dependencies.md` | 组件依赖图 | 按需 |
| `06_invariants.md` ★ | 不变量 —— 改造时不能破坏的约束 | 开工前读 |
| `07_design_intent.md` ★ | 设计意图 —— 哪些"看似 bug"实为有意 | 开工前读 |
| `08_component_inventory.md` | 组件清单 | 按需 |
| `09_measured_baseline.md` | 实测基线数值 | 按需 |
| `10_open_questions.md` | 未解清单 | 按需 |
| `11_prepared_not_deployed.md` ★ | 已备好、未部署的下一代定位方案 | 按需 |

> ⚠️ **两套基准并存,别混**
> - `01`–`11` = 2026-07-27 整机快照(**删代码之前**)
> - `12`–`16` = 本仓库当前状态(**删完之后**)
>
> `01`–`11` **没有写错**,它们记录的是那个时间点的真实状态。
> 但里面描述的一些组件(4G 治理整套、legacy 命令桥等)**现在已从仓库删除**。
>
> 另外 `01`–`11` 引用的 `go2_saas_agent.py` **行号已漂移**(3630 → 3633 行):
> `1–52` 不用调 · `53–480` **+3** · **`481–3184` +5**(绝大多数在此段) · `3186` 之后 +3。
> **每篇顶部都有这个换算表**,不用记。

---

## 四步计划走到哪了

```
① 详细解析背板程序          ✅ 完成(docs/baseline/ 17 篇)
② 删掉肯定用不上的          ✅ 完成(真机编译 9/9 通过验证)
③ 分析代码,给改造方案      ✅ 完成(16 篇 = 主交付,15 篇 = 执行细节)
④ 中期重构                  🚧 进行中（首轮已部署真机；运动安全验证尚未执行）
```

---

## 代码来源与构建

见 [`PROVENANCE.md`](PROVENANCE.md)。要点:

- 源自 2026-07-27 从 Go2 U2 整机抓取的只读快照(88,334 文件 SHA-256 全验)
- **不含编译产物**,部署前必须 `colcon build`(真机实测 5 分 38 秒)
- 另需:云端凭证 `~/.config/go2_saas.env`、基准地图 `maps/console/xbf.pcd`

## 开发回归

```bash
python3 -m unittest discover -s tests -v
PYTHONPATH=src/go2_fastlio_patrol \
  python3 -m unittest discover \
  -s src/go2_fastlio_patrol/test -p 'test_patrol_control.py' -v
python3 -m compileall -q \
  scripts src/go2_fastlio_patrol src/go2_site_ops src/go2_nav2_runtime \
  services/go2_mapping_pipeline apps/go2_site_console/backend tests tools
python3 tools/check_integrity.py
```

当前顶层回归包含 **531 个现役链路/契约测试**（这台 Mac 的系统 Python 因缺少可执行的 NumPy/OpenCV/Open3D/PyYAML 分析环境跳过 29 项），另有 **36 个巡检控制回归**；两组均 0 失败，仓库完整性检查 0 断裂。Linux x86_64 目标环境的 84 个 Python wheel 和 199 个 PDAL/GDAL Conda 包已全部下载并逐包核对 SHA-256，但这不替代正式 Ubuntu 建图电脑上的运行探针。新增覆盖坐标契约、重力对齐的 LIO 初始化、安装外参与 MID360 内参组合、绑定具体狗/雷达的 release 标定包、新场地第一遍走线、按时间戳把现场路线注册到 GLIM `map` 轨迹、参考路线与安装标定的哈希门禁、短时多帧初始定位证据、候选筛选预算与定位失效看门狗、真实机身里程计、MID360 PointCloud2 字段与绝对逐点事件时间、采集高亮、现场 ROS 数据接入、狗端/日常运行互斥的建图模式、双轮消息活性预检、可刷新恢复的预检租约、静态真机验收回执、录包与覆盖证据同步门、采集收尾、可恢复的 rosbag→GLIM 后台、历史 Livox 时间归一化转换、自动 pass marker、OctoMap 跨遍可观测性、按采集轮次注册的 PLY→Potree 同视角对照、可撤回审阅、审阅证据硬门禁、每道审阅任务自动回到标题、现场规则来源、精确禁入多边形、保存前冲突路段高亮、现场人员中文动作提示、Unitree 物理状态门禁、GLIM 任务、Humble/Unitree 依赖锁、历史 bag 证据分级、PLY 到 Potree 的受支持 LAS 桥接、带地图坐标的二维总览、Potree 字节流、不可变地图版本、持续定位状态机、未激活候选地图回放、逐 bag/计划/轨迹三层内容封存、外部真值安全场景、精简真机 release、原子安装、整代运行时切换和发布回执；完整性检查覆盖 Python import、setup.py 入口、SaaS 脚本引用、shell 引用、CMake 源文件和测试 import。历史真机基线为 **Orin Python 3.8.10 全部通过，0 断裂**；本轮目标源码已在真机 Orin 的隔离 Jammy/Humble arm64 用户态完成 13 包构建和 52 项 ROS 测试，并完成建图原始源静态验收，仍需完成安装标定、完整目标运行时、性能与运动验收。

---

## 五件必须知道的事(均已实证)

**① 起点对齐检查是自证的。**
`go2_saas_agent.py:2772` 先把路线旋转平移到狗身上,`:2777` 再检查转完的那份 —— 两处指向同一个文件。

真机数据坐实:同一次巡检,`route_original` 起点 `(6.736, −6.469)` → `route_runtime` `(−0.002, −0.038)` →
`route_horizontal` `(0, 0)`。**1277 个路点整体搬到狗脚下**,那道检查量到的差距只有 3.8 厘米。

**狗摆歪 1° 这件事,链路上没有任何环节能发现**(@436m = 7.61m)。

**② nav2 / AMCL / slam_toolbox 配置零引用,而且比想的更彻底。**
5 份 yaml 没有一行代码读过,**而且 `slam_toolbox` 和 `nav2_bringup` 在狗上根本没装**。
不是"改改就能用",是从来没接上过。

**③ 全系统只有"停"有冗余。**
两条看门狗 + 两把刹车(其中 `go2_sdk2_motion_probe` 绕过 ROS 直连 SDK)。
**位置来源只有 FAST-LIO 一个、路线对齐只有一种、朝向锁完就冻** —— 全是单点。

**④ 雷达驱动比 SLAM 算法本体贵 5.4 倍。**
真机实测:`livox_ros_driver2_node` **1.128 核** vs `fastlio_mapping` **0.210 核**。
稳态第一大 CPU 开销,而且它的配置在我们手里。

**⑤ 雷达和 FAST-LIO 不是开机自启。**
开机只有 4 个服务(命令/视频/补传/有线SSH救援)。雷达+定位是收到巡检命令后才拉起的。
仓库里有 `deploy/systemd_user/go2-fastlio-base.service` 这个文件,但**狗上从未安装**。

目标架构已经新增 `deploy/systemd_user/go2-active-map-runtime.service`：它在基础雷达/FAST-LIO 就绪后常驻启动固定地图定位、Nav2、碰撞监视、最终安全门和 UDP 运动桥。SaaS 的 `startPatrol` 因而只调用已就绪的 `/go2/patrol/start`，不再在命令路径中启动几十个进程。该服务仍未安装到真狗的现役生产目录，必须在安装标定和候选运行时真机验收后切换。
