# Go2 巡检狗 · 背板代码基线

Unitree Go2 EDU 四足巡检狗背板(Jetson Orin NX / Ubuntu 20.04 / ROS2 Foxy)的源码基线。
Livox MID-360 + FAST-LIO 激光 SLAM 定位;人工录 CSV 路线 → 自动巡线;接 llyj SaaS 云端。

---

## 想读懂这套系统,从这里开始

### 👉 [`docs/baseline/12_one_line_walkthrough.md`](docs/baseline/12_one_line_walkthrough.md)

**一条线走完整个系统**,细到 file:line。
从"你想让狗走一条固定路线"一句话出发,每一步都是上一步逼出来的:

```
⓪ 五条常驻循环 → ① 录制 → ② 定位 → ③ 扶正 → ④ 路线对齐
   → ⑤ 算法(331行) → ⑥ 外壳(1259行) → ⑦ 安全 → ⑧ 搬运+刹车
   → ⑨ 编排(57步) → ⑩ 云端 → ⑪ 观测 → ⑫ 监督 → ⑬ 证据
```

外加五条分支(录制链 / 相机链 / 上传链 / 救援链 / 离线建图)。

### 👉 [`docs/baseline/13_file_accounting.md`](docs/baseline/13_file_accounting.md)

**213 个团队文件逐个归位** —— 上面那条线装得下多少代码。
**56 个在线上,18 个够不着**(零引用 / 悬空链 / 编译了没人跑),逐个点名。

---

## 完整文档索引

见 [`docs/baseline/00_README.md`](docs/baseline/00_README.md)。

| 文件 | 内容 |
|---|---|
| **`12_one_line_walkthrough.md`** ★★ | **一条线走完整个系统** —— 入口 |
| **`13_file_accounting.md`** ★★ | **213 文件全量归位** |
| `01_terms.md` | 术语表 |
| `02_flow_timeline.md` | 端到端时序(57 步启动链) |
| `03_dataflow.md` | 数据流:一帧点云 → 一个 UDP 包 |
| `04_state_and_gates.md` | 状态与门控(7 个共享状态文件) |
| `05_dependencies.md` | 组件依赖图 |
| `06_invariants.md` ★ | 不变量 —— 改造时不能破坏的约束 |
| `07_design_intent.md` ★ | 设计意图 —— 哪些"看似 bug"实为有意 |
| `08_component_inventory.md` | 组件清单(不下删除结论) |
| `09_measured_baseline.md` | 实测基线数值 |
| `10_open_questions.md` | 未解清单 |
| `11_prepared_not_deployed.md` ★ | 已备好、未部署的下一代定位方案 |

> ⚠️ **基准不同**:`01–11` 基于 2026-07-27 整机快照(删除前);
> `12–13` 基于本仓库 `8b3d789`(删除后)。行号以各自声明为准。

---

## 代码来源与构建

见 [`PROVENANCE.md`](PROVENANCE.md)。要点:

- 源自 2026-07-27 从 Go2 U2 整机抓取的只读快照(88,334 文件 SHA-256 全验)
- **不含编译产物**,部署前必须 `colcon build`
- 另需:云端凭证 `~/.config/go2_saas.env`、基准地图 `maps/console/xbf.pcd`

## 删除后自检

```bash
python3 tools/check_integrity.py
```
6 项检查:Python import / setup.py 入口 / saas 脚本引用 / shell 引用 /
CMakeLists 源文件 / 测试 import。

---

## 三件必须知道的事(均已 file:line 实证)

**① 起点对齐检查是自证的。**
`go2_saas_agent.py:2772` 先把路线旋转平移到狗身上,`:2777` 再检查转完的那份 ——
两处指向同一个文件。**狗摆歪 1° 这件事,链路上没有任何环节能发现**(@436m = 7.61m)。

**② nav2 / AMCL / slam_toolbox 五份配置零引用。**
配置放好了,没有一行代码读过它们。不是"改改就能用",是从来没接上过。

**③ 全系统只有"停"有冗余。**
两条看门狗 + 两把刹车(其中 `go2_sdk2_motion_probe` 绕过 ROS 直连 SDK)。
定位、路线、朝向,全是单点。
