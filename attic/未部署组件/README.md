# 未部署组件 · 归档说明

这些代码**写好了、带单元测试、但从未在生产巡检中运行过**。
归档而非删除,因为它们是"当年为什么失败"的唯一证据。

## 内容

| 文件 | 行数 | 说明 |
|---|---:|---|
| `waypoint_follower.py` | 1425 | **完整控制器**,含横向纠偏。现役是 `waypoint_follower_go2_2.py`(330 行,纯追踪) |
| `patrol_control.py` | 471 | 上者的控制库。含 `line_follow_command` / `predict_lateral_error` / `feedback_motion_scale` 等 11 个函数,**现役 follower 一个都没 import** |
| `route_quality.py` | 1108 | **完整录制流水线**:录→洗→验。含 `OdometryQualityGate` / `AdaptiveRouteSampler` / `simplify_rdp` / `validate_route_report`。现役是 `route_recorder.py`(133 行) |

## 为什么保留

用户口述:"跑起来非常不稳,不知道为什么",因而回退到简化版。

而时间线显示:
```
7/15–7/16  这批代码密集调参(10 个 .bak)
7/25       坐标系水平化才统一
```
**它们是在一个歪 34.324° 的世界坐标系里被调的。**
这只是时间相关性、不构成因果,但删掉之后就再也无法验证这个假设。

## 使用方式

如需在当前(已水平化)条件下复测:
1. 恢复到 `src/go2_fastlio_patrol/go2_fastlio_patrol/`
2. `setup.py` 的 `console_scripts` 中 `waypoint_follower` 入口仍在
3. 对照 `docs/baseline/09_measured_baseline.md` 的 8 项基线判断是否改善
