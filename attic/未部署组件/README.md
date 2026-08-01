# 未部署组件 · 归档说明

## 当前内容:空

原归档的三个文件已按下述处置:

| 文件 | 行数 | 处置 | 原因 |
|---|---:|---|---|
| `patrol_control.py` | 471 | **移回主线** | ⚠️ 归档是错的 —— 现役 `unitree_safe_cmd_node.py:13` 依赖它的 `limit_planar_command` / `point_in_lateral_motion_roi` / `stream_receive_age` 三个函数,均在运动链关键路径上。移走会导致 safe 节点 ImportError,狗无法启动 |
| `waypoint_follower.py` | 1425 | **删除** | 全仓活代码零引用;`setup.py` 的对应 console_scripts 入口已同步移除 |
| `route_quality.py` | 1108 | **删除** | 全仓活代码零引用(仅其自身的单元测试引用,已一并删除) |

## 如何找回

两份被删文件均可从以下任一处取得:
- git 历史:`git show 23eeaa1:attic/未部署组件/waypoint_follower.py`
- 只读快照:`go2_dog_snapshots/2026-07-27_2130_go2_u2_live/mirror/home/unitree/go2_fastlio_ws/src/go2_fastlio_patrol/go2_fastlio_patrol/`

## 教训

`patrol_control.py` 一事说明:判定"是否被使用"时,只查一个调用方是不够的。
本项目此前的记录写"仅被 waypoint_follower(未部署)import",
**漏掉了现役 safe 节点也在 import 它**。
"归档"比"删除"更隐蔽 —— 文件仍在,但 import 路径已断。
