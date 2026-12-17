# finenav_detour_planner

`finenav_detour_planner::DetourPlanner` 每周期从机器人当前位置搜索连接段，再拼接参考轨迹后缀。插件注册名和参数命名空间均为 `finenav_detour_planner`。输入和输出只使用位姿。

## 地图接口与搜索

实现独立的 [IWorldView](include/finenav_detour_planner/world_view.hpp)，提供以米为单位的栅格步长、通行判定和 `[0, 1]` 归一化代价。

- 默认执行 2D 八连通 Dijkstra。起点以所在格中心的 `isWalkable` 为准。
- `supportsPoseCheck()` 返回 `true` 时，搜索使用 8 个离散航向。相对起点离散航向，第一步最多转 90°，后续每步最多转 45°。参考点优先使用前方非零长度段的切线角，末端沿用最后一段切线。单点或全部重合时使用机器人朝向。
- 轮廓和余量均由 WorldView 判断。`isPoseLethal` 默认返回 `!isPoseWalkable`。如需贴墙脱困，适配器应覆盖该方法以区分实际碰撞与余量不足。
- 脱困期间允许直接进入可通行位姿。仍在余量内的下一步必须无实际碰撞。当前代价为正时，下一步代价必须严格下降。当前代价为零时，每条脱困路径最多允许 6 次这样的余量内探索。进入可通行区后禁止回到余量内。

搜索以机器人所在格为中心，半径取最远候选格的切比雪夫距离与 `ceil(scan_distance_m / step)` 的较大值。直移和斜移的步长代价分别为 1 和 √2，边代价为 `step_cost * (1 + obstacle_cost_weight * getCost(neighbour))`。搜索在首次迭代及随后每 64 次迭代检查时间预算。

连接段中间点的高度按步数在机器人与重接点之间线性插值，参考后缀保留原有位姿。空参考轨迹返回有效空输出。步长无效、2D 起点不可通行、SE(2) 起点实际碰撞、超时或无解时透传原参考轨迹。上层仍需负责执行前的安全检查。

## 参数

参数由 [detour_planner.yaml](detour_planner.yaml) 生成。

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `scan_distance_m` | 5.0 | 从最近参考点沿路径向前扫描的距离（m） |
| `blockage_threshold` | 0.8 | 不可通行或代价达到该阈值时触发绕行 |
| `reconnect_offset_m` | 1.0 | 沿参考轨迹越过堵塞点后开始尝试重接的距离（m） |
| `obstacle_cost_weight` | 1.0 | 地图代价权重 |
| `max_planning_time` | 0.1 | 单次搜索时间预算（s） |
| `blockage_release_frames` | 5 | 连续无堵帧数，非正值关闭迟滞 |

迟滞期间只推后重接候选起点，连接段依当前地图代价选路。连续无堵达到第 N 帧时恢复正常重接。再次检测到堵塞会重新计数。最近参考点越过堵塞点、参考轨迹清空、点数或首尾 XY 坐标变化时立即清除锁存。若换线只改变中间点且点数不变，调用方可通过 `reset()` 主动清除锁存。
