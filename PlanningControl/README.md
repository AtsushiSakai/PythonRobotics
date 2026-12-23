# 道路与场景建模

在 PythonRobotics 根目录执行。需要 NumPy、SciPy 和 Matplotlib。

```powershell
conda activate robot_nav
python PlanningControl/preview.py
```

也可以在 VS Code 选择 `robot_nav` 解释器并直接运行 `preview.py`。以下命令依次用于按模块启动、导出图片和运行测试。

```powershell
python -m PlanningControl.preview
python -m PlanningControl.preview --save PlanningControl/scenarios.png
python -m unittest discover -s PlanningControl/tests -v
```

![四个场景的初始状态](scenarios.png)

绿色为自车初始位置，青线为道路参考线，黄色菱形为目标站点。橙色为障碍物，半透明矩形是慢车在 2 秒和 4 秒时的位置。图中只展示道路前段，目标后保留 60 m 供规划器向前查询。

| 名称 | 车道数 | 场景 |
|---|---:|---|
| straight | 1 | 直线巡航 |
| s_curve | 1 | 连续反向弯道 |
| static | 2 | 右车道 x=60 m 处停放车辆 |
| slow_car | 2 | 右车道 x=40 m 处车辆以 4 m/s 前进 |

## 接入规划器

```python
from PlanningControl.environment.scenarios import make_scenario

scene = make_scenario("slow_car")
road = scene.road
s, d = road.project(scene.start.x, scene.start.y)
ref = road.reference(s)
left_xy = road.to_xy(s, road.lane_width)
left_boundary = road.offset_line(road.edges[-1])
future = scene.obstacles_at(1.2 + 2.0)  # 当前仿真时间 1.2 秒，向前预测 2 秒
```

- 自车位置取后轴中心，初速 8 m/s，目标速度 10 m/s。障碍物位置取矩形几何中心，长 4.5 m、宽 2 m。所有角度为弧度。
- 参考线为最右车道中心，左侧为正。车道宽 3.5 m。双车道的边线和分隔线对应 d 为 -1.75、1.75、5.25 m。
- 自定义道路可调用 `Road([(0, 0), (30, 2), (60, 0)], lanes=2)`。沿用上游 CubicSpline2D 的累计弦长参数 s，近似弧长。默认采样间隔不超过 0.25 m。通过 road.s、xy、yaw、curvature 读取采样数组。
- project 适用于无自交、投影唯一的平缓道路。超出道路两端时投影到端点。contains 只判断单点，车辆越界检查还需考虑车身轮廓。
- obstacles_at 使用从场景开始计时的绝对秒数，按固定全局航向匀速外推，不随道路转向。此模块仅提供场景输入，不执行自车控制或碰撞检测。
