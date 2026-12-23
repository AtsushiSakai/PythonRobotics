# 道路场景与车辆运动学

## 车辆运动学演示

在仓库根目录的 robot_nav 环境中执行。

```powershell
python -m PlanningControl.vehicle_demo
python -m PlanningControl.vehicle_demo --save PlanningControl/lane_change.png
```

![开环换道](lane_change.png)

演示给定 4 秒的正弦转向输入，随后回正。绿色矩形为不同时刻的车身，黄色曲线为后轴中心轨迹。输入针对初速 8 m/s 设置，未使用障碍物反馈、规划器或控制器。

```python
from PlanningControl.environment.scenarios import make_scenario
from PlanningControl.vehicle.bicycle_model import BicycleModel, ControlCommand

car = BicycleModel(make_scenario("straight").start)
cmd = ControlCommand(acceleration=1.0, steering=0.05)
for _ in range(2):  # 0.1 秒控制周期内执行两个仿真步
    state = car.update(cmd, dt=0.05)
print(state, car.applied, car.lateral_acceleration)
print(car.footprint())
```

- 状态位置取后轴中心，航向角连续累积，左转为正，角度用弧度。轴距 2.5 m，长 4.5 m，宽 2 m，后悬 1 m。footprint() 从左前角起逆时针返回四个世界坐标点。
- 默认仅前进，速度范围 0 到 15 m/s，加速度范围 −3 到 2 m/s²，转角上限 35°，转角变化率上限 30°/s。可用 VehicleParams 修改参数。
- 每步先限制前轮转角变化，再保持该角度按恒曲率圆弧积分。步内达到速度边界后按剩余时间匀速或静止。applied 记录本步平均加速度与所用转角。
- lateral_acceleration 为步末速度平方乘以有符号曲率，仅用于监测。模型不包含轮胎侧滑或附着限制。

## 道路场景预览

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
