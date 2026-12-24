# PlanningControl 运行指南

## 动态回放与 GIF 导出

![MPC 慢车绕行](results/slow_car-mpc.gif)

在仓库根目录激活 robot_nav，使用 Pillow、Matplotlib 和已有仿真依赖生成回放。导出完成后用浏览器打开 HTML，无需网络或本地服务器。

```powershell
python -m PlanningControl.replay --scene slow_car --controller mpc --html PlanningControl/results/slow_car-mpc.html --gif PlanningControl/results/slow_car-mpc.gif
python -m PlanningControl.replay --scene s_curve --controller pp
```

场景可选 straight、s_curve、static、slow_car，控制器可选 pp 和 mpc。省略输出参数时在 results 下生成“场景-控制器.html”。相同文件名会被覆盖。HTML 内嵌每帧图像，默认只保存在本机。

- 播放器支持拖动、空格暂停、方向键逐帧、0.25 至 4 倍速、全屏和重播。回放基于一次实际闭环仿真，切换参数需要重新生成。
- 画面每 0.1 秒更新。地图显示此刻最新的 5 Hz 规划结果，底部曲线使用 10 Hz 实际执行记录。绿色为选中路径，灰色为其他可行路径，粉色为筛除路径，金色为后轴轨迹。橙色圆点表示未来 1、2、3、4 秒的慢车中心。
- Road offset 是后轴相对右侧车道中心的偏移。Local lateral error 是相对刚执行的计划的法向误差，单位毫米，重规划时使用更新前的计划计算。Body clearance 是当前帧多圆包络间距。速度虚线为巡航目标。
- 原有性能实验只保存执行轨迹，无法还原当时每条候选轨迹。回放命令重新运行仿真并记录规划快照。遇到失败会在最后一帧标记原因。

## 自动化性能评估与消融

[本机实验报告](results/baseline/report.md) · [逐次指标](results/baseline/runs.csv)

在仓库根目录、robot_nav 环境执行以下任一命令。默认按时间新建结果目录，指定 --out 时请选择尚不存在的目录。

```powershell
# 快速检查 14 次
python -m PlanningControl.evaluation.benchmark --quick
# 完整实验 70 次
python -m PlanningControl.evaluation.benchmark --out PlanningControl/results/experiment01
# 用已有日志重新生成 CSV、图和报告
python -m PlanningControl.evaluation.benchmark --report PlanningControl/results/experiment01
```

完整配置为四场景 × 两控制器 × 五种起始条件。默认起速 8 m/s、横向偏移 0，其他四种分别单独改为 7 或 9 m/s、−0.25 或 +0.25 m。每次重新创建控制器。随机性不参与这些工况，不能据此估计真实道路成功概率。

30 次单因素消融固定使用 MPC。静态和慢车场景分别关闭间距代价或终点跟车代价，慢车场景另测关闭动态预测，S 弯另测关闭 2 秒快速纠偏。关闭预测仅冻结规划时域内的障碍物，下一次规划仍更新观测。执行后始终用真实障碍物运动及原有硬约束检查。

- 成功要求 30 秒内到达目标、无车身包络越界、障碍物间距至少 0.3 m 且无控制器降级。no_plan 表示无解，clearance 表示余量不足，overlap 表示包络重叠。失败记录保留在分母中。超时和横向加速度峰值另外记录。
- 控制频率 10 Hz。jerk_rms、steer_rate_rms 用相邻实际加速度、转角差分计算。peak_lat_acc 是控制周期末横向加速度绝对值的最大值。speed_rmse_mps 相对短时计划速度，cruise_rmse_mps 相对巡航目标。间距为多圆包络间距。
- config.json 记录环境和工况，runs.jsonl 每次运行追加一行，异常包含堆栈。按 trace 文件名读取本地 NPZ，x、y、yaw、d 为 20 Hz 状态，samples 为 10 Hz 控制记录，columns 给出列名。plan_ms 与 control_ms 为每次调用耗时。NPZ 默认不加入 Git，重新运行可生成。

## MPC 横纵向联合控制

在仓库根目录的 robot_nav 环境执行。使用 NumPy、SciPy、Matplotlib 和 OSQP 1.x（本机 1.1.3）。

```powershell
python -m PlanningControl.control_demo --controller mpc
python -m PlanningControl.control_demo --controller mpc --save PlanningControl/mpc.png --csv PlanningControl/mpc.csv
python -m PlanningControl.compare_control
python -m unittest discover -s PlanningControl/tests
```

![MPC 四场景仿真](mpc.png)

每辆车单独创建一个 `MPC(car.params)`，每 0.1 秒调用
`controller.solve(car.state, path, elapsed, applied_acceleration=car.applied.acceleration)`。
elapsed 为本次规划的相对时间，重规划后归零。预测 12 步，规划剩余时域至少要有 1.2 秒。

- 以位置、速度、航向误差为状态，围绕时序参考轨迹对自行车模型的中点积分公式逐步线性化。参考加速度来自速度差分，参考转角为 atan(轴距 × 曲率)。保留参考轨迹与模型预测之间的残差。
- 消去预测状态，用 OSQP 每个周期求解一次含 24 个控制变量的二次规划。目标包括状态误差、控制量相对参考输入的偏差及输入变化。上一周期解向前移一步作为初值，仅执行第一组加速度和转角。
- 约束速度、加减速度、前轮转角、转角变化率和纵向 jerk（默认 4 m/s³）。第一步以上次实际加速度和当前转角为基准。碰撞、边界和横向加速度检查由规划层负责。
- 缺少足够长的轨迹或求解失败时请求最大制动并保持当前转角，该降级指令优先于 jerk 限制。status 和 failures 记录求解状态与降级次数。演示遇到规划无解会直接报告失败。
- 联调时将纵向多项式改用采样弧长，输出 s 仍对应道路样条参数。单车道在 2 秒内完成横向纠偏，其余时段保持中心。双车道保留 4 至 5 秒的换道时域。两个控制器共用这些改动。

固定轨迹对比关闭重规划。两车从横向偏移 0.3 m、初速 8 m/s 开始，跟踪同一条 9 m/s 的 S 弯，运行 18 秒。每 0.1 秒记录后轴中心相对道路的法向偏移和速度误差。P95 仅统计控制调用，受机器负载影响。此实验与每 0.2 秒更新参考的闭环演示分开评价。

## Pure Pursuit + 纵向 P 闭环

在仓库根目录使用 robot_nav 环境运行。第一条打开对比图，第二条无窗口导出图片和逐周期数据。

```powershell
python -m PlanningControl.control_demo
python -m PlanningControl.control_demo --save PlanningControl/control.png --csv PlanningControl/control.csv
python -m unittest discover -s PlanningControl/tests
```

![四场景闭环结果](control.png)

每 0.2 秒按当前车辆状态重规划，每 0.1 秒调用一次
`PurePursuit().solve(state, path, elapsed)`，车辆以 0.05 秒积分两步。
elapsed 是本次规划已过去的秒数，每次重规划后从零开始。

- 横向以车辆后轴为圆心，预瞄半径为 2 + 0.2v 米。从最近轨迹点向前找圆与折线的交点，剩余轨迹较短时使用终点。将目标转换到车身坐标，按实际距离计算前轮转角。车辆模型执行转角变化率限制。
- 纵向 P 增益为 1.2 /s。预读 1 秒后的规划速度，超出时域时取末速度，避免重规划时直接使用起点速度得到零加速度。控制器对转角与加速度限幅。
- 控制器收到空轨迹、过期轨迹或车后目标时请求制动。演示遇到规划无解会停止并报告失败，不验证紧急停车。
- CSV 每行对应控制周期末的状态。local_error_m 和 plan_speed_mps 按重规划前的轨迹在对应时刻计算，只反映 0.1 至 0.2 秒的短时跟踪。road_offset_m 为相对右侧车道中心的有符号偏移，绕行时含主动换道位移。图中橙色障碍物标在初始位置，间距检测使用实时位置。

## 运行四场景滚动规划（仅前馈）

在仓库根目录的 robot_nav 环境中执行。

```powershell
python -m PlanningControl.planner_demo
python -m PlanningControl.planner_demo --save PlanningControl/frenet.png
python -m unittest discover -s PlanningControl/tests -v
```

![滚动规划](frenet.png)

金色为实际仿真轨迹。绿色为第 2.4 秒的车身和选中轨迹，灰线包括被拒绝的候选，橙色为该时刻的障碍物。慢车继续向前运动。单车道的多个速度方案在平面上重叠。

```python
from PlanningControl.environment.scenarios import make_scenario
from PlanningControl.vehicle.bicycle_model import BicycleModel
from PlanningControl.planning.frenet_planner import FrenetPlanner

scene = make_scenario("slow_car")
car = BicycleModel(scene.start)
planner = FrenetPlanner(scene, car.params)
path = planner.plan(car.state, now=0.0, acceleration=car.applied.acceleration)
if path is not None:
    print(path.t, path.x, path.y, path.yaw, path.v, path.a, path.curvature)
print([p.rejection or p.cost for p in planner.candidates])
```

- now 为绝对仿真秒数，path.t 从本次规划起算。每轮从后轴状态投影，横向五次多项式采样车道中心，纵向四次多项式采样目标速度及低 2、4 m/s 的正速度。时域 4、4.5、5 秒，间隔 0.1 秒。
- 检查速度、纵向加速度、横向加速度、转角和转角变化率。两车各用五个覆盖车身的圆，沿相邻采样时刻的相对圆心线段检查最小间距，默认预留 0.3 m。道路边界在采样时刻检查。参考线按累计弦长近似弧长。
- 对可行轨迹比较纵横向 jerk、终速误差、终点偏移、时长、障碍间距和终点跟车距离。权重是演示初值。仅支持向前巡航，停车、反向、道路剩余长度不足或无可行解时可能返回 None，调用方需单独处理。
- 这个前馈示例每 0.2 秒重规划，按加速度与曲率执行 4 个 0.05 秒的车辆模型步。到达目标站点后检查执行轨迹的边界和包络间距。无解即停止演示。需要反馈控制时运行 control_demo。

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
