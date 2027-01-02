# Frenet 轨迹规划与车辆闭环控制

**Python · NumPy · SciPy · OSQP · Pure Pursuit · LTV-MPC**

前车以 4 m/s 行驶，自车从 8 m/s 加速，目标巡航速度为 10 m/s。系统每 200 ms 从自车实际位置重新规划，在保持车道与向左绕行之间选择，再由控制器执行。下图中的黄色轨迹来自自行车模型积分。

![慢车绕行，橙色圆点表示未来四秒的慢车位置](results/slow_car-mpc.gif)

[算法报告](docs/technical-report.md) · [下载 PDF](output/pdf/technical-report.pdf) · [70 次实验](results/baseline/report.md) · [逐次 CSV](results/baseline/runs.csv) · [运行指南](GUIDE.md)

## 项目贡献

| 问题 | 实现 | 关键代码 |
|---|---|---|
| 规划轨迹能否执行？ | 从后轴状态初始化 Frenet 轨迹，统一车辆约束，按实际加速度和转角反馈重规划 | [规划器](planning/frenet_planner.py) · [调度](planner_demo.py) |
| 慢车会在哪里？ | 恒速度预测、五圆车身包络、相邻采样时刻间的最近距离检查 | [碰撞检测](planning/collision.py) |
| 平滑控制有什么代价？ | 让两种控制器共用场景、执行器和采样时钟，比较车速误差和加速度变化率 | [Pure Pursuit](control/pure_pursuit.py) · [MPC](control/mpc.py) |
| 哪项改动真的有用？ | 单因素消融、失败归档、同工况配对和逐帧回放 | [批量实验](evaluation/benchmark.py) · [回放](replay.py) |

## 实验发现

完整配置各跑 20 次。下表先计算每次运行的指标，再对工况等权平均。速度误差相对 10 m/s 巡航目标，包含加速阶段。

| 控制器 | 通过 | 纵向 Jerk RMS (m/s³) | 巡航速度 RMSE (m/s) | 控制调用 P95 均值 (ms) |
|---|---:|---:|---:|---:|
| Pure Pursuit + P | 20/20 | 0.4140 | 0.4856 | 0.090 |
| LTV-MPC | 20/20 | 0.1274 | 0.6633 | 3.450 |

MPC 的纵向 Jerk RMS 降低 **69.2%**，巡航速度 RMSE 增加 **36.6%**。在另外 30 次消融中，关闭间距代价后，10 组配对的最小车身包络间距平均减少 **0.489 m**。关闭动态预测的 5 次慢车测试均出现规划无解。

![分场景统计](results/baseline/comparison.png)

这些结果来自确定性运动学仿真，不能推断实车表现。闭环对比包含重规划的影响。要单独比较跟踪器，请运行固定参考轨迹实验。

## 从仓库根目录运行

已验证环境为 Windows、Python 3.13。请保留同仓库的 PathPlanning 目录。已有 robot_nav 环境可直接执行后四条命令。

```powershell
python -m pip install -r PlanningControl/requirements.txt
python -m PlanningControl.replay --scene slow_car --controller mpc
python -m PlanningControl.compare_control
python -m PlanningControl.evaluation.benchmark --quick
python -m unittest discover -s PlanningControl/tests -v
```

第一条演示命令生成 `PlanningControl/results/slow_car-mpc.html`，可离线播放、暂停、逐帧和拖动。快速实验运行 14 次，去掉 `--quick` 即运行完整 70 次。详见[完整操作指南](GUIDE.md)。

## 来源与边界

基于 [Atsushi Sakai 等贡献者的 PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)，遵循 [MIT 许可](../LICENSE)。直接复用[三次样条](../PathPlanning/CubicSpline/cubic_spline_planner.py)、[四次多项式](../PathPlanning/FrenetOptimalTrajectory/frenet_optimal_trajectory.py)和[五次多项式](../PathPlanning/QuinticPolynomialsPlanner/quintic_polynomials_planner.py)。本目录实现闭环调度、规划筛选、控制器、评估和可视化。

仅覆盖已知道路与障碍物状态下的前进巡航。规划无解会记录并结束实验，未验证紧急停车、轮胎侧滑或感知误差。

[项目讲解与面试问答](docs/interview.md) · [简历与演示提纲](docs/application.md)
