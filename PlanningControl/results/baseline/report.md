# 闭环仿真性能与消融实验

共 70 次运行，每个场景 5 组起始条件。成功要求到达目标、通过边界与间距检查且没有触发控制器降级。

![控制器对比](comparison.png)

## 完整配置

各栏为成功运行的等权平均，耗时先逐次取 P95。间距列为所有成功运行的最小值。横向误差相对道路中心线，换道场景不统计。车速误差相对 10 m/s 巡航目标，包含加速阶段。

|场景|控制器|成功|横向 RMSE (m)|车速 RMSE (m/s)|Jerk RMS (m/s³)|最小间距 (m)|规划 P95 (ms)|控制 P95 (ms)|
|---|---|---|---|---|---|---|---|---|
|straight|PP|5/5|0.0236|0.5031|0.3845|—|5.2661|0.1071|
|straight|MPC|5/5|0.0234|0.6776|0.1183|—|5.0779|3.8900|
|s_curve|PP|5/5|0.0449|0.4793|0.3683|—|4.9235|0.0862|
|s_curve|MPC|5/5|0.0462|0.6453|0.1248|—|4.2494|3.0067|
|static|PP|5/5|—|0.4807|0.4514|0.8741|9.3243|0.0809|
|static|MPC|5/5|—|0.6656|0.1335|0.9198|8.8954|3.3553|
|slow_car|PP|5/5|—|0.4793|0.4519|0.9060|9.2344|0.0851|
|slow_car|MPC|5/5|—|0.6647|0.1329|0.8940|9.3998|3.5461|

## 完整配置总体表现

每个成功工况等权。超时次数包含所有运行，规划和控制预算分别为 200 和 100 ms。

|控制器|成功|车速 RMSE (m/s)|纵向 Jerk RMS (m/s³)|转角速率 RMS (rad/s)|规划超时|控制超时|
|---|---|---|---|---|---|---|
|PP|20/20|0.4856|0.4140|0.0167|0|0|
|MPC|20/20|0.6633|0.1274|0.0149|0|0|

## MPC 单因素消融

差值为关闭该项后减去完整配置，只统计双方都成功的配对。间距增加为改善，Jerk 和误差降低为改善。破折号表示无适用数据。

|关闭项|完整成功|关闭后成功|配对数|间距变化 (m)|Jerk RMS 变化 (m/s³)|横向 RMSE 变化 (m)|
|---|---|---|---|---|---|---|
|间距代价|10/10|10/10|10|-0.4886|-0.0121|—|
|终点跟车代价|10/10|10/10|10|0.0903|-0.0030|—|
|动态预测|5/5|0/5|0|—|—|—|
|快速纠偏|5/5|0/5|0|—|—|—|

## 未通过的运行

- s_curve / nominal / mpc / fast_settle  no_plan@11.4s
- s_curve / slower / mpc / fast_settle  no_plan@11.8s
- s_curve / faster / mpc / fast_settle  no_plan@11.2s
- s_curve / right / mpc / fast_settle  no_plan@11.4s
- s_curve / left / mpc / fast_settle  no_plan@11.4s
- slow_car / nominal / mpc / predict_motion  no_plan@6.6s, clearance
- slow_car / slower / mpc / predict_motion  no_plan@7.0s
- slow_car / faster / mpc / predict_motion  no_plan@6.2s, clearance
- slow_car / right / mpc / predict_motion  no_plan@6.6s
- slow_car / left / mpc / predict_motion  no_plan@6.6s, clearance

这些结果来自确定性仿真。相同初始工况下，两种控制器会影响各自的下一次规划，结果代表整体闭环表现。耗时受本机负载影响。

[逐次数据](runs.csv) · [配置](config.json) · [原始日志](runs.jsonl)
