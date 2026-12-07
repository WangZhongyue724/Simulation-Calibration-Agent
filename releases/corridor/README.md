# J1–J4 四路口干线 R14

- [视频](comparison.mp4) 左侧为实测轨迹重绘，右侧为 R14 标定后仿真。视频采用种子 42。
- [正式基线选择](selected_calibration.json)、[分转向过线误差](evaluation/movements.csv)、[排队](evaluation/queues.csv) 和 [运行安全](evaluation/safety.csv)。
- 两个评价时段为 08:28–08:45 和 08:45–09:00。共用网络位于 `inputs/`，需求和信号按时段保存。运行时按种子和时段选择 `runs/seed*/period*/traffic.sumocfg`。
- 新近右转权限试验没有替代 R14。干线结果属于开发期证据。
